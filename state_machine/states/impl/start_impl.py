"""Implements the behavior of the Start state."""

import asyncio
import json
import logging
import os
import time

import dronekit

from state_machine.flight_settings import SimMode
from state_machine.interdrone import CMD_MSG, get_input_or
from state_machine.states.start import Start
from state_machine.states.state import State
from state_machine.states.takeoff import Takeoff
from vision.Cameras.baseCamera import BaseCamera

# Paths in these configs are relative to the repo root, since that is the service
# WorkingDirectory.
VISION_CONFIG_PATH = "./vision/config.json"
AIRSIM_VISION_CONFIG_PATH = "./vision/airsim_config.json"

# Longer than a normal load, which takes up to about a minute on a Pi.
CAMERA_LOAD_TIMEOUT_S: float = 90.0
CAMERA_LOAD_ATTEMPTS: int = 3
CAMERA_RETRY_DELAY_S: float = 5.0


def _open_camera(sim_mode: SimMode | None) -> BaseCamera:
    """
    Open the camera for this sim mode and load its model.

    Blocks for seconds (up to about a minute on a Pi), so run it in a thread.
    """
    airsim: bool = sim_mode is SimMode.AIRSIM
    with open(AIRSIM_VISION_CONFIG_PATH if airsim else VISION_CONFIG_PATH) as config_file:
        vision_config = json.load(config_file)

    # Checked here because ultralytics tries to download a missing model instead of failing.
    model_path: str = vision_config["modelPath"]
    if not os.path.isfile(model_path):
        raise FileNotFoundError(f"Camera model file not found: {os.path.abspath(model_path)}")

    # Imported here, not at module level: picamera2 only exists on a Pi, and run.py has to
    # start on machines without a camera.
    if airsim:
        from vision.Cameras.MrrsimCamera.MrrsimCamera import MrrsimCamera

        camera = MrrsimCamera(vision_config)
    else:
        from vision.Cameras.RPICamera.RPICamera import RPICamera

        camera = RPICamera(vision_config)
    camera.initialize_camera()
    return camera


async def _load_camera(sim_mode: SimMode | None) -> BaseCamera:
    """Open the camera in a thread, with a time limit and retries. Raises if it can't."""
    attempt: int = 1
    while True:
        try:
            return await asyncio.wait_for(
                asyncio.to_thread(_open_camera, sim_mode), CAMERA_LOAD_TIMEOUT_S
            )
        except (TimeoutError, ImportError):
            # A timed-out thread can't be stopped and may still hold the camera, and a
            # missing package won't appear, so retrying either is pointless.
            raise
        except Exception:
            if attempt >= CAMERA_LOAD_ATTEMPTS:
                raise
            logging.warning(
                "Camera setup attempt %d of %d failed, retrying in %.0fs",
                attempt,
                CAMERA_LOAD_ATTEMPTS,
                CAMERA_RETRY_DELAY_S,
                exc_info=True,
            )
        attempt += 1
        await asyncio.sleep(CAMERA_RETRY_DELAY_S)


async def run(self: Start) -> State:
    """
    Implements the run method for the Start state.

    This method establishes a connection with the drone, waits for the drone to be
    discovered, opens the camera, ensures the drone has a global position estimate, arms the drone,
    and transitions to the Takeoff state.

    Returns
    -------
    Takeoff : State
        The next state after the Start state has successfully run.

    Notes
    -----
    This method is responsible for initializing the drone and transitioning it to the
    Takeoff state, which is the next step in the state machine.

    """
    try:
        logging.info("Start state running")

        await self.drone.connect_drone()
        self.drone.vehicle.mode = dronekit.VehicleMode("GUIDED")

        # Open the camera async so it's ready when flight starts
        try:
            self.drone.camera = await _load_camera(self.flight_settings.sim_mode)
            logging.info("Camera ready")
        except Exception:
            # Not fatal: a plain TAKEOFF doesn't need the camera. Takeoff refuses a mission.
            logging.exception("Camera setup failed -- this drone will refuse START_MISSION")

        # TODO: Drone 1 creates the taskmaker here (#93).
        # TODO: Drone 1 also pings the app, and answers a start command with a Nack if it
        # arrives before every other drone has answered a ping.

        # Wait until this drone can arm and every other drone answers a ping.
        # is_armable is checked first since it's a local property, while pinging
        # costs a network round trip -- during the (much longer) wait for EKF/GPS
        # convergence there's no point putting ping traffic on the network at all.
        ping_ok: bool = False
        ever_armable: bool = False
        prev_armable: bool = False
        wait_started: float = time.monotonic()
        while True:
            armable: bool = self.drone.vehicle.is_armable
            if armable and not ever_armable:
                ever_armable = True
                logging.info(
                    "Drone %s became armable after %.1fs -- starting pings",
                    self.drone.id,
                    time.monotonic() - wait_started,
                )
            elif prev_armable and not armable:
                # EKF/GPS can fall back out of a converged state. Without this the
                # regression is indistinguishable from a ping failure in the log.
                logging.warning("Drone %s is no longer armable", self.drone.id)
            prev_armable = armable
            if armable:
                ping_ok = await self.interdrone.ping_drones()
                if ping_ok:
                    break
            logging.info("Waiting to start -- armable: %s, ping: %s", armable, ping_ok)
            await asyncio.sleep(1.0)
        logging.info("All drones connected and armable")

        # Wait until the drone has a global position estimate
        # ^Check if itself is ready to arm
        if self.flight_settings.mission_type == "Prompted":
            # A prompted run can be started from the console *or* from the app.
            # The app's ARM only ever lands in interdrone.cmd_msg, so waiting on
            # the console alone leaves the drone parked at this prompt with the
            # command already delivered and nothing looking at it.
            def armed_by_app() -> bool:
                return self.interdrone.get_cmd_msg() == CMD_MSG.ARM

            msg: str | None = await get_input_or(
                "Type 'arm' to arm the drone and start the mission: ", armed_by_app
            )
            while msg is not None and msg.strip().lower() != "arm":
                msg = await get_input_or(
                    "Invalid input. Type 'arm' to arm the drone and start the mission: ",
                    armed_by_app,
                )
            if msg is not None:
                # Armed from the console. Publish it the same way the app's ARM
                # would have, since later states and the app's swarm status both
                # read cmd_msg to decide what this drone is doing.
                self.interdrone.set_cmd_msg(CMD_MSG.ARM)
        else:
            while self.interdrone.get_cmd_msg() != CMD_MSG.ARM:
                await asyncio.sleep(0.1)

        if self.drone.id == 1:
            for drone_id in self.flight_settings.drones_in_mission:
                if drone_id != self.drone.id:
                    await self.interdrone.send_ARM((drone_id,))
            logging.info("Waiting for all drones to be armed...")
        # Drone 1 arms last, so it doesn't sit armed while another drone is still getting
        # ready (e.g. loading its camera) and answering ARM with a NACK.
        while (
            not await self.interdrone.all_armed() or self.interdrone.get_cmd_msg() == CMD_MSG.DISARM
        ):
            await asyncio.sleep(0.1)

        await self.drone.arm()

        return Takeoff(self.drone, self.flight_settings, self.interdrone)
    except asyncio.CancelledError as ex:
        logging.error("Start state canceled")
        raise ex  # noqa: TRY201
    finally:
        pass


# Setting the run_callable attribute of the Start class to the run function
Start.run_callable = run
