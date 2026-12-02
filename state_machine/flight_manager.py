"""Tests the state machine."""

import asyncio
import logging

import dronekit

import flight.flight_log as flight_log
from state_machine.drone import Drone
from state_machine.drone_state import DroneState
from state_machine.state_machine import StateMachine
from state_machine.states import Start
from state_machine.flight_settings import FlightSettings, SimMode
from state_machine.interdrone import Interdrone

# How long run_manager waits, after the state machine goes idle, for a
# cancel-and-restart to bring it back before treating the flight as finished.
# A restart takes a couple of event loop passes; this is generous.
RESTART_GRACE_S: float = 2.0


class FlightManager:
    """
    Class that manages the state machine, kill switch, and gracefully exiting the program.

    Methods
    -------
    __init__(self) -> None
        Initialize a flight manager object.
    run_manager(flight_settings: FlightSettings) -> Awaitable[None]
        Run the state machine until completion in a separate process.
        Sets the drone address to the simulation or physical address.
    _run_state_machine(drone: Drone) -> None
        Create and run a state machine until completion in the event loop.
        This method should be called in its own process.
    run_kill_switch(state_machine_process: Process, drone: Drone) -> None
        Create and run a kill switch in the event loop.
    _kill_switch(state_machine_process: Process, drone: Drone) -> Awaitable[None]
        Enable the kill switch and wait until it activates. The drone should be
        in manual mode after this method returns.
    _graceful_exit(drone: Drone) -> Awaitable[None]
        Lands the drone and exits the program.
    """

    def __init__(self) -> None:
        self.drone: Drone = Drone()

    async def run_manager(
        self,
        flight_settings: FlightSettings,
    ) -> None:
        """
        Run the state machine until completion in a separate process.
        Sets the drone address to the simulation or physical address.

        Parameters
        ----------
        flight_settings : FlightSettings
            The flight settings to use.
        """
        self.drone.id = flight_settings.current_drone_ID
        self.drone.use_settings(flight_settings.sim_mode)

        logging.info("Initializing drone connection")
        await self.drone.connect_drone()

        # 5 Hz own-position samples into this drone's JSONL for the whole run.
        position_logger = flight_log.PositionLogger(self.drone)
        position_logger.start()

        if flight_settings.sim_mode is SimMode.AIRSIM:
            self.drone.remove_arming_check()

        interdrone_state: Interdrone = Interdrone(flight_settings, self.drone)

        logging.info("Starting processes")
        state_machine: StateMachine = StateMachine(
            Start(self.drone, flight_settings, interdrone_state),
            self.drone,
            flight_settings,
            interdrone_state,
        )
        state_machine_task: asyncio.Task[None] = asyncio.ensure_future(state_machine.run())
        interdrone_state_task: asyncio.Task[None] = asyncio.ensure_future(
            interdrone_state.start_interdrone()
        )
        # TODO START INTERDRONE TASK IN STATE MACHINE TOO
        asyncio.ensure_future(self.kill_switch(state_machine_task))

        try:
            while True:
                if state_machine.run_task is not None or not state_machine_task.done():
                    await asyncio.sleep(0.25)
                    continue

                # The original task being done no longer means the flight is
                # over: an EMERGENCY_LAND cancels that task and restarts the
                # machine into a new one. Exiting on the first task to finish
                # would tear the process down while the drone is still
                # descending, so give a restart a moment to take hold.
                await asyncio.sleep(RESTART_GRACE_S)
                if state_machine.run_task is None and state_machine_task.done():
                    break

            logging.info("State machine task has completed. Exiting...")
            return
        except KeyboardInterrupt:
            logging.critical(
                "Keyboard interrupt detected. Killing state machine and landing drone."
            )
            state_machine_task.cancel()
            if state_machine.run_task is not None:
                state_machine.run_task.cancel()
            await self._graceful_exit()
        finally:
            position_logger.stop()

    async def kill_switch(self, state_machine_process: asyncio.Task[None]) -> None:
        """
        Enable the kill switch and wait until it activates. The drone should be
        in manual mode after this method returns.
        Continuously check for whether or not the kill switch has been activated.

        Parameters
        ----------
        state_machine_process: asyncio.Task
            The task running the state machine to kill. This task will
            be cancelled.
        """

        # connect to the drone
        logging.debug("Kill switch running")

        await self.drone.connect_drone()
        logging.info("Kill switch has been enabled.")

        while self.drone.vehicle.mode.name != "POSITION":
            await asyncio.sleep(0.5)

        logging.critical("Kill switch activated. Terminating state machine.")

        state_machine_process.cancel()

    async def _graceful_exit(self) -> None:
        """
        Land the drone and exit the program.
        """
        await self.drone.connect_drone()

        logging.critical("Beginning graceful exit. Landing drone...")
        self.drone.vehicle.mode = dronekit.VehicleMode("RTL")
        while self.drone.vehicle.mode.name != "RTL":
            await asyncio.sleep(0.5)

        while self.drone.vehicle.system_status.state != "STANDBY":
            await asyncio.sleep(0.5)

        while self.drone.vehicle.armed:
            await asyncio.sleep(0.5)

        logging.info("Drone landed successfully.")
        logging.info("Drone landed. Exiting program...")
