"""Tests the state machine."""

import asyncio
import logging

import dronekit

from flight import flight_log
from state_machine.drone import Drone
from state_machine.flight_settings import FlightSettings, SimMode
from state_machine.interdrone import Interdrone, log_task_failure
from state_machine.state_machine import StateMachine
from state_machine.states import Start

# How long run_manager waits, after the state machine goes idle, for a
# cancel-and-restart to bring it back before treating the flight as finished.
# A restart takes a couple of event loop passes; this is generous.
RESTART_GRACE_S: float = 2.0

# Flight modes the flight code itself commands. Once the vehicle has been put in
# GUIDED, any other mode means the safety pilot (or an autopilot failsafe) has
# taken over, so the kill switch stands the state machine down.
CODE_COMMANDED_MODES: frozenset[str] = frozenset({"GUIDED", "LAND", "RTL"})

# How often the kill switch polls the flight mode.
KILL_SWITCH_POLL_S: float = 0.25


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
        # Held on self: the event loop keeps only weak references to tasks.
        self._interdrone_task: asyncio.Task[None] = asyncio.ensure_future(
            interdrone_state.start_interdrone()
        )
        self._interdrone_task.add_done_callback(log_task_failure)
        # TODO START INTERDRONE TASK IN STATE MACHINE TOO
        self._kill_switch_task: asyncio.Task[None] = asyncio.ensure_future(
            self.kill_switch(state_machine_task, state_machine)
        )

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

    async def kill_switch(
        self, state_machine_process: asyncio.Task[None], state_machine: StateMachine
    ) -> None:
        """
        Wait for the safety pilot to take over, then stand the state machine down.

        Arms once the vehicle has first reached GUIDED (Start puts it there), so
        the mode it boots in doesn't trip it. From then on, any mode outside
        CODE_COMMANDED_MODES fires it: the state machine is cancelled -- both the
        original run task and any run a cancel-and-restart started -- and the
        pilot keeps manual control.

        Parameters
        ----------
        state_machine_process: asyncio.Task
            The task running the state machine. This task will be cancelled.
        state_machine: StateMachine
            The state machine, so a restarted run (StateMachine.run_task) is
            cancelled too.
        """
        logging.debug("Kill switch waiting for GUIDED")
        while self.drone.vehicle.mode.name != "GUIDED":
            await asyncio.sleep(KILL_SWITCH_POLL_S)
        logging.info("Kill switch has been enabled.")

        while self.drone.vehicle.mode.name in CODE_COMMANDED_MODES:
            await asyncio.sleep(KILL_SWITCH_POLL_S)

        mode = self.drone.vehicle.mode.name
        logging.critical("Kill switch activated (mode=%s). Terminating state machine.", mode)
        flight_log.event("kill_switch", mode=mode, armed=self.drone.vehicle.armed)

        state_machine_process.cancel()
        if state_machine.run_task is not None:
            state_machine.run_task.cancel()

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
