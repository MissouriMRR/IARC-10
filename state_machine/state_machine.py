"""Defines the StateMachine class."""

import asyncio
import logging
import time
from asyncio import Task

import flight.flight_log as flight_log
from flight.utils.goto import FlightInterrupted
from state_machine.drone import Drone
from state_machine.flight_settings import FlightSettings
from state_machine.interdrone import CMD_MSG, Interdrone
from state_machine.states import EmergencyLand, State

# How long `run()` will wait for a previous run to finish tearing down before
# giving up on starting a new one. Only ever nonzero on a cancel-and-restart,
# where the wait is a couple of event loop passes.
RESTART_WAIT_S: float = 5.0


class StateMachine:
    """
    A state machine controlling a drone.

    Attributes
    ----------
    current_state : State
        The state this state machine is currently running.
    drone : Drone
        The drone this state machine controls.
    flight_settings : FlightSettings
        The flight settings this flight uses.
    interdrone : Interdrone
        The interdrone object this state machine uses.
    run_task : Task[None] | None
        The task that runs through the states in a loop. If the state machine
        is not running, this should be None.

    Methods
    -------
    __init__(
        initial_state: State,
        drone: Drone,
        flight_settings: FlightSettings,
        interdrone: Interdrone,
    )
        Initialize a new state machine object.
    run(initial_state: State | None) -> Awaitable[None]
        Run the flight code specific to each state until completion.
    """

    def __init__(
        self,
        initial_state: State,
        drone: Drone,
        flight_settings: FlightSettings,
        interdrone: Interdrone,
    ):
        """
        Initialize a new state machine object.

        Parameters
        ----------
        initial_state : State
            The first state that runs when the state machine is started by the
            `run()` method.
        drone : Drone
            The drone this state machine will control.
        flight_settings : FlightSettings
            The flight settings to use.
        interdrone : Interdrone
            The interdrone communication object to use to coordinate.
        """
        self.current_state: State | None = initial_state
        self.drone: Drone = drone
        self.flight_settings: FlightSettings = flight_settings
        self.interdrone: Interdrone = interdrone
        self.run_task: Task[None] | None = None

        self.interdrone.register_state_machine(self.run)

    async def run(self, initial_state: State | None = None) -> None:
        """Run the flight code specific to each state until completion.

        Parameters
        ----------
        initial_state : State | None
            If provided, sets the state machine's current state. This must
            share the same drone and flight settings as this state machine.

        Raises
        ------
        RuntimeError
            If a previous run is still running after RESTART_WAIT_S.
        """
        if self.run_task is not None:
            # A previous run is usually just finishing its teardown. This is the
            # normal case on a cancel-and-restart: cancel_state() awaits the
            # cancelled inner task, but the run() that owns it only clears
            # run_task on its own next pass through the event loop. Returning
            # early here instead of waiting drops the restart with no error at
            # all -- and the restart that matters most is the one landing the
            # drone.
            deadline: float = time.monotonic() + RESTART_WAIT_S
            while self.run_task is not None and time.monotonic() < deadline:
                await asyncio.sleep(0.01)

            if self.run_task is not None:
                raise RuntimeError(
                    f"cannot start state machine: a previous run is still active after"
                    f" {RESTART_WAIT_S:.0f}s"
                )

        if initial_state is not None:
            self.current_state = initial_state

        if self.current_state is None:
            raise ValueError("No state to run")

        run_task: Task[None] = asyncio.ensure_future(self._run())
        self.interdrone.update_task(run_task)
        self.run_task = run_task
        logging.info("State Machine started")

        # run_task must be cleared on every exit path: run_manager waits while
        # it is set, so an exception escaping a state would hang the program.
        failed_state: State | None = None
        try:
            await run_task
        except asyncio.CancelledError:
            logging.info("State Machine cancelled")
        except FlightInterrupted as ex:
            # The pilot or an autopilot failsafe took the vehicle out of GUIDED.
            logging.warning("State Machine stopped: %s", ex)
        except Exception:
            logging.exception("State Machine stopped on an error")
            # _run leaves current_state on the state that raised.
            failed_state = self.current_state
        finally:
            if self.run_task is not None:
                self.run_task = None

                logging.info("State Machine complete")

        if failed_state is not None:
            await self._land_after_error(failed_state)

    async def _land_after_error(self, failed_state: State) -> None:
        """Land in place after a state raised, if the flight code still has the vehicle.

        Without this, run_manager exits and leaves the vehicle hovering in GUIDED
        with nothing commanding it. Only acts when armed and in GUIDED: any other
        mode means the pilot or an autopilot failsafe already has it.
        """
        try:
            vehicle = self.drone.vehicle
            ours: bool = vehicle.armed and vehicle.mode.name == "GUIDED"
        except Exception:  # pylint: disable=broad-except
            logging.exception("Cannot read the vehicle after a state error; not landing")
            return
        if not ours:
            return

        flight_log.event("error_land", state=failed_state.name)
        if isinstance(failed_state, EmergencyLand):
            # Restarting into the state that just failed could loop; go straight to LAND.
            self.interdrone.command_vehicle_mode("LAND")
            return

        logging.critical(
            "%s failed with the vehicle still in GUIDED -- landing in place", failed_state.name
        )
        # Same as an app EMERGENCY_LAND, so a later LAND command doesn't fly it home.
        self.interdrone.set_cmd_msg(CMD_MSG.EMERGENCY_LAND)
        await self.run(EmergencyLand(self.drone, self.flight_settings, self.interdrone))

    async def _run(self) -> None:
        """Runs the flight code specific to each state until completion."""
        while self.current_state:
            self.interdrone.update_state(self.current_state)
            self.current_state = await self.current_state.run()
