"""Implements the behavior of the AwaitingTask state."""

import logging

from state_machine.states.awaiting_task import AwaitingTask
from state_machine.states.land import Land
from state_machine.states.state import State


async def run(self: AwaitingTask) -> State:
    """
    Implements the run method for the AwaitingTask state.

    SKELETON: tasks don't exist yet, so this lands straight away rather than leave the
    drone hovering.

    Returns
    -------
    Land : State
        Always, until tasks are implemented.
    """
    logging.info("AwaitingTask state running")

    # TODO: Before asking for a task, return Land if
    # self.drone.time_exceeded(self.flight_settings.max_flight_time). In a RealTimeGen
    # mission nothing else checks the flight time limit.

    # TODO: Get the next task.
    # - Drone 1: call the taskmaker's getTask function directly (#93).
    # - Drones 2-4: send a "request task" message with this drone's ID and location to
    #   drone 1 (#96), then poll interdrone for the reply. Use asyncio.sleep between polls
    #   so the interdrone loop keeps running, and resend if no reply arrives.

    # TODO: Return the state that carries out the task:
    # - Scan task (drones 2-4):  Scan(..., target=(lat, lon))
    # - Validate task (drone 1): Validate(..., target=(lat, lon))
    # - Center task (any drone): Center(...)
    # - Land task (any drone):   Land(...)
    # - No task available:       wait here and ask again

    logging.warning("AwaitingTask is not implemented yet -- landing")
    return Land(self.drone, self.flight_settings, self.interdrone)


# Setting the run_callable attribute of the AwaitingTask class to the run function
AwaitingTask.run_callable = run
