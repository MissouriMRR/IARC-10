"""Implements the behavior of the Validate state."""

import logging

from state_machine.states.awaiting_task import AwaitingTask
from state_machine.states.state import State
from state_machine.states.validate import Validate


async def run(self: Validate) -> State:
    """
    Implements the run method for the Validate state.

    SKELETON: does nothing yet. Only drone 1 is given validate tasks.

    Returns
    -------
    AwaitingTask : State
        To get the next task.
    """
    logging.info("Validate state running")

    # TODO: Fly to self.target at flight_settings.mission_altitude_m (see Scan).
    # TODO: Take images there and run mine detection on them (see Scan).
    # TODO: Pass the image corners and mine locations to the taskmaker, which marks those
    # cells validated and adds the mines (the "scan task complete" handler, #93). Drone 1
    # owns the taskmaker, so this is a direct call, not an interdrone message.
    # After the MVP, a Guide state goes between this state and AwaitingTask.

    logging.warning("Validate is not implemented yet")
    return AwaitingTask(self.drone, self.flight_settings, self.interdrone)


# Setting the run_callable attribute of the Validate class to the run function
Validate.run_callable = run
