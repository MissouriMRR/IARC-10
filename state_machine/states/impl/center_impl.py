"""Implements the behavior of the Center state."""

import logging

from state_machine.states.awaiting_task import AwaitingTask
from state_machine.states.center import Center
from state_machine.states.state import State


async def run(self: Center) -> State:
    """
    Implements the run method for the Center state.

    SKELETON: does nothing yet. Vision is writing this state (#71, #80) as "Calibration" on
    the branch State-For-Drones-to-Determine-Exact-Location-Using-Given-Mine-Box, in
    state_machine/states/impl/calibration_impl.py.

    Returns
    -------
    AwaitingTask : State
        To get the next task.
    """
    logging.info("Center state running")

    # TODO: Port vision's algorithm:
    # 1. Fly to this drone's assigned mine, whose exact position is known.
    # 2. Photograph and vote on detections (vision.common.mine_voting.vote_on_frames).
    #    Climb a little if no mine is visible, descend a little if there are several, and
    #    repeat until exactly one is.
    # 3. Move by the mine's offset from the drone until the drone has stayed centered over
    #    it for several checks in a row.
    # 4. Save the known position minus the GPS position as this drone's GPS offset.
    # 5. Report the center task complete, to the taskmaker on drone 1 or over interdrone
    #    on drones 2-4.

    # TODO: Fix these when porting. The branch's version is untested and can't run as is:
    # - Step 1 passes lat/lon to a move command that takes meters north/east. UNSAFE TO FLY.
    #   Use flight.utils.goto.move_to for lat/lon targets.
    # - move() is awaited but isn't async, and doesn't wait for the drone to arrive.
    # - Losing sight of the mine in step 3 crashes it: the offset is then None.
    # - Its loops have no timeout or attempt limit.
    # - The vehicle and camera are self.drone.vehicle and self.drone.camera.
    # - Mines are indexed by drone ID from 0, but drone IDs start at 1.
    # - It imports state_tracker and gen_predef_path, which no longer exist.
    # - Nothing applies the saved GPS offset to later flight or mine positions.

    logging.warning("Center is not implemented yet")
    return AwaitingTask(self.drone, self.flight_settings, self.interdrone)


# Setting the run_callable attribute of the Center class to the run function
Center.run_callable = run
