"""Implements the behavior of the Land state."""

import asyncio
import logging

from state_machine.states.land import Land


async def run(self: Land) -> None:
    """
    Implements the run method for the Land state.

    Flies back above the home location at mission altitude and lands there
    (Drone.return_to_launch). Land is terminal: it returns no next state, so the
    state machine finishes once the drone has landed and disarmed.

    """
    try:
        logging.info("Land state running")

        if self.drone.position_stream is not None:
            self.drone.position_stream.cancel()
            self.drone.position_stream = None

        # TODO: Fly to a landing spot passed into this state instead of home (#81). Keep it
        # optional: the LAND command and failsafes create this state without one.
        await self.drone.return_to_launch(self.flight_settings.mission_altitude_m)

        logging.info("Land state complete.")
        return
    except asyncio.CancelledError as ex:
        logging.error("Land state canceled")
        raise ex  # noqa: TRY201


# Setting the run_callable attribute of the Land class to the run function
Land.run_callable = run
