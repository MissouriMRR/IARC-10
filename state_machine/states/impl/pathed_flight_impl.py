"""Implements the behavior of the PathedFlight state."""

import asyncio
import logging

import flight.flight_log as flight_log
from flight.waypoint import Waypoint
from state_machine.drone import MISSION_ALTITUDE_M
from state_machine.state_tracker import (
    update_drone,
    update_flight_settings,
    update_state,
)
from state_machine.states.land import Land
from state_machine.states.pathed_flight import PathedFlight
from state_machine.states.state import State


def _capture_photo(self: PathedFlight, waypoint: Waypoint) -> None:
    """Takes one photo where the drone is now and keeps it on Drone.last_captured_image."""
    camera = self.drone.camera
    if camera is None:
        logging.warning("drone %d has no camera configured -- skipping photo", self.drone.id)
        return

    image = camera.capture_image(only_metadata=False)
    if image is None or image.image is None:
        logging.warning("drone %d: camera capture failed -- skipping photo", self.drone.id)
        return

    self.drone.last_captured_image = image
    flight_log.event(
        "photo_captured",
        waypoint=flight_log.waypoint_brief(waypoint),
        size=image.image.size,
    )


async def run(self: PathedFlight) -> State:
    """
    Implements the run method for the PathedFlight state.

    Flies this drone's route from the mission config's flight_path in order, at
    MISSION_ALTITUDE_M, taking one photo at each waypoint, then lands. No planner and
    nothing shared with other drones. FlightSettings.from_mission_config has already
    checked that this drone has a route.

    Returns
    -------
    Land : State
        Once the route is flown, or FlightSettings.max_flight_time has been exceeded.

    Raises
    ------
    asyncio.CancelledError
        If the execution of the PathedFlight state is canceled.
    """
    try:
        update_state("PathedFlight")
        update_drone(self.drone)
        update_flight_settings(self.flight_settings)
        logging.info("PathedFlight state running")

        route = self.flight_settings.flight_path[str(self.drone.id)]
        self.drone.resetWaypoints(
            [
                Waypoint(self.drone.id, point["lat"], point["lon"], name=f"path_{i}")
                for i, point in enumerate(route)
            ]
        )
        flight_log.event("pathed_route_loaded", waypoints=len(route))

        while self.drone.waypoints:
            if self.drone.time_exceeded(self.flight_settings.max_flight_time):
                flight_log.event("pathed_time_exceeded", remaining=len(self.drone.waypoints))
                break

            reached = await self.drone.gotoWaypoint(altitude_m=MISSION_ALTITUDE_M)
            self.drone.last_reached_waypoint = reached
            _capture_photo(self, reached)
            update_drone(self.drone)

        flight_log.event("pathed_route_done")
        return Land(self.drone, self.flight_settings, self.interdrone)
    except asyncio.CancelledError as ex:
        logging.error("PathedFlight state canceled")
        raise ex


# Setting the run_callable attribute of the PathedFlight class to the run function
PathedFlight.run_callable = run
