"""Implements the behavior of the Scan state."""

import asyncio
import logging
import math

from flight import flight_log
from flight.waypoint import Waypoint
from state_machine.states.awaiting_task import AwaitingTask
from state_machine.states.scan import Scan
from state_machine.states.state import State
from vision.common.drone_coordinates import DronePose


def _camera_pose(self: Scan) -> DronePose:
    """The drone's current pose, for working out where image pixels are on the ground.

    Altitude comes from self.drone.rangefinder_altitude_agl_m, the only real AGL source
    (GPS/relative-frame altitude drifts with terrain and takeoff-point error). Falls back
    to flight_settings.mission_altitude_m, with a logged warning, if there is no fresh
    rangefinder3 reading. Only for image math, never for flight control.
    """
    vehicle = self.drone.vehicle
    location = vehicle.location.global_relative_frame
    attitude = vehicle.attitude
    altitude_agl_m = self.drone.rangefinder_altitude_agl_m
    if altitude_agl_m is None:
        logging.warning(
            "drone %d: no fresh rangefinder3 reading -- falling back to %.1fm for image math",
            self.drone.id,
            self.flight_settings.mission_altitude_m,
        )
        altitude_agl_m = self.flight_settings.mission_altitude_m

    # DroneKit types these as optional, but they are always set once the drone is flying.
    return DronePose(
        lat=location.lat,  # pyright: ignore[reportArgumentType]
        lon=location.lon,  # pyright: ignore[reportArgumentType]
        altitude=altitude_agl_m,
        # dronekit's Attitude is in radians; DronePose expects degrees.
        yaw=math.degrees(attitude.yaw),  # pyright: ignore[reportArgumentType]
        pitch=math.degrees(attitude.pitch),  # pyright: ignore[reportArgumentType]
        roll=math.degrees(attitude.roll),  # pyright: ignore[reportArgumentType]
    )


def _capture_footprint(self: Scan) -> list[tuple[float, float]] | None:
    """Takes a photo and returns the (lat, lon) corners of the ground it covers, from the
    camera's real FOV/mount geometry. The corners are in order around the edge. None if the
    photo failed or a corner points above the horizon."""
    camera = self.drone.camera
    image = camera.capture_image(only_metadata=False)
    if image is None or image.image is None:
        logging.warning("drone %d: camera capture failed -- skipping photo", self.drone.id)
        return None
    self.drone.last_captured_image = image

    width, height = image.image.size
    top_left, top_right, bottom_left, bottom_right = camera.get_image_corner_coordinates(
        width, height, _camera_pose(self)
    )
    if None in (top_left, top_right, bottom_left, bottom_right):
        logging.warning(
            "drone %d: a corner ray never reached the ground -- no footprint", self.drone.id
        )
        return None
    # Reordered to go around the rectangle, so the corners form a valid polygon.
    return [top_left, top_right, bottom_right, bottom_left]


def _detect_mine(self: Scan) -> tuple[float, float] | None:
    """Runs mine detection and returns the (lat, lon) of the most confident find, or None.

    capture_and_detect_mines() takes its own photo, so this isn't the exact frame
    _capture_footprint used, but the drone is hovering in the same place.
    """
    # TODO: Return every mine in view, not just the most confident one.
    # TODO: Vote over several frames instead of trusting one (useVoting, scanFrames, ... in
    # vision/config.json). vision.BIGVISIONCLASS.Vision.scan does this but isn't wired in.
    camera = self.drone.camera
    detections = camera.capture_and_detect_mines()
    if not detections:
        return None
    best = max(detections, key=lambda d: d.score)
    px, py, _w, _h = best.box
    image_width, image_height = best.imageSize

    ground = camera.get_pixel_coordinate(px, py, image_width, image_height, _camera_pose(self))
    if ground is None:
        logging.warning(
            "drone %d: mine detection's pixel ray never reached the ground", self.drone.id
        )
    return ground


async def run(self: Scan) -> State:
    """
    Implements the run method for the Scan state.

    Flies to self.target, photographs it and looks for mines. Only drones 2-4 are given
    scan tasks. PARTIAL: the results are logged but not sent to drone 1 yet.

    Returns
    -------
    AwaitingTask : State
        To get the next task.

    Raises
    ------
    asyncio.CancelledError
        If the execution of the Scan state is canceled.
    """
    try:
        logging.info("Scan state running")

        lat, lon = self.target
        self.drone.resetWaypoints([Waypoint(self.drone.id, lat, lon, name="scan")])
        reached = await self.drone.gotoWaypoint(altitude_m=self.flight_settings.mission_altitude_m)
        self.drone.last_reached_waypoint = reached
        flight_log.event("scan_waypoint_reached", waypoint=flight_log.waypoint_brief(reached))

        if self.drone.camera is None:
            logging.warning("drone %d has no camera configured -- skipping scan", self.drone.id)
            return AwaitingTask(self.drone, self.flight_settings, self.interdrone)

        # TODO: Check that the photo covers the whole area this task was for. Last year's
        # version climbed 0.5 m and retook the photo until it did, up to 8 times and never
        # above flight_settings.max_flight_height.
        corners = _capture_footprint(self)
        mine = _detect_mine(self) if corners is not None else None
        flight_log.event("scan_result", corners=corners, mine=mine)

        # TODO: Send the corners and mines to drone 1 in an "image" message (#76), including
        # when the photo failed, so the taskmaker knows to hand the task out again.

        return AwaitingTask(self.drone, self.flight_settings, self.interdrone)
    except asyncio.CancelledError as ex:
        logging.error("Scan state canceled")
        raise ex  # noqa: TRY201


# Setting the run_callable attribute of the Scan class to the run function
Scan.run_callable = run
