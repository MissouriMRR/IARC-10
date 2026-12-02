"""Defines the Drone class for the state machine."""

import asyncio
import collections
import collections.abc
import logging
import os
import sys
import time
from typing import Any, NamedTuple

# dronekit uses removed collections aliases (Python 3.10+)
collections.MutableMapping = collections.abc.MutableMapping  # type: ignore[attr-defined]
collections.Mapping = collections.abc.Mapping  # type: ignore[attr-defined]
collections.MutableSet = collections.abc.MutableSet  # type: ignore[attr-defined]
collections.Callable = collections.abc.Callable  # type: ignore[attr-defined]

import dronekit

from state_machine.flight_settings import SimMode
from flight.waypoint import Waypoint, segment_distance
import flight.flight_log as flight_log
from flight.utils.goto import move_to

# Off by default so a real-mode run never blocks on a console that isn't there.
WAIT_FOR_USER_INPUT: bool = os.environ.get("WAIT_FOR_USER_INPUT", "0") not in (
    "0",
    "false",
    "False",
    "",
)

# Mapping-mission altitude. Paired with the FOV in vision/config.json for photo
# footprint size, and used as the geolocation fallback when the rangefinder is
# stale, so it must match the altitude actually commanded.
MISSION_ALTITUDE_M: float = 2.0

# Groundspeed for every waypoint leg (gotoWaypoint, recall, return_to_launch).
LEG_GROUNDSPEED_M_S: float = 2.0

# The vehicle flies to LEG_TOLERANCE_M whenever it can
LEG_TOLERANCE_M: float = 0.35
LEG_MAX_TOLERANCE_M: float = 0.6

# RNGFND3 is assumed to arrive as DISTANCE_SENSOR id 2 (params are 1-indexed, the
# wire id 0-indexed). Convention, not guaranteed -- verify on real hardware.
RANGEFINDER3_MAVLINK_ID: int = 2

# DISTANCE_SENSOR distances are in centimeters.
_RANGEFINDER_CM_PER_M: float = 100.0

# Rangefinder readings older than this are ignored.
RANGEFINDER_STALE_S: float = 1.0


class CrossPairMineReport(NamedTuple):
    """A mine from the partner side, staged for the planner to apply later."""

    lat: float
    lon: float


class SharedPhotoReport(NamedTuple):
    """A SHARE_PHOTOS entry from the side-mate, staged for the planner to apply later."""

    corner_coordinates: list[tuple[float, float]]
    mines: list[tuple[float, float]]
    # Set for a failed capture (where it was planned); corner_coordinates is then empty.
    failed_at: tuple[float, float] | None = None


class Drone:
    """
    A drone for the state machine to control.

    Wraps the DroneKit Vehicle and is passed to every state. Each state's run()
    is a fresh call, so anything one state hands to the next (waypoints, the
    last photo, planner, route-join progress) is stored here.

    Attributes
    ----------
    address : str
        Connection string for the vehicle; set by use_settings().
    baud : int | None
        Serial baud rate, or None when the address isn't a serial device.
    id : int
        This drone's ID in the mission (1 is the lead / app link).
    vehicle : dronekit.Vehicle
        The connected Vehicle; raises RuntimeError before connect_drone().
    is_connected : bool
        Whether connect_drone() has succeeded.
    sim_mode : SimMode | None
        REAL, SIM or AIRSIM, as set by use_settings().
    waypoints : list[Waypoint]
        The queue gotoWaypoint() flies, head first.
    startTime : float | None
        time.monotonic() at mission takeoff; used by time_exceeded().
    planner, side
        The side's mission planner and the agent driving it (set at Takeoff).
    camera
        The configured camera (set at Takeoff), or None.
    rangefinder_altitude_agl_m : float | None
        Latest fresh rangefinder3 reading in meters AGL, for footprint math.
    mission_path : list[tuple[float, float]]
        The reported route as (lat, lon) points.

    The remaining attributes are mission bookkeeping (data staged by
    interdrone for the planner, and route-join state for EndRun); see the
    comments in __init__.

    Methods
    -------
    use_settings(sim_mode)
        Set the sim mode and the matching connection address/baud.
    connect_drone()
        Connect to the vehicle (idempotent).
    remove_arming_check()
        Skip arming checks (AirSim only).
    arm()
        Arm in GUIDED mode.
    takeoff(takeoff_alt, margin=1.5)
        Climb vertically to takeoff_alt meters.
    gotoWaypoint(altitude_m=MISSION_ALTITUDE_M)
        Fly to the head of the waypoint queue and return that waypoint.
    commandPoint(lat, long, altitude, groundspeed=None, force=False)
        Command a target location without waiting to arrive.
    recall()
        Fly to the nearest field edge.
    return_to_launch()
        Fly home at mission altitude, then land in LAND mode.
    close()
        Close the DroneKit Vehicle.
    currentPosition()
        Live (lat, lon).
    time_exceeded(max_flight_time)
        Whether the mission has run longer than max_flight_time seconds.
    get_mission_iarc_path(buffer_width=0)
        mission_path in the IARC text-reporting format.
    resetWaypoints / updateWaypoints / getWaypoints / getWaypointChecksum
        Replace, extend, read or checksum the waypoint queue.
    """

    def __init__(self, address: str = "", baud: int | None = None, id: int = 0) -> None:
        """Initialize a new Drone object, but do not connect to a drone."""
        self._sim_mode: SimMode | None = None
        self._vehicle: dronekit.Vehicle | None = None
        self.address: str = address
        self.baud: int | None = baud
        self.id = id
        self.waypoints = []
        # Reason string set by interdrone when new data may invalidate the queued
        # waypoints; cleared once CalcScanPath replans.
        self.replan_needed: str | None = None
        # The waypoint Scan last reached, for DroneShare.
        self.last_reached_waypoint: Waypoint | None = None
        self.startTime: float | None = None
        # Last speed sent to the autopilot, so commandPoint can skip re-sending it.
        self._commanded_groundspeed: float | None = None
        # Latest rangefinder3 AGL reading and its timestamp. Used only for
        # image-footprint math, not flight control.
        self._rangefinder_altitude_agl_m: float | None = None
        self._rangefinder_updated_at: float | None = None
        # Set by Takeoff (mission branch).
        self.camera: Any = None
        # Latest capture and its ground footprint (None if the capture failed), for DroneShare.
        self.last_captured_image: Any = None
        self.last_photo_corners_latlon: list[tuple[float, float]] | None = None
        # The reported route as (lat, lon) points. On drone 1 in a two-sided mission,
        # EndRun replaces it with the joined full-field route.
        self.mission_path: list[tuple[float, float]] = []
        # Side planner and its agent, built by Takeoff's configureField.
        self.planner = None
        self.side = None
        # Staged by interdrone, applied by the side agent on its next planning pass:
        self.pending_cross_pair_mines: list[CrossPairMineReport] = []
        self.pending_photo_reports: list[SharedPhotoReport] = []
        self.pending_partner_point_a: tuple[float, float] | None = None
        self.pending_partner_coverage: list[list[tuple[float, float]]] = []
        # Latest SIDE_JOB announced by each other drone, by sender id.
        self.peer_jobs: dict[int, Any] = {}
        # The planner found no route at all (distinct from a finished scan).
        self.no_valid_path_found: bool = False
        # Route join (EndRun, two-sided missions). Drone 1: the partner's route.
        self.partner_route: list[tuple[float, float]] | None = None
        self.partner_route_complete: bool = False
        self.partner_route_mine_hash: str | None = None
        # Drone 1: join done, and the mine hash it used.
        self.route_joined: bool = False
        self.joined_mine_hash: str | None = None
        # Top side's speaker: the mine hash drone 1 acked (CROSS_PAIR_CHAIN_ACK).
        self.partner_route_ack_hash: str | None = None
        # POSITION_REPORT task, started by Takeoff and cancelled by Land.
        self.position_stream = None
        # Drone 1: only this side's half was reported (partner route missing or disjoint).
        self.reported_half_route: bool = False
        # TODO: add reference to mine and path data classes

    @property
    def is_connected(self) -> bool:
        """Whether a vehicle connection has been made."""
        return self._vehicle is not None

    @property
    def sim_mode(self) -> SimMode | None:
        """The simulation mode, or None if not set."""
        return self._sim_mode

    @property
    def vehicle(self) -> dronekit.Vehicle:
        """The DroneKit Vehicle. Raises RuntimeError if not connected yet."""
        vehicle: dronekit.Vehicle | None = self._vehicle
        if vehicle is None:
            raise RuntimeError("we haven't connected to the drone yet")
        return vehicle

    async def connect_drone(self) -> None:
        """Connect to the drone (idempotent). Raises RuntimeError if no address is set."""
        if self.is_connected:
            return

        if len(self.address) == 0:
            raise RuntimeError("no connection address specified")

        logging.info("Waiting for drone to connect...")
        self._vehicle = (
            dronekit.connect(self.address, wait_ready=True, timeout=90)
            if self.baud is None
            else dronekit.connect(self.address, wait_ready=True, baud=self.baud, timeout=90)
        )
        logging.info("Drone discovered!")
        self._vehicle.add_message_listener("DISTANCE_SENSOR", self._on_distance_sensor)

        if self._sim_mode is not SimMode.REAL or not WAIT_FOR_USER_INPUT:
            return

        # Under systemd there's no console, so a prompt would hang the boot.
        if not sys.stdin.isatty():
            logging.warning("WAIT_FOR_USER_INPUT is set but stdin is not a terminal; continuing.")
            return

        message_1: str = "Waiting for user input to continue... "
        message_2: str = "(press enter when ready) "
        input(f"\x1b[38;2;255;255;0m{message_1}" f"\x1b[3m{message_2}" "\x1b[0m")

    def _on_distance_sensor(self, _vehicle: dronekit.Vehicle, _name: str, message) -> None:
        """DISTANCE_SENSOR listener; records rangefinder3 readings, ignores other sensors."""
        if message is None or message.id != RANGEFINDER3_MAVLINK_ID:
            return
        self._rangefinder_altitude_agl_m = message.current_distance / _RANGEFINDER_CM_PER_M
        self._rangefinder_updated_at = time.time()

    @property
    def rangefinder_altitude_agl_m(self) -> float | None:
        """Latest rangefinder3 altitude in meters AGL, or None if missing or stale."""
        if self._rangefinder_altitude_agl_m is None or self._rangefinder_updated_at is None:
            return None
        if time.time() - self._rangefinder_updated_at > RANGEFINDER_STALE_S:
            return None
        return self._rangefinder_altitude_agl_m

    def remove_arming_check(self) -> None:
        """For AirSim: skip every arming check."""
        self.vehicle.parameters["ARMING_SKIPCHK"] = -1

    async def arm(self) -> None:
        """Arm the drone in GUIDED mode."""

        logging.info("Waiting for vehicle to intialize...")
        while not self.vehicle.is_armable:
            await asyncio.sleep(0.5)

        self.vehicle.mode = dronekit.VehicleMode("GUIDED")
        self.vehicle.armed = True

        logging.info("Waiting for arming...")
        while not self.vehicle.armed or self.vehicle.mode.name != "GUIDED":
            await asyncio.sleep(0.5)

    async def takeoff(self, takeoff_alt: float, margin: float = 1.5) -> None:
        """Take off vertically to takeoff_alt meters.

        margin is extra altitude commanded so the climb overshoots; pass 0 to end
        up at exactly takeoff_alt.
        """
        logging.info("Using takeoff altitude of %f m (+%f m margin)", takeoff_alt, margin)
        self.vehicle.simple_takeoff(takeoff_alt + margin)

        while self.vehicle.location.global_relative_frame.alt < takeoff_alt:
            await asyncio.sleep(0.5)
        logging.info("Reached target altitude (%f m).", takeoff_alt)

    async def return_to_launch(self) -> None:
        """Fly back above home at MISSION_ALTITUDE_M, then land there in LAND mode. Used by Land.

        No climb first: the leg home is flown at mission altitude and leg speed,
        like any other waypoint leg. If the home location can't be read, lands
        where it is instead. Returns once the motors have disarmed.
        """
        home = self.vehicle.home_location
        if home is None:
            # DroneKit only fills home_location after the mission is downloaded.
            await asyncio.to_thread(self._download_home)
            home = self.vehicle.home_location

        if home is None:
            logging.warning("Home location unknown -- landing in place")
            flight_log.event("rtl_no_home")
        else:
            logging.info("Moving to home lat/lon at %.1f m...", MISSION_ALTITUDE_M)
            flight_log.event("rtl_start", home=(home.lat, home.lon), frm=self.currentPosition())
            await move_to(
                self.vehicle,
                home.lat,
                home.lon,
                MISSION_ALTITUDE_M,
                groundspeed=LEG_GROUNDSPEED_M_S,
                tolerance=LEG_TOLERANCE_M,
                max_tolerance=LEG_MAX_TOLERANCE_M,
            )

        logging.info("Descending...")
        land_sent_at: float | None = None
        while self.vehicle.armed:
            # Mode sets are fire-and-forget over MAVLink: re-send until it takes.
            if self.vehicle.mode.name != "LAND" and (
                land_sent_at is None or time.monotonic() - land_sent_at >= 1.0
            ):
                self.vehicle.mode = dronekit.VehicleMode("LAND")
                land_sent_at = time.monotonic()
            await asyncio.sleep(0.5)
        logging.info("Landed and disarmed.")
        flight_log.event("rtl_landed")

    def _download_home(self) -> None:
        """Blocking: download the mission so DroneKit populates home_location."""
        try:
            self.vehicle.commands.download()
            self.vehicle.commands.wait_ready()
        except Exception as ex:
            logging.warning("Could not download home location: %s", ex)

    async def close(self) -> None:
        """Close the owned DroneKit Vehicle object."""
        self.vehicle.close()

    def use_settings(self, sim_mode: SimMode) -> None:
        """Set the sim mode and the matching connection address/baud.

        Raises ValueError for an invalid sim_mode.
        """
        self._sim_mode = sim_mode
        # MAVProxy holds SITL's 5760, so default to 5762. Set SITL_MAVLINK_PORT=5760
        # when running SITL with --no-mavproxy.
        port = int(os.environ.get("SITL_MAVLINK_PORT", "5762"))
        # The sim host's address when the flight code runs on another machine (e.g. a Pi).
        host = os.environ.get("SITL_MAVLINK_HOST", "127.0.0.1")

        match sim_mode:
            case SimMode.REAL:
                # Default is the FC's UART directly. If MAVProxy is running it owns the
                # port: stop it, or set REAL_MAVLINK_ADDRESS=udpin:127.0.0.1:14551.
                self.address = os.environ.get("REAL_MAVLINK_ADDRESS", "/dev/serial0")
                self.baud = 115200 if self.address.startswith("/dev/") else None
            case SimMode.SIM:
                logging.info(f"Using SIM mode settings with port {port}")
                self.address = "tcp:127.0.0.1:" + str(port)
                self.baud = None
            case SimMode.AIRSIM:

                port += (self.id - 1) * 10  # Each drone's SITL is 10 ports above the last.
                logging.info(f"Using AIRSIM mode settings with host {host} port {port}")
                self.address = f"tcp:{host}:{port}"
                self.baud = None
            case _:
                raise ValueError("invalid sim mode")

    def updateWaypoints(self, waypoints):
        for waypoint in waypoints:
            self.waypoints.append(waypoint)

    def resetWaypoints(self, waypoints):
        self.waypoints = waypoints

    def getWaypoints(self):
        return self.waypoints

    def getWaypointChecksum(self):
        return Waypoint.getChecksum(self.waypoints)

    def get_mission_iarc_path(self, buffer_width: int = 0) -> str:
        """self.mission_path in the IARC text-reporting format.

        Raises ValueError if mission_path is empty or this drone has no planner."""
        if self.planner is None:
            raise ValueError(
                "get_mission_iarc_path needs a planner for coordinate geometry, and this"
                " drone has none"
            )
        # Non-strict: a discontinuity is logged, not raised, so the drone isn't left hovering.
        return self.planner.iarc_path(self.mission_path, buffer_width)

    def currentPosition(self) -> tuple[float, float]:
        """This drone's live position as a (latitude, longitude) pair."""
        position = self.vehicle.location.global_relative_frame
        return (position.lat, position.lon)

    def time_exceeded(self, max_flight_time: float) -> bool:
        """Whether more than max_flight_time seconds have passed since startTime.

        False if startTime isn't set yet. Uses time.monotonic(), like startTime."""
        if self.startTime is None:
            return False
        return time.monotonic() - self.startTime > max_flight_time

    def commandPoint(
        self,
        lat: float,
        long: float,
        altitude: float,
        groundspeed: float | None = None,
        force: bool = False,
    ) -> None:
        """Command a target location without waiting to arrive (unlike move_to).

        groundspeed is only re-sent when it changes; pass force to re-send it anyway.
        """
        if force:
            self._commanded_groundspeed = None
        if groundspeed is not None and groundspeed != self._commanded_groundspeed:
            self._commanded_groundspeed = groundspeed
            self.vehicle.simple_goto(
                dronekit.LocationGlobalRelative(lat, long, altitude),
                groundspeed=groundspeed,
            )
            return
        self.vehicle.simple_goto(dronekit.LocationGlobalRelative(lat, long, altitude))

    async def gotoWaypoint(self, altitude_m: float = MISSION_ALTITUDE_M):
        """Fly to the next waypoint."""
        curWaypoint = self.waypoints[0]
        target = (curWaypoint.lat, curWaypoint.long)
        leg_from = self.currentPosition()

        flight_log.event(
            "leg_start",
            target=flight_log.waypoint_brief(curWaypoint),
            frm=leg_from,
            queued=len(self.waypoints),
        )

        move_started = time.monotonic()
        await move_to(
            self.vehicle,
            curWaypoint.lat,
            curWaypoint.long,
            altitude_m,
            groundspeed=LEG_GROUNDSPEED_M_S,
            tolerance=LEG_TOLERANCE_M,
            max_tolerance=LEG_MAX_TOLERANCE_M,
        )

        curWaypoint.has_visited = True
        arrived_at = self.currentPosition()
        flight_log.event(
            "wp_reached",
            target=flight_log.waypoint_brief(curWaypoint),
            at=arrived_at,
            error_m=segment_distance(arrived_at, arrived_at, target, target),
            leg_seconds=time.monotonic() - move_started,
        )
        logging.info(f"Reached waypoint {curWaypoint.waypoint_id}")

        # The queue may have been replaced mid-leg: remove this waypoint only if it's
        # still queued, rather than popping whatever is at the head now.
        for i, queued in enumerate(self.waypoints):
            if queued is curWaypoint:
                del self.waypoints[i]
                break
        return curWaypoint

    async def recall(self) -> None:
        """Fly to the nearest field edge at MISSION_ALTITUDE_M, before Land returns home.

        No-op if this drone has no planner."""
        planner = self.planner
        if planner is None:
            return
        lat, lon = self.currentPosition()
        x, y = planner.latlon_to_local(lat, lon)
        w, h = planner.field_w, planner.field_h
        # (distance to the edge, the point on it) for left, right, bottom, top.
        _dist, (target_x, target_y) = min(
            (x, (0.0, y)),
            (w - x, (w, y)),
            (y, (x, 0.0)),
            (h - y, (x, h)),
            key=lambda edge: edge[0],
        )
        target_lat, target_lon = planner.local_to_latlon(target_x, target_y)
        self.commandPoint(
            target_lat, target_lon, MISSION_ALTITUDE_M, groundspeed=LEG_GROUNDSPEED_M_S
        )
        target = (target_lat, target_lon)
        while (
            segment_distance(self.currentPosition(), self.currentPosition(), target, target)
            > LEG_TOLERANCE_M
        ):
            await asyncio.sleep(0.5)
