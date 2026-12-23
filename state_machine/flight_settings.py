"""Class to contain setters, getters & parameters for current flight"""

import argparse
import importlib.util
import logging
from asyncio import Event
from enum import Enum
from typing import Final

from state_machine import mission_config
from state_machine.mission_config import MissionConfig, SimModeConfig

DEFAULT_RUN_TITLE: Final[str] = "IARC Test Flight"
DEFAULT_RUN_DESCRIPTION: Final[str] = "Test flight for IARC 2026"
DEFAULT_CONFIG_PATH: Final[str] = "mission_config.json"

# The pathfinding planner modules RealTimeGen needs: exactly what Takeoff's
# configureField imports (keep the two in sync). They were removed in the codebase
# purge and are being rebuilt; from_mission_config refuses RealTimeGen until they exist.
PLANNER_MODULES: Final[tuple[str, ...]] = (
    "flight.pathfinding.mission_planner",
    "flight.pathfinding.side_agent",
)


class SimMode(Enum):
    """
    Distinguishes whether a drone is real, running in the sim, or running in airsim.
    """

    REAL = "real"
    SIM = "sim"
    AIRSIM = "airsim"


class FlightDirective(Enum):
    """
    How the mapping mission gets its waypoints. The values are the mission config's
    flight_directive strings.
    """

    PATHED = "Pathed"  # fly each drone's route from the mission config's flight_path
    REAL_TIME_GEN = "RealTimeGen"  # the planner generates the route during the mission


def _check_flight_path(flight_path: object, drone_ids: list[int]) -> None:
    """
    Raises ValueError unless every drone in the mission has a non-empty route of
    {"lat": number, "lon": number} points. PathedFlight reads the route after takeoff,
    so a bad one has to stop run.py here, on the ground.
    """
    if not isinstance(flight_path, dict):
        raise ValueError(  # noqa: TRY004
            'A Pathed mission needs flight_path: {"<drone id>": [{"lat": ..., "lon": ...}, ...]}'
        )
    for drone_id in drone_ids:
        route = flight_path.get(str(drone_id))
        if not isinstance(route, list) or not route:
            raise ValueError(f"flight_path has no route for drone {drone_id}")
        for i, point in enumerate(route):
            if not isinstance(point, dict) or not all(
                isinstance(point.get(key), (int, float)) for key in ("lat", "lon")
            ):
                raise ValueError(
                    f'flight_path["{drone_id}"][{i}] must be {{"lat": number, "lon": number}},'
                    f" not {point!r}"
                )


class Side(Enum):
    """
    Distinguishes which field edge a drone's pathfinding graph starts from.

    Passed to the planner as its start edge: START -> "bottom",
    END -> "top" (mirrored, for the other pair in two-pair mode).
    """

    START = "start"
    END = "end"


def mission_sides(n_drones: int) -> list[list[int]]:
    """The mission's sides, START edge first: 1-2 drones work one side; 3-4 split into two
    (1/2 from the START edge, 3/4 from the END edge). A side's drones are equals: each keeps
    its own copy of the side's planner (Drone.planner, being rebuilt) -- there are no
    roles."""
    if n_drones <= 2:
        return [list(range(1, n_drones + 1))]
    return [[1, 2], list(range(3, n_drones + 1))]


# pylint: disable=too-many-instance-attributes
class FlightSettings:
    """
    Class to contain basic information for a flight, as well as some flight parameters

    Attributes
    ----------
    _read_sim_mode: bool
        Whether the sim mode has been read. Used to determine when to show the message
        about the sim mode.
    __simple_takeoff: bool
        Sets if the drone will ascend vertically or at an angle
    __run_title: str
        The name for the current flight operation
    __run_description: str
        A small description for the current flight
    __sim_mode: SimMode
        Whether the drone is real, running in the ardupilot sim, or running in airsim
    __mission_data_path: str
        The path to the JSON file containing the boundary data.
    __app_latitude: float
        The latitude of the app
    __app_longitude: float
        The longitude of the app
    __yolo_status: Event
        An asyncio Event tracking whether the YOLO model has
        finished processing images.

    Methods
    -------
    add_flight_arguments(parser: argparse.ArgumentParser) -> argparse.ArgumentParser
        Adds the flight settings command line arguments to an existing parser
    parse_args() -> argparse.Namespace
        Parses the flight settings command line arguments
    from_mission_config() -> FlightSettings
        Creates a new FlightSettings object from the mission config
    simple_takeoff() -> bool
        Returns the status of the takeoff type for the flight
    simple_takeoff(simple_takeoff: bool) -> None
        Sets the parameter for a simple or diagonal takeoff
    run_title() -> str
        `Returns the flight title
    run_title(new_title: str) -> None
        Sets a new title for the current flight
    run_description() -> str
        Returns the small description for the current flight
    run_description(new_description: str) -> None
        Sets a new description for the new flight
    sim_mode() -> SimMode
        Returns the simulation mode
    sim_mode(sim_mode: SimMode) -> None
        Sets the simulation mode
    mission_data_path() -> str
        Return the path to the JSON file containing the boundary data.
    mission_data_path(mission_data_path: str) -> None
        Set the path to the JSON file containing the boundary data.
    app_latitude() -> float
        Returns the latitude of the app
    app_latitude(latitude: float) -> None
        Sets the latitude of the app
    app_longitude() -> float
        Returns the longitude of the app
    app_longitude(longitude: float) -> None
        Sets the longitude of the app
    gps_lat_offset() -> float
        Returns this drone's calculated/received GPS latitude offset
    gps_lat_offset(lat_offset: float) -> None
        Sets this drone's GPS latitude offset
    gps_lon_offset() -> float
        Returns this drone's calculated/received GPS longitude offset
    gps_lon_offset(lon_offset: float) -> None
        Sets this drone's GPS longitude offset
    """

    _read_sim_mode: bool = False

    # pylint: disable=too-many-arguments
    def __init__(
        self,
        simple_takeoff: bool = False,
        app_opperable: bool = False,
        title: str = DEFAULT_RUN_TITLE,
        description: str = DEFAULT_RUN_DESCRIPTION,
        drone_ID: int = 1,
        drones_in_mission: list[int] | None = None,
        drone_info: list[mission_config.DroneInfo] | None = None,
        app_IP: str = "",
        app_port: int = 0,
        app_latitude: float = 0.0,
        app_longitude: float = 0.0,
        gps_lat_offset: float = 0.0,
        gps_lon_offset: float = 0.0,
        mission_corners: list[dict[str, float]] | None = None,
        max_height: float = 10,
        mission_altitude_m: float = 2.0,
        start_coord: dict | None = None,
        mission_type: str = "",
        sim_mode: SimMode = SimMode.REAL,
        mission_data_path: str = "flight/data/golf_data.json",
        flight_directive: FlightDirective = FlightDirective.REAL_TIME_GEN,
        flight_path: dict[str, list[dict[str, float]]] | None = None,
    ) -> None:
        """
        Default Constructor for flight settings

        Parameters
        ----------
        simple_takeoff : bool, default False
            Sets if flight will use a simple vertical takeoff.
        title : str
            The name for the flight execution.
        description : str
            Sets a descriptive explanation for the current flight execution.
        sim_mode : SimMode, default SimMode.REAL
            Whether the drone is real, running in the ardupilot sim, or running in airsim.
        mission_data_path : str, default "flight/data/golf_data.json"
            The path to the JSON file containing the boundary data.
        """
        self.__simple_takeoff: bool = simple_takeoff
        self.__run_title: str = title
        self.__run_description: str = description
        self.__app_opperable: bool = app_opperable
        self.__app_IP: str = app_IP
        self.__app_port: int = app_port
        self.__app_latitude: float = app_latitude
        self.__app_longitude: float = app_longitude
        self.__gps_lat_offset: float = gps_lat_offset
        self.__gps_lon_offset: float = gps_lon_offset
        self.__current_drone_ID = drone_ID
        self.__drones_in_mission: list[int] = (
            [1, 2, 3, 4] if drones_in_mission is None else list(drones_in_mission)
        )
        self.__drone_info: list[mission_config.DroneInfo] = list(drone_info or [])
        self.__mission_field_corners: list[dict[str, float]] = mission_corners or []
        self.__max_flight_height: float = max_height
        self.__mission_altitude_m: float = mission_altitude_m
        self.__start_coord: dict = start_coord or {}
        self.__sim_mode: SimMode = sim_mode
        self.__mission_data_path: str = mission_data_path
        self.__mission_type: str = mission_type
        self.__flight_directive: FlightDirective = flight_directive
        self.__flight_path: dict[str, list[dict[str, float]]] | None = flight_path
        self.__yolo_status: Event = Event()

        # Sides below are assigned by drone id, so the mission's drones must be exactly
        # 1..n: fielding [1, 3, 4] would silently pair the wrong drones.
        if sorted(self.__drones_in_mission) != list(range(1, len(self.__drones_in_mission) + 1)):
            raise ValueError(
                f"drones_in_mission must be 1..n (got {self.__drones_in_mission}): sides are"
                " assigned by drone id"
            )

        # This drone's side (see mission_sides).
        self.__start_side: Side = Side.START
        self.__paired_drone: int | None = None
        for side_index, side in enumerate(mission_sides(len(self.__drones_in_mission))):
            if drone_ID in side:
                self.__start_side = Side.START if side_index == 0 else Side.END
                others = [d for d in side if d != drone_ID]
                self.__paired_drone = others[0] if others else None
        self.max_flight_time = 60 * 7

    @staticmethod
    def add_flight_arguments(parser: argparse.ArgumentParser) -> argparse.ArgumentParser:
        """
        Adds the flight settings command line arguments to an existing parser.

        Use this from scripts that need their own extra arguments, then pass the parsed
        namespace to `from_mission_config(args=...)`.

        Parameters
        ----------
        parser : argparse.ArgumentParser
            The parser to add the flight settings arguments to.

        Returns
        -------
        argparse.ArgumentParser
            The same parser, for convenience.
        """
        parser.add_argument("-i", "--id", help="Self ID", type=int, default=None)
        parser.add_argument("-s", "--sim", help="Run in sim mode", action="store_true")
        parser.add_argument("-a", "--airsim", help="Run in airsim mode", action="store_true")
        parser.add_argument(
            "--config",
            help="Path to the mission config file",
            type=str,
            default=DEFAULT_CONFIG_PATH,
        )
        return parser

    @staticmethod
    def parse_args() -> argparse.Namespace:
        """
        Parses the flight settings command line arguments.

        Unknown arguments are ignored so this can be called from scripts that take
        arguments of their own.

        Returns
        -------
        argparse.Namespace
            The parsed flight settings arguments.
        """
        parser: argparse.ArgumentParser = FlightSettings.add_flight_arguments(
            argparse.ArgumentParser()
        )
        args, _ = parser.parse_known_args()
        return args

    @staticmethod
    def from_mission_config(
        self_id: int | None = None, args: argparse.Namespace | None = None
    ) -> "FlightSettings":
        """
        Creates a new FlightSettings object from the mission config file and command line
        arguments

        Parameters
        ----------
        self_id : int | None
            Override for which drone ID is "self". Takes precedence over -i/--id.
            Defaults to -i/--id, then to self_id in the config file.
        args : argparse.Namespace | None
            Already parsed arguments, for scripts that build their own parser with
            `add_flight_arguments()`. Defaults to parsing the command line here.

        Returns
        -------
        FlightSettings
            A FlightSettings object with settings from mission_config.json.
        """
        if args is None:
            args = FlightSettings.parse_args()

        sim_flag: bool = args.sim
        airsim_flag: bool = args.airsim

        sim_mode: SimMode = (
            SimMode.AIRSIM if airsim_flag else SimMode.SIM if sim_flag else SimMode.REAL
        )
        if not FlightSettings._read_sim_mode:
            FlightSettings._read_sim_mode = True
            logging.info(
                "Running in %s mode."
                " Pass -s or --sim to run in sim mode."
                " Pass -a or --airsim to run in airsim mode.",
                sim_mode.name,
            )
        config_path: str = args.config
        logging.info("Using mission config file at %s", config_path)

        config: MissionConfig = mission_config.get_mission_config(config_path)
        cli_id: int | None = getattr(args, "id", None)
        resolved_id: int = (
            self_id
            if self_id is not None
            else (cli_id if cli_id is not None else config["self_id"])
        )

        sim_mode_config: SimModeConfig = (
            config["airsim_mode_config"]
            if airsim_flag
            else (config["sim_mode_config"] if sim_flag else config["real_mode_config"])
        )

        all_drones: list[mission_config.DroneInfo] = config["drone_info"]
        if not any(d["id"] == resolved_id for d in all_drones):
            raise ValueError(f"Drone ID {resolved_id} not found in drone_info")
        # A drone outside the mission has no route and no side, and would only find
        # that out after takeoff.
        if resolved_id not in config["drones_in_mission"]:
            raise ValueError(
                f"Drone ID {resolved_id} is not in drones_in_mission {config['drones_in_mission']}"
            )

        # Parsed here, before anything flies: a directive with no mission loop must stop
        # run.py at startup, not leave a drone hovering after takeoff.
        try:
            flight_directive = FlightDirective(config["flight_directive"])
        except ValueError:
            raise ValueError(
                f"flight_directive must be one of {[d.value for d in FlightDirective]},"
                f" not {config['flight_directive']!r}"
            ) from None

        # RealTimeGen needs the pathfinding planner modules that Takeoff's configureField
        # imports. Without this check a missing planner is only found after the drone has
        # armed. Once those modules exist the check passes on its own.
        if flight_directive is FlightDirective.REAL_TIME_GEN:
            missing = [m for m in PLANNER_MODULES if importlib.util.find_spec(m) is None]
            if missing:
                raise ValueError(
                    f"flight_directive RealTimeGen needs the pathfinding planner modules"
                    f" {missing}, which don't exist (see TECHNICAL_DEBT.md)."
                    ' Use "Pathed" with a flight_path for now. If you believe RealTimeGen is ready to fly disable this check in flight_settings.py'
                )

        # Optional: only Pathed missions fly a flight_path.
        flight_path = config.get("flight_path") or None
        if flight_directive is FlightDirective.PATHED:
            _check_flight_path(flight_path, config["drones_in_mission"])

        mission_altitude_m = config["mission_altitude_m"]
        if not 0 < mission_altitude_m <= config["max_flight_height"]:
            raise ValueError(
                f"mission_altitude_m must be above 0 and at most max_flight_height"
                f" ({config['max_flight_height']}), not {mission_altitude_m!r}"
            )

        config_settings: FlightSettings = FlightSettings(
            simple_takeoff=config["simple_takeoff"],
            app_opperable=config["app_opperable"],
            title=config["run_title"],
            description=config["run_description"],
            drone_ID=resolved_id,
            drones_in_mission=list(config["drones_in_mission"]),
            drone_info=all_drones,
            app_IP=config["app_info"]["ip"],
            app_port=int(config["app_info"]["port"]),
            app_latitude=config["app_info"]["latitude"],
            app_longitude=config["app_info"]["longitude"],
            mission_corners=config["mission_field_corners"],
            max_height=config["max_flight_height"],
            mission_altitude_m=mission_altitude_m,
            start_coord=config["start_coord"],
            mission_type=config["mission_type"],
            sim_mode=sim_mode,
            mission_data_path=sim_mode_config["mission_data_path"],
            flight_directive=flight_directive,
            flight_path=flight_path,
        )
        return config_settings

    @property
    def flight_directive(self) -> FlightDirective:
        """
        Returns the flight directive

        Returns
        -------
        flight_directive : FlightDirective
            How the mapping mission gets its waypoints (see FlightDirective)
        """

        return self.__flight_directive

    @flight_directive.setter
    def flight_directive(self, flight_directive: FlightDirective) -> None:
        """
        Sets the flight directive

        Parameters
        ----------
        flight_directive : FlightDirective
            How the mapping mission gets its waypoints (see FlightDirective)
        """
        self.__flight_directive = flight_directive

    @property
    def flight_path(self) -> dict[str, list[dict[str, float]]] | None:
        """
        Returns the mission type

        Returns
        -------
        flight_path : dict[str, list[dict[str, float]]]
            Drone id (as a string) -> list of GPS coordinates (lat/lon) to go to in order
        """

        return self.__flight_path

    @flight_path.setter
    def flight_path(self, flight_path: dict[str, list[dict[str, float]]] | None) -> None:
        """
        Sets the mission type

        Parameters
        ----------
        flight_path : dict[str, list[dict[str, float]]]
            Drone id (as a string) -> list of GPS coordinates (lat/lon) to go to in order
        """

        self.__flight_path = flight_path

    @property
    def mission_type(self) -> str:
        """
        Returns the mission type

        Returns
        -------
        mission_type : str
            The mission type, either "Prompted" or "Automatic"
        """
        return self.__mission_type

    @mission_type.setter
    def mission_type(self, mission_type: str) -> None:
        """
        Sets the mission type

        Parameters
        ----------
        mission_type : str
            The mission type, either "Prompted" or "Automatic"
        """
        if mission_type not in ["Prompted", "Automatic"]:
            raise ValueError("mission_type must be either 'Prompted' or 'Automatic'")
        self.__mission_type = mission_type

    # ----- Takeoff Settings ----- #

    @property
    def simple_takeoff(self) -> bool:
        """
        Gets simple_takeoff as a private member variable

        Returns
        -------
        simple_takeoff : bool
            Flag for vertical takeoff implementation or other
        """
        return self.__simple_takeoff

    @simple_takeoff.setter
    def simple_takeoff(self, simple_takeoff: bool) -> None:
        """
        Sets the flag for vertical takeoff

        Parameters
        ----------
        simple_takeoff : bool
            Flag for vertical takeoff
        """
        self.__simple_takeoff = simple_takeoff

    @property
    def app_opperable(self) -> bool:
        """
        Gets app_opperable as a private member variable

        Returns
        -------
        app_opperable : bool
            Flag for if app is active
        """
        return self.__app_opperable

    @app_opperable.setter
    def app_opperable(self, app_opperable: bool) -> None:
        """
        Sets the flag for if app is opperational

        Parameters
        ----------
        app_opperable : bool
            Flag for if app is active
        """
        self.__app_opperable = app_opperable

    # ----- Flight Initialization Settings ----- #
    @property
    def run_title(self) -> str:
        """
        Return the title for the current flight execution

        Returns
        -------
        run_title : str
            Current title for the flight
        """
        return self.__run_title

    @run_title.setter
    def run_title(self, new_title: str) -> None:
        """
        Sets a new title for the current flight

        Parameters
        ----------
        new_title : str
            New title for the flight execution
        """
        self.__run_title = new_title

    @property
    def run_description(self) -> str:
        """
        Returns the description for the current flight execution

        Returns
        -------
        run_description : str
            Detailed description for the current flight plan
        """
        return self.__run_description

    @run_description.setter
    def run_description(self, new_description: str) -> None:
        """
        Sets a new description for the flight

        Parameters
        ----------
        new_description : str
            New description for the current flight
        """
        self.__run_description = new_description

    @property
    def current_drone_ID(self) -> int:
        """
        Returns this drone's ID integer

        Returns
        -------
        current_drone_ID : int
            Integer ID for the current drone
        """
        return int(self.__current_drone_ID)

    @current_drone_ID.setter
    def current_drone_ID(self, drone_ID: str) -> None:
        """
        Sets a new ID for this drone

        Parameters
        ----------
        current_drone_ID : int
            New ID for the current drone
        """
        self.__current_drone_ID = drone_ID

    @property
    def side_drones(self) -> list[int]:
        """This drone's side: itself and its side-mate, ascending."""
        return next(
            side
            for side in mission_sides(len(self.__drones_in_mission))
            if self.__current_drone_ID in side
        )

    @property
    def partner_side_drones(self) -> list[int]:
        """The other side's drones (empty with one side): where cross-side messages go."""
        sides = mission_sides(len(self.__drones_in_mission))
        return next((side for side in sides if self.__current_drone_ID not in side), [])

    @property
    def paired_drone(self) -> int | None:
        """
        Returns this drone's side-mate: the other drone of its side.

        Returns
        -------
        paired_drone : int | None
            Its ID, or None if this drone works its side alone.
        """
        return self.__paired_drone

    @paired_drone.setter
    def paired_drone(self, paired_drone: int | None) -> None:
        """
        Sets the 1-indexed drone ID this drone is paired with.

        Parameters
        ----------
        paired_drone : int | None
            The paired drone's ID, or None if this drone has no partner.
        """
        self.__paired_drone = paired_drone

    @property
    def start_side(self) -> Side:
        """
        Returns which field edge this drone's pathfinding graph starts from.

        Returns
        -------
        start_side : Side
            START or END; maps to the planner's start edge.
        """
        return self.__start_side

    @start_side.setter
    def start_side(self, start_side: Side) -> None:
        """
        Sets which field edge this drone's pathfinding graph starts from.

        Parameters
        ----------
        start_side : Side
            START or END; maps to the planner's start edge.
        """
        self.__start_side = start_side

    # Other drones in mission_is_used to get other drones ids
    @property
    def other_drones_in_mission(self) -> list[int]:

        return [
            drone_id for drone_id in self.__drones_in_mission if drone_id != self.__current_drone_ID
        ]

    @property
    def drones_in_mission(self) -> list[int]:
        return self.__drones_in_mission

    @drones_in_mission.setter
    def drones_in_mission(self, drones_in_mission: list[int]) -> None:
        self.__drones_in_mission = list(drones_in_mission)

    @property
    def drone_info(self) -> list[mission_config.DroneInfo]:
        return self.__drone_info

    @drone_info.setter
    def drone_info(self, info: list[mission_config.DroneInfo]) -> None:
        self.__drone_info = list(info)

    @property
    def app_IP(self) -> str:
        """
        Returns the app's IP address

        Returns
        -------
        app_IP : str
            IP for the app that the drone tries to connect to
        """
        return self.__app_IP

    @app_IP.setter
    def app_IP(self, app_IP: str) -> None:
        """
        Sets a new IP address the app

        Parameters
        ----------
        app_IP : str
            New IP for the app that the drone tries to connect to
        """
        self.__app_IP = app_IP

    @property
    def app_port(self) -> int:
        return self.__app_port

    @app_port.setter
    def app_port(self, port: int) -> None:
        self.__app_port = port

    @property
    def app_latitude(self) -> float:
        return self.__app_latitude

    @app_latitude.setter
    def app_latitude(self, latitude: float) -> None:
        self.__app_latitude = latitude

    @property
    def app_longitude(self) -> float:
        return self.__app_longitude

    @app_longitude.setter
    def app_longitude(self, longitude: float) -> None:
        self.__app_longitude = longitude

    @property
    def gps_lat_offset(self) -> float:
        return self.__gps_lat_offset

    @gps_lat_offset.setter
    def gps_lat_offset(self, lat_offset: float) -> None:
        self.__gps_lat_offset = lat_offset

    @property
    def gps_lon_offset(self) -> float:
        return self.__gps_lon_offset

    @gps_lon_offset.setter
    def gps_lon_offset(self, lon_offset: float) -> None:
        self.__gps_lon_offset = lon_offset

    @property
    def number_of_total_drones(self) -> int:
        return len(self.__drone_info)

    @property
    def other_drone_info(self) -> list[mission_config.DroneInfo]:
        return [d for d in self.__drone_info if d["id"] != self.__current_drone_ID]

    @property
    def mission_field_corners(self) -> list[dict[str, float]]:
        """
        Returns

        Returns
        -------
         :

        """
        return self.__mission_field_corners

    @mission_field_corners.setter
    def mission_field_corners(self, field_corners: list[dict[str, float]]) -> None:
        """
        Sets a new

        Parameters
        ----------
         :
            New
        """
        self.__mission_field_corners = field_corners

    @property
    def start_coord(self) -> dict:
        """
        Returns

        Returns
        -------
         :

        """
        return self.__start_coord

    @start_coord.setter
    def start_coord(self, start_coord: dict) -> None:
        """
        Sets a new

        Parameters
        ----------
         :
            New
        """
        self.__start_coord = start_coord

    @property
    def max_flight_height(self) -> float:
        """
        Returns

        Returns
        -------
         :

        """
        return self.__max_flight_height

    @max_flight_height.setter
    def max_flight_height(self, max_height: float) -> None:
        """
        Sets a new

        Parameters
        ----------
         :
            New
        """
        self.__max_flight_height = max_height

    @property
    def mission_altitude_m(self) -> float:
        """Altitude in metres for takeoff, every waypoint leg and the leg home."""
        return self.__mission_altitude_m

    @property
    def sim_mode(self) -> SimMode:
        """
        Returns the simulation mode

        Returns
        -------
        sim_mode : SimMode
            The simulation mode
        """
        return self.__sim_mode

    @sim_mode.setter
    def sim_mode(self, sim_mode: SimMode) -> None:
        """
        Sets the simulation mode

        Parameters
        ----------
        sim_mode : SimMode
            The simulation mode
        """
        self.__sim_mode = sim_mode

    @property
    def mission_data_path(self) -> str:
        """
        Return the path to the JSON file containing the boundary data.

        Returns
        -------
        mission_data_path : str
            The path to the JSON file containing the boundary data.
        """
        return self.__mission_data_path

    @mission_data_path.setter
    def mission_data_path(self, mission_data_path: str) -> None:
        """
        Set the path to the JSON file containing the boundary data.

        Parameters
        ----------
        mission_data_path : str
            The path to the JSON file containing the boundary data.
        """

    def get_drone_by_id(self, drone_id: int) -> mission_config.DroneInfo:
        for drone in self.__drone_info:
            if drone["id"] == drone_id:
                return drone
        raise ValueError(f"Drone ID {drone_id} not found in drone_info")

    @property
    def yolo_status(self) -> Event:
        """
        Return the asyncio Event that tracks for completion of image processing.

        Returns
        -------
        yolo_status : Event
            The Event with status tracking the YOLO model.
        """
        return self.__yolo_status
