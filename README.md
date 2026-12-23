
# IARC-10

Flight code for the IARC-10 drone swarm: a per-drone state machine (`state_machine/`), the
interdrone/app networking layer (`interdrone_communication/`), flight helpers (`flight/`), and
the cameras and mine detection (`vision/`). Known gaps and tech debt are tracked in
[TECHNICAL_DEBT.md](TECHNICAL_DEBT.md).

## Running

```
uv run run.py [-i ID] [-s | -a] [--config PATH]
```

| Flag | Meaning |
|---|---|
| `-i`, `--id` | This drone's ID. Overrides `self_id` in the config. |
| `-s`, `--sim` | ArduPilot SITL on `tcp:127.0.0.1:5762` (`SITL_MAVLINK_PORT` overrides the port). |
| `-a`, `--airsim` | MRRSim: SITL at `SITL_MAVLINK_HOST` (default `127.0.0.1`), port 5762 + 10 per drone above 1, with the MRRSim camera. (The flag is still named after AirSim.) |
| neither | Real drone: `/dev/serial0` at 115200, or `REAL_MAVLINK_ADDRESS` if set. |
| `--config` | Mission config file. Default `mission_config.json`. |

Logs go to `Logs/<run_id>/drone_<id>.log` (text) and `drone_<id>.jsonl` (events, including
5 Hz position samples). Set `FLIGHT_LOG_RUN` to the same value on every drone to share one
run directory.

## Code checks

Install the development tools and the Git hooks once per clone:

```
uv sync --dev
uv run prek install
```

The hooks then run on every commit; `uv run prek run --all-files` runs them by hand. GitHub
Actions runs the same linters on every pull request:

- `lint.yml`: `ruff check`, `ruff format --check` and `basedpyright`.
- `commitlint.yml`: `gitlint`. Commit titles must look like `[#42] Fix flaky camera test` (or
  `[hotfix] ...`) and be 10 to 72 characters long. On Windows gitlint runs from the commit hook,
  but `uv run gitlint` isn't available.

Errors that predate these checks are recorded as `# noqa` comments (ruff) and in
`.basedpyright/baseline.json` (basedpyright), so only new ones fail. When you fix a recorded type
error, commit the updated baseline.

## Mission config (`mission_config.json`)

The schema is `MissionConfig` in [state_machine/mission_config.py](state_machine/mission_config.py);
`FlightSettings.from_mission_config` reads it at startup and stops `run.py` on a bad value
before anything arms. Example configs live in `mission_configs/` and
`tests/pathed_mission_config.json`.

| Key | Type | Meaning |
|---|---|---|
| `run_title`, `run_description` | string | Labels for the flight. |
| `self_id` | int | This drone's ID. `-i` overrides it. |
| `drones_in_mission` | list of int | IDs of the drones flying this mission. Drone 1 leads and talks to the app. |
| `drone_info` | list of `{id, IP, port}` | Network address of every drone, including this one. |
| `app_info` | `{ip, port, latitude, longitude}` | Ground-control app address and location. |
| `mission_type` | `"Prompted"` or `"Automatic"` | Prompted: ARM and the mission command can be typed at the console (or sent by the app). Automatic: wait for the app's commands only. |
| `flight_directive` | `"Pathed"` or `"RealTimeGen"` | Pathed: fly `flight_path`. RealTimeGen: the planner generates the route; needs the pathfinding planner (`flight/pathfinding/mission_planner.py`, `side_agent.py`), which is being rebuilt. Until those exist, `run.py` stops at startup with a message saying so. |
| `flight_path` | `{"<drone id>": [{lat, lon}, ...]}` | Pathed only: each drone's route in order. Every drone in `drones_in_mission` needs a non-empty route. |
| `mission_field_corners` | 4 × `{lat, lon}` | Field boundary, for RealTimeGen. Check the coordinates in Google Earth before flying. |
| `max_flight_height` | float | Maximum altitude, metres. |
| `mission_altitude_m` | float | Altitude for takeoff, every waypoint leg and the leg home, metres. Above 0 and at most `max_flight_height`. Also sizes the planned photo footprint and is the geolocation fallback when the rangefinder is stale. |
| `simple_takeoff` | bool | Vertical takeoff. |
| `real_mode_config`, `sim_mode_config`, `airsim_mode_config` | `{mission_data_path}` | Per-mode settings. `mission_data_path` is currently unused. |
| `app_opperable`, `start_coord` | | Read but currently unused. |
| `speed_test_kb_data_size`, `range_test_toggle` | | Currently unused (the network test tools take their own arguments). |

Example: a one-drone Pathed mission.

```json
{
  "self_id": 1,
  "drones_in_mission": [1],
  "drone_info": [{ "id": 1, "IP": "127.0.0.1", "port": 5001 }],
  "app_info": { "ip": "127.0.0.8", "port": "1234", "latitude": 0.0, "longitude": 0.0 },
  "mission_type": "Automatic",
  "flight_directive": "Pathed",
  "flight_path": {
    "1": [{ "lat": 34.62505, "lon": -86.80905 }, { "lat": 34.6249, "lon": -86.8089 }]
  }
}
```

(Abbreviated: a real config also needs the remaining keys in the table.)
