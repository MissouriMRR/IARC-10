# Technical debt

Known gaps, deliberate stubs and cleanup still owed, recorded during the poif-purge cleanup
(PR #69, 2026-12). References name files and symbols rather than line numbers so they don't rot;
search for the symbol.

Each section ends with a **Direction** where one is clear. Items marked _(issue)_ are meant to be
tracked as GitHub issues.

---

## 1. RealTimeGen mission: tasks aren't implemented _(issue)_

Last year's planner and its states were removed (#94). The MVP states replace them, but most are
skeletons, so a RealTimeGen mission takes off, enters `AwaitingTask` and lands. What each state
still needs is in the TODO comments in `state_machine/states/impl/`.

- **Taskmaker, field and A\*** (#72 to #75, #93). `flight/pathfinding/algorithms/aStar.py` and
  `cellField/field.py` are early versions that nothing in the state machine uses yet.
  `lightweight_simulation/` only runs from its own folder (bare sibling imports).
- **Task messages** (#76, #78, #79, #96). Until they exist, `Scan` logs its results and drops them.
- **`Center`** (#71, #80). Vision's version is on the branch
  `State-For-Drones-to-Determine-Exact-Location-Using-Given-Mine-Box`. `center_impl.py` lists what
  must be fixed before it can fly.
- **Flight time limit.** Only `PathedFlight` checks `max_flight_time`. `AwaitingTask` must check it
  once it stops going straight to `Land`.

**Left over from last year's planner**, to remove with its messages in #85:
- `Drone.planner`, `replan_needed`, `pending_*`, `peer_jobs`, `partner_route*`, `route_joined` and
  `joined_mine_hash`. Interdrone handlers fill or read them, but no state does.
- `Drone.mission_path` and `get_mission_iarc_path()`. Nothing fills `mission_path`, so the app's
  map request always answers "not ready". The taskmaker may want to reuse these.
- The senders for `SIDE_JOB`, `CROSS_PAIR_*`, `SHARE_PHOTOS` and `FIELD_CHECKSUM`, and
  `FlightSettings.partner_side_drones`.
- The POSITION_REPORT stream (`Interdrone.stream_positions`, started in Takeoff's mission branch)
  is stored on `DroneState.set_live_position` and read by nothing, but costs mesh bandwidth.
  The taskmaker may want it, to give each drone its nearest task.

`Drone.commandPoint()` has no callers either. It may be useful for continuous movement (#87).

## 2. Interdrone messaging

`state_machine/interdrone.py` (~2100 lines) plus `interdrone_communication/`.

### 2.1 The receive loop has no exception guard _(issue)_
`Interdrone.interdrone_loop` is `try: while True: ... except KeyboardInterrupt`. Asyncio never
delivers `KeyboardInterrupt` into a task, and `run_manager` starts the loop without a done
callback, so **any exception in any case permanently stops all interdrone communication**
(including LAND / EMERGENCY_LAND) while the state machine keeps flying. Live triggers include
unguarded `message.data["key"]` access (2.2) and `self.drone._vehicle.parameters[...]` when not
connected.
**Direction.** Wrap per-message dispatch in `try/except Exception: logging.exception(...)`, and
attach `_log_task_failure` (already defined in the file) to the loop task.

### 2.2 Validation failure empties `data` instead of rejecting the message
`Message.__post_init__` (`message_types.py`) warns and sets `data = {}` on a schema mismatch, then
lets the message through; handlers then `KeyError` on `message.data[...]` (see 2.1). The
`UNKNOWN` fallback also sets `sender_id` to `()`, a tuple, where an int is expected.
**Direction.** Reject invalid messages (drop with a log) rather than hollowing them out.

### 2.3 `send()` can block the flight event loop
`Interdrone.send` → `NetworkingInterface.queue_client_message` waits on
`run_coroutine_threadsafe(...).result(timeout=None)` from the flight loop's thread. If the
networking thread stalls, every `send()` blocks the whole flight loop, emergency land included.
`interdrone_loop` also blocks up to 20 ms per tick in `try_get_server_message(timeout=0.02)`.
**Direction.** Bounded timeout and a failure result; longer term, an awaitable transport.

### 2.4 `SEND_GROUND_TRUTH_COORDS` blocks the loop and throws away its result
The case averages position with `for i in range(10): ... await asyncio.sleep(0.5)` **inline**, so
no message (EMERGENCY_LAND included) is handled for 5 s. It writes the offset only to ArduPilot
params, through the private `self.drone._vehicle`, with inconsistent names (`GPS1_LAT_OFS` vs
`GPS_LNG_OFS`), and leaves `flight_settings.gps_lat_offset/gps_lon_offset` at `0.0`, so a later
`COMMAND_OFFSET_DISTRIBUTION` distributes zeros and acks success.
**Direction.** Background task; store the computed offset; public `vehicle`; check param names.

### 2.5 `interdrone_messages` leaks
Every received message is also `setdefault(...).put()` into `self.interdrone_messages` (the line
marked `TODO GET RID OF THIS SOON`), but only `PING_ACK`, `PING_NACK`, `SEND_GPS_OFFSET_ACK` and
`SEND_DRONE_STATUS` are ever drained. POSITION_REPORT and SHARE_PHOTOS accumulate for the whole
flight.
**Direction.** Mailbox only the request/response types that need one.

### 2.6 The dispatch is one ~670-line `match` with no default _(issue)_
41 cases in `interdrone_loop`, no `case _:`, so unhandled or `UNKNOWN` messages vanish without a
log. Several bodies are near-duplicates (the "set one DroneState flag from the sender" acks; the
"promote cmd_msg, drone 1 fans out, else ack" commands; the drone-1 relays). The file also mixes
four jobs: console input (`get_input_or`), message encoders, state-machine control
(`cancel_state`, `interrupt_into`, `start_emergency_land`, ...) and the dispatch.
**Direction.** A `dict[MessageType, handler]` with `touch()`, lookup, `try/except` and
log-on-miss done once in the loop; then split the file along those seams.

### 2.7 Smaller items
- **Relay amplification (suspected).** The `SEND_GROUND_TRUTH_COORDS` and
  `COMMAND_OFFSET_DISTRIBUTION` relays test `drones_to_send_data != (current_drone_ID,)`. A message
  addressed to `(1, 2)` makes drone 1 re-send it, possibly to itself, repeatedly. Use a membership
  test and strip self.
- **REACHED_WAYPOINT.** The match loop binds the *last* equal waypoint, then `list.remove()`
  removes the *first*.
- **Liveness.** `DroneState.touch()` is called from only some cases, and `is_stale()` has no
  callers. Call `touch()` once per message in the loop if liveness gets used.
- `DroneState.waypoint_up_to_date` is written in several places and read nowhere.
- `Interdrone.read()` has no callers (the loop inlines the same call).
- `SEND_APP_COORDS_ACK` is a `pass` case with a TODO.
- **Reliability rules are scattered.** The resend set is in `client.py`, ack expectations are in
  the handlers, and the "deliberately unacked" notes are in docstrings. `ARM_ACK` and
  `START_MISSION_ACK` are themselves resent. One table beside `EXPECTED_SCHEMA` would make it explicit.

### 2.8 Unused message types and senders _(issue: coordinate with the app team, IDs are shared)_
- Send helpers with no callers and no receive case: `send_survey_start/ack/end/end_ack`,
  `send_mission_end/_ack`, `send_seen/_ack`.
- Never assigned: `CMD_MSG.SURVEY_START`, `CMD_MSG.MISSION_DONE`.
- Schemas neither sent nor handled by the flight code: `APP_TEST`, `SET_SCAN_STATUS`,
  `SET_HOVER_STATUS`, `REQUEST_DRONE_LOCATIONS`, `SEND_DRONE_LOCATIONS` (which also hardcodes two
  drones), `SEND_APP_SCANNING_ERROR`, `MISC2-4`.
- `HEARTBEAT`, `SERVER_DEFAULT_RESPONSE` and `SPEED_TEST_*` are used by the standalone tools; keep
  them.

## 3. Flight and safety

- **Ctrl-C graceful landing never runs** _(issue)_. `run_manager`'s `except KeyboardInterrupt`
  can't fire inside a task under `asyncio.run` (Python 3.11+ cancels the main task instead), so
  `_graceful_exit` is unreachable.
- **No collision avoidance.** The POIF avoidance was removed. Anything that routes several drones
  through shared airspace (a common landing spot, crossing routes) needs separation designed in.
  EmergencyLand lands in place for this reason.
- **Failsafe RTL uses the autopilot's home.** The Land state flies to `vehicle.home_location` at
  `mission_altitude_m` (mission config). An ArduPilot failsafe RTL uses the autopilot's own home and `RTL_ALT`
  parameter, so check `RTL_ALT` on each drone.

## 4. Vision

- `BIGVISIONCLASS.Vision.scan()` (burst capture + vote + geolocation) is not wired into Scan,
  which does single-shot detection _(issue)_.
- `Vision._cluster` is broken and uncalled (wrong `great_circle` arity; `Detection` has no
  `world_coords`).
- `vision/common/__init__.py` re-exports `Attitude`, `BoundingBox`, `CameraInfo` and `Coordinate`,
  which nothing uses.
- The Pi and the sim run different models (`vision/models/pi_imx500/mine_detector.rpk` vs
  `vision/models/sim_yolo/mine_v11s_2026-02-16.pt`), so sim detection results don't reflect the
  Pi's model.

## 5. Configuration

- **Dead mission-config fields** _(issue)_:
  - `mission_data_path` (all three mode blocks; points at a nonexistent file, and the
    `FlightSettings.mission_data_path` setter has an empty body).
  - `speed_test_kb_data_size` and `range_test_toggle` (the network tools take their own arguments).
  - `app_opperable` and `start_coord` (read into FlightSettings, used by nothing).
  - `mission_field_corners` is for RealTimeGen, but nothing uses it until the field object exists (#73).
- `FlightSettings.__init__` assigns `mission_type` directly, skipping the setter's validation, so
  an invalid value only surfaces as wrong behavior.
- **Naming** _(issue)_: `SimMode.AIRSIM`, `-a/--airsim`, `airsim_mode_config` and
  `vision/airsim_config.json` all mean MRRSim.

## 6. Deployment scripts (`interdrone_communication/`)

- `drone-flight.service` has `Requires=batman-mesh.service`, which doesn't exist (the unit is
  `batman-net.service`), and also requires `mavproxy-forward.service`, whose own comment says the
  two must not run together; both want `/dev/serial0`. Reconcile with the `68-mavproxy-via-batman`
  branch _(issue)_.
- `drone-flight.service`, `mavproxy-forward.service` and `mavproxy_start.sh` hardcode
  `/home/mrrdt-1` and `-i 1`.
- `startup_script.sh` fetches `instruction_set.sh` from the old `Interdrone-Communication/` path,
  so that step is broken.
- `vm-batman-setup.sh` is superseded by `wsl-batman-setup.sh` for Windows, but the WSL script
  still points native-Linux users at it.

## 7. Tests

- **No pytest configuration and no CI.** Several hardware scripts match pytest's `*_test.py`
  pattern and fail collection off the Pi: `vision/tests/mine_stream_test.py`,
  `scan_trigger_test.py`, `scan_timing_test.py`, `mine_test.py`, `live_mine_geolocation_test.py`.
  `tests/app_coms_test.py` and `networking_test.py` are multi-process scripts, not unit tests.
  Real pytest tests today: `vision/tests/scan_trigger_logic_test.py` only. _(issue)_
- `vision/tests/mine_voting_test.py` runs standalone but has no `test_` functions.
- `interdrone_communication/Tests/message_unit_tests.py` is stale (calls `Message.create` without
  the required `sender_id`).
- `state_machine/Interdrone_state_test/restart_test.py` crashes on startup (default
  `FlightSettings` has drones 1-4 and an empty `drone_info`), and pytest tries to collect its
  `TestState*` classes.
