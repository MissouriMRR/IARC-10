# Interdrone Communication

The networking layer drones use to talk to each other and to the ground-control app. Each
drone runs a TCP server and client on a background thread (`networking_thread.py`, `server.py`,
`client.py`) and exchanges JSON messages defined in `message_types.py`. The flight code drives it
through `state_machine/interdrone.py`.

It is part of the main project, not a separate package: run everything from the repo root with
the root environment (`uv sync` there). Addresses and ports come from the mission config's
`drone_info` and `app_info` (see the root README).

## Testing

- `tests/networking_test.py`: checks that the drones in `drones_in_mission` reach each other and
  that drone 1's commands get acked. Run it on every drone, followers first:
  `uv run tests/networking_test.py -i 2`, ..., then `-i 1`. For a local test, give each drone a
  `127.0.0.N` address in `drone_info`.
- `tests/app_coms_test.py`: plays the app against the drones.
- `uv run -m interdrone_communication.main -i N`: a minimal heartbeat exchange.
- `Tests/range_test.py`, `Tests/network_speed_test.py`, `Tests/compile_range_test_data.py`: field
  tools for mesh range and throughput. Run them as modules from the repo root, e.g.
  `uv run -m interdrone_communication.Tests.range_test -i 1 ...`.

## Mesh setup

`batman-mesh-setup.sh` (run by `batman-net.service`) sets up the BATMAN mesh on a Pi.
`wsl-batman-setup.sh` joins a Windows machine to the mesh through WSL2; `vm-batman-setup.sh` is
the older VM equivalent.

## Additional Information

For additional information please visit the MRRDocs Website:
https://missourimrr.github.io/interdrone/
