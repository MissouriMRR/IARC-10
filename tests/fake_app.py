"""
Fake app: type flight commands and send them to drone 1 the way the real app does.

    python tests/fake_app.py [--ip 127.0.0.1] [--port 5001]

Send only: replies from the drones are not received. Each command opens its own
connection, so the simulator can be restarted while this keeps running.
"""

import argparse
import json
import socket

APP_ID = 0

# IDs from MessageType in interdrone_communication/message_types.py, copied so this
# runs on any Python 3 without the project's environment.
COMMANDS = {
    "arm": 520,
    "disarm": 523,
    "takeoff": 530,
    "mission": 540,
    "land": 556,
    "emergency_land": 555,
}


def send(ip: str, port: int, message_id: int) -> None:
    """Send one command to drone 1, which relays it to the rest of the swarm."""
    message = {
        "id": message_id,
        "drones_to_send_data": [1],
        "sender_id": APP_ID,
        "data": {},
    }
    with socket.create_connection((ip, port), timeout=5) as connection:
        connection.sendall((json.dumps(message) + "\n").encode())


def main() -> None:
    parser = argparse.ArgumentParser(description="Send fake app commands to drone 1")
    parser.add_argument("--ip", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5001)
    args = parser.parse_args()

    print(f"Sending to {args.ip}:{args.port}")
    print(f"Commands: {', '.join(COMMANDS)}, quit")
    while True:
        command = input("> ").strip().lower()
        if command == "quit":
            break
        if command not in COMMANDS:
            print(f"Unknown command. Use one of: {', '.join(COMMANDS)}, quit")
            continue
        try:
            send(args.ip, args.port, COMMANDS[command])
            print(f"Sent {command}")
        except OSError as e:
            print(f"Could not send: {e}")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        pass
