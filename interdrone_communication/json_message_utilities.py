# Outside Imports
import json
from typing import get_args, get_origin

from flight.waypoint import Waypoint

# Interdrone Imports
from interdrone_communication.message_types import EXPECTED_SCHEMA, Message, MessageType


def _restore_tuples(value, expected_type):
    """JSON has no tuples: turn lists back into tuples wherever expected_type declares one
    (e.g. list[tuple[float, float]]), so the received message passes schema validation."""
    origin = get_origin(expected_type)
    args = get_args(expected_type)
    if origin is tuple and isinstance(value, list):
        if len(args) == 2 and args[1] is Ellipsis:
            return tuple(_restore_tuples(v, args[0]) for v in value)
        if len(args) == len(value):
            return tuple(_restore_tuples(v, t) for v, t in zip(value, args))
        return tuple(value)
    if origin is list and isinstance(value, list) and args:
        return [_restore_tuples(v, args[0]) for v in value]
    return value


# Contains message to help convert Messages to and from JSON
# NOTE please review this! These methods may be better implemented in message_types.py but this is just a clean way for now.
class JsonMessageUtilities:
    # Static method allows us to not take self parameter
    @staticmethod
    def message_from_json(payload: str) -> Message:
        data = json.loads(payload)
        message_id_value = data.get("id")

        try:
            message_type = MessageType(message_id_value)
        except ValueError:
            print(f"Unknown message id received: {message_id_value!r}, defaulting to UNKNOWN")
            message_type = MessageType.UNKNOWN

        nested_data: dict = data.get("data", {})

        # Reconstruct Waypoint objects for fields that the schema declares as list[Waypoint],
        # and tuples wherever the schema declares one (JSON turns them into lists)
        schema = EXPECTED_SCHEMA.get(message_type, {})
        for key, expected_type in schema.items():
            if key in nested_data and get_origin(expected_type) is list:
                args = get_args(expected_type)
                if args and args[0] is Waypoint:
                    nested_data[key] = [Waypoint.from_dict(wp) for wp in nested_data[key]]
                    continue
            if key in nested_data:
                nested_data[key] = _restore_tuples(nested_data[key], expected_type)

        return Message.create(
            id=message_type,
            drones_to_send_data=tuple(data.get("drones_to_send_data", ())),
            sender_id=data.get("sender_id"),
            data=nested_data,
        )

    @staticmethod
    def message_to_json(message: Message) -> str:
        def _default(obj: object) -> object:
            if isinstance(obj, Waypoint):
                return obj.to_dict()
            raise TypeError(f"Object of type {type(obj).__name__} is not JSON serializable")

        return json.dumps(
            {
                "id": message.id.value,
                "drones_to_send_data": message.drones_to_send_data,
                "sender_id": message.sender_id,
                "data": message.data,
            },
            default=_default,
        )
