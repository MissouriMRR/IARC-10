"""Implements the run_callable class attributes of the state classes."""

from state_machine.states.impl.awaiting_task_impl import (
    AwaitingTask,  # noqa: F401  # pyright: ignore[reportPrivateLocalImportUsage, reportUnusedImport]
)
from state_machine.states.impl.center_impl import (
    Center,  # noqa: F401  # pyright: ignore[reportPrivateLocalImportUsage, reportUnusedImport]
)
from state_machine.states.impl.emergency_land_impl import EmergencyLand  # noqa: F401
from state_machine.states.impl.land_impl import Land  # noqa: F401
from state_machine.states.impl.pathed_flight_impl import PathedFlight  # noqa: F401
from state_machine.states.impl.scan_impl import Scan  # noqa: F401
from state_machine.states.impl.start_impl import Start  # noqa: F401
from state_machine.states.impl.takeoff_impl import Takeoff  # noqa: F401
from state_machine.states.impl.validate_impl import (
    Validate,  # noqa: F401  # pyright: ignore[reportPrivateLocalImportUsage, reportUnusedImport]
)
