import json
from pathlib import Path


class TaskSettings:
    """Shared task settings, read once from taskSettings.json on first import."""

    filePath: Path = Path(__file__).with_name("taskSettings.json")
    settings: dict[str, dict[str, float]] = json.loads(filePath.read_text())
