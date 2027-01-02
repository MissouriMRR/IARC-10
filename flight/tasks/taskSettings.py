import json
from pathlib import Path

class TaskSettings:
    """Shared task settings, read once from taskSettings.json on first import."""
    filePath = Path("./flight/pathfinding/tasks/taskSettings.json")
    settings: dict = json.loads(filePath.read_text())
