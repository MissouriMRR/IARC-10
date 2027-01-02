from common.coordinate import Coordinate
from flight.tasks.baseTask import baseTask, taskType


class centerTask(baseTask):
    # TODO: What makes a center task complete? Define it better, then add a completion method.
    # Until then this task never reaches COMPLETE.
    def __init__(self, centerCoordinate: Coordinate):
        super().__init__(taskType.CENTER)
        self.coordinate: Coordinate = centerCoordinate

    def getCoordinate(self) -> Coordinate:
        return self.coordinate
