from common.coordinate import Coordinate
from flight.tasks.baseTask import baseTask, taskType


class centerTask(baseTask):
    def __init__(self, centerCoordinate: Coordinate):
        super().__init__(taskType.CENTER)
        self.coordinate = centerCoordinate

    def getCoordinate(self) -> Coordinate:
        return self.coordinate
