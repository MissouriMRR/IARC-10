from common.coordinate import Coordinate
from common.detection import Detection
from common.footprint import Footprint
from flight.tasks.baseTask import baseTask, taskType


class validationTask(baseTask):
    def __init__(self, validationCoordinate: Coordinate):
        super().__init__(taskType.VALIDATION)
        self.coordinate: Coordinate = validationCoordinate
        # Both stay empty until validationCompleted is called.
        self.footprint: Footprint | None = None
        self.mines: list[Detection] = []

    def getValidationCoordinate(self) -> Coordinate:
        return self.coordinate

    def validationCompleted(self, footprint: Footprint, mines: list[Detection]):
        self.footprint = footprint
        self.mines = mines
        self._setComplete()

    def getFootprint(self) -> Footprint | None:
        return self.footprint

    def getMines(self) -> list[Detection]:
        return self.mines
