from common.coordinate import Coordinate
from common.detection import Detection
from common.footprint import Footprint
from flight.tasks.baseTask import baseTask, taskType


class scanTask(baseTask):
    def __init__(self, scanCoordinate: Coordinate):
        super().__init__(taskType.SCAN)
        self.coordinate: Coordinate = scanCoordinate
        # Both stay empty until scanCompleted is called.
        self.footprint: Footprint | None = None
        self.mines: list[Detection] = []

    def getScanCoordinate(self) -> Coordinate:
        return self.coordinate

    def scanCompleted(self, footprint: Footprint, mines: list[Detection]):
        self.footprint = footprint
        self.mines = mines
        self._setComplete()

    def getFootprint(self) -> Footprint | None:
        return self.footprint

    def getMines(self) -> list[Detection]:
        return self.mines
