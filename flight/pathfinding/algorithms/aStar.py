import heapq
from collections.abc import Callable
from itertools import count

from flight.pathfinding.cellField.field import Cell


def reconstructPath(came_from: dict[Cell, Cell], current: Cell) -> list[Cell]:
    total_path = [current]
    while current in came_from:
        current = came_from[current]
        total_path.append(current)
    return total_path[::-1]


def aStar(start: Cell, goal: Cell, heuristic: Callable[[Cell, Cell], float]) -> list[Cell]:

    cameFrom: dict[Cell, Cell] = {}

    gScore: dict[Cell, float] = {}
    gScore[start] = 0

    fScore: dict[Cell, float] = {}
    fScore[start] = heuristic(start, goal)

    # Entries are (fScore, tiebreak, cell): the heap sorts on fScore, and the
    # tiebreak keeps it from ever comparing two cells.
    tiebreak = count()
    openSet = [(fScore[start], next(tiebreak), start)]

    while openSet:
        current = heapq.heappop(openSet)[2]
        if current == goal:
            return reconstructPath(cameFrom, current)

        for neighbor in current.get_neighbors():
            if neighbor.impassible():
                continue
            tenativeGscore = gScore[current] + 1
            if not (neighbor in gScore) or tenativeGscore < gScore[neighbor]:
                cameFrom[neighbor] = current
                gScore[neighbor] = tenativeGscore
                fScore[neighbor] = tenativeGscore + heuristic(neighbor, goal)
                # A cell may be pushed more than once; the copy with the
                # lowest fScore pops first, so stale copies are harmless.
                heapq.heappush(openSet, (fScore[neighbor], next(tiebreak), neighbor))

    return []
