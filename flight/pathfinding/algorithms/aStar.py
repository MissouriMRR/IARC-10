import heapq
from flight.pathfinding.cellField.field import Cell


def reconstructPath(came_from, current) -> list:
    total_path = [current]
    while current in came_from:
        current = came_from[current]
        total_path.append(came_from)
    return reversed(total_path)

def aStar(start:Cell, goal:int, heuristic:function):
    
    cameFrom = map()

    gScore = map()
    gScore[start] = 0

    fScore = map()
    fScore[start] = heuristic(start, goal)

    openSet = [(start, fScore[start])]

    while openSet:
        current = openSet.pop(0)[0]
        if current == goal:
            return reconstructPath(cameFrom, current)

        for neighbor in  current.get_neighbors():
            tenativeGscore = gScore[current] + 1
            if not(neighbor in gScore) or tenativeGscore < gScore[neighbor]:
                cameFrom[neighbor] = current
                gScore[neighbor] = tenativeGscore
                fScore[neighbor] = tenativeGscore + heuristic(neighbor)
                if neighbor not in openSet:
                    heapq.heappush(openSet,(neighbor, fScore[neighbor]))

    return []
