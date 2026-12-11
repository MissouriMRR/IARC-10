"""Grid of cells used for pathfinding around mines."""

from __future__ import annotations


class Cell:
    """One square of the field: tracks mines, its neighbors and the next cell in a path."""

    def __init__(self, x: int, y: int) -> None:
        self.__x: int = x
        self.__y: int = y
        self.__mine: bool = False
        self.__neighbor_mine: bool = False
        self.__next_in_path: Cell | None = None
        self.__neighbors: list[Cell] = []

    @property
    def x(self) -> int:
        """Column of this cell in the field."""
        return self.__x

    @property
    def y(self) -> int:
        """Row of this cell in the field."""
        return self.__y

    def impassible(self) -> bool:
        """Return True if this cell holds a mine."""
        return self.__mine

    def add_neighbor(self, neighbor: Cell) -> None:
        """Record an adjacent cell."""
        self.__neighbors.append(neighbor)

    def set_neighbor_mine(self, neighbor_mine: bool) -> None:
        """Set whether an adjacent cell holds a mine."""
        self.__neighbor_mine = neighbor_mine

    def add_mine(self) -> None:
        """Mark this cell as holding a mine."""
        self.__mine = True

    def remove_mine(self) -> None:
        """Mark this cell as clear of mines."""
        self.__mine = False

    def set_next(self, other: Cell) -> None:
        """Set the cell that follows this one in the path."""
        self.__next_in_path = other

    def get_neighbors(self) -> list[Cell]:
        """Return the adjacent cells."""
        return self.__neighbors

    def __str__(self) -> str:
        if self.__mine:
            return "X"
        if self.__neighbor_mine:
            return "x"
        if self.__next_in_path:
            nxt = self.__next_in_path
            match (nxt.__x - self.__x, nxt.__y - self.__y):
                case (0, 1):
                    return "N"
                case (0, -1):
                    return "S"
                case (1, 0):
                    return "E"
                case (-1, 0):
                    return "W"
        return " "


class Field:
    """A width x height grid of 4-connected cells."""

    def __init__(self, width: int, height: int) -> None:
        self.__width: int = width
        self.__height: int = height
        self.__cells: list[list[Cell]] = [[Cell(x, y) for x in range(width)] for y in range(height)]
        for y in range(height):
            for x in range(width):
                for neighbor in self.__adjacent(x, y):
                    self.__cells[y][x].add_neighbor(neighbor)

    def __adjacent(self, x: int, y: int) -> list[Cell]:
        """Return the in-bounds cells directly N, S, E and W of (x, y)."""
        return [
            self.__cells[ty][tx]
            for tx, ty in ((x, y + 1), (x, y - 1), (x - 1, y), (x + 1, y))
            if 0 <= tx < self.__width and 0 <= ty < self.__height
        ]

    def get_cell(self, x: int, y: int) -> Cell:
        """Return the cell at (x, y)."""
        return self.__cells[y][x]

    def impassible(self, x: int, y: int) -> bool:
        """Return True if the cell at (x, y) holds a mine."""
        return self.__cells[y][x].impassible()

    def add_mine(self, x: int, y: int) -> None:
        """Place a mine at (x, y) and flag the cells around it."""
        self.__cells[y][x].add_mine()
        for neighbor in self.__adjacent(x, y):
            neighbor.set_neighbor_mine(True)

    def remove_mine(self, x: int, y: int) -> None:
        """Clear the mine at (x, y) and unflag cells no longer next to any mine."""
        self.__cells[y][x].remove_mine()
        for neighbor in self.__adjacent(x, y):
            neighbor.set_neighbor_mine(any(c.impassible() for c in neighbor.get_neighbors()))

    # Need to add safety checks for ensuring no mines along side valid movement
    def add_path_segment(self, x1: int, y1: int, x2: int, y2: int) -> None:
        """Link the cell at (x1, y1) to the cell at (x2, y2) in the path."""
        self.__cells[y1][x1].set_next(self.__cells[y2][x2])

    def __str__(self) -> str:
        border = "-" * (self.__width + 2)
        rows = [f"|{''.join(str(c) for c in row)}|" for row in self.__cells]
        return "\n".join([border, *rows, border])


if __name__ == "__main__":
    grid = Field(10, 10)
    grid.add_mine(5, 5)
    grid.add_mine(8, 3)
    grid.add_path_segment(0, 0, 0, 1)
    grid.add_path_segment(0, 1, 1, 1)
    grid.add_path_segment(1, 1, 1, 2)
    grid.add_path_segment(1, 2, 1, 3)
    print(grid)
