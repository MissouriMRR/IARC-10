"""Implements a Footprint class representing the ground area seen in an image."""

from dataclasses import dataclass

from common.coordinate import Coordinate


@dataclass(frozen=True)
class Footprint:
    """
    A class representing the ground area covered by an image.

    Attributes
    ----------
    topLeft : Coordinate
        The ground coordinate of the image's top-left corner.
    topRight : Coordinate
        The ground coordinate of the image's top-right corner.
    bottomLeft : Coordinate
        The ground coordinate of the image's bottom-left corner.
    bottomRight : Coordinate
        The ground coordinate of the image's bottom-right corner.
    """

    topLeft: Coordinate
    topRight: Coordinate
    bottomLeft: Coordinate
    bottomRight: Coordinate
