# Pretty much only holds the list of detections found in an image.


# BOX STORES THE center x, center y, width and height.
class Detection:
    def __init__(self, score, box: tuple[int, int, int, int], imageSize: tuple[int, int]):
        self.score = score
        self.box = box
        self.imageSize = imageSize


def merge_duplicates(detections: list[Detection], radius: float = 1.0) -> list[Detection]:
    """Keep one box per object within a single frame.

    The int8 IMX500 model (mine_detector_robust2) often puts 2-4 slightly shifted
    boxes on one mine, and the on-chip NMS (IoU 0.7) keeps them all. Keeps the most
    confident box and drops any box whose center is closer than radius x (the larger
    side of a kept box) to a kept center. radius <= 0 turns it off.
    """
    if radius <= 0:
        return list(detections)
    keep: list[Detection] = []
    for d in sorted(detections, key=lambda d: d.score, reverse=True):
        cx, cy = d.box[0], d.box[1]
        if not any(
            ((cx - k.box[0]) ** 2 + (cy - k.box[1]) ** 2) ** 0.5 < radius * max(k.box[2], k.box[3])
            for k in keep
        ):
            keep.append(d)
    return keep
