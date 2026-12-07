"""Coordinates digitized from the 715 x 412 reference (pixels, top-left origin)."""
from math import floor
from motion import slot

SCALE = 14.0
ORIGIN = (346, 210)
NUM_ROBOTS = 20


def xy(p):
    return ((p[0] - ORIGIN[0]) / SCALE, (ORIGIN[1] - p[1]) / SCALE)


def cell(p):
    x, y = xy(p)
    return floor(x + 25), floor(y + 25)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


WALLS = [
    rect(130, 89, 290, 103),
    rect(276, 96, 290, 316),
    rect(130, 307, 290, 323),
    rect(130, 98, 143, 179),
    rect(129, 173, 170, 185),
    rect(130, 241, 172, 253),
    rect(130, 247, 143, 314),
    [(421, 165), (440, 152), (459, 165), (452, 187), (428, 187)],
    rect(475, 245, 524, 291),
]

GROUPS = {
    "Inside trap": [
        (253, 147),
        (250, 164),
        (238, 182),
        (267, 180),
        (242, 206),
        (254, 200),
        (260, 214),
        (268, 198),
    ],
    "Upper left": [(68, 122), (58, 144)],
    "Lower left": [(117, 372), (134, 389)],
    "Below square": [(439, 371), (461, 362), (531, 352)],
}
MINERALS = [p for group in GROUPS.values() for p in group]
DEPOT = (609, 169)
STOCK = []
BASE = cell(DEPOT)
STARTS = [
    (ORIGIN[0] + SCALE * x, ORIGIN[1] - SCALE * y)
    for x, y in (slot(BASE, i) for i in range(NUM_ROBOTS))
]


def intersects(a, b):
    """Positive-area intersection of two convex polygons (separating axes)."""
    for poly in (a, b):
        for (x, y), (u, v) in zip(poly, poly[1:] + poly[:1]):
            nx, ny = y - v, u - x
            first = [i * nx + j * ny for i, j in a]
            second = [i * nx + j * ny for i, j in b]
            if min(max(first), max(second)) - max(min(first), min(second)) <= 1e-9:
                return False
    return True


def occupancy(layout="reference"):
    cells = set()
    for w in polygons(layout):
        poly = [xy(p) for p in w]
        for i in range(floor(min(x for x, y in poly)) + 25, floor(max(x for x, y in poly)) + 26):
            for j in range(floor(min(y for x, y in poly)) + 25, floor(max(y for x, y in poly)) + 26):
                if intersects(poly, rect(i - 25, j - 25, i - 24, j - 24)):
                    cells.add((i, j))
    return cells


def polygons(layout):
    if layout == "reference":
        return WALLS
    if layout == "rectangle":
        return [rect(405, 122, 470, 218)]
    if layout == "triangle":
        return [[(400, 170), (470, 117), (470, 223)]]
    raise ValueError(layout)
