"""Local steering geometry for one permitted grid step, in meters."""
import heapq
import math


def slot(cell, number):
    return (
        cell[0] - 24.5 + (number % 5 - 2) * 0.20,
        cell[1] - 24.5 + (number // 5 - 1.5) * 0.20,
    )


def bounds(a, b):
    return (
        min(a[0], b[0]) - 25,
        max(a[0], b[0]) - 24,
        min(a[1], b[1]) - 25,
        max(a[1], b[1]) - 24,
    )


def overlap(a, b):
    return a[0] < b[1] and b[0] < a[1] and a[2] < b[3] and b[2] < a[3]


def batches(old, new):
    pending = [i for i in range(len(old)) if old[i] != new[i]]
    while pending:
        selected = []
        for i in pending:
            if all(not overlap(bounds(old[i], new[i]), bounds(old[j], new[j])) for j in selected):
                selected.append(i)
        yield selected
        pending = [i for i in pending if i not in selected]


def detour(start, goal, box, parked, clearance=0.105):
    """A* within the one-step rectangle while keeping safe clearance from nearby robots."""
    x0, x1, y0, y1 = box
    pad = clearance + 0.05
    nearby = [
        p for p in parked
        if (x0 - pad) < p[0] < (x1 + pad) and (y0 - pad) < p[1] < (y1 + pad)
    ]

    def clear(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        square = dx * dx + dy * dy
        for px, py in nearby:
            if square > 1e-12:
                u = max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy) / square))
                closest_x = a[0] + u * dx
                closest_y = a[1] + u * dy
            else:
                closest_x, closest_y = a[0], a[1]
            if math.hypot(px - closest_x, py - closest_y) < clearance:
                return False
        return True

    if clear(start, goal):
        return [goal]

    # Grid anchored on the target parking slot; 1 m is 50 increments (0.02 m step).
    step_m = 0.02

    def point(key):
        return (goal[0] + key[0] * step_m, goal[1] + key[1] * step_m)

    first = (
        int(round((start[0] - goal[0]) / step_m)),
        int(round((start[1] - goal[1]) / step_m)),
    )
    if not clear(start, point(first)):
        raise RuntimeError('No clear detour')

    parent = {first: None}
    score = {first: 0.0}
    queue = [(math.hypot(*first), 0.0, first)]
    neighbors = (
        (1, 0), (-1, 0), (0, 1), (0, -1),
        (1, 1), (1, -1), (-1, 1), (-1, -1),
    )

    while queue:
        _, cost, current = heapq.heappop(queue)
        if cost != score.get(current, math.inf):
            continue
        if current == (0, 0):
            break
        cur_pt = point(current)
        for dx, dy in neighbors:
            key = (current[0] + dx, current[1] + dy)
            nxt_pt = point(key)
            x, y = nxt_pt
            if not (x0 + 0.055 <= x <= x1 - 0.055 and y0 + 0.055 <= y <= y1 - 0.055):
                continue
            new_cost = cost + math.hypot(dx, dy)
            if new_cost < score.get(key, math.inf) and clear(cur_pt, nxt_pt):
                parent[key] = current
                score[key] = new_cost
                heapq.heappush(queue, (new_cost + math.hypot(*key), new_cost, key))

    if (0, 0) not in parent:
        raise RuntimeError('No clear detour')

    reverse = []
    key = (0, 0)
    while key is not None:
        reverse.append(point(key))
        key = parent[key]

    route = list(reversed(reverse))
    result = []
    anchor = start
    while route:
        j = len(route) - 1
        while j >= 0 and not clear(anchor, route[j]):
            j -= 1
        if j < 0:
            raise RuntimeError('No clear detour')
        anchor = route[j]
        result.append(anchor)
        route = route[j + 1:]

    return result if result else [goal]
