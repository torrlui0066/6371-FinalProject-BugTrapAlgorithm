"""One local process per ARGoS experiment. Read actual poses between batches."""
import sys
from model import Simulation
from motion import detour, slot, bounds
from math import dist, ceil
from scene import MINERALS, NUM_ROBOTS, BASE


def receive():
    line = sys.stdin.readline()
    if not line:
        raise EOFError
    values = list(map(float, line.split()))
    expected = NUM_ROBOTS * 2
    if len(values) != expected:
        raise ValueError(f"{NUM_ROBOTS} x,y pairs required, got {len(values)}")
    return list(zip(values[::2], values[1::2]))


def status(sim):
    remaining = sum(1 << item for item in sim.remaining)
    carrying = sum(1 << bot for bot in sim.held)
    return (sim.tick, sim.deliveries, sim.server.uploads, remaining, carrying)


def samples(start, path):
    """Sample a swept path at intervals no longer than 4 cm."""
    points = [start]
    for end in path:
        n = max(1, ceil(dist(start, end) / .04))
        points.extend((start[0]+(end[0]-start[0])*i/n,
                       start[1]+(end[1]-start[1])*i/n) for i in range(1, n+1))
        start = end
    return points


def schedule(old, new, positions, pending):
    # Keep parallel wheel movement unless two swept paths come close.
    chosen, occupied = {}, []
    for i in pending:
        goal = slot(new[i], i)
        box = bounds(old[i], new[i])
        if BASE in (old[i], new[i]):
            # The depot has a clear one-cell apron around its dense parking grid.
            box = (BASE[0]-26, BASE[0]-23, BASE[1]-26, BASE[1]-23)
        parked = [p for j, p in enumerate(positions) if j != i]
        try:
            route = detour(positions[i], goal, box, parked)
        except RuntimeError:
            continue
        path = samples(positions[i], route)
        if any(any(dist(p, q) < .135 for p in path for q in other)
               for start, other in occupied if dist(positions[i], start) < 3.4):
            continue
        chosen[i] = route
        occupied.append((positions[i], path))
    if not chosen and pending:
        raise RuntimeError(f'No clear local path for robots {pending}')
    return chosen


def serve(layout, seed, limit):
    sim = Simulation(layout, seed)
    positions = receive()
    while sim.tick < limit and sim.deliveries < len(MINERALS):
        committed = status(sim)
        old = [r.cell for r in sim.robots]
        sim.step()
        new = [r.cell for r in sim.robots]
        moving = [i for i in range(len(old)) if old[i] != new[i]]
        attempts = [0] * NUM_ROBOTS
        while moving:
            routes = schedule(old, new, positions, moving)
            payload = []
            for i, route in routes.items():
                attempts[i] += 1
                if attempts[i] > 5:
                    raise RuntimeError(f'Robot {i} failed to reach step {sim.tick}')
                payload.extend([i, len(route)])
                for x, y in route:
                    payload.extend([x, y])
            print(*committed, len(routes), *payload, flush=True)
            positions = receive()
            moving = [i for i in moving if i not in routes or
                      dist(positions[i], slot(new[i], i)) > .055]
    print(*status(sim), -1, flush=True)


if __name__ == '__main__':
    try:
        serve(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
    except EOFError:
        pass  # Closing or resetting the simulator stops the worker.
