"""One local process per ARGoS experiment. Read actual poses between batches."""
import sys
from model import Simulation
from motion import detour, slot
from scene import MINERALS, NUM_ROBOTS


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


def plan_route(robot_id, old_cell, new_cell, positions, active_group):
    goal = slot(new_cell, robot_id)
    box = (
        min(old_cell[0], new_cell[0]) - 25,
        max(old_cell[0], new_cell[0]) - 24,
        min(old_cell[1], new_cell[1]) - 25,
        max(old_cell[1], new_cell[1]) - 24,
    )
    others = [p for j, p in enumerate(positions) if j != robot_id]
    try:
        route = detour(positions[robot_id], goal, box, others)
        return route if route else [goal]
    except RuntimeError:
        return [goal]


def serve(layout, seed, limit):
    sim = Simulation(layout, seed)
    positions = receive()
    while sim.tick < limit and sim.deliveries < len(MINERALS):
        committed = status(sim)
        old = [r.cell for r in sim.robots]
        sim.step()
        new = [r.cell for r in sim.robots]
        moving = [i for i in range(len(old)) if old[i] != new[i]]
        moving_set = set(moving)
        payload = []
        for i in moving:
            route = plan_route(i, old[i], new[i], positions, moving_set)
            payload.extend([i, len(route)])
            for x, y in route:
                payload.extend([x, y])
        print(*committed, len(moving), *payload, flush=True)
        positions = receive()
    print(*status(sim), -1, flush=True)


if __name__ == '__main__':
    try:
        serve(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
    except EOFError:
        pass  # Closing or resetting the simulator stops the worker.
