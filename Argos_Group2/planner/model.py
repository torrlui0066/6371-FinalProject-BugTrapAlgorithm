"""Discrete swarm navigation. Only Simulation sees the full arena layout."""
import math
import random
from collections import defaultdict, deque

from scene import BASE, MINERALS, STARTS, cell, occupancy

LIMIT = 50
ARENA_SIZE = 50
DIRECTIONS = [(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1) if x or y]


def visible(cell_pos, walls):
    x, y = cell_pos

    def clear(i, j):
        return 0 <= i < ARENA_SIZE and 0 <= j < ARENA_SIZE and (i, j) not in walls

    return [
        (x + i, y + j)
        for i, j in DIRECTIONS
        if clear(x + i, y + j) and (not (i and j) or (clear(x + i, y) and clear(x, y + j)))
    ]


class Server:
    """Tracks discovered connectivity, frontier exits, and reinforced mineral trails."""

    def __init__(self):
        self.graph = defaultdict(set)
        self.home = {BASE: BASE}
        self.frontier = set()
        self.exits = {}
        self.reservations = {}
        self.pheromone = defaultdict(float)
        self.uploads = 0

    def decay_pheromones(self, factor=0.985):
        if not self.pheromone:
            return
        stale = []
        for edge, weight in self.pheromone.items():
            updated = weight * factor
            if updated < 0.05:
                stale.append(edge)
            else:
                self.pheromone[edge] = updated
        for edge in stale:
            del self.pheromone[edge]

    def trail_weight(self, a, b):
        edge = (a, b) if a <= b else (b, a)
        return self.pheromone.get(edge, 0.0)

    def dispatch(self, number, rng):
        if self.frontier:
            available = self.frontier.difference(self.reservations.values())
            pool = sorted(available or self.frontier)
            weighted = [
                (node, 1.0 + self.trail_weight(self.home.get(node, node), node))
                for node in pool
            ]
            total = sum(w for _, w in weighted)
            pick = rng.uniform(0.0, total) if total > 0 else 0.0
            target = pool[-1]
            acc = 0.0
            for node, w in weighted:
                acc += w
                if pick <= acc:
                    target = node
                    break
            self.reservations[number] = target
        else:
            target = BASE
        forward = {}
        node = target
        while node != BASE and node in self.home:
            parent = self.home[node]
            if parent == node:
                break
            forward[parent] = node
            node = parent
        return forward

    def upload(self, number, trail, cargo):
        self.reservations.pop(number, None)
        changed = False
        boost = 4.0 if cargo else 0.75

        for c, mask in trail:
            self.graph[c]
            if c not in self.exits:
                self.exits[c] = [
                    (c[0] + dx, c[1] + dy)
                    for i, (dx, dy) in enumerate(DIRECTIONS)
                    if mask & (1 << i)
                ]

        for (a, _), (b, _) in zip(trail, trail[1:]):
            if a == b:
                continue
            if b not in self.graph[a]:
                self.graph[a].add(b)
                self.graph[b].add(a)
                changed = True
            edge = (a, b) if a <= b else (b, a)
            self.pheromone[edge] = min(25.0, self.pheromone.get(edge, 0.0) + boost)

        if changed:
            queue = deque([BASE])
            self.home = {BASE: BASE}
            while queue:
                p = queue.popleft()
                for q in sorted(self.graph[p]):
                    if q not in self.home:
                        self.home[q] = p
                        queue.append(q)

        affected = set()
        for c, _ in trail:
            affected.add(c)
            affected.update((c[0] + dx, c[1] + dy) for dx, dy in DIRECTIONS)
        for p in affected:
            if any(q not in self.home for q in self.exits.get(p, ())):
                self.frontier.add(p)
            else:
                self.frontier.discard(p)
        self.uploads += 1


class Robot:
    def __init__(self, number, rng):
        self.number, self.rng = number, rng
        self.cell = BASE
        self.trail = []
        self.trip_walls = set()
        self.mode = 'depart'
        self.cargo = False
        self.peak = self.deliveries = 0
        self.index = 0
        self.wall_side = 1 if number % 2 == 0 else -1
        self.follow_dir = None
        self.follow_steps = 0
        self.follow_goal = None
        fan_angle = (2.0 * math.pi * number / 20.0) + rng.uniform(-0.22, 0.22)
        self.fan_vec = (math.cos(fan_angle), math.sin(fan_angle))

    def _observe_local_mask(self, pos, mask):
        x, y = pos
        for i, (dx, dy) in enumerate(DIRECTIONS):
            nx, ny = x + dx, y + dy
            if 0 <= nx < ARENA_SIZE and 0 <= ny < ARENA_SIZE:
                if not (mask & (1 << i)):
                    self.trip_walls.add((nx, ny))

    def _touches_known_wall(self, pos):
        x, y = pos
        return any((x + dx, y + dy) in self.trip_walls for dx, dy in DIRECTIONS)

    def _reset_follow(self):
        self.follow_dir = None
        self.follow_steps = 0
        self.follow_goal = None

    def _step_toward(self, legal, goal, blocked=frozenset()):
        candidates = [p for p in legal if p not in blocked] or list(legal)
        if not candidates:
            return None
        return min(
            candidates,
            key=lambda p: (abs(p[0] - goal[0]) + abs(p[1] - goal[1]), self.rng.random()),
        )

    def _wall_step(self, legal, goal=None, fresh=None, blocked=frozenset()):
        candidates_legal = [p for p in legal if p not in blocked] or list(legal)
        if not candidates_legal:
            return None
        if self.follow_dir is None or self.follow_goal != goal:
            self.follow_dir = self.rng.choice(DIRECTIONS)
            self.follow_steps = 0
            self.follow_goal = goal

        self.follow_steps += 1
        start_idx = DIRECTIONS.index(self.follow_dir) if self.follow_dir in DIRECTIONS else 0
        candidates = []

        for step in range(1, len(DIRECTIONS) + 1):
            idx = (start_idx + self.wall_side * step) % len(DIRECTIONS)
            dx, dy = DIRECTIONS[idx]
            nxt = (self.cell[0] + dx, self.cell[1] + dy)
            if nxt in candidates_legal:
                candidates.append(((dx, dy), nxt))

        if not candidates:
            self._reset_follow()
            return self._step_toward(candidates_legal, goal, blocked) if goal is not None else None

        hugging = [item for item in candidates if self._touches_known_wall(item[1])]
        chosen_dir, chosen_cell = hugging[0] if hugging else candidates[0]
        self.follow_dir = chosen_dir

        if goal is not None:
            cur_dist = abs(self.cell[0] - goal[0]) + abs(self.cell[1] - goal[1])
            nxt_dist = abs(chosen_cell[0] - goal[0]) + abs(chosen_cell[1] - goal[1])
            if nxt_dist < cur_dist and not self._touches_known_wall(chosen_cell):
                self._reset_follow()
        elif fresh and chosen_cell in fresh and self.follow_steps >= 2:
            self._reset_follow()

        if self.follow_steps >= 120:
            self._reset_follow()

        return chosen_cell

    def _record_trail(self, mask):
        self._observe_local_mask(self.cell, mask)
        if not self.trail or self.trail[-1][0] != self.cell:
            if len(self.trail) == LIMIT:
                del self.trail[0]
            self.trail.append((self.cell, mask))
            self.peak = max(self.peak, len(self.trail))

    def _pick_fan_cell(self, legal, server, blocked):
        free = [p for p in legal if p not in blocked] or list(legal)
        if not free:
            return self.cell
        seen = {p for p, _ in self.trail}
        fresh = [p for p in free if p not in server.home and p not in seen]
        pool = fresh or free

        def score(p):
            dx = p[0] - self.cell[0]
            dy = p[1] - self.cell[1]
            norm = math.hypot(dx, dy) or 1.0
            fan_align = (dx / norm) * self.fan_vec[0] + (dy / norm) * self.fan_vec[1]
            trail_bonus = server.trail_weight(self.cell, p)
            unseen_bonus = 2.0 if p not in seen else 0.0
            return -(fan_align * 1.5 + trail_bonus * 0.8 + unseen_bonus) + self.rng.uniform(0.0, 0.75)

        return min(pool, key=score)

    def propose_move(self, legal, available_mines, mask, server, orders, blocked):
        self._observe_local_mask(self.cell, mask)

        if self.mode == 'initial':
            if len(self.trail) == LIMIT:
                del self.trail[0]
            self.trail.append((self.cell, mask))
            self.peak = max(self.peak, len(self.trail))
            if self.cell == BASE:
                return BASE, 'depart', None, self.cargo
            if available_mines and not self.cargo:
                target_mine = min(
                    available_mines,
                    key=lambda m: (abs(m[0] - self.cell[0]) + abs(m[1] - self.cell[1]), self.rng.random()),
                )
                if target_mine not in blocked:
                    return target_mine, 'return', target_mine, None
            if self.cell in server.home and server.home[self.cell] in legal and server.home[self.cell] not in blocked:
                return server.home[self.cell], 'initial', None, None
            connected = [p for p in legal if p in server.home and p not in blocked]
            recent = {p for p, _ in self.trail}
            choices = connected or [p for p in legal if p not in recent and p not in blocked] or [p for p in legal if p not in blocked] or list(legal)
            nxt = min(choices, key=lambda p: (max(abs(p[0] - BASE[0]), abs(p[1] - BASE[1])) + self.rng.random() * 3))
            return nxt, 'initial', None, None

        if self.mode == 'depart':
            orders[self.number] = server.dispatch(self.number, self.rng)
            self.mode = 'transit'
            self._reset_follow()

        if not self.cargo and available_mines:
            target_mine = min(
                available_mines,
                key=lambda m: (abs(m[0] - self.cell[0]) + abs(m[1] - self.cell[1]), self.rng.random()),
            )
            if target_mine not in blocked:
                return target_mine, 'return', target_mine, None

        if self.mode == 'transit':
            nxt = orders.get(self.number, {}).get(self.cell)
            if nxt is not None and nxt in legal and nxt not in blocked:
                self._reset_follow()
                return nxt, 'transit', None, None
            if self.cell in server.home and server.home[self.cell] in legal and server.home[self.cell] not in blocked:
                self._reset_follow()
                return server.home[self.cell], 'transit', None, None
            if self._touches_known_wall(self.cell) or self.follow_dir is not None:
                bug_nxt = self._wall_step(legal, goal=BASE, blocked=blocked)
                if bug_nxt is not None:
                    return bug_nxt, 'transit', None, None
            self.mode = 'search'
            self._reset_follow()

        if self.mode == 'search':
            if len(self.trail) >= LIMIT:
                return self.cell, 'return', None, None
            seen = {p for p, _ in self.trail}
            fresh = [p for p in legal if p not in server.home and p not in seen and p not in blocked]
            if (self._touches_known_wall(self.cell) and not fresh) or self.follow_dir is not None:
                bug_nxt = self._wall_step(legal, goal=None, fresh=set(fresh), blocked=blocked)
                if bug_nxt is not None and bug_nxt not in blocked:
                    return bug_nxt, 'search', None, None
            nxt = self._pick_fan_cell(legal, server, blocked)
            return nxt, 'search', None, None

        if self.cell == BASE:
            return BASE, 'depart', None, self.cargo

        if self.cell in server.home and server.home[self.cell] in legal and server.home[self.cell] not in blocked:
            self._reset_follow()
            nxt = server.home[self.cell]
        elif 0 < self.index < len(self.trail) and self.trail[self.index - 1][0] in legal and self.trail[self.index - 1][0] not in blocked:
            self.index -= 1
            nxt = self.trail[self.index][0]
        elif self._touches_known_wall(self.cell) or self.follow_dir is not None:
            nxt = self._wall_step(legal, goal=BASE, blocked=blocked) or self._step_toward(legal, BASE, blocked)
        else:
            nxt = self._step_toward(legal, BASE, blocked)

        if nxt is None or nxt in blocked:
            nxt = self.cell
        return nxt, 'return', None, None

    def apply_move(self, nxt, next_mode, picked_mine, uploaded_cargo, mask, server, orders):
        if uploaded_cargo is not None:
            server.upload(self.number, self.trail, uploaded_cargo)
            self.deliveries += int(uploaded_cargo)
            self.trail.clear()
            self.trip_walls.clear()
            self.cargo = False
            self.mode = 'depart'
            self.index = 0
            self._reset_follow()
            orders.pop(self.number, None)
            self.cell = BASE
            return

        self.cell = nxt
        self.mode = next_mode

        if picked_mine is not None:
            self.cargo = True
            self.mode = 'return'
            self.index = max(0, len(self.trail) - 1)
            self._reset_follow()
            return

        if self.mode in ('depart', 'transit', 'search'):
            self._record_trail(mask)
            self.index = max(0, len(self.trail) - 1)

        if nxt == BASE:
            server.upload(self.number, self.trail, self.cargo)
            self.deliveries += int(self.cargo)
            self.trail.clear()
            self.trip_walls.clear()
            self.cargo = False
            self.mode = 'depart'
            self.index = 0
            self._reset_follow()
            orders.pop(self.number, None)


class Simulation:
    def __init__(self, shape='reference', seed=7):
        self.shape = shape
        self.walls = occupancy(shape)
        self.server = Server()
        self.orders = {}
        self.robots = [Robot(i, random.Random(seed * 1000 + i)) for i in range(len(STARTS))]
        for r, p in zip(self.robots, STARTS):
            r.cell = cell(p)
            r.mode = 'depart'
        self.remaining = {i: cell(p) for i, p in enumerate(MINERALS)}
        self.held = {}
        self.delivered = {}
        assert all(p not in self.walls for p in list(self.remaining.values()) + [r.cell for r in self.robots])
        self.tick = self.deliveries = 0
        self.first = None
        self.sensor_cache = {}

    def _sensors(self, pos):
        if pos not in self.sensor_cache:
            legal = visible(pos, self.walls)
            mask = sum(1 << DIRECTIONS.index((a - pos[0], b - pos[1])) for a, b in legal)
            self.sensor_cache[pos] = legal, mask
        return self.sensor_cache[pos]

    def step(self):
        self.tick += 1
        self.server.decay_pheromones()

        claimed_cells = set()
        claimed_mines = set()
        proposals = []

        order = list(range(len(self.robots)))
        shift = self.tick % max(1, len(order))
        order = order[shift:] + order[:shift]

        mine_to_id = {pos: mine_id for mine_id, pos in self.remaining.items()}
        robot_map = {r.number: r for r in self.robots}

        for idx in order:
            r = robot_map[idx]
            legal, mask = self._sensors(r.cell)
            avail_mines = [
                p for p in mine_to_id
                if p in legal and mine_to_id[p] not in claimed_mines
            ]
            blocked = set(claimed_cells)
            blocked.discard(BASE)

            nxt, next_mode, picked_mine, uploaded_cargo = r.propose_move(
                legal, avail_mines, mask, self.server, self.orders, blocked
            )

            if nxt != BASE and nxt in claimed_cells:
                alternatives = [
                    p for p in legal
                    if p != r.cell and p != BASE and p not in claimed_cells
                ]
                if alternatives:
                    nxt = min(
                        alternatives,
                        key=lambda p: (
                            abs(p[0] - r.cell[0]) + abs(p[1] - r.cell[1]),
                            r.rng.random(),
                        ),
                    )
                    if picked_mine is not None and nxt != picked_mine:
                        picked_mine = None
                    if next_mode == 'return' and not r.cargo:
                        next_mode = 'search'
                else:
                    nxt = r.cell
                    picked_mine = None
                    if next_mode == 'return' and not r.cargo:
                        next_mode = 'search'

            if nxt != BASE:
                claimed_cells.add(nxt)

            mine_id = None
            if picked_mine is not None and not r.cargo:
                candidate_id = mine_to_id.get(picked_mine)
                if candidate_id is not None and candidate_id not in claimed_mines:
                    mine_id = candidate_id
                    claimed_mines.add(mine_id)
                else:
                    picked_mine = None

            proposals.append((r, mask, nxt, next_mode, picked_mine, mine_id, uploaded_cargo))

        for r, mask, nxt, next_mode, picked_mine, mine_id, uploaded_cargo in proposals:
            old = r.cell
            legal, _ = self._sensors(old)
            before_deliveries = r.deliveries
            before_cargo = r.cargo

            r.apply_move(nxt, next_mode, picked_mine, uploaded_cargo, mask, self.server, self.orders)

            if mine_id is not None and r.cargo and not before_cargo and mine_id in self.remaining:
                del self.remaining[mine_id]
                self.held[r.number] = (mine_id, self.tick)

            if before_cargo and not r.cargo and r.number in self.held:
                item, pickup = self.held.pop(r.number)
                self.delivered[item] = (r.number, pickup, self.tick)

            assert r.cell == old or r.cell in legal
            assert len(r.trail) <= LIMIT
            if r.deliveries > before_deliveries:
                assert r.cell == BASE and not r.trail
                self.deliveries += 1
                if self.first is None:
                    self.first = self.tick

        assert len(self.remaining) + len(self.held) + len(self.delivered) == len(MINERALS)
