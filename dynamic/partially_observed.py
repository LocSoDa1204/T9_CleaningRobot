from core.building import Building
from core.search import find_path, path_cost


def make_belief(truth):
    return Building([["#" if c == "#" else "." for c in row] for row in truth.grid])


def observe(truth, belief, pos, radius):
    seen = set()
    for r in range(max(0, pos[0] - radius), min(truth.rows, pos[0] + radius + 1)):
        for c in range(max(0, pos[1] - radius), min(truth.cols, pos[1] + radius + 1)):
            if abs(r - pos[0]) + abs(c - pos[1]) <= radius:
                belief.grid[r][c] = truth.grid[r][c]
                seen.add((r, c))
    return seen


def explore(truth, start, dirt, radius=3, max_steps=3000):
    belief, pos = make_belief(truth), start
    seen, left, steps = set(), set(dirt), 0
    skipped = set()
    while steps < max_steps:
        seen |= observe(truth, belief, pos, radius)
        left.discard(pos)
        targets = (left & seen) - skipped
        if not targets:
            targets = {(r, c) for r in range(truth.rows) for c in range(truth.cols)
                       if belief.is_walkable((r, c))} - seen - skipped
        if not targets:
            break
        goal = min(targets, key=lambda p: (abs(p[0] - pos[0]) + abs(p[1] - pos[1]), p))
        path = find_path(belief, pos, goal)[0]
        if path is None:
            skipped.add(goal)
            continue
        pos = path[1] if len(path) > 1 else pos
        steps += 1
    cleaned = len(dirt) - len(left)
    return {"steps": steps, "cleaned": cleaned, "total": len(dirt), "seen": len(seen)}


def lrta_star(truth, start, goal, H=None, radius=1, max_steps=3000):
    H = {} if H is None else H
    belief, pos, path = make_belief(truth), start, [start]
    h = lambda p: H.get(p, abs(p[0] - goal[0]) + abs(p[1] - goal[1]))
    while pos != goal and len(path) <= max_steps:
        observe(truth, belief, pos, radius)
        options = [(belief.get_cost(n) + h(n), n) for n in belief.get_neighbors(pos)]
        if not options:
            return None, H
        best, nxt = min(options)
        H[pos] = max(h(pos), best)
        pos = nxt
        path.append(pos)
    return (path if pos == goal else None), H