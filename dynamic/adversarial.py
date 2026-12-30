from collections import deque
from dataclasses import dataclass, replace
from functools import lru_cache

MOVES = [(-1, 0), (1, 0), (0, -1), (0, 1), (0, 0)]   # 4 hướng + đứng yên


def neighbors(grid, pos):
    for dr, dc in MOVES:
        r, c = pos[0] + dr, pos[1] + dc
        if 0 <= r < len(grid) and 0 <= c < len(grid[0]) and grid[r][c] not in "#XO":
            yield (r, c)


@lru_cache(maxsize=None)
def dist_map(grid, goal):
    dist, q = {goal: 0}, deque([goal])
    while q:
        cur = q.popleft()
        for n in neighbors(grid, cur):
            if n not in dist:
                dist[n] = dist[cur] + 1
                q.append(n)
    return dist


@dataclass(frozen=True)
class Corridor:
    grid: tuple
    robot: tuple
    human: tuple
    goal: tuple

    def children(self, robot_turn):
        who = "robot" if robot_turn else "human"
        return [replace(self, **{who: p}) for p in neighbors(self.grid, getattr(self, who))]

    def terminal(self, depth):
        if self.robot == self.human:
            return -1000 - depth
        if self.robot == self.goal:
            return 1000 + depth
        return None

    def evaluate(self):
        d = dist_map(self.grid, self.goal).get(self.robot, 999)
        gap = abs(self.robot[0] - self.human[0]) + abs(self.robot[1] - self.human[1])
        return -10 * d - (5 if gap <= 1 else 0)


@dataclass(frozen=True)
class Dirt:
    grid: tuple
    robot: tuple
    enemy: tuple
    dirty: frozenset
    cleaned: frozenset = frozenset()
    budget: int = 2          # số lần đối thủ còn được làm bẩn lại

    def children(self, robot_turn):
        out = []
        if robot_turn:
            for p in neighbors(self.grid, self.robot):
                if p == self.enemy:
                    continue
                hit = {p} & self.dirty
                out.append(replace(self, robot=p, dirty=self.dirty - hit,
                                   cleaned=self.cleaned | hit))
        else:
            for p in neighbors(self.grid, self.enemy):
                if p == self.robot:
                    continue
                if p in self.cleaned and self.budget:
                    out.append(replace(self, enemy=p, dirty=self.dirty | {p},
                                       cleaned=self.cleaned - {p}, budget=self.budget - 1))
                else:
                    out.append(replace(self, enemy=p))
        return out

    def terminal(self, depth):
        return 1000 + depth if not self.dirty else None

    def evaluate(self):
        near = min(dist_map(self.grid, d).get(self.robot, 99) for d in self.dirty)
        return -100 * len(self.dirty) - 5 * near


def _search(s, depth, robot_turn, algo, alpha, beta, stats):
    stats["nodes"] += 1
    t = s.terminal(depth)
    if t is not None:
        return t
    if depth == 0:
        return s.evaluate()
    children = s.children(robot_turn)
    if not robot_turn and algo == "expectimax":
        return sum(_search(c, depth - 1, True, algo, alpha, beta, stats)
                   for c in children) / len(children)
    best = float("-inf") if robot_turn else float("inf")
    for c in children:
        v = _search(c, depth - 1, not robot_turn, algo, alpha, beta, stats)
        best = max(best, v) if robot_turn else min(best, v)
        if algo == "alphabeta":
            if robot_turn:
                alpha = max(alpha, best)
            else:
                beta = min(beta, best)
            if alpha >= beta:
                stats["pruned"] += 1
                break
    return best


def best_move(state, algo="alphabeta", depth=4):
    if algo not in ("minimax", "alphabeta", "expectimax"):
        raise ValueError(f"Invalid algorithm: {algo}")
    stats = {"nodes": 0, "pruned": 0}
    best, value = state.robot, float("-inf")
    for child in state.children(True):
        v = _search(child, depth - 1, False, algo, value, float("inf"), stats)
        if v > value:
            best, value = child.robot, v
    return best, value, stats


def play(state, algo="alphabeta", depth=4, enemy="worst", rng=None, max_turns=40):
    for turn in range(1, max_turns + 1):
        move = best_move(state, algo, depth)[0]
        state = next((c for c in state.children(True) if c.robot == move), state)
        t = state.terminal(0)
        if t is not None:
            return ("win" if t > 0 else "crash"), turn, state
        replies = state.children(False)
        if enemy == "random":
            state = rng.choice(replies)
        else:
            state = min(replies, key=lambda c: _search(
                c, depth - 1, True, "alphabeta", float("-inf"), float("inf"),
                {"nodes": 0, "pruned": 0}))
        if state.terminal(0) is not None and state.terminal(0) < 0:
            return "crash", turn, state
    return "out of times", max_turns, state