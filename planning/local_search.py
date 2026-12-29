"""
planning/local_search.py - Tối ưu lịch làm việc của robot bằng Local Search (đồ án T9).

Đầu vào: kết quả phân công hợp lệ từ planning/csp.py  {task_id: (robot_id, time_slot)}.
Local Search KHÔNG đổi robot của task (nên ràng buộc chức năng, dụng cụ, quyền vào lab, pin
vẫn giữ nguyên), chỉ đổi time_slot giữa các task của cùng một robot để:
  - giảm tổng quãng đường robot phải đi (trạm sạc -> các phòng theo thứ tự giờ -> trạm sạc),
  - làm task ưu tiên cao (priority 3 = khẩn cấp) sớm hơn.

Lân cận (neighbor) của một lời giải:
  1. swap : đổi time_slot của 2 task cùng robot.
  2. move : chuyển 1 task sang một time_slot mà robot đó đang rảnh.
Mọi neighbor đều được kiểm tra lịch phòng (phòng có người ở slot đó thì không được).

Thuật toán:
  - "hill_climbing" : steepest-ascent Hill Climbing + random restart.
  - "sa"            : Simulated Annealing (làm nguội theo cấp số nhân).

Python >= 3.8, không cần thư viện ngoài. Cần file planning/csp.py cùng thư mục.
Chạy thử:  python planning/local_search.py
"""

from __future__ import annotations

import math
import os
import random
import sys
import time
from typing import Callable, Dict, List, Optional, Tuple

# Cho phép chạy cả "python planning/local_search.py" lẫn "import planning.local_search"
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from csp import Assignment, Building, Robot, Task, assign_tasks, sample_data  # noqa: E402

Point = Tuple[int, int]

# Toạ độ (hàng, cột) giả định của các phòng trên bản đồ.
# Khi Dũng làm xong core/search.py thì thay bằng distance_matrix() tính từ bản đồ thật.
ROOM_POS: Dict[str, Point] = {
    "A101": (2, 2), "A102": (2, 8), "A103": (2, 14),
    "LIB": (8, 3), "OFFICE": (8, 12), "HALL": (12, 8),
    "LAB1": (16, 3), "LAB2": (16, 14),
}
CHARGER_POS: Point = (12, 0)       # trạm sạc, robot xuất phát và quay về đây
PRIORITY_WEIGHT = 2.0              # trọng số phạt làm muộn task ưu tiên cao


def manhattan(a: Point, b: Point) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


class ScheduleOptimizer:
    def __init__(
        self,
        assignment: Assignment,
        tasks: List[Task],
        robots: List[Robot],
        building: Building,
        room_pos: Optional[Dict[str, Point]] = None,
        dist: Optional[Callable[[Point, Point], float]] = None,
        seed: Optional[int] = None,
    ):
        if not assignment:
            raise ValueError("assignment rỗng - hãy chạy CSP (assign_tasks) trước.")
        self.tasks = {t.id: t for t in tasks}
        self.robots = {r.id: r for r in robots}
        self.building = building
        self.room_pos = room_pos or ROOM_POS
        self.dist = dist or manhattan
        self.rng = random.Random(seed)
        self.slot_index = {s: i for i, s in enumerate(building.time_slots)}

        for tid, (rid, slot) in assignment.items():
            if tid not in self.tasks:
                raise ValueError(f"Task '{tid}' không có trong danh sách tasks.")
            if rid not in self.robots:
                raise ValueError(f"Robot '{rid}' không có trong danh sách robots.")
            if slot not in self.slot_index:
                raise ValueError(f"Time slot {slot} không có trong building.time_slots.")
            if self.tasks[tid].room not in self.room_pos:
                raise ValueError(f"Phòng '{self.tasks[tid].room}' chưa có toạ độ trong room_pos.")
        self.initial = dict(assignment)
        self.evaluations = 0   # số lần tính hàm chi phí (để so sánh thuật toán)

    # ------------------------------------------------------------------ chi phí
    def robot_route(self, assignment: Assignment, robot_id: str) -> List[str]:
        """Danh sách task của robot, sắp theo time_slot."""
        mine = [t for t, (r, _) in assignment.items() if r == robot_id]
        return sorted(mine, key=lambda t: assignment[t][1])

    def cost(self, assignment: Assignment) -> float:
        self.evaluations += 1
        total = 0.0
        for rid in self.robots:
            route = self.robot_route(assignment, rid)
            pos = CHARGER_POS
            for tid in route:
                nxt = self.room_pos[self.tasks[tid].room]
                total += self.dist(pos, nxt)
                pos = nxt
                # task càng khẩn cấp mà làm càng muộn thì phạt càng nặng
                total += PRIORITY_WEIGHT * self.tasks[tid].priority * self.slot_index[assignment[tid][1]]
            if route:
                total += self.dist(pos, CHARGER_POS)
        return total

    # ------------------------------------------------------------------ lân cận
    def _room_free(self, task_id: str, slot: int) -> bool:
        return slot not in self.building.occupied.get(self.tasks[task_id].room, set())

    def neighbors(self, assignment: Assignment) -> List[Assignment]:
        result = []
        for rid in self.robots:
            mine = [t for t, (r, _) in assignment.items() if r == rid]
            used = {assignment[t][1] for t in mine}
            # 1. swap slot giữa 2 task cùng robot
            for i in range(len(mine)):
                for j in range(i + 1, len(mine)):
                    a, b = mine[i], mine[j]
                    sa, sb = assignment[a][1], assignment[b][1]
                    if self._room_free(a, sb) and self._room_free(b, sa):
                        nb = dict(assignment)
                        nb[a], nb[b] = (rid, sb), (rid, sa)
                        result.append(nb)
            # 2. move 1 task sang slot robot đang rảnh
            for t in mine:
                for s in self.building.time_slots:
                    if s not in used and self._room_free(t, s):
                        nb = dict(assignment)
                        nb[t] = (rid, s)
                        result.append(nb)
        return result

    def random_neighbor(self, assignment: Assignment) -> Optional[Assignment]:
        nbs = self.neighbors(assignment)
        return self.rng.choice(nbs) if nbs else None

    # ------------------------------------------------------------------ Hill Climbing
    def hill_climbing(self, restarts: int = 5, shake_steps: int = 6) -> Tuple[Assignment, List[float]]:
        """Steepest-ascent: mỗi bước chọn neighbor tốt nhất; dừng khi không cải thiện được.
        Random restart: xuất phát lại từ lời giải ban đầu đã bị xáo trộn ngẫu nhiên vài bước."""
        best, best_cost = dict(self.initial), self.cost(self.initial)
        history = [best_cost]
        for r in range(restarts + 1):
            current = dict(self.initial)
            if r > 0:                                   # lần 0 chạy từ lời giải CSP gốc
                for _ in range(shake_steps):
                    current = self.random_neighbor(current) or current
            current_cost = self.cost(current)
            while True:
                nbs = self.neighbors(current)
                if not nbs:
                    break
                cand = min(nbs, key=self.cost)
                cand_cost = self.cost(cand)
                if cand_cost >= current_cost:           # đỉnh cục bộ (local optimum)
                    break
                current, current_cost = cand, cand_cost
                if current_cost < best_cost:
                    best, best_cost = dict(current), current_cost
                history.append(best_cost)
        return best, history

    # ------------------------------------------------------------------ Simulated Annealing
    def simulated_annealing(
        self, t0: float = 50.0, alpha: float = 0.995, t_min: float = 0.01, max_iter: int = 5000
    ) -> Tuple[Assignment, List[float]]:
        """Nhận neighbor tệ hơn với xác suất exp(-delta / T) để thoát đỉnh cục bộ."""
        if not (0 < alpha < 1):
            raise ValueError("alpha phải nằm trong (0, 1).")
        current = dict(self.initial)
        current_cost = self.cost(current)
        best, best_cost = dict(current), current_cost
        history = [best_cost]
        t = t0
        for _ in range(max_iter):
            if t < t_min:
                break
            nb = self.random_neighbor(current)
            if nb is None:
                break
            nb_cost = self.cost(nb)
            delta = nb_cost - current_cost
            if delta < 0 or self.rng.random() < math.exp(-delta / t):
                current, current_cost = nb, nb_cost
                if current_cost < best_cost:
                    best, best_cost = dict(current), current_cost
            history.append(best_cost)
            t *= alpha
        return best, history


def optimize_order(
    assignment: Assignment, tasks: List[Task], robots: List[Robot], building: Building,
    method: str = "sa", seed: Optional[int] = 0,
) -> Tuple[Assignment, List[float], dict]:
    """Hàm dùng chung cho cả nhóm (mục 5 trong kế hoạch).
    Trả về (lịch mới, lịch sử chi phí tốt nhất qua từng bước, thống kê)."""
    opt = ScheduleOptimizer(assignment, tasks, robots, building, seed=seed)
    start_cost = opt.cost(assignment)
    start = time.perf_counter()
    if method == "hill_climbing":
        best, history = opt.hill_climbing()
    elif method == "sa":
        best, history = opt.simulated_annealing()
    else:
        raise ValueError(f"method '{method}' không hỗ trợ. Dùng: hill_climbing | sa")
    stats = {
        "method": method,
        "start_cost": start_cost,
        "best_cost": history[-1],
        "evaluations": opt.evaluations,
        "time_ms": (time.perf_counter() - start) * 1000,
    }
    return best, history, stats


def print_schedule(assignment: Assignment, tasks: List[Task], robots: List[Robot]) -> None:
    task_map = {t.id: t for t in tasks}
    for r in robots:
        route = sorted((t for t, (rid, _) in assignment.items() if rid == r.id),
                       key=lambda t: assignment[t][1])
        parts = [f"{assignment[t][1]}h {t}({task_map[t].room},p{task_map[t].priority})" for t in route]
        print(f"  {r.id}: " + (" -> ".join(parts) if parts else "(không có task)"))


if __name__ == "__main__":
    tasks, robots, building = sample_data()
    assignment, csp_stats = assign_tasks(tasks, robots, building, "mrv_fc")
    if assignment is None:
        print("CSP không tìm được phân công hợp lệ, không thể tối ưu.")
        sys.exit(1)

    print("=== Lịch ban đầu (kết quả CSP) ===")
    print_schedule(assignment, tasks, robots)

    results = {}
    for m in ["hill_climbing", "sa"]:
        results[m] = optimize_order(assignment, tasks, robots, building, m, seed=0)

    best_method = min(results, key=lambda m: results[m][2]["best_cost"])
    print(f"\n=== Lịch sau tối ưu ({best_method}) ===")
    print_schedule(results[best_method][0], tasks, robots)

    print("\n=== So sánh thuật toán ===")
    print(f"{'method':<15}{'start':>8}{'best':>8}{'giảm %':>9}{'evals':>8}{'time (ms)':>11}")
    for m, (_, _, st) in results.items():
        drop = (st["start_cost"] - st["best_cost"]) / st["start_cost"] * 100
        print(f"{m:<15}{st['start_cost']:>8.0f}{st['best_cost']:>8.0f}{drop:>8.1f}%"
              f"{st['evaluations']:>8}{st['time_ms']:>11.1f}")
