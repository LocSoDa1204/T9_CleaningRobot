"""
planning/csp.py - Phân công nhiệm vụ cho robot bằng CSP (đồ án T9).

Mô hình CSP:
  - Biến (variable)      : mỗi Task.
  - Miền giá trị (domain): các cặp (robot_id, time_slot).
  - Ràng buộc (constraint):
      1. Chức năng : task "clean" chỉ giao cho robot "clean", task "maintain" cho robot "maintain".
      2. Dụng cụ   : task bảo trì cần tool nào thì robot phải có tool đó.
      3. Quyền vào : phòng thí nghiệm (lab) chỉ robot có lab_access mới vào.
      4. Lịch phòng: phòng đang có người ở time_slot nào thì không làm task ở slot đó.
      5. Không trùng: một robot không làm 2 task trong cùng một time_slot.
      6. Pin       : tổng năng lượng các task của một robot + reserve <= battery.

Thuật toán:
  - "backtracking" : Backtracking thuần (thứ tự biến cố định, không lọc miền).
  - "mrv_fc"       : MRV (+ degree tie-break) + Forward Checking.
  - "mrv_fc_ac3"   : như trên + AC-3 tiền xử lý.

Python >= 3.8, không cần thư viện ngoài.
Chạy thử:  python planning/csp.py
"""

from __future__ import annotations

import random
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

Value = Tuple[str, int]            # (robot_id, time_slot)
Assignment = Dict[str, Value]      # task_id -> (robot_id, time_slot)

VALID_KINDS = {"clean", "maintain"}


# ----------------------------------------------------------------------------
# Dữ liệu
# ----------------------------------------------------------------------------
@dataclass
class Robot:
    id: str
    kind: str                          # "clean" | "maintain"
    battery: float                     # năng lượng hiện có
    tools: Set[str] = field(default_factory=set)
    lab_access: bool = False


@dataclass
class Task:
    id: str
    kind: str                          # "clean" | "maintain"
    room: str
    energy: float                      # năng lượng ước tính để đi tới + làm task
    required_tool: Optional[str] = None
    priority: int = 1                  # 1 thấp .. 3 khẩn cấp (Local Search dùng)


@dataclass
class Building:
    time_slots: List[int]                                    # vd [8, 9, 10, ...] (giờ)
    lab_rooms: Set[str] = field(default_factory=set)
    occupied: Dict[str, Set[int]] = field(default_factory=dict)  # room -> slot có người
    battery_reserve: float = 10.0                            # pin chừa để về trạm sạc


def validate_input(tasks: List[Task], robots: List[Robot], building: Building) -> None:
    """Kiểm tra input cơ bản, sai thì raise ValueError."""
    if not tasks:
        raise ValueError("Danh sách task rỗng.")
    if not robots:
        raise ValueError("Danh sách robot rỗng.")
    if not building.time_slots:
        raise ValueError("Building phải có ít nhất 1 time_slot.")
    if len({t.id for t in tasks}) != len(tasks):
        raise ValueError("Task id bị trùng.")
    if len({r.id for r in robots}) != len(robots):
        raise ValueError("Robot id bị trùng.")
    for t in tasks:
        if t.kind not in VALID_KINDS:
            raise ValueError(f"Task {t.id}: kind '{t.kind}' không hợp lệ.")
        if t.energy < 0:
            raise ValueError(f"Task {t.id}: energy âm.")
    for r in robots:
        if r.kind not in VALID_KINDS:
            raise ValueError(f"Robot {r.id}: kind '{r.kind}' không hợp lệ.")
        if r.battery < 0:
            raise ValueError(f"Robot {r.id}: battery âm.")


# ----------------------------------------------------------------------------
# Lớp CSP
# ----------------------------------------------------------------------------
class TaskAssignmentCSP:
    def __init__(self, tasks: List[Task], robots: List[Robot], building: Building):
        validate_input(tasks, robots, building)
        self.tasks = {t.id: t for t in tasks}
        self.robots = {r.id: r for r in robots}
        self.building = building
        self.variables = [t.id for t in tasks]
        # Miền ban đầu đã lọc theo ràng buộc 1 biến (1-4): node consistency
        self.domains: Dict[str, List[Value]] = {
            tid: self._unary_domain(self.tasks[tid]) for tid in self.variables
        }
        # Thống kê
        self.nodes = 0          # số lần thử gán một giá trị
        self.backtracks = 0

    # ---- ràng buộc 1 biến ----
    def _unary_ok(self, task: Task, robot: Robot, slot: int) -> bool:
        if task.kind != robot.kind:
            return False
        if task.required_tool and task.required_tool not in robot.tools:
            return False
        if task.room in self.building.lab_rooms and not robot.lab_access:
            return False
        if slot in self.building.occupied.get(task.room, set()):
            return False
        if task.energy + self.building.battery_reserve > robot.battery:
            return False
        return True

    def _unary_domain(self, task: Task) -> List[Value]:
        return [
            (r.id, s)
            for r in self.robots.values()
            for s in self.building.time_slots
            if self._unary_ok(task, r, s)
        ]

    # ---- ràng buộc nhiều biến (5, 6) ----
    def _energy_used(self, robot_id: str, assignment: Assignment) -> float:
        return sum(self.tasks[t].energy for t, (r, _) in assignment.items() if r == robot_id)

    def is_consistent(self, task_id: str, value: Value, assignment: Assignment) -> bool:
        robot_id, slot = value
        # 5. robot không làm 2 task cùng slot
        for other, v in assignment.items():
            if other != task_id and v == value:
                return False
        # 6. pin
        used = self._energy_used(robot_id, assignment)
        robot = self.robots[robot_id]
        return used + self.tasks[task_id].energy + self.building.battery_reserve <= robot.battery

    # ---- MRV + degree ----
    def _select_mrv(self, assignment: Assignment, domains: Dict[str, List[Value]]) -> str:
        unassigned = [v for v in self.variables if v not in assignment]

        def degree(tid: str) -> int:
            # số task chưa gán cùng loại -> có thể tranh (robot, slot) với tid
            k = self.tasks[tid].kind
            return sum(1 for o in unassigned if o != tid and self.tasks[o].kind == k)

        return min(unassigned, key=lambda t: (len(domains[t]), -degree(t)))

    # ---- Forward Checking ----
    def _forward_check(
        self, task_id: str, value: Value, assignment: Assignment, domains: Dict[str, List[Value]]
    ) -> Optional[Dict[str, List[Value]]]:
        """Trả về domains mới đã lọc, hoặc None nếu có biến bị rỗng miền."""
        robot_id, _ = value
        robot = self.robots[robot_id]
        remaining = robot.battery - self.building.battery_reserve - self._energy_used(robot_id, assignment)
        new_domains = {}
        for other in self.variables:
            if other in assignment:
                new_domains[other] = domains[other]
                continue
            e = self.tasks[other].energy
            pruned = [
                v for v in domains[other]
                if v != value and not (v[0] == robot_id and e > remaining)
            ]
            if not pruned:
                return None
            new_domains[other] = pruned
        return new_domains

    # ---- AC-3 (ràng buộc nhị phân: hai task không cùng (robot, slot)) ----
    def ac3(self, domains: Dict[str, List[Value]]) -> bool:
        """Lọc domains tại chỗ. Trả về False nếu có miền rỗng (vô nghiệm)."""
        queue = deque(
            (xi, xj) for xi in self.variables for xj in self.variables
            if xi != xj and self.tasks[xi].kind == self.tasks[xj].kind
        )
        while queue:
            xi, xj = queue.popleft()
            # với ràng buộc "khác nhau", xi chỉ mất giá trị v khi miền xj chỉ còn đúng v
            if len(domains[xj]) == 1:
                v = domains[xj][0]
                if v in domains[xi]:
                    domains[xi] = [x for x in domains[xi] if x != v]
                    if not domains[xi]:
                        return False
                    for xk in self.variables:
                        if xk not in (xi, xj) and self.tasks[xk].kind == self.tasks[xi].kind:
                            queue.append((xk, xi))
        return True

    # ---- Backtracking thuần ----
    def _bt_plain(self, assignment: Assignment) -> Optional[Assignment]:
        if len(assignment) == len(self.variables):
            return dict(assignment)
        task_id = next(v for v in self.variables if v not in assignment)
        for value in self.domains[task_id]:
            self.nodes += 1
            if self.is_consistent(task_id, value, assignment):
                assignment[task_id] = value
                result = self._bt_plain(assignment)
                if result:
                    return result
                del assignment[task_id]
        self.backtracks += 1
        return None

    # ---- Backtracking + MRV + FC ----
    def _bt_mrv_fc(self, assignment: Assignment, domains: Dict[str, List[Value]]) -> Optional[Assignment]:
        if len(assignment) == len(self.variables):
            return dict(assignment)
        task_id = self._select_mrv(assignment, domains)
        for value in domains[task_id]:
            self.nodes += 1
            if not self.is_consistent(task_id, value, assignment):
                continue
            assignment[task_id] = value
            new_domains = self._forward_check(task_id, value, assignment, domains)
            if new_domains is not None:
                result = self._bt_mrv_fc(assignment, new_domains)
                if result:
                    return result
            del assignment[task_id]
        self.backtracks += 1
        return None

    def solve(self, method: str = "mrv_fc") -> Tuple[Optional[Assignment], dict]:
        self.nodes = 0
        self.backtracks = 0
        start = time.perf_counter()

        # miền rỗng ngay từ đầu -> vô nghiệm, khỏi tìm
        empty = [t for t, d in self.domains.items() if not d]
        if empty:
            result = None
        elif method == "backtracking":
            result = self._bt_plain({})
        elif method == "mrv_fc":
            result = self._bt_mrv_fc({}, {k: list(v) for k, v in self.domains.items()})
        elif method == "mrv_fc_ac3":
            domains = {k: list(v) for k, v in self.domains.items()}
            result = self._bt_mrv_fc({}, domains) if self.ac3(domains) else None
        else:
            raise ValueError(f"method '{method}' không hỗ trợ. Dùng: backtracking | mrv_fc | mrv_fc_ac3")

        stats = {
            "method": method,
            "nodes": self.nodes,
            "backtracks": self.backtracks,
            "time_ms": (time.perf_counter() - start) * 1000,
            "empty_domain_tasks": empty,
        }
        return result, stats


def assign_tasks(tasks: List[Task], robots: List[Robot], building: Building,
                 method: str = "mrv_fc") -> Tuple[Optional[Assignment], dict]:
    """Hàm dùng chung cho cả nhóm (theo mục 5 trong kế hoạch)."""
    return TaskAssignmentCSP(tasks, robots, building).solve(method)


# ----------------------------------------------------------------------------
# Dữ liệu giả để test (sau này thay bằng dữ liệu từ Building của Dũng)
# ----------------------------------------------------------------------------
def sample_data(n_tasks: int = 16, seed: int = 42) -> Tuple[List[Task], List[Robot], Building]:
    rng = random.Random(seed)
    rooms = ["A101", "A102", "A103", "LIB", "OFFICE", "LAB1", "LAB2", "HALL"]
    building = Building(
        time_slots=[8, 9, 10, 11, 13, 14],
        lab_rooms={"LAB1", "LAB2"},
        occupied={"A101": {8, 9, 10}, "A102": {13, 14}, "LIB": {9, 10, 11}, "LAB1": {8, 13}},
        battery_reserve=10,
    )
    robots = [
        Robot("C1", "clean", battery=100),
        Robot("C2", "clean", battery=80, lab_access=True),
        Robot("M1", "maintain", battery=90, tools={"electric", "aircon"}, lab_access=True),
        Robot("M2", "maintain", battery=70, tools={"electric", "projector"}),
    ]
    tools = ["electric", "aircon", "projector"]
    tasks = []
    for i in range(n_tasks):
        kind = "clean" if i % 3 != 2 else "maintain"
        tasks.append(Task(
            id=f"T{i + 1}",
            kind=kind,
            room=rng.choice(rooms),
            energy=rng.randint(8, 18),
            required_tool=rng.choice(tools) if kind == "maintain" else None,
            priority=rng.randint(1, 3),
        ))
    return tasks, robots, building


if __name__ == "__main__":
    tasks, robots, building = sample_data()

    print("=== Phân công bằng MRV + Forward Checking ===")
    result, stats = assign_tasks(tasks, robots, building, "mrv_fc")
    if result is None:
        print("Không tìm được phân công thỏa mãn.", stats["empty_domain_tasks"] or "")
    else:
        for t in tasks:
            r, s = result[t.id]
            print(f"{t.id:>4} | {t.kind:<8} | {t.room:<6} | {s:>2}h | robot {r}")

    print("\n=== So sánh thuật toán ===")
    print(f"{'method':<14}{'nodes':>8}{'backtracks':>12}{'time (ms)':>12}  ok")
    for m in ["backtracking", "mrv_fc", "mrv_fc_ac3"]:
        res, st = assign_tasks(tasks, robots, building, m)
        print(f"{m:<14}{st['nodes']:>8}{st['backtracks']:>12}{st['time_ms']:>12.2f}  {res is not None}")
