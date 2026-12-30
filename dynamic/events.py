from core.search import find_path

PRIORITY = {"LOW": 0, "MEDIUM": 1, "HIGH": 2, "URGENT": 3}
CELL_EVENTS = {"block": "O", "restrict": "X", "crowd": "P"}


def apply_event(building, event):
    """event: {'type': block|restrict|crowd|clear, 'pos': (r,c)}
             | {'type': 'close_room'|'open_room', 'cells': [...]}
             | {'type': 'urgent_task', 'robot': robot, 'task': Task}"""
    if not hasattr(building, "original"):
        building.original = [row[:] for row in building.grid]
    kind = event["type"]
    if kind == "urgent_task":
        event["task"].priority = "URGENT"
        event["robot"].tasks.append(event["task"])
        return
    cells = event.get("cells") or [event["pos"]]
    for r, c in cells:
        if not building.is_valid((r, c)):
            raise ValueError(f"Cell is out of map: {(r, c)}")
        if kind in CELL_EVENTS:
            building.grid[r][c] = CELL_EVENTS[kind]
        elif kind == "close_room":
            building.grid[r][c] = "X"
        elif kind in ("clear", "open_room"):
            building.grid[r][c] = building.original[r][c]
        else:
            raise ValueError(f"Invalid event: {kind}")


def replan(robot, building, algo="astar"):
    options, deferred = [], []
    for i, task in enumerate(robot.tasks):
        if task.status == "DONE":
            continue
        path = find_path(building, robot.position, task.location, algo)[0]
        if path is None:
            task.status = "DEFERRED"
            deferred.append(task)
        else:
            task.status = "PENDING"
            options.append((-PRIORITY[task.priority], i, task, path))
    if not options:
        robot.path = []
        return None, None, deferred
    *_, task, path = min(options)
    robot.path = path[1:]
    return task, path, deferred


def run_robot(robot, building, events=None, max_steps=500, log=print):
    events = dict(events or {})
    steps, task = 0, None
    for tick in range(max_steps):
        changed = tick in events
        for ev in events.pop(tick, []):
            apply_event(building, ev)
            log(f"  Step {tick}: event {ev['type']}")
        if changed or task is None:
            task, _, deferred = replan(robot, building)
            if task:
                log(f"  Step {tick}: go straight {task.task_id} {task.location}")
            for d in deferred:
                log(f"  Step {tick}: delay {d.task_id} (không tới được)")
        if task is None:
            if not events:
                break
            continue                      # chờ sự kiện mở đường
        if robot.path:
            if not robot.move_to(robot.path[0]):
                log("Out of battery")
                break
            robot.path.pop(0)
            steps += 1
        if robot.position == task.location:
            task.status = "DONE"
            log(f"  Step {tick}: Done {task.task_id}")
            task = None
    return steps