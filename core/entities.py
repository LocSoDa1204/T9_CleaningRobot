class Robot:
    def __init__(
            self,
            robot_id,
            position,
            battery = 100,
            speed = 1,
            energy_per_step = 1
    ):
        self.robot_id = robot_id
        self.position = position
        self.battery  = battery
        self.speed    = speed
        self.energy_per_step = energy_per_step
        self.path = []
        self.status   = "IDLE"

    def move_to(self, position):
        if self.battery < self.energy_per_step:
            self.status = "LOW_BATTERY"
            return False

        self.position = position
        self.battery  = self.energy_per_step
        return True

class Task:
    def __init__(
            self,
            task_id,
            location,
            task_type,
            priority = "MEDIUM",
            duration = 10,
            energy = 5,
    ):
        self.task_id = task_id
        self.location = location
        self.task_type = task_type
        self.priority = priority
        self.duration = duration
        self.energy = energy
        self.status = "PENDING"