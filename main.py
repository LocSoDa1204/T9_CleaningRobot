from core.building import Building 
from core.entities import Robot, Task

def main():
    building = Building.from_file("maps/floor1.txt")
    print("BUILDING MAP")
    building.display()
    print("\nMAP INFORMATION")
    print("Rows: ", building.rows)
    print("Columns: ", building.cols)

    robot = Robot(
        robot_id = "R01",
        position = (2,2)
    )

    task = Task (
        task_id = "T01",
        location = (2,10),
        task_type = "CLEANING",
        priority = "HIGH"
    )

    print ("\nROBOT")
    print ("ID: ", robot.robot_id)
    print ("Position: ", robot.position)
    print ("Battery: ", robot.battery)

    print ("\nTASK")
    print ("ID: ", task.task_id)
    print ("Location: ", task.location)
    print ("Type: ", task.task_type)
    print ("Priority: ", task.priority)

    print ("\nNEIGHBORS")
    print (building.get_neighbors(robot.position))

if __name__ == "__main__":
    main()