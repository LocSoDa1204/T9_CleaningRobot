from pathlib import Path


class Building:
    # Chi phí khi robot đi vào một ô
    TERRAIN_COST = {
        ".": 1,
        "R": 1,
        "*": 1,
        "D": 2,
        "W": 3,
        "P": 4,
        "F": 1,
        "C": 1,
        "L": 5,
        "S": 5,
    }

    BLOCKED = {"#","O","X"}

    #Di chuyển 4 hướng
    DIRECTIONS = [
        (-1,0), # lên
        (1,0), #xuống
        (0,1), #phải
        (0,-1), #trái
    ]

    def __init__(self, grid):
        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0])

        if not all(len(row) == self.cols for row in grid):
            raise ValueError("Các hàng trong bản đồ phải có cùng số ") 

    @classmethod
    def from_file(cls, filepath):
        path = Path(filepath)
        with path.open("r", encoding="utf-8") as file:
            grid = [list (line.strip()) for line in file if line.strip()]

        if not grid:
            raise ValueError("Bản đồ không được để trống")

        return cls(grid)

    def is_valid(self, position):
        row, col = position
        return(
            0 <= row < self.rows
            and 0 <= col < self.cols
        )

    def is_walkable(self,position):
        if not self.is_valid(position):
            return False

        row, col = position
        terrain = self.grid[row][col]
        return terrain not in self.BLOCKED

    def get_neighbors(self, position):
        row, col = position
        neighbors = []
        for dr,dc in self.DIRECTIONS:
            next_position = (row + dr, col + dc)
            if self.is_walkable (next_position):
                neighbors.append(next_position)

        return neighbors

    def get_cost(self,position):
        if not self.is_walkable(position):
            return float("inf")

        row, col = position
        terrain = self.grid[row][col]

        return self.TERRAIN_COST.get(terrain,float("inf"))

    def display(self):
        for row in self.grid:
            print("".join(row))

    
    
        
