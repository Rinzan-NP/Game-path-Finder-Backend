import heapq
import math
from typing import List, Tuple, Optional

class Node:
    """Represents a node in the grid"""
    def __init__(self, position: Tuple[int, int], g_cost: float = 0, h_cost: float = 0):
        self.position = position
        self.g_cost = g_cost  # Cost from start
        self.h_cost = h_cost  # Heuristic cost to goal
        self.parent = None
    
    @property
    def f_cost(self) -> float:
        """Total cost: g + h"""
        return self.g_cost + self.h_cost
    
    def __lt__(self, other):
        """For priority queue comparison"""
        return self.f_cost < other.f_cost
    
    def __eq__(self, other):
        return self.position == other.position
    
    def __hash__(self):
        return hash(self.position)

class AStar:
    """A* pathfinding algorithm implementation"""
    
    def __init__(self, grid: List[List[int]], allow_diagonal: bool = True):
        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0]) if grid else 0
        self.allow_diagonal = allow_diagonal
    
    def heuristic(self, pos: Tuple[int, int], goal: Tuple[int, int]) -> float:
        """Heuristic function: Euclidean distance"""
        dx = abs(pos[0] - goal[0])
        dy = abs(pos[1] - goal[1])
        return math.sqrt(dx * dx + dy * dy)
    
    def get_neighbors(self, pos: Tuple[int, int]) -> List[Tuple[int, int]]:
        """Get valid neighboring positions"""
        row, col = pos
        neighbors = []
        
        directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        if self.allow_diagonal:
            directions.extend([(-1, -1), (-1, 1), (1, -1), (1, 1)])
        
        for dr, dc in directions:
            new_row, new_col = row + dr, col + dc
            if 0 <= new_row < self.rows and 0 <= new_col < self.cols:
                if self.grid[new_row][new_col] == 0:
                    neighbors.append((new_row, new_col))
        
        return neighbors
    
    def get_movement_cost(self, pos1: Tuple[int, int], pos2: Tuple[int, int]) -> float:
        row1, col1 = pos1
        row2, col2 = pos2
        if row1 != row2 and col1 != col2:
            return 1.414
        return 1.0
    
    def find_path(self, start: Tuple[int, int], goal: Tuple[int, int]) -> dict:
        if not (0 <= start[0] < self.rows and 0 <= start[1] < self.cols) or \
           not (0 <= goal[0] < self.rows and 0 <= goal[1] < self.cols):
            return {"path": None, "visited": []}
        
        if self.grid[start[0]][start[1]] == 1 or self.grid[goal[0]][goal[1]] == 1:
            return {"path": None, "visited": []}
        
        open_set = []
        closed_set = set()
        visited_order = []  # Track order of exploration
        start_node = Node(start, g_cost=0, h_cost=self.heuristic(start, goal))
        
        heapq.heappush(open_set, start_node)
        visited = {start: start_node}
        
        while open_set:
            current = heapq.heappop(open_set)
            
            if current.position == goal:
                return {
                    "path": self._reconstruct_path(current),
                    "visited": visited_order
                }
            
            if current.position in closed_set:
                continue
                
            closed_set.add(current.position)
            visited_order.append(current.position)
            
            for neighbor_pos in self.get_neighbors(current.position):
                if neighbor_pos in closed_set:
                    continue

                
                movement_cost = self.get_movement_cost(current.position, neighbor_pos)
                new_g_cost = current.g_cost + movement_cost
                h_cost = self.heuristic(neighbor_pos, goal)
                
                if neighbor_pos not in visited or new_g_cost < visited[neighbor_pos].g_cost:
                    neighbor_node = Node(neighbor_pos, g_cost=new_g_cost, h_cost=h_cost)
                    neighbor_node.parent = current
                    visited[neighbor_pos] = neighbor_node
                    heapq.heappush(open_set, neighbor_node)
        
        return {"path": None, "visited": visited_order}


    def _reconstruct_path(self, node: Node) -> List[Tuple[int, int]]:
        path = []
        current = node
        while current is not None:
            path.append(current.position)
            current = current.parent
        return path[::-1]
