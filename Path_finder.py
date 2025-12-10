import heapq

# Helper function to calculate Manhattan distance
def manhattan_distance(start, goal):
    return abs(start[0] - goal[0]) + abs(start[1] - goal[1])

# A* Pathfinding Algorithm
def a_star(grid, start, goal):
    # Directions for movement: up, down, left, right
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    
    # Check if start equals goal
    if start == goal:
        return [start]
    
    # Initialize open set (priority queue), closed set, and came_from dictionary
    open_set = []
    heapq.heappush(open_set, (0, start))  # Priority queue with f-cost
    came_from = {}
    
    g_score = {start: 0}  # g-score is the cost from start to node
    f_score = {start: manhattan_distance(start, goal)}  # f-score = g + h (Manhattan distance)
    
    while open_set:
        # Get the current node with the lowest f-score
        current_f_score, current = heapq.heappop(open_set)
        
        # If we reach the goal, reconstruct the path
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            path.reverse()  # Path from start to goal
            return path
        
        # Explore neighbors
        for direction in directions:
            neighbor = (current[0] + direction[0], current[1] + direction[1])
            
            # Check if neighbor is within grid boundaries and not an obstacle
            if 0 <= neighbor[0] < len(grid) and 0 <= neighbor[1] < len(grid[0]) and grid[neighbor[0]][neighbor[1]] == 0:
                tentative_g_score = g_score[current] + 1  # Assuming equal cost for all moves
                
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + manhattan_distance(neighbor, goal)
                    
                    # Add to open set
                    if neighbor not in [i[1] for i in open_set]:
                        heapq.heappush(open_set, (f_score[neighbor], neighbor))
    
    return None  # No valid path found

# Function to update obstacles dynamically (for testing purposes)
def update_obstacles(grid, new_obstacles):
    for obstacle in new_obstacles:
        grid[obstacle[0]][obstacle[1]] = 1  # Mark the cell as blocked (1)
    return grid

# Test the A* algorithm
grid = [
    [0, 0, 0, 0, 1],
    [0, 1, 1, 0, 0],
    [0, 1, 0, 1, 0],
    [0, 0, 0, 1, 0],
    [1, 0, 0, 0, 0]
]

start = (0, 0)
goal = (4, 4)

# Run A* to find a path
path = a_star(grid, start, goal)

# If no path is found, return a message
if path:
    print("Path found:", path)
else:
    print("No valid path found")

# Simulate new dynamic obstacles (e.g., cell (2, 2) becomes blocked)
new_obstacles = [(2, 2), (1, 3)]
grid = update_obstacles(grid, new_obstacles)

# Run A* again after updating obstacles
path = a_star(grid, start, goal)
if path:
    print("Path found after updating obstacles:", path)
else:
    print("No valid path found after updating obstacles")
