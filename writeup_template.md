# 3D Motion Planning Writeup
 
## Explain the Starter Code
 
`backyard_flyer_solution.py` and `motion_planning.py` are both event-driven. Callbacks for position, velocity and state move the drone through a series of flight states.
 
| | Backyard Flyer | Motion Planning (starter) |
|---|---|---|
| States | Manual, arming, takeoff, waypoint, landing, disarming | Adds a `PLANNING` state between arming and takeoff |
| Waypoints | A fixed 10 m square from `calculate_box()`, made after takeoff | Computed by `plan_path()` using A* before takeoff |
| Altitude | 3 m | 5 m |
| Home position | Set to the current position when arming | Not set (left as a TODO) |
| Waypoint format | Position | Position plus heading (starter heading is 0) |
| Visualization | None | `send_waypoints()` sends the route to the simulator |
 
### Backyard Flyer verification
`backyard_flyer_solution.py` flew all four corners of the square, then landed, disarmed and returned to manual.
 
[Terminal output](evidence/backyard_output.txt) | [Flight log](evidence/backyard_navlog.txt)
 
### Starter path planning
In the starter `plan_path()`, the target altitude and safety distance are set, `colliders.csv` is loaded, and a grid is built. The start is the map center and the goal is 10 m north and 10 m east of it. The A* path is then converted from grid cells to local waypoints using the grid offsets.
 
The functions in `planning_utils.py` do the following:
 
- `create_grid()` builds a 2D occupancy grid at the flight altitude, padding obstacles by the safety distance, and returns the north and east offsets.
- `Action` and `valid_actions()` define the possible moves and remove blocked or off-grid ones. The starter has four moves: north, south, east and west.
- `a_star()` expands cells in order of path cost plus heuristic, then retraces the path from the goal.
- `heuristic()` is the straight-line distance to the goal.
 
## Implementing the Path Planning Algorithm
 
### 1. Set global home
`get_latlon_fromfile()` reads `lat0` and `lon0` as floats from the first line of `colliders.csv`. `send_home()` passes them to `self.set_home_position(lon0, lat0, 0)`. The simulator reports the new home asynchronously, so planning waits until `self.global_home` matches.
 
### 2. Current local position
```python
global_position = np.array([self._longitude, self._latitude, self._altitude])
local = global_to_local(global_position, self.global_home)
```
 
### 3. Start from the current position
The local position is rounded and shifted by the grid offsets to give `grid_start`. If that cell is blocked, `nearest_free()` picks the closest free cell.
 
### 4. Goal from latitude and longitude
`--goal_latitude` and `--goal_longitude` are converted to a local position and then to `grid_goal`. A goal inside an obstacle or off the map moves to the nearest free cell.
 
### 5. A* with diagonal motion
I added four diagonal actions to `Action`, each a row step, column step and cost:
 
```python
NORTH_WEST = (-1, -1, np.sqrt(2))
NORTH_EAST = (-1, 1, np.sqrt(2))
SOUTH_WEST = (1, -1, np.sqrt(2))
SOUTH_EAST = (1, 1, np.sqrt(2))
