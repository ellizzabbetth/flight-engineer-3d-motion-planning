import argparse
import time
from enum import Enum, auto

import msgpack
import numpy as np

from planning_utils import (a_star, create_grid, get_latlon_fromfile,
                            heuristic, nearest_free, prune_path)
from udacidrone import Drone
from udacidrone.connection import MavlinkConnection
from udacidrone.messaging import MsgID
from udacidrone.frame_utils import global_to_local

TARGET_ALTITUDE = 5
SAFETY_DISTANCE = 5


class States(Enum):
    MANUAL = auto()
    ARMING = auto()
    TAKEOFF = auto()
    WAYPOINT = auto()
    LANDING = auto()
    DISARMING = auto()
    PLANNING = auto()


class MotionPlanning(Drone):

    def __init__(self, connection, goal_lon, goal_lat):
        super().__init__(connection)
        self.goal_lon = goal_lon
        self.goal_lat = goal_lat
        self.target_position = np.array([0.0, 0.0, 0.0])
        self.waypoints = []
        self.in_mission = True
        self.requested_home = None

        # initial state
        self.flight_state = States.MANUAL

        # register all your callbacks here
        self.register_callback(MsgID.LOCAL_POSITION, self.local_position_callback)
        self.register_callback(MsgID.LOCAL_VELOCITY, self.velocity_callback)
        self.register_callback(MsgID.STATE, self.state_callback)

    def local_position_callback(self):
        if self.flight_state == States.TAKEOFF:
            if -1.0 * self.local_position[2] > 0.95 * self.target_position[2]:
                self.waypoint_transition()
        elif self.flight_state == States.WAYPOINT:
            if np.linalg.norm(self.target_position[0:2] - self.local_position[0:2]) < 1.0:
                if self.waypoints:
                    self.waypoint_transition()
                elif np.linalg.norm(self.local_velocity[0:2]) < 1.0:
                    self.landing_transition()

    def velocity_callback(self):
        if self.flight_state == States.LANDING:
            if self.global_position[2] - self.global_home[2] < 0.1:
                if abs(self.local_position[2]) < 0.1:
                    self.disarming_transition()

    def state_callback(self):
        if not self.in_mission:
            return
        if self.flight_state == States.MANUAL:
            self.arming_transition()
        elif self.flight_state == States.ARMING:
            if self.armed:
                if self.requested_home is None:
                    self.send_home()
                # plan only once the simulator reports the new global home
                elif np.allclose(self.global_home[:2], self.requested_home, rtol=0, atol=1e-4):
                    self.plan_path()
        elif self.flight_state == States.PLANNING:
            self.takeoff_transition()
        elif self.flight_state == States.DISARMING:
            if not self.armed and not self.guided:
                self.manual_transition()

    def arming_transition(self):
        self.flight_state = States.ARMING
        print("arming transition")
        self.arm()
        self.take_control()

    def takeoff_transition(self):
        self.flight_state = States.TAKEOFF
        print("takeoff transition")
        self.takeoff(self.target_position[2])

    def waypoint_transition(self):
        self.flight_state = States.WAYPOINT
        self.target_position = np.array(self.waypoints.pop(0), dtype=float)
        print("target position", self.target_position)
        self.cmd_position(*self.target_position)

    def landing_transition(self):
        self.flight_state = States.LANDING
        print("landing transition")
        self.land()

    def disarming_transition(self):
        self.flight_state = States.DISARMING
        print("disarm transition")
        self.disarm()
        self.release_control()

    def manual_transition(self):
        self.flight_state = States.MANUAL
        print("manual transition")
        self.stop()
        self.in_mission = False

    def send_waypoints(self):
        print("Sending waypoints to simulator ...")
        self.connection._master.write(msgpack.dumps(self.waypoints))

    def send_home(self):
        # TODO: read lat0, lon0 from colliders into floating point values
        lat0, lon0 = get_latlon_fromfile('colliders.csv')

        # TODO: set home position to (lon0, lat0, 0)
        self.set_home_position(lon0, lat0, 0)
        self.requested_home = (lon0, lat0)

    def plan_path(self):
        self.flight_state = States.PLANNING
        print("Searching for a path ...")
        self.target_position[2] = TARGET_ALTITUDE

        # TODO: retrieve current global position
        global_position = np.array([self._longitude, self._latitude, self._altitude])

        # TODO: convert to current local position using global_to_local()
        local = global_to_local(global_position, self.global_home)
        print('global home {0}, position {1}, local position {2}'.format(self.global_home, global_position, local))

        # Read in obstacle map
        data = np.loadtxt('colliders.csv', delimiter=',', dtype='float64', skiprows=2)

        # Define a grid for a particular altitude and safety margin around obstacles
        grid, north_offset, east_offset = create_grid(data, TARGET_ALTITUDE, SAFETY_DISTANCE)
        print("North offset = {0}, east offset = {1}".format(north_offset, east_offset))

        def to_grid(position):
            cell = (int(round(float(position[0]))) - north_offset,
                    int(round(float(position[1]))) - east_offset)
            return nearest_free(grid, cell)

        # Define starting point on the grid (this is just grid center)
        # TODO: convert start position to current position rather than map center
        grid_start = to_grid(local)

        # Set goal as some arbitrary position on the grid
        # TODO: adapt to set goal as latitude / longitude position and convert
        goal_local = global_to_local(np.array([self.goal_lon, self.goal_lat, 0.0]), self.global_home)
        grid_goal = to_grid(goal_local)
        # Run A* to find a path from start to goal
        # TODO: add diagonal motions with a cost of sqrt(2) to your A* implementation
        # or move to a different search space such as a graph (not done here)
        print('Local Start and Goal: ', grid_start, grid_goal)
        path, _ = a_star(grid, heuristic, grid_start, grid_goal)
        if not path:
            print("No path found, disarming. Try another goal or safety distance.")
            self.disarming_transition()
            return

        # TODO: prune path to minimize number of waypoints
        # TODO (if you're feeling ambitious): Try a different approach altogether!
        path = prune_path(path)

        # Convert path to waypoints
        waypoints = []
        previous = path[0]
        for point in path:
            heading = float(np.arctan2(point[1] - previous[1], point[0] - previous[0]))
            waypoints.append([point[0] + north_offset, point[1] + east_offset,
                              TARGET_ALTITUDE, heading])
            previous = point

        print("{} waypoints".format(len(waypoints)))
        # Set self.waypoints
        self.waypoints = waypoints
        # TODO: send waypoints to sim (this is just for visualization of waypoints)
        self.send_waypoints()

    def start(self):
        self.start_log("Logs", "NavLog.txt")
        print("starting connection")
        self.connection.start()

        # Only required if they do threaded
        # while self.in_mission:
        #    pass

        self.stop_log()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=5760, help='Port number')
    parser.add_argument('--host', type=str, default='127.0.0.1', help="host address")
    parser.add_argument('--goal_longitude', type=float, default=-122.398414)
    parser.add_argument('--goal_latitude', type=float, default=37.7939265)
    args = parser.parse_args()

    conn = MavlinkConnection('tcp:{0}:{1}'.format(args.host, args.port), timeout=60)
    drone = MotionPlanning(conn, args.goal_longitude, args.goal_latitude)
    time.sleep(1)
    drone.start()
