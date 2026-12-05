"""Walk the planned ADL round trip and return to the starting position.

The route itself is computed by plan_route.py from the simulation scene and stored
in adl_route.json: it keeps the robot in the middle of every corridor and gap, at
least MIN_CLEARANCE away from walls, pillars, the pool table, the stairs and the
benches. This script only follows that line.

Start the simulator first, then run this file in a second terminal:
    python3 code/adl_path.py

After changing the environment or the checkpoints, plan the route again first:
    python3 code/plan_route.py

How it works: ten times per second the robot reads where it is, finds the nearest
point on the planned line and steers towards a point LOOKAHEAD metres further
along it ("pure pursuit"). It slows down in curves and when it drifts off the line,
and stops if it is ever more than MAX_DEVIATION away from it. At the end it walks
back onto its start position and turns to the heading it started with.
"""
from isem_go2_interface import Go2
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from isem_go2_interface.OnnxController import quat_to_rot_matrix
from time import sleep, time
from types import SimpleNamespace
import json
import math
import os
import numpy as np

ROUTE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "adl_route.json")

# True for the MuJoCo simulation. It switches on a correction that the simulation needs
# (see use_body_frame_velocity below). The correction has not been checked on the real robot.
SIMULATION = True

SPEED = 0.5             # m/s forward speed on straight parts (allowed maximum is 1.0)
CURVE_SPEED = 0.25      # m/s forward speed in tight curves
TURN_SPEED = 0.8        # rad/s maximum turning speed (allowed maximum is 1.0)
LOOKAHEAD = 0.6         # m, how far ahead on the line the robot aims; smaller follows tighter
ACCELERATION = 0.5      # m/s^2, how fast the forward speed may change
TURN_ACCELERATION = 2.0 # rad/s^2, how fast the turning speed may change
MAX_DEVIATION = 0.35    # m, stop if the robot is further than this from the planned line
FINISH_RADIUS = 0.08    # m, how close to the start position the robot has to get at the end
FINISH_HEADING = math.radians(5)   # how exactly it has to face the start direction at the end
TIMEOUT = 300           # s, give up if the whole route takes longer than this
STEP = 0.1              # s, time between two commands


def wrap(angle):
    """Bring an angle into the range -pi..pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def approach(current, wanted, max_change):
    """Move current towards wanted, but by no more than max_change."""
    return current + clamp(wanted - current, max_change)


def use_body_frame_velocity(go2):
    """Correction for the simulation: without it the robot falls over as soon as it
    faces more than about 90 degrees away from the direction it started in.

    The simulator reports the robot's velocity in room directions (x, y of the world).
    The walking controller expects it as seen from the robot (forward, sideways).
    Both are the same only while the robot faces its start direction, so this turns
    the reported velocity into the robot's own directions before the controller uses it.
    """
    controller = go2.controller
    original = controller.get_lowstate_obs

    def corrected(lowstate, sportmodestate, command=[0, 0, 0]):
        world_to_body = quat_to_rot_matrix(lowstate.imu_state.quaternion).T
        velocity = world_to_body @ np.array(sportmodestate.velocity)
        return original(lowstate, SimpleNamespace(velocity=velocity), command=command)

    controller.get_lowstate_obs = corrected


def fallen(go2):
    """True if the body is tilted by more than 60 degrees (robot lies on its side or back)."""
    _, qx, qy, _ = go2.lowstate.imu_state.quaternion
    return 1 - 2 * (qx * qx + qy * qy) < 0.5


def odometry(go2):
    """Position (x, y) and heading as the robot reports them, in its own frame."""
    x, y, _ = go2.get_position()
    w, qx, qy, qz = go2.lowstate.imu_state.quaternion
    heading = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return x, y, heading


class RoomFrame:
    """Converts the robot's own position reading into room coordinates.

    The robot is assumed to stand at `start` facing `start_heading` when this object
    is created, so the route does not depend on where the robot's own coordinate
    system has its origin.
    """

    def __init__(self, go2, start, start_heading):
        self.go2 = go2
        self.start = start
        self.x0, self.y0, heading0 = odometry(go2)
        self.rotation = start_heading - heading0

    def pose(self):
        x, y, heading = odometry(self.go2)
        dx, dy = x - self.x0, y - self.y0
        c, s = math.cos(self.rotation), math.sin(self.rotation)
        return (self.start[0] + c * dx - s * dy,
                self.start[1] + s * dx + c * dy,
                wrap(heading + self.rotation))


class Route:
    """The planned line, with distances measured along it."""

    def __init__(self, points):
        self.points = np.array(points, float)
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        self.along = np.concatenate([[0.0], np.cumsum(steps)])
        self.length = self.along[-1]

    def point_at(self, s):
        s = min(max(s, 0.0), self.length)
        return np.array([np.interp(s, self.along, self.points[:, 0]),
                         np.interp(s, self.along, self.points[:, 1])])

    def project(self, position, s_last, window=1.5):
        """Nearest point of the line to `position`, searched only a little behind and ahead
        of s_last. This keeps the robot from jumping to another part of the loop where
        the line passes close by (start and finish are at the same place)."""
        best_s, best_d = s_last, math.inf
        for i in range(len(self.points) - 1):
            if self.along[i + 1] < s_last - 0.3 or self.along[i] > s_last + window:
                continue
            a, b = self.points[i], self.points[i + 1]
            ab = b - a
            t = np.clip(np.dot(position - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
            d = np.linalg.norm(position - (a + t * ab))
            if d < best_d:
                best_s, best_d = self.along[i] + t * np.linalg.norm(ab), d
        return max(best_s, s_last), best_d

    def bend(self, s, distance=1.0):
        """How much the line turns (rad) over the next `distance` metres."""
        a, b, c = self.point_at(s), self.point_at(s + distance / 2), self.point_at(s + distance)
        return abs(wrap(math.atan2(*(c - b)[::-1]) - math.atan2(*(b - a)[::-1])))


class Walker:
    """Sends smooth speed commands and follows the route."""

    def __init__(self, go2, frame):
        self.go2 = go2
        self.frame = frame
        self.forward = 0.0
        self.turn = 0.0

    def command(self, forward, turn):
        """Send a speed command, limited to the allowed accelerations."""
        self.forward = approach(self.forward, forward, ACCELERATION * STEP)
        self.turn = approach(self.turn, turn, TURN_ACCELERATION * STEP)
        self.go2.move(self.forward, 0, self.turn, 1, sync=False)   # keeps walking until the next command
        sleep(STEP)

    def follow(self, route, started):
        """Follow the line to its end. Returns "done", "fallen", "off route" or "timeout"."""
        s = 0.0
        last_report = -1
        while route.length - s > LOOKAHEAD / 2:
            if fallen(self.go2):
                return "fallen"
            if time() - started > TIMEOUT:
                return "timeout"
            x, y, heading = self.frame.pose()
            position = np.array([x, y])
            s, deviation = route.project(position, s)
            if deviation > MAX_DEVIATION:
                print(f"Robot is {deviation:.2f} m off the planned line at ({x:.2f}, {y:.2f}).")
                return "off route"

            target = route.point_at(s + LOOKAHEAD)
            error = wrap(math.atan2(target[1] - y, target[0] - x) - heading)
            # slower in curves, when the robot does not face the line, and when it drifts off it
            curve = min(1.0, route.bend(s) / (math.pi / 2))
            speed = SPEED - (SPEED - CURVE_SPEED) * curve
            speed *= max(0.0, math.cos(error)) ** 2 * (1 - 0.5 * deviation / MAX_DEVIATION)
            turn = clamp(2 * max(speed, 0.2) * math.sin(error) / LOOKAHEAD, TURN_SPEED)
            self.command(speed, turn)

            progress = int(10 * s / route.length)
            if progress != last_report:
                last_report = progress
                print(f"{10 * progress:3d} % of the route, {deviation:.2f} m from the line")
        return "done"

    def finish(self, goal, heading_goal, started):
        """Walk slowly onto the goal position, then turn to the goal heading."""
        while True:
            if fallen(self.go2):
                return "fallen"
            if time() - started > TIMEOUT:
                return "timeout"
            x, y, heading = self.frame.pose()
            dx, dy = goal[0] - x, goal[1] - y
            distance = math.hypot(dx, dy)
            if distance < FINISH_RADIUS:
                break
            error = wrap(math.atan2(dy, dx) - heading)
            speed = min(CURVE_SPEED, distance) * max(0.0, math.cos(error)) ** 2
            self.command(speed, clamp(1.5 * error, TURN_SPEED))
        while True:
            _, _, heading = self.frame.pose()
            error = wrap(heading_goal - heading)
            if abs(error) < FINISH_HEADING:
                return "done"
            self.command(0, clamp(1.2 * error, 0.5))

    def stop(self):
        """Slow down gradually until the robot stands still."""
        while abs(self.forward) > 1e-3 or abs(self.turn) > 1e-3:
            self.command(0, 0)


if __name__ == "__main__":
    if not os.path.exists(ROUTE_FILE):
        raise SystemExit("adl_route.json is missing: run  python3 code/plan_route.py  first.")
    with open(ROUTE_FILE) as f:
        plan = json.load(f)
    route = Route(plan["path"])
    start, start_heading = tuple(plan["start"]), plan["start_heading"]
    print(f"Route: {route.length:.1f} m, start and finish at {start}")

    # "lo" for the simulation installed with install_mono.sh
    ChannelFactoryInitialize(0, "lo")
    go2 = Go2()
    if SIMULATION:
        use_body_frame_velocity(go2)

    go2.standup()
    print("Stood up")
    frame = RoomFrame(go2, start, start_heading)
    walker = Walker(go2, frame)

    started = time()
    result = walker.follow(route, started)
    if result == "done":
        result = walker.finish(start, start_heading, started)

    if result != "fallen":
        walker.stop()
        go2.move(0, 0, 0, 1)    # stand still for 1 s
    x, y, heading = frame.pose()
    if result == "done":
        print(f"Back at the start after {time() - started:.0f} s: ({x:.2f}, {y:.2f}), "
              f"{math.degrees(wrap(heading - start_heading)):.0f} degrees from the start direction")
    else:
        print(f"Stopped ({result}) at ({x:.2f}, {y:.2f}).")

    go2.damp()
    print("Damp!")
