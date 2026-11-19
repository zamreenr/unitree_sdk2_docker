"""Walk the ADL round trip from the floor plan: in through the door, past the
pool table, around the stairs platform, through the 1.2 m gap and back to the door.

Start the simulator first, then run this file in a second terminal:
    python3 code/adl_path.py

How it works: the robot walks from waypoint to waypoint. Ten times per second it
reads where it is (position + heading), turns towards the next waypoint and walks
forward. A waypoint counts as reached when the robot is closer than REACHED_RADIUS.
Speed changes are made gradually, because the walking controller can stumble when
the commanded speed jumps.
"""
from isem_go2_interface import Go2
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from isem_go2_interface.OnnxController import quat_to_rot_matrix
from time import sleep, time
from types import SimpleNamespace
import math
import numpy as np

# ---------------------------------------------------------------------------
# The path. Room coordinates in metres (same as the Inventor/USD model):
#   origin = middle of the door opening, on the inner face of the door wall
#   x = into the room, y = to the left when looking in through the door
# Change, add or remove lines here to test a different path.
# ---------------------------------------------------------------------------
WAYPOINTS = [
    (0.80,  0.50),   # in through the door
    (1.35,  1.90),   # turn left, towards the lane between pillars and pool table
    (1.35,  4.40),   # along the pool table (table edge is at x = 2.07)
    (1.90,  5.70),   # past the end of the pool table
    (2.60,  6.60),   # move over to the middle lane
    (2.60, 11.00),   # long straight, stairs platform on the right
    (3.00, 14.20),
    (4.20, 15.30),   # start of the U-turn at the far end of the room
    (5.80, 15.40),
    (7.20, 14.60),   # end of the U-turn
    (7.20, 12.50),   # way back, between stairs platform and the far wall pillars
    (7.20,  9.00),
    (7.08,  7.62),   # line up in front of the 1.2 m gap
    (6.40,  6.63),   # middle of the gap (stairs platform corner / seating block corner)
    (5.75,  5.60),   # out of the gap
    (5.80,  2.80),   # along the seating block (position of the yellow item in the plan)
    (5.80,  1.00),
    (5.10, -0.30),   # turn back towards the door
    (3.30, -0.75),
    (0.50, -0.60),   # stop just inside the door
]

# True for the MuJoCo simulation. It switches on a correction that the simulation needs
# (see use_body_frame_velocity below). The correction has not been checked on the real robot.
SIMULATION = True

# Where the robot stands when the program starts (room coordinates) and where it looks.
START_POSITION = (-0.10, 0.0)   # middle of the door opening
START_HEADING = 0.0             # rad, 0 = looking into the room (+x)

SPEED = 0.6             # m/s forward speed on straight parts (allowed maximum is 1.0)
TURN_SPEED = 0.8        # rad/s maximum turning speed (allowed maximum is 1.0)
TURN_GAIN = 1.5         # how strongly the robot steers towards the waypoint
ACCELERATION = 0.5      # m/s^2, how fast the forward speed may change
TURN_ACCELERATION = 2.0 # rad/s^2, how fast the turning speed may change
REACHED_RADIUS = 0.30   # m, distance at which a waypoint counts as reached
WAYPOINT_TIMEOUT = 60   # s, give up if one waypoint takes longer than this (robot is stuck)
STEP = 0.1              # s, time between two commands


def wrap(angle):
    """Bring an angle into the range -pi..pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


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


def approach(current, wanted, max_change):
    """Move current towards wanted, but by no more than max_change."""
    return current + max(-max_change, min(max_change, wanted - current))


def odometry(go2):
    """Position (x, y) and heading as the robot reports them, in its own frame."""
    x, y, _ = go2.get_position()
    w, qx, qy, qz = go2.lowstate.imu_state.quaternion
    heading = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return x, y, heading


class RoomFrame:
    """Converts the robot's own position reading into room coordinates.

    The robot is assumed to stand at START_POSITION with START_HEADING when this
    object is created, so the path does not depend on where the robot's own
    coordinate system has its origin.
    """

    def __init__(self, go2):
        self.go2 = go2
        self.x0, self.y0, heading0 = odometry(go2)
        self.rotation = START_HEADING - heading0

    def pose(self):
        x, y, heading = odometry(self.go2)
        dx, dy = x - self.x0, y - self.y0
        c, s = math.cos(self.rotation), math.sin(self.rotation)
        return (START_POSITION[0] + c * dx - s * dy,
                START_POSITION[1] + s * dx + c * dy,
                wrap(heading + self.rotation))


class Walker:
    """Walks to waypoints and remembers the last command so speed changes stay smooth."""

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

    def walk_to(self, target):
        """Walk to one waypoint. Returns "reached", "timeout" or "fallen"."""
        started = time()
        while time() - started < WAYPOINT_TIMEOUT:
            if fallen(self.go2):
                return "fallen"
            x, y, heading = self.frame.pose()
            dx, dy = target[0] - x, target[1] - y
            if math.hypot(dx, dy) < REACHED_RADIUS:
                return "reached"

            error = wrap(math.atan2(dy, dx) - heading)   # how far the waypoint is off to the side
            turn = max(-TURN_SPEED, min(TURN_SPEED, TURN_GAIN * error))
            # full speed when the waypoint is straight ahead, slower the more it is off to
            # the side, no forward motion when it is beside or behind the robot
            forward = SPEED * max(0.0, math.cos(error)) ** 2
            self.command(forward, turn)
        return "timeout"

    def stop(self):
        """Slow down gradually until the robot stands still."""
        while abs(self.forward) > 1e-3 or abs(self.turn) > 1e-3:
            self.command(0, 0)


if __name__ == "__main__":
    # "lo" for the simulation installed with install_mono.sh
    ChannelFactoryInitialize(0, "lo")
    go2 = Go2()
    if SIMULATION:
        use_body_frame_velocity(go2)

    go2.standup()
    print("Stood up")
    frame = RoomFrame(go2)
    walker = Walker(go2, frame)

    result = "reached"
    for number, waypoint in enumerate(WAYPOINTS, start=1):
        result = walker.walk_to(waypoint)
        x, y, _ = frame.pose()
        if result == "fallen":
            print(f"The robot fell over on the way to waypoint {number} {waypoint}, at ({x:.2f}, {y:.2f}). Stopping.")
            break
        if result == "timeout":
            print(f"Stuck on the way to waypoint {number} {waypoint}, robot is at ({x:.2f}, {y:.2f}). Stopping.")
            break
        print(f"Reached waypoint {number}/{len(WAYPOINTS)} {waypoint}")

    if result != "fallen":
        walker.stop()
        go2.move(0, 0, 0, 1)    # stand still for 1 s
    if result == "reached":
        x, y, _ = frame.pose()
        print(f"Path finished at ({x:.2f}, {y:.2f})")

    go2.damp()
    print("Damp!")
