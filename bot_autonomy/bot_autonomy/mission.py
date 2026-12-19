"""mission: delivers all three objects into the loading bay on its own.

It follows the same steps as the teleop delivery in the README, as a state machine:

  SCOUT      first find all the objects, LiDAR first: the LiDAR sees all round, so standing
             still at the start it already shows everything that is not in the map
             (object_detector's /objects/unknown). The robot turns the camera to each of
             these, nearest first, and the camera names it; one too far for the camera gets a
             Nav2 drive (claw folded) to 1.4 m from it. A LiDAR object the camera still cannot
             name from close by is not one of the objects and is ignored. Only when the LiDAR
             shows nothing new while objects are still missing (hidden behind something) does
             the robot drive to lookout points (plan_lookouts, seeing the arena floor within
             scout_range), stopping as soon as the LiDAR shows something new
  GO_HOME_OPEN, OPEN_HOME  then back to the start (open space) and open the claw there for the
             first object (OPEN_SMALL), if the claw's swing is clear there
  then for each object on the checklist, in order:
  TRAVEL     with the claw open: turn on the spot, drive straight, turn on the spot, to a point
             facing the object (small objects) or behind the sphere on its route (large sphere).
             Every move is checked first against the map and the objects still to deliver
             (open_travel: the open claw's whole outline, open_margin), and the robot stops
             if the LiDAR sees something in the way. No such moves fit (fallback):
  FOLD_FIRST fold the claw and go the folded way: Nav2 to the opening point, open there (GO_STAGE)
  (go)       the large sphere, which must be watched before planning, first FACE: turn to it with
             the claw open; if it still cannot be seen, fold and GO_LOOK: Nav2 to a viewpoint
             1.4 m from it
  FIND       object not where it was seen: turn 45 deg, stop and look, repeat (one full turn);
             still not seen: SCOUT again for it, once; then FAILED
  GO_STAGE   Nav2 (claw folded) to an opening point 0.75-1.5 m from the object, facing it
             (open_plan): from there the robot can drive straight in with the claw open and
             close it round the object without the claw or body coming near a wall, pillar
             or other object, and the opening point itself is open space (nothing within
             reach of the claw's unfolding swing, 15 cm margin, as for folding)
  AIM        stop, wait for a fresh sighting (LiDAR and camera), turn to face the object
             within 3 deg; the camera's colour here is the object's name for the checklist
  OPEN       claw to OPEN_SMALL, at the opening point (skipped when the claw is already open)
  APPROACH   creep forward with the claw open, steering at the nearest LiDAR points between
             the arms, until the object touches the V pusher (without pushing it before)
  GRAB       claw to HOLD_SMALL
  NUDGE      drive 12 cm forward: if the LiDAR points in the claw move with the robot, the
             object is held; otherwise open, back off and try again
  GO_LINEUP  Nav2 to a point in front of the bay opening, facing into the bay; Nav2's robot
             outline includes the claw and object while holding
  PUSH_IN    drive straight into the bay along the bay's centre line (plus a side offset)
  RELEASE    if the LiDAR still sees the object in the claw, it is crossed off the checklist
             (delivered once = done, even if it rolls out later); claw to OPEN_SMALL
  BACK_OUT   reverse straight out of the bay, and keep reversing until the claw's folding
             swing (each arm sweeps 0.58 m round its hinge) hits nothing: no wall in the map
             and no other object within swing_clearance; stop if something is behind
             When another object is next, the robot also reverses until it has room to turn
             with the claw open (room_to_turn), then
  READY      keeps OPEN_SMALL for a small object, or switches to OPEN_LARGE for the large
             sphere (if the claw's swing is clear and there is an open-claw way to behind the
             sphere: checked first, so the claw is not opened wide only to fold again), and
             goes for it (TRAVEL)
  FOLD       nothing left (or no room to keep the claw open): claw to FOLDED, Nav2's outline
             back to normal
  GO_HOME    all objects delivered: Nav2 (claw folded) back to where the robot started, facing
             the way it started; then DONE, print the total runtime and stop the program
             (also after FAILED)

Objects still to deliver are never touched while going for another one: every check (open-claw
moves, opening points, the line in, the sphere's route) keeps clear of them, and Nav2 sees them
as obstacles. Objects already crossed off (in the bay) may be touched.

The large sphere is delivered last, pushed along one route from where it lies into the bay,
without letting go on the way. The sphere slips through the hooks when the robot turns on the
spot (README, "The large-sphere hold test"), but it stays in the claw on gentle curves: tested
down to 0.7 m radius and through 90 deg (testws/hold_test.py). The route (curved_route) is a
straight line from the sphere, a curve of at least ball_turn_radii[0] (1.0 m) and a straight run
up the middle of the opening:
  WATCH_BALL wait until the sphere has stopped rolling before planning (not on the first
             approach: nothing has touched it since it was seen, and AIM checks it is there)
  GO_STAGE, AIM  Nav2 (claw folded) to a point behind the sphere, facing along the route
  OPEN, APPROACH, GRAB, NUDGE  as above, with OPEN_LARGE / HOLD_LARGE
  PUSH_BALL  follow the route, steering so the sphere (0.45 m ahead) stays on it
  BALL_SETTLE stop, hooks still closed, until the sphere is still in the claw
  then RELEASE, BACK_OUT (slowly at first, so the sphere does not follow the robot out) and FOLD
  as for the small objects. The sphere is crossed off if it is past ball_done_depth.
Fallback when no such route fits (the sphere behind the bay or in a corner): one straight push
to an open spot from which a route fits, let go there (BALL_SETTLE first pulls the sphere back
against the V; LEG_RELEASE, LEG_BACK reverse until the claw can fold), find it again and plan.

Where things are:
  objects  /objects/<name> from object_detector (LiDAR + camera, no ground truth); the
           message time stamp says when the object was last seen
  claw     /scan directly: the claw is below the scan plane, so points between the arms are
           the object
  bay      found in the saved SLAM map at start-up: the bay's U shape (three walls, open on
           one side) is matched against the map, which gives the opening and the way in
  robot    AMCL, through TF (map -> base_footprint)

Topics and actions:
  subscribes  /map (OccupancyGrid), /objects/<name> (PointStamped), /scan (LaserScan)
  action      navigate_to_pose (nav2_msgs/NavigateToPose)
  publishes   /cmd_vel (TwistStamped, only while Nav2 is not driving)
              /arm_controller/commands (Float64MultiArray), /bot/arm_mode (String)
              /local_costmap/footprint, /global_costmap/footprint (Polygon)
              /mission/state (String), /mission/checklist (String), /mission/markers
"""
import heapq
import math
import time

import cv2
from geometry_msgs.msg import Point, Point32, PointStamped, Polygon, PoseArray, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Claw modes [arm, hook] in radians, the same as the teleop (README, "Claw modes").
CLAW_MODES = {
    'FOLDED': (0.0, 0.0),
    'OPEN_SMALL': (3.14, 1.57),
    'HOLD_SMALL': (3.14, 3.14),
    'OPEN_LARGE': (2.76, 2.20),
    'HOLD_LARGE': (2.76, 3.14),
}

# Robot outlines for Nav2, in base_footprint (x forward). With the claw holding an object the
# outline reaches the closed hooks (x = 0.63 m), so the held object is inside it: Nav2 clears
# obstacles inside the outline, so it does not see the object as an obstacle in front.
FOOTPRINTS = {
    'FOLDED': [(0.24, 0.215), (0.24, -0.215), (-0.18, -0.215), (-0.18, 0.215)],
    'HOLD_SMALL': [(0.65, 0.22), (0.65, -0.22), (-0.18, -0.22), (-0.18, 0.22)],
}

# Areas in base_footprint (x forward, y left), for LiDAR points: (x_min, x_max, half width).
CHANNEL = (0.10, 1.70, 0.18)   # between the open arms, ahead of the V (opening points up to 1.5 m away)
CAGE = (0.12, 0.60, 0.20)      # inside the closed claw
BEHIND = (-0.60, -0.20, 0.25)  # behind the robot (its back is at -0.18), checked while reversing

# Claw hinges in base_footprint (URDF: arm joints at the V tips) and the reach of arm + hook
# (0.40 + 0.18 m) plus a 15 cm margin for the map's 5 cm cells and AMCL error (a 5 cm margin
# let a hook touch the bay wall): folding sweeps each arm round its hinge.
HINGES = ((0.23, 0.205), (0.23, -0.205))
CLAW_REACH = 0.73
ARM_LENGTH, HOOK_LENGTH = 0.40, 0.18
# Corners checked along a route: the open claw's elbows and hook tips, and the robot's back.
ROUTE_CORNERS = ((0.62, 0.37), (0.62, -0.37), (0.80, 0.30), (0.80, -0.30), (-0.18, 0.22), (-0.18, -0.22))


def claw_points(arm, hook):
    """Points along both arms and hooks in base_footprint for these joint angles (URDF: at arm
    0 the arm points back, pi forward; at hook 0 the hook lies across the back, pi/2 in line
    with the arm, pi bent inward)."""
    pts = []
    for hx, hy in HINGES:
        side = 1.0 if hy > 0 else -1.0
        a = side * (math.pi - arm)                       # arm direction
        ex, ey = hx + ARM_LENGTH * math.cos(a), hy + ARM_LENGTH * math.sin(a)
        h = a + side * (math.pi / 2 - hook)              # hook direction
        tx, ty = ex + HOOK_LENGTH * math.cos(h), ey + HOOK_LENGTH * math.sin(h)
        pts += [(hx + (ex - hx) * k / 8, hy + (ey - hy) * k / 8) for k in range(9)]
        pts += [(ex + (tx - ex) * k / 4, ey + (ty - ey) * k / 4) for k in range(1, 5)]
    return pts


BODY = (-0.18, 0.24, 0.215)   # robot body in base_footprint: back x, front x, half width
# The open claw, for LiDAR points in its way while it drives open: (x_min, x_max, half width).
OPEN_AHEAD = {'OPEN_SMALL': (0.24, 0.91, 0.26), 'OPEN_LARGE': (0.24, 0.88, 0.40)}


def outline_points(mode):
    """Points along the robot's outline with the claw in this mode: the body's edges, both arms
    and both hooks, in base_footprint."""
    arm, hook = CLAW_MODES[mode]
    pts = claw_points(arm, hook)
    x0, x1, h = BODY
    pts += [(x0 + (x1 - x0) * k / 8, side * h) for k in range(9) for side in (1, -1)]
    pts += [(x, -h + 2 * h * k / 8) for k in range(1, 8) for x in (x0, x1)]
    return np.array(pts)


def claw_sweep(start, end):
    """All points the claw passes through going from one mode to another, in base_footprint.

    The two joints may not move in step, so arm-first, hook-first and both-together are all
    included."""
    (a0, h0), (a1, h1) = CLAW_MODES[start], CLAW_MODES[end]
    steps = [k / 24 for k in range(25)]
    paths = ([(a0 + (a1 - a0) * t, h0 + (h1 - h0) * t) for t in steps]
             + [(a0 + (a1 - a0) * t, h0) for t in steps] + [(a1, h0 + (h1 - h0) * t) for t in steps]
             + [(a0, h0 + (h1 - h0) * t) for t in steps] + [(a0 + (a1 - a0) * t, h1) for t in steps])
    pts = {(round(x / 0.02) * 0.02, round(y / 0.02) * 0.02) for a, h in paths for x, y in claw_points(a, h)}
    return np.array(sorted(pts))


# Per object:
#   radius   floor radius (world README), to keep the claw swing clear of it
#   touch_x  nearest LiDAR point (x in base_footprint) when the object touches the V pusher:
#            V at 0.17 m + radius, minus the object's half width at the 0.17 m scan height
#   lane     its side of the bay: offset to the left of the bay's centre line, looking in
#   open, hold  claw modes for it
#   pushed   delivered with straight pushes (large sphere), not carried
# The large sphere touches the V with its centre about 0.435 m ahead (its 0.254 m radius at the
# V's 0.14 m top); touch_x 0.21 closes the hooks just before that, with the sphere already
# between the arms (its centre about 0.48 m ahead, its front 3 cm behind the closing hooks).
OBJECT_SETTINGS = {
    'small_sphere': {'radius': 0.10, 'touch_x': 0.23, 'lane': 0.20,
                     'open': 'OPEN_SMALL', 'hold': 'HOLD_SMALL', 'pushed': False},
    'cylinder':     {'radius': 0.10, 'touch_x': 0.20, 'lane': -0.20,
                     'open': 'OPEN_SMALL', 'hold': 'HOLD_SMALL', 'pushed': False},
    'large_sphere': {'radius': 0.30, 'touch_x': 0.21, 'lane': 0.0,
                     'open': 'OPEN_LARGE', 'hold': 'HOLD_LARGE', 'pushed': True},
}

NAV_STATUS_SUCCEEDED = 4


def yaw_from_quaternion(q):
    """Heading (rad) of a quaternion, assuming the frame is level."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    """Smallest signed difference a - b between two angles (rad)."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def find_bay(grid, info, inner_width, inner_depth, wall):
    """Find the bay's U shape in an occupancy grid.

    Returns (opening_x, opening_y, inward_yaw, score): the centre of the opening and the
    direction into the bay, in the map frame, or None when the map has no clear match.
    """
    res = info.resolution
    w, d = round(inner_width / res), round(inner_depth / res)
    t = max(1, round(wall / res))
    # map values: occupied +1, free -1, unknown 0
    val = np.where(grid >= 65, 1.0, np.where(grid >= 0, -1.0, 0.0)).astype(np.float32)
    # template with the opening along row 0 (low y): two side walls, a back wall, free inside
    template = np.zeros((d + t, w + 2 * t), np.float32)
    template[:, :t] = 1.0
    template[:, -t:] = 1.0
    template[-t:, :] = 1.0
    template[:d, t:-t] = -1.0
    template /= np.abs(template).sum()

    best = None
    for k in range(4):
        tk = np.ascontiguousarray(np.rot90(template, k))
        if tk.shape[0] > val.shape[0] or tk.shape[1] > val.shape[1]:
            continue
        scores = cv2.matchTemplate(val, tk, cv2.TM_CCORR)
        _, score, _, (col, row) = cv2.minMaxLoc(scores)
        if best is None or score > best[0]:
            best = (score, tk, col, row)
    if best is None or best[0] < 0.5:
        return None
    score, tk, col, row = best
    h, wd = tk.shape
    # The opening is the template edge with the most free (-1) cells.
    edges = {'low_y': tk[0, :], 'high_y': tk[-1, :], 'low_x': tk[:, 0], 'high_x': tk[:, -1]}
    opening = min(edges, key=lambda e: edges[e].sum())
    x0 = info.origin.position.x + col * res
    y0 = info.origin.position.y + row * res
    cx, cy = x0 + wd * res / 2.0, y0 + h * res / 2.0
    side = {'low_y': (cx, y0, math.pi / 2), 'high_y': (cx, y0 + h * res, -math.pi / 2),
            'low_x': (x0, cy, 0.0), 'high_x': (x0 + wd * res, cy, math.pi)}[opening]
    return side[0], side[1], side[2], float(score)


class Mission(Node):
    """Picks up each object on the checklist in turn and delivers it into the bay."""

    def __init__(self):
        super().__init__('mission')
        p = self.declare_parameter
        self.order = list(p('objects', ['small_sphere', 'cylinder']).value)
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.bay_width = p('bay_inner_width', 1.0).value      # m, from the world README
        self.bay_depth = p('bay_inner_depth', 1.2).value      # m
        self.bay_wall = p('bay_wall_thickness', 0.1).value    # m
        self.stage_distance = p('stage_distance', 0.75).value  # m, nearest opening point to the object
        self.open_max = p('open_max_distance', 1.5).value       # m, furthest opening point
        self.swing_clearance = p('swing_clearance', 0.85).value  # m, free radius for the claw to open
        self.approach_speed = p('approach_speed', 0.08).value  # m/s
        self.push_speed = p('push_speed', 0.12).value         # m/s
        self.max_turn = p('max_turn', 0.3).value              # rad/s, own turning limit
        self.aim_tolerance = p('aim_tolerance', 0.05).value   # rad, facing the object before opening
        self.fresh_age = p('fresh_age', 1.0).value            # s, a sighting younger than this is fresh
        self.restage_distance = p('restage_distance', 0.25).value  # m, object moved: plan again
        self.nudge_distance = p('nudge_distance', 0.12).value  # m, forward move to test the grip
        self.nudge_tolerance = p('nudge_tolerance', 0.05).value  # m, held object stays within this
        self.lineup_distance = p('lineup_distance', 0.70).value  # m, robot centre before the opening
        self.in_depth = p('in_depth', 0.35).value             # m, robot centre past the opening
        self.fold_extra = p('fold_extra', 1.0).value          # m, most extra reversing to find room to fold
        self.ball_stage = p('ball_stage_distance', 0.95).value  # m, sphere centre to robot centre at staging
        self.ball_contact = p('ball_contact', 0.45).value     # m, sphere centre ahead of the robot when held
        self.ball_entry = p('ball_entry', 0.7).value          # m, route straight for at least this before the opening
        self.ball_radii = list(p('ball_turn_radii', [1.0, 1.5]).value)  # m, curve radii the route may use
        self.ball_in_depth = p('ball_in_depth', 0.52).value   # m, sphere centre past the opening at the end
        self.ball_done_depth = p('ball_done_depth', 0.40).value  # m, at least this far in to cross it off
        self.ball_speed = p('ball_speed', 0.10).value         # m/s, pushing the sphere
        self.ball_back = p('ball_back', 0.6).value            # m, reverse after letting go between pushes
        self.claw_wait = p('claw_wait', 1.5).value            # s, time for the claw to move
        self.find_turn = p('find_turn', 0.3).value            # rad/s, turning between looks
        self.find_step = p('find_step', 0.785).value          # rad, turn between looks (45 deg)
        self.find_look = p('find_look', 1.5).value            # s, standing still to look
        self.scout_range = p('scout_range', 3.0).value        # m, floor a lookout point counts as seeing
        self.scout_coverage = p('scout_coverage', 0.95).value  # share of the floor the lookouts must see
        self.scout_max = p('scout_max_points', 8).value       # most lookout points
        self.scout_settle = p('scout_settle', 2.0).value      # s, standing still for the LiDAR tracks
        self.scout_look = p('scout_look', 3.0).value          # s, camera on a LiDAR object to name it
        self.scout_name_range = p('scout_name_range', 2.5).value  # m, not named from this close: not an object
        self.open_speed = p('open_travel_speed', 0.12).value  # m/s, driving with the claw open
        self.open_margin = p('open_margin', 0.10).value       # m, open claw to walls/pillars when moving

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.arm_pub = self.create_publisher(Float64MultiArray, 'arm_controller/commands', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mode_pub = self.create_publisher(String, 'bot/arm_mode', latched)
        self.state_pub = self.create_publisher(String, 'mission/state', latched)
        self.checklist_pub = self.create_publisher(String, 'mission/checklist', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'mission/markers', latched)
        self.footprint_pubs = [self.create_publisher(Polygon, topic, 10) for topic in
                               ('local_costmap/footprint', 'global_costmap/footprint')]

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.objects = {}        # name -> (x, y, last seen in seconds), from object_detector
        for name in OBJECT_SETTINGS:
            self.create_subscription(PointStamped, f'objects/{name}',
                                     lambda msg, n=name: self.on_object(n, msg), 10)
        self.unknown = []        # (x, y) LiDAR objects the camera has not named yet
        self.create_subscription(PoseArray, 'objects/unknown', self.on_unknown, 10)

        # The checklist: True once an object has been let go inside the bay. A crossed-off
        # object is never picked up again in this run, even if it rolls out later.
        self.checklist = {name: False for name in self.order}

        self.grid = None
        self.map_info = None
        self.bay = None          # (opening_x, opening_y, inward_yaw)
        self.scan = None         # latest LaserScan
        self.lidar_x = None      # LiDAR position in base_footprint (x, y)
        self.state = 'WAIT'
        self.state_since = self.now()
        self.target = None       # name of the object being delivered
        self.home = None         # (x, y, yaw) where the robot started (AMCL, map frame)
        self.home_tries = 0      # Nav2 goals sent to get back there
        self.nav_result = None
        self.nav_seq = 0         # number of the current Nav2 goal (results of older goals are ignored)
        self.nav_handle = None   # current Nav2 goal, to cancel it
        self.lookouts = []       # (x, y) lookout points of the current scouting tour
        self.scout_i = -1        # lookout being visited (-1: looking round where scouting started)
        self.scout_for = {}      # object name -> only sightings after this time count (scouting again)
        self.tried = {}          # object name -> sighting time of the position last gone for
        self.rescouted = set()   # objects already scouted for again
        self.stage_tries = 0
        self.restages = 0
        self.stage_object = None  # object position the staging point was planned for
        self.phase = None        # sub-step inside FIND / AIM / NUDGE
        self.phase_since = 0.0
        self.turned = 0.0        # total turn while looking for an object (rad)
        self.step_turned = 0.0   # turn since the last look (rad)
        self.last_yaw = None
        self.aim_cycles = 0
        self.move_start = None   # robot (x, y) when a straight move started
        self.cage_x = None       # where the held object was before the nudge (x in base_footprint)
        self.leg = None          # the large sphere's current push (see ball_route_leg)
        self.open_distance = 0.0  # m, robot to object when the claw opened (approach travel limit)
        self.last_held = 0.0     # last time the LiDAR saw the sphere in the claw while pushing
        self.progress = None     # (time, distance along) for spotting a stalled last push
        self.release_depth = 0.0  # robot depth past the opening when it let go
        self.watch = None        # (x, y, time) of the sphere when WATCH_BALL last looked
        self.settle = None       # (cage x, time) of the sphere when BALL_SETTLE last saw it move
        self.push_end = None     # (final, stalled) of the push that BALL_SETTLE is finishing
        self.sweeps = {}         # (from mode, to mode) -> claw sweep points, see claw_sweep
        self.free_dist = None    # m, distance from each map cell to the nearest wall/obstacle cell
        self.path_i = 0          # index of the route sample nearest the sphere while pushing
        self.claw_mode = 'FOLDED'  # last claw mode sent
        self.spots = None        # turn_spots, worked out once
        self.leg_i = 0           # leg of the open-claw drive being driven
        self.scouted = False     # first scouting done (then home to open the claw)
        self.ignored = []        # (x, y) LiDAR objects the camera could not name from close by
        self.candidate = None    # (x, y) LiDAR object being looked at while scouting
        self.near_tried = False  # Nav2 already drove nearer to the candidate
        self.travel = None       # current open-claw move, see open_travel
        self.faced = False       # FACE already tried for the current target
        self.untouched = True    # the target has not been approached yet (so it lies where it was seen)
        self.ball_plan = None    # (sphere position, pose, open-claw plan) found before the claw switch
        self.after_fold = None   # what FOLD_FIRST does once the claw is folded
        self.outlines = {}       # claw mode -> outline_points
        self.start_time = None   # sim time (s) when the mission started
        self.start_wall = None   # wall clock (s) when the mission started
        self.finished = False    # DONE or FAILED: main() stops the program
        self.finish_at = 0.0
        self.create_timer(0.1, self.step)
        self.get_logger().info(f'mission started, checklist: {self.order}')

    # ------------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        """Keep the map and find the bay in it."""
        self.grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.map_info = msg.info
        free = ((self.grid >= 0) & (self.grid < 65)).astype(np.uint8)
        self.free_dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * msg.info.resolution
        found = find_bay(self.grid, msg.info, self.bay_width, self.bay_depth, self.bay_wall)
        if found is None:
            self.get_logger().error('bay not found in the map')
            return
        x, y, yaw, score = found
        self.bay = (x, y, yaw)
        self.get_logger().info(f'bay found in the map: opening at ({x:.2f}, {y:.2f}), '
                               f'way in {math.degrees(yaw):.0f} deg, match {score:.2f}')
        self.publish_markers()

    def on_object(self, name, msg):
        seen = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.objects[name] = (msg.point.x, msg.point.y, seen)

    def on_unknown(self, msg):
        self.unknown = [(q.position.x, q.position.y) for q in msg.poses]

    def on_scan(self, msg):
        self.scan = msg
        if self.lidar_x is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, Time())
                self.lidar_x = (tf.transform.translation.x, tf.transform.translation.y)
            except TransformException:
                pass

    def robot_pose(self):
        """(x, y, yaw) of base_footprint in the map frame, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform
        return t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation)

    def fresh(self, name, since=None):
        """True when the object was seen within fresh_age (and after `since`, if given)."""
        if name not in self.objects:
            return False
        seen = self.objects[name][2]
        return self.now() - seen < self.fresh_age and (since is None or seen > since)

    def scan_points(self, area):
        """LiDAR points inside an area of the robot frame: arrays (x, y) in base_footprint."""
        if self.scan is None or self.lidar_x is None:
            return np.empty(0), np.empty(0)
        s = self.scan
        r = np.asarray(s.ranges, dtype=float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r < s.range_max)
        x = self.lidar_x[0] + r[ok] * np.cos(a[ok])
        y = self.lidar_x[1] + r[ok] * np.sin(a[ok])
        x_min, x_max, half = area
        inside = (x > x_min) & (x < x_max) & (np.abs(y) < half)
        return x[inside], y[inside]

    def in_robot_frame(self, x, y, pose):
        """Map point -> (forward, left) in the robot frame."""
        dx, dy = x - pose[0], y - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return c * dx + s * dy, -s * dx + c * dy

    def bay_frame(self, pose):
        """Robot position relative to the bay: (depth past the opening, left of centre line)."""
        bx, by, yaw = self.bay
        dx, dy = pose[0] - bx, pose[1] - by
        c, s = math.cos(yaw), math.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def bay_point(self, depth, left):
        """Map point at this depth past the opening and this offset left of the centre line."""
        bx, by, yaw = self.bay
        c, s = math.cos(yaw), math.sin(yaw)
        return bx + c * depth - s * left, by + s * depth + c * left

    def travelled(self, pose):
        return math.hypot(pose[0] - self.move_start[0], pose[1] - self.move_start[1])

    # ------------------------------------------------------------------ outputs
    def set_state(self, state, note=''):
        self.state = state
        self.state_since = self.now()
        self.phase = None
        if state == 'APPROACH':
            self.untouched = False                   # from here on the object may have been moved
        text = f'{state} {self.target or ""} {note}'.strip()
        self.state_pub.publish(String(data=text))
        self.get_logger().info(f'-> {text}')
        if state in ('DONE', 'FAILED') and not self.finished:
            self.stop()
            self.finished = True
            self.finish_at = time.monotonic() + 1.0        # main() stops the program after this
            if self.start_time is not None:
                sim = int(round(self.now() - self.start_time))
                wall = int(round(time.monotonic() - self.start_wall))
                self.get_logger().info(f'total runtime: {sim // 60} min {sim % 60} s '
                                       f'(simulation time; {wall // 60} min {wall % 60} s on the wall clock)')

    def set_phase(self, phase):
        self.phase = phase
        self.phase_since = self.now()

    def publish_checklist(self):
        text = ', '.join(f'{n}: {"done" if d else "to do"}' for n, d in self.checklist.items())
        self.checklist_pub.publish(String(data=text))
        self.get_logger().info(f'checklist: {text}')

    def set_claw(self, mode):
        arm, hook = CLAW_MODES[mode]
        self.claw_mode = mode
        self.arm_pub.publish(Float64MultiArray(data=[arm, arm, hook, hook]))
        self.mode_pub.publish(String(data=mode))

    def set_footprint(self, mode):
        poly = Polygon(points=[Point32(x=x, y=y) for x, y in FOOTPRINTS[mode]])
        for pub in self.footprint_pubs:
            pub.publish(poly)

    def drive(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(max(-self.max_turn, min(self.max_turn, w)))
        self.cmd_pub.publish(msg)

    def stop(self):
        self.drive(0.0, 0.0)

    def send_nav_goal(self, x, y, yaw):
        """Start a Nav2 goal; the result arrives in self.nav_result."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.nav_result = None
        self.nav_seq += 1
        seq = self.nav_seq
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_goal_response(f, seq))

    def on_goal_response(self, future, seq):
        handle = future.result()
        if seq != self.nav_seq:                       # an older goal: cancel it, ignore it
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.nav_result = -1
            return
        self.nav_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_nav_result(f, seq))

    def on_nav_result(self, future, seq):
        if seq == self.nav_seq:
            self.nav_result = future.result().status

    def cancel_nav(self):
        """Stop the current Nav2 goal (its result is then ignored)."""
        self.nav_seq += 1
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None
        self.stop()

    # ------------------------------------------------------------------ planning helpers
    def is_clear(self, x, y, radius):
        """True when the static map is free in a circle around (x, y)."""
        info = self.map_info
        r = int(math.ceil(radius / info.resolution))
        cx = int((x - info.origin.position.x) / info.resolution)
        cy = int((y - info.origin.position.y) / info.resolution)
        if cx - r < 0 or cy - r < 0 or cx + r >= info.width or cy + r >= info.height:
            return False
        patch = self.grid[cy - r:cy + r + 1, cx - r:cx + r + 1]
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        inside = xx * xx + yy * yy <= r * r
        return bool(np.all((patch[inside] >= 0) & (patch[inside] < 65)))

    def swing_is_clear(self, x, y, skip=()):
        """Room for the claw to swing at (x, y): no wall, obstacle or other object (except skip)."""
        if not self.is_clear(x, y, self.swing_clearance):
            return False
        for name, (ox, oy, _) in self.objects.items():
            if name != self.target and name not in skip and \
                    math.hypot(ox - x, oy - y) < self.swing_clearance + OBJECT_SETTINGS[name]['radius']:
                return False
        return True

    def fold_is_clear(self, pose, skip=()):
        """Room to fold the claw here: nothing in the map within reach of either hinge, and no
        other object (except skip) within swing_clearance of the robot."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for hx, hy in HINGES:
            if not self.is_clear(pose[0] + c * hx - s * hy, pose[1] + s * hx + c * hy, CLAW_REACH):
                return False
        return self.swing_is_clear(pose[0], pose[1], skip)

    def claw_sweep_clear(self, pose, start, end, avoid=(), margin=0.05):
        """True when the claw can move from one mode to the other at this pose: no map wall or
        obstacle within margin (default about 5 cm) of anything it sweeps through, and no
        (x, y, r) in avoid."""
        key = (start, end)
        if key not in self.sweeps:
            self.sweeps[key] = claw_sweep(start, end)
        return self.points_clear(pose, self.sweeps[key], avoid, margin)

    def points_clear(self, pose, pts, avoid=(), margin=0.05, avoid_margin=0.03):
        """True when none of these points (base_footprint, robot at pose) is within margin of a
        map wall or obstacle, or within avoid_margin of a (x, y, r) in avoid."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx = pose[0] + c * pts[:, 0] - s * pts[:, 1]
        wy = pose[1] + s * pts[:, 0] + c * pts[:, 1]
        info = self.map_info
        ix = ((wx - info.origin.position.x) / info.resolution).astype(int)
        iy = ((wy - info.origin.position.y) / info.resolution).astype(int)
        m = max(1, int(round(margin / info.resolution)))  # margin in cells, all round
        if ix.min() < m or iy.min() < m or ix.max() >= info.width - m or iy.max() >= info.height - m:
            return False
        for dx in range(-m, m + 1):
            for dy in range(-m, m + 1):
                if dx * dx + dy * dy > m * m:
                    continue
                cells = self.grid[iy + dy, ix + dx]
                if np.any((cells < 0) | (cells >= 65)):
                    return False
        for ox, oy, r in avoid:
            if np.min(np.hypot(wx - ox, wy - oy)) < r + avoid_margin:
                return False
        return True

    def outline(self, mode):
        if mode not in self.outlines:
            pts = outline_points(mode)
            self.outlines[mode] = np.unique(np.round(pts / 0.02), axis=0) * 0.02
        return self.outlines[mode]

    def turn_way(self, pose, yaw_to, mode, avoid):
        """Way to turn on the spot to yaw_to with the claw in this mode (+1 left, -1 right,
        shorter way first) so the robot's whole outline touches nothing, or None."""
        base = self.outline(mode)
        first = 1 if angle_diff(yaw_to, pose[2]) >= 0 else -1
        for way in (first, -first):
            total = angle_diff(yaw_to, pose[2])
            if way > 0 and total < 0:
                total += 2.0 * math.pi
            elif way < 0 and total > 0:
                total -= 2.0 * math.pi
            n = max(1, int(abs(total) / math.radians(4.0)) + 1)
            pts = []
            for k in range(n + 1):
                c, s = math.cos(total * k / n), math.sin(total * k / n)
                pts.append(np.column_stack((c * base[:, 0] - s * base[:, 1], s * base[:, 0] + c * base[:, 1])))
            if self.points_clear(pose, np.vstack(pts), avoid, self.open_margin, 0.08):
                return way
        return None

    def drive_clear(self, a, b, mode, avoid):
        """Driving straight from a to b, facing b, with the claw in this mode touches nothing."""
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        base = self.outline(mode)
        n = int(length / 0.05) + 1
        pts = np.vstack([base + (length * k / n, 0.0) for k in range(n + 1)])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        return self.points_clear((a[0], a[1], yaw), pts, avoid, self.open_margin, 0.08)

    def open_travel(self, pose, goals, mode, avoid):
        """The cheapest way to one of the goals (x, y, yaw) with the claw open in this mode, as
        straight drives with turns on the spot between them: turn to face the goal, drive
        straight, turn to yaw; if no goal can be reached like that, the same through one
        waypoint where the robot has room to turn right round (room_to_turn). Every turn and
        drive must miss the map's walls and pillars (open_margin) and every (x, y, r) in avoid.
        Returns {'goal', 'legs': [(x, y, heading, turn way)], 'turn2', 'length'} or None."""
        def cost(g):
            d = math.hypot(g[0] - pose[0], g[1] - pose[1])
            h = math.atan2(g[1] - pose[1], g[0] - pose[0]) if d >= 0.05 else pose[2]
            return d + 0.3 * (abs(angle_diff(h, pose[2])) + abs(angle_diff(g[2], h)))
        goals = sorted(goals, key=cost)
        for g in goals:                               # one straight drive
            d = math.hypot(g[0] - pose[0], g[1] - pose[1])
            if d < 0.05:
                way = self.turn_way(pose, g[2], mode, avoid)
                if way is not None:
                    return {'goal': g, 'legs': [], 'turn2': way, 'length': 0.0}
                continue
            h = math.atan2(g[1] - pose[1], g[0] - pose[0])
            way1 = self.turn_way(pose, h, mode, avoid)
            if way1 is None or not self.drive_clear(pose, g, mode, avoid):
                continue
            way2 = self.turn_way((g[0], g[1], h), g[2], mode, avoid)
            if way2 is not None:
                return {'goal': g, 'legs': [(g[0], g[1], h, way1)], 'turn2': way2, 'length': d}
        # two straight drives through a waypoint with room to turn right round
        started = time.monotonic()
        reach = []
        for w in self.turn_spots():
            if any(math.hypot(w[0] - ox, w[1] - oy) < 0.84 + self.open_margin + r for ox, oy, r in avoid):
                continue
            d1 = math.hypot(w[0] - pose[0], w[1] - pose[1])
            if d1 < 0.3:
                continue
            h1 = math.atan2(w[1] - pose[1], w[0] - pose[0])
            way1 = self.turn_way(pose, h1, mode, avoid)
            if way1 is not None and self.drive_clear(pose, w, mode, avoid):
                reach.append((w, h1, way1, d1))
        pairs = sorted(((r, g) for r in reach for g in goals[:40]),
                       key=lambda rg: rg[0][3] + math.hypot(rg[1][0] - rg[0][0][0], rg[1][1] - rg[0][0][1]))
        for (w, h1, way1, d1), g in pairs:
            if time.monotonic() - started > 3.0:
                break
            d2 = math.hypot(g[0] - w[0], g[1] - w[1])
            if d2 < 0.05 or not self.drive_clear(w, g, mode, avoid):
                continue
            h2 = math.atan2(g[1] - w[1], g[0] - w[0])
            way3 = self.turn_way((g[0], g[1], h2), g[2], mode, avoid)
            if way3 is None:
                continue
            way2 = 1 if angle_diff(h2, h1) >= 0 else -1    # room to turn right round there
            return {'goal': g, 'legs': [(w[0], w[1], h1, way1), (g[0], g[1], h2, way2)],
                    'turn2': way3, 'length': d1 + d2}
        return None

    def turn_spots(self):
        """Points every 0.25 m (outside the bay) where the map leaves room to turn right round
        with the claw open: possible waypoints for open-claw drives."""
        if getattr(self, 'spots', None) is None:
            info = self.map_info
            x0, y0, res = info.origin.position.x, info.origin.position.y, info.resolution
            reach = 0.84 + self.open_margin
            self.spots = [(x, y) for x in np.arange(x0 + 0.125, x0 + info.width * res, 0.25)
                          for y in np.arange(y0 + 0.125, y0 + info.height * res, 0.25)
                          if self.clear(x, y, reach + 0.03)
                          and not (self.bay_frame((x, y))[0] > -0.1 and abs(self.bay_frame((x, y))[1]) < 0.8)]
        return self.spots

    def undelivered(self, skip=None):
        """(x, y, radius) of the objects still on the checklist, except skip."""
        return [(ox, oy, OBJECT_SETTINGS[n]['radius']) for n, (ox, oy, _) in self.objects.items()
                if n != skip and not self.checklist.get(n, False)]

    def room_to_turn(self, pose):
        """Room to turn right round with the claw open (0.84 m reach): nothing in the map within
        open_margin of that circle, and no object still to deliver in it."""
        reach = 0.84 + self.open_margin
        return self.is_clear(pose[0], pose[1], reach) and all(
            math.hypot(ox - pose[0], oy - pose[1]) >= reach + r for ox, oy, r in self.undelivered())

    def open_goals_small(self, obj):
        """Points facing the small object where the robot can stop with the claw open and drive
        straight in to it (line_in_clear): all round it, stage_distance to open_max_distance."""
        goals = []
        for k in range(32):
            a = k * math.pi / 16
            for d in np.arange(self.stage_distance, self.open_max + 0.01, 0.1):
                o = (obj[0] + d * math.cos(a), obj[1] + d * math.sin(a), a + math.pi)
                if self.is_clear(o[0], o[1], 0.32) and self.line_in_clear(obj, o):
                    goals.append(o)
        return goals

    def open_goals_ball(self, leg):
        """Points behind the sphere on its route's first heading, where the robot can stop with
        the claw open and drive straight in to it (as stage_for, without the unfolding)."""
        bx, by, h0 = leg['path'][0][0], leg['path'][0][1], leg['path'][0][2]
        touch = (bx - self.ball_contact * math.cos(h0), by - self.ball_contact * math.sin(h0))
        others = self.others_to_deliver()
        goals = []
        for back in np.arange(self.ball_stage, self.ball_stage + 0.91, 0.1):
            sx, sy = bx - back * math.cos(h0), by - back * math.sin(h0)
            if self.is_clear(sx, sy, 0.32) and self.corridor_clear((sx, sy), touch, 0.40, False) and all(
                    self.segment_dist((sx, sy), touch, (ox, oy)) >= r + 0.40 for ox, oy, r in others):
                goals.append((sx, sy, h0))
        return goals

    def corridor_clear(self, a, b, half, final):
        """The straight strip from a to b, half wide, is free in the map; on the last push the
        part past 0.25 m before the opening is not checked (that is the bay itself)."""
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        for k in range(int(length / 0.1) + 1):
            t = k * 0.1 / max(length, 1e-6)
            x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            if final and self.bay_frame((x, y))[0] > -0.25:
                continue
            if not self.is_clear(x, y, half):
                return False
        return True

    def ball_leg(self, start, end, final=False):
        """One straight push of the sphere from start to end, if the robot can do it: a staging
        point behind the sphere on the line where the claw can open, and room along the line for
        the sphere (0.30 m radius) and the robot with its open claw (0.37 m half width)."""
        length = math.hypot(end[0] - start[0], end[1] - start[1])
        if length < 0.1:
            return None
        ux, uy = (end[0] - start[0]) / length, (end[1] - start[1]) / length
        yaw = math.atan2(uy, ux)
        others = [(ox, oy, OBJECT_SETTINGS[n]['radius']) for n, (ox, oy, _) in self.objects.items()
                  if n != self.target and not self.checklist.get(n, False)]
        for back in (self.ball_stage, self.ball_stage + 0.25):
            sx, sy = start[0] - ux * back, start[1] - uy * back
            if self.is_clear(sx, sy, 0.32) and self.claw_sweep_clear(
                    (sx, sy, yaw), 'FOLDED', 'OPEN_LARGE', [(start[0], start[1], 0.30)] + others):
                break
        else:
            return None
        robot_end = (end[0] - ux * self.ball_contact, end[1] - uy * self.ball_contact)
        if not (self.corridor_clear((sx, sy), robot_end, 0.40, final)
                and self.corridor_clear(start, end, 0.33, final)):
            return None
        for ox, oy, r in others:                        # an object still to deliver in the way
            t = max(0.0, min(1.0, ((ox - sx) * ux + (oy - sy) * uy) / (length + back)))
            if math.hypot(sx + ux * t * (length + back) - ox, sy + uy * t * (length + back) - oy) < 0.40 + r:
                return None
        return {'start': start, 'end': end, 'final': final, 'stage': (sx, sy, yaw)}

    def clear(self, x, y, r):
        """True when nothing in the map is within r of (x, y) (distance map, fast)."""
        info = self.map_info
        ix = int((x - info.origin.position.x) / info.resolution)
        iy = int((y - info.origin.position.y) / info.resolution)
        if ix < 0 or iy < 0 or ix >= info.width or iy >= info.height:
            return False
        return bool(self.free_dist[iy, ix] >= r + info.resolution / 2)

    def route_path(self, start, end, arc=None):
        """Samples (x, y, heading, curvature) every 5 cm along a route for the sphere's centre:
        straight from start, optionally round arc = (centre, radius, start angle, sweep, turn
        direction), then straight to end."""
        pts = []

        def line(a, b):
            n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
            h = math.atan2(b[1] - a[1], b[0] - a[0])
            pts.extend((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, h, 0.0) for k in range(n))
        if arc is None:
            line(start, end)
        else:
            (cx, cy), r, phi, sweep, turn = arc
            q = (cx + r * math.cos(phi), cy + r * math.sin(phi))
            if math.hypot(q[0] - start[0], q[1] - start[1]) > 0.01:
                line(start, q)
            n = max(1, int(r * sweep / 0.05))
            for k in range(n):
                a = phi + turn * sweep * k / n
                pts.append((cx + r * math.cos(a), cy + r * math.sin(a), a + turn * math.pi / 2, turn / r))
            a = phi + turn * sweep
            line((cx + r * math.cos(a), cy + r * math.sin(a)), end)
        pts.append((end[0], end[1], pts[-1][2], 0.0))
        return np.array(pts)

    def robot_on_route(self, x, y, h, k):
        """Robot pose that keeps the sphere's centre at (x, y) moving along heading h on a route
        of curvature k: the robot trails ball_contact behind and turns a little less."""
        yaw = h - math.copysign(math.asin(min(0.9, self.ball_contact * abs(k))), k)
        return x - self.ball_contact * math.cos(yaw), y - self.ball_contact * math.sin(yaw), yaw

    def others_to_deliver(self):
        """(x, y, radius) of the other objects still on the checklist: the route avoids them."""
        return [(ox, oy, OBJECT_SETTINGS[n]['radius']) for n, (ox, oy, _) in self.objects.items()
                if n != self.target and not self.checklist.get(n, False)]

    def sample_clear(self, x, y, h, k, others):
        """The sphere at (x, y) moving along heading h on a route of curvature k, and the robot
        pushing it, touch nothing: no map obstacle within 0.33 m of the sphere, 0.30 m of the
        robot centre or 4 cm of the claw's corners and the robot's back corners."""
        if not self.clear(x, y, 0.33):
            return False
        rx, ry, yaw = self.robot_on_route(x, y, h, k)
        if not self.clear(rx, ry, 0.30):
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        for fx, fy in ROUTE_CORNERS:
            if not self.clear(rx + c * fx - s * fy, ry + s * fx + c * fy, 0.04):
                return False
        return all(math.hypot(x - ox, y - oy) >= 0.40 + r for ox, oy, r in others)

    def stage_for(self, bx, by, h0, others):
        """Staging point behind the sphere for a route starting along h0: room for the robot and
        for the claw to open, and a clear run in to the sphere. None if there is none."""
        for back in (self.ball_stage, self.ball_stage + 0.25, self.ball_stage + 0.5):
            sx, sy = bx - back * math.cos(h0), by - back * math.sin(h0)
            if self.is_clear(sx, sy, 0.32) and self.open_space_clear(
                    (sx, sy, h0), [(bx, by, 0.30)] + others, 'FOLDED', 'OPEN_LARGE'):
                break
        else:
            return None
        touch = (bx - self.ball_contact * math.cos(h0), by - self.ball_contact * math.sin(h0))
        if not self.corridor_clear((sx, sy), touch, 0.40, False):
            return None
        return (sx, sy, h0)

    def route_stage(self, path, final):
        """Staging point for a route, if the robot can push the sphere along all of it (see
        stage_for and sample_clear). On a route into the bay the part past 0.25 m before the
        opening is the bay itself, which is not checked."""
        others = self.others_to_deliver()
        stage = self.stage_for(path[0][0], path[0][1], path[0][2], others)
        if stage is None:
            return None
        for x, y, h, k in path[::2]:
            if final and self.bay_frame((x, y))[0] > -0.25:
                continue
            if not self.sample_clear(x, y, h, k, others):
                return None
        return stage

    def curved_route(self, ball):
        """The shortest route the sphere can be pushed along from where it lies into the bay:
        straight in if it is lined up within 10 deg, otherwise straight, a curve that joins the
        bay's centre line at least ball_entry before the opening, then straight in."""
        target = self.bay_point(self.ball_in_depth, 0.0)
        yaw = self.bay[2]
        nx, ny = -math.sin(yaw), math.cos(yaw)              # left of the way in
        options = []
        depth, left = self.bay_frame(ball)
        if depth <= -0.5 and abs(math.atan2(left, self.ball_in_depth - depth)) <= math.radians(10):
            options.append((math.hypot(target[0] - ball[0], target[1] - ball[1]), None))
        for r in self.ball_radii:
            for turn in (1.0, -1.0):                        # 1: curve to the left, -1: to the right
                for a in np.arange(-self.ball_entry, -3.01, -0.1):
                    ax, ay = self.bay_point(a, 0.0)
                    cx, cy = ax + turn * r * nx, ay + turn * r * ny
                    d = math.hypot(ball[0] - cx, ball[1] - cy)
                    if d <= r + 0.05:
                        continue
                    beta, delta = math.atan2(ball[1] - cy, ball[0] - cx), math.acos(r / d)
                    for phi in (beta + delta, beta - delta):   # the tangent point that runs our way
                        qx, qy = cx + r * math.cos(phi), cy + r * math.sin(phi)
                        tx, ty = -turn * math.sin(phi), turn * math.cos(phi)
                        if tx * (qx - ball[0]) + ty * (qy - ball[1]) > 0:
                            break
                    sweep = (turn * (math.atan2(ay - cy, ax - cx) - phi)) % (2 * math.pi)
                    if sweep > math.radians(200):
                        continue
                    length = math.hypot(qx - ball[0], qy - ball[1]) + r * sweep + self.ball_in_depth - a
                    options.append((length, ((cx, cy), r, phi, sweep, turn)))
        for length, arc in sorted(options, key=lambda o: o[0]):
            path = self.route_path(ball, target, arc)
            stage = self.route_stage(path, final=True)
            if stage:
                return {'start': ball, 'end': target, 'final': True, 'stage': stage, 'path': path,
                        'length': length}
        return None

    def search_route(self, ball, limit=20000):
        """Search (hybrid A*) for a route made of 0.39 m pieces, each straight or a 22.5 deg curve
        of radius ball_turn_radii[0], from the sphere to the bay's centre line, then straight in.
        Used when one curve is not enough (the sphere beside or behind the bay, or behind an
        obstacle). Positions are kept exactly; only the closed set is on a 0.1 m / 22.5 deg grid."""
        r = self.ball_radii[0]
        step_a = math.pi / 8
        step = r * step_a
        yaw0 = self.bay[2]
        target = self.bay_point(self.ball_in_depth, 0.0)
        aim = self.bay_point(-1.2, 0.0)
        others = self.others_to_deliver()
        pieces = []
        for turn in (0.0, 1.0, -1.0):
            samples = []
            for k in range(1, 5):
                length = step * k / 4
                if turn == 0.0:
                    samples.append((length, 0.0, 0.0, 0.0))
                else:
                    a = length / r
                    samples.append((r * math.sin(a), turn * r * (1 - math.cos(a)), turn * a, turn / r))
            pieces.append((turn, samples))

        def key(x, y, h):
            return int(round(x / 0.1)), int(round(y / 0.1)), int(round(h / step_a)) % 16
        nodes = []                                   # (x, y, h, parent, samples of the piece)
        heap = []
        for i in range(16):
            h = angle_diff(i * step_a, 0.0)
            if self.stage_for(ball[0], ball[1], h, others):
                nodes.append((ball[0], ball[1], h, -1, [(ball[0], ball[1], h, 0.0)]))
                heapq.heappush(heap, (math.hypot(aim[0] - ball[0], aim[1] - ball[1]), 0.0, len(nodes) - 1))
        closed = set()
        while heap and len(closed) < limit:
            _, g, n = heapq.heappop(heap)
            x, y, h = nodes[n][:3]
            kk = key(x, y, h)
            if kk in closed:
                continue
            closed.add(kk)
            depth, left = self.bay_frame((x, y))
            if (abs(angle_diff(h, yaw0)) < 0.01 and depth <= -self.ball_entry
                    and abs(math.atan2(left, self.ball_in_depth - depth)) <= math.radians(8)):
                tail = self.route_path((x, y), target)
                if all(self.bay_frame((px, py))[0] > -0.25 or self.sample_clear(px, py, ph, pk, others)
                       for px, py, ph, pk in tail[::2]):
                    pts = []
                    while n >= 0:
                        pts = list(nodes[n][4]) + pts
                        n = nodes[n][3]
                    leg = self.resample(pts + [tuple(p) for p in tail[1:]])
                    if leg:
                        return leg
            c, s = math.cos(h), math.sin(h)
            for turn, samples in pieces:
                piece = []
                for lx, ly, dh, k in samples:
                    px, py, ph = x + c * lx - s * ly, y + s * lx + c * ly, angle_diff(h + dh, 0.0)
                    if not self.sample_clear(px, py, ph, k, others):
                        break
                    piece.append((px, py, ph, k))
                else:
                    nx, ny, nh = piece[-1][:3]
                    if key(nx, ny, nh) in closed:
                        continue
                    g2 = g + step * (1.15 if turn else 1.0)
                    f = g2 + 1.2 * (math.hypot(aim[0] - nx, aim[1] - ny) + 0.3 * abs(angle_diff(nh, yaw0)))
                    nodes.append((nx, ny, nh, n, piece))
                    heapq.heappush(heap, (f, g2, len(nodes) - 1))
        return None

    def resample(self, pts):
        """Route points (x, y, heading, curvature) -> samples every 5 cm, as a leg for PUSH_BALL."""
        out = [pts[0]]
        for p in pts[1:]:
            d = math.hypot(p[0] - out[-1][0], p[1] - out[-1][1])
            if d < 0.045:
                continue
            n = max(1, int(round(d / 0.05)))
            a = out[-1]
            for k in range(1, n + 1):
                out.append((a[0] + (p[0] - a[0]) * k / n, a[1] + (p[1] - a[1]) * k / n, p[2], p[3]))
        path = np.array(out)
        stage = self.route_stage(path, final=True)
        if stage is None:
            return None
        return {'start': tuple(path[0][:2]), 'end': tuple(path[-1][:2]), 'final': True, 'stage': stage,
                'path': path, 'length': 0.05 * (len(path) - 1)}

    def ball_route_leg(self, ball):
        """What to do with the sphere: 'in' if it is already in the bay, a route into the bay,
        or (fallback) one straight push to the nearest open spot from which a route fits."""
        depth, left = self.bay_frame(ball)
        if self.ball_done_depth <= depth <= self.bay_depth - 0.30 and abs(left) <= self.bay_width / 2 - 0.30:
            return 'in'
        route = self.curved_route(ball) or self.search_route(ball)
        if route:
            return route
        spots = []
        for dist in np.arange(0.5, 3.01, 0.25):
            for k in range(16):
                a = k * math.pi / 8
                w = (ball[0] + dist * math.cos(a), ball[1] + dist * math.sin(a))
                if self.clear(w[0], w[1], 0.60):
                    spots.append((dist, w))
        for dist, w in spots:
            leg = self.ball_leg(ball, w)
            if leg and (self.curved_route(w) or self.search_route(w, 4000)):
                leg['path'] = self.route_path(ball, w)
                leg['length'] = dist
                return leg
        return None

    def open_space_clear(self, pose, avoid=(), start='FOLDED', end='OPEN_SMALL'):
        """Room to unfold the claw here: no map wall or pillar within 15 cm of anything the
        claw sweeps through from start to end mode (the margin used for folding: map cells
        and AMCL error), and the sweep misses every (x, y, r) in avoid."""
        return self.claw_sweep_clear(pose, start, end, avoid, margin=0.15)

    def open_plan(self, obj, pose, attempt):
        """Where to open the claw for a small object: (x, y, yaw) facing the object, or None.

        Sides are tried all round the object, 11.25 deg apart, the robot's side first. A side is
        good when the robot can drive straight in from the opening point with the claw open
        and close it round the object: the strip it covers (body and claw, 0.28 m half width,
        from the robot's back to 5 cm past the open hooks' tips) is free in the map and keeps
        clear of the other objects, and the hooks closing miss everything. The opening point is
        the nearest one on that line, from stage_distance out to open_max_distance, where the
        robot fits and the claw has room to unfold (open_space_clear, 15 cm margin). Retries take the next
        good side."""
        base = math.atan2(pose[1] - obj[1], pose[0] - obj[0])
        found = []
        for k in range(32):
            a = base + ((k + 1) // 2) * (math.pi / 16) * (1 if k % 2 else -1)   # 0, +11.25, -11.25, ...
            yaw = a + math.pi                         # robot facing the object
            for d in np.arange(self.stage_distance, self.open_max + 0.01, 0.1):
                o = (obj[0] - d * math.cos(yaw), obj[1] - d * math.sin(yaw), yaw)
                if self.open_point_clear(obj, o):
                    break
            else:
                continue
            if self.line_in_clear(obj, o):
                found.append(o)
        return found[attempt] if attempt < len(found) else None

    def other_objects(self):
        """(x, y, radius) of the other objects still to deliver: they must not be touched. The
        ones already crossed off (in the bay) may be."""
        return self.undelivered(skip=self.target)

    def open_point_clear(self, obj, o):
        """The robot fits at o and the claw has room to unfold there (15 cm margin), missing
        the object at obj and the others."""
        st = OBJECT_SETTINGS[self.target]
        return self.is_clear(o[0], o[1], 0.32) and self.open_space_clear(
            o, self.other_objects() + [(obj[0], obj[1], st['radius'])], 'FOLDED', st['open'])

    def line_in_clear(self, obj, o):
        """From o (facing the object at obj) the robot can drive straight in with the claw open
        and close it round the object: the strip it covers (0.28 m half width, from the robot's
        back to 5 cm past the open hooks' tips after the nudge) is free in the map and keeps
        clear of the other objects, and the hooks closing miss everything."""
        st = OBJECT_SETTINGS[self.target]
        others = self.other_objects()
        yaw = math.atan2(obj[1] - o[1], obj[0] - o[0])
        ux, uy = math.cos(yaw), math.sin(yaw)
        grab = st['touch_x'] + st['radius']           # robot centre to object centre when it touches the V
        g = (obj[0] - grab * ux, obj[1] - grab * uy, yaw)
        if not self.claw_sweep_clear(g, st['open'], st['hold'], others):
            return False
        reach = 0.81 + 0.05 + self.nudge_distance    # open hooks' tips, 5 cm, and the nudge
        tip = (g[0] + reach * ux, g[1] + reach * uy)
        back = (o[0] - 0.18 * ux, o[1] - 0.18 * uy)
        if not self.corridor_clear(back, tip, 0.28, False):
            return False
        return all(self.segment_dist(back, tip, (ox, oy)) >= r + 0.28 for ox, oy, r in others)

    @staticmethod
    def segment_dist(a, b, p):
        """Distance from point p to the segment a-b."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / max(dx * dx + dy * dy, 1e-9)))
        return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])

    # ------------------------------------------------------------------ state machine
    def step(self):
        """Called at 10 Hz: run the current state."""
        pose = self.robot_pose()
        if pose is None and self.state != 'WAIT':
            return
        elapsed = self.now() - self.state_since
        getattr(self, 'state_' + self.state.lower())(pose, elapsed)

    def state_wait(self, pose, elapsed):
        if pose is None or self.bay is None or not self.nav.server_is_ready():
            return
        self.home = pose                                # remember the start, to drive back at the end
        self.start_time, self.start_wall = self.now(), time.monotonic()
        self.get_logger().info(f'start pose ({pose[0]:.2f}, {pose[1]:.2f}, '
                               f'{math.degrees(pose[2]):.0f} deg) remembered: back here when done')
        self.set_claw('FOLDED')
        self.set_footprint('FOLDED')
        self.publish_checklist()
        self.start_scout('looking for all the objects first')

    def next_object(self):
        """The first object on the checklist that is not done yet."""
        remaining = [n for n in self.order if not self.checklist[n]]
        if not remaining:
            self.target = None
            self.go_home()
            return
        self.target = remaining[0]
        self.stage_tries = 0
        self.restages = 0
        self.faced = False
        self.untouched = True
        self.start_find()

    def start_find(self):
        """Go for the target: straight to its opening point when it was seen just now or its
        position is known (from scouting; AIM checks it is still there), for the large sphere
        first to a viewpoint near it (GO_LOOK); otherwise look round here (FIND)."""
        if self.fresh(self.target):
            self.start_stage()
            return
        is_open = self.claw_mode != 'FOLDED'
        pushed = OBJECT_SETTINGS[self.target]['pushed']
        known = self.objects.get(self.target)
        if known is not None and pushed and self.untouched and self.tried.get(self.target) != known[2]:
            self.tried[self.target] = known[2]       # first approach: it lies where it was seen,
            self.plan_ball_stage((known[0], known[1]))   # no turning to it or watching (AIM checks)
            return
        if known is not None and pushed and is_open and not self.faced:
            self.start_face(known)                   # turn the camera to it, claw open
            return
        if known is not None and self.tried.get(self.target) != known[2]:
            self.tried[self.target] = known[2]       # go for this sighting once
            if pushed and is_open:
                self.fold_first('the sphere cannot be seen from here', lambda: self.go_look(known))
            elif pushed:
                self.go_look(known)
            else:
                self.start_stage()
            return
        if is_open:                                  # looking round turns on the spot: fold first
            self.fold_first(f'{self.target} not seen', self.start_find)
            return
        self.turned, self.last_yaw = 0.0, None
        self.set_state('FIND')
        self.set_phase('look')

    def start_face(self, obj):
        """Turn on the spot (claw open) to face where the object was seen, then watch it."""
        self.faced = True
        pose = self.robot_pose()
        yaw = math.atan2(obj[1] - pose[1], obj[0] - pose[0])
        avoid = self.undelivered(skip=self.target) + [(obj[0], obj[1], OBJECT_SETTINGS[self.target]['radius'])]
        way = self.turn_way(pose, yaw, self.claw_mode, avoid)
        if way is None:
            self.fold_first('no room to turn to the sphere with the claw open', self.start_find)
            return
        self.travel = {'goal': (pose[0], pose[1], yaw), 'legs': [], 'turn2': way}
        self.set_state('FACE', f'turning to where it was seen ({obj[0]:.2f}, {obj[1]:.2f})')

    def state_face(self, pose, elapsed):
        if self.turn_step(pose, self.travel['goal'][2], self.travel['turn2']) or elapsed > 25.0:
            self.stop()
            x, y, _ = self.objects[self.target]
            self.start_ball_stage((x, y))

    def turn_step(self, pose, yaw, way):
        """Turn on the spot towards yaw, only in the checked direction way. True when facing it."""
        err = angle_diff(yaw, pose[2])
        if abs(err) < 0.03:
            self.stop()
            return True
        if err * way > 0:
            self.drive(0.0, way * min(self.max_turn, 1.5 * abs(err) + 0.05))
        else:                                        # the long way round: keep turning that way
            self.drive(0.0, way * self.max_turn)
        return False

    def fold_first(self, why, then):
        """Fallback: fold the claw (reversing first if there is no room), then go on folded."""
        self.get_logger().warn(f'{why}: folding the claw and going the folded way')
        self.stop()
        self.after_fold = then
        self.move_start = None
        self.set_state('FOLD_FIRST', why)

    def state_fold_first(self, pose, elapsed):
        if self.phase is None:
            delivered = [n for n, done in self.checklist.items() if done]
            if self.move_start is None:
                self.move_start = pose[:2]
            if self.fold_is_clear(pose, delivered):
                self.stop()
                self.set_claw('FOLDED')
                self.set_footprint('FOLDED')
                self.set_phase('folding')
            elif self.travelled(pose) > 1.0:
                self.stop()
                self.set_state('FAILED', 'no room to fold the claw after backing away 1 m')
            elif len(self.scan_points(BEHIND)[0]) > 0:
                self.stop()
                self.set_state('FAILED', 'something behind the robot, and no room to fold the claw here')
            else:
                self.drive(-0.08, 0.0)
        elif self.now() - self.phase_since >= self.claw_wait:
            self.set_footprint('FOLDED')
            self.after_fold()

    def go_look(self, obj):
        """Nav2 to a point 1.4 m from where the object was seen, facing it, then look (FIND)."""
        pose = self.robot_pose()
        base = math.atan2(pose[1] - obj[1], pose[0] - obj[0])
        for off in (0.0, 0.5, -0.5, 1.0, -1.0, 1.6, -1.6, 2.3, -2.3, math.pi):
            a = base + off
            x, y = obj[0] + 1.4 * math.cos(a), obj[1] + 1.4 * math.sin(a)
            if self.is_clear(x, y, 0.45):
                self.send_nav_goal(x, y, a + math.pi)
                self.set_state('GO_LOOK', f'to ({x:.2f}, {y:.2f}), 1.4 m from where it was seen')
                return
        self.turned, self.last_yaw = 0.0, None   # nowhere clear near it: look from here
        self.set_state('FIND')
        self.set_phase('look')

    def state_go_look(self, pose, elapsed):
        if self.nav_result is None and elapsed < 90.0:
            return
        if self.nav_result != NAV_STATUS_SUCCEEDED:
            self.cancel_nav()
            self.get_logger().warn(f'Nav2 did not reach the viewpoint (status {self.nav_result}): looking from here')
        self.turned, self.last_yaw = 0.0, None
        self.set_state('FIND')
        self.set_phase('look')

    def look_round(self, pose):
        """One step of looking round on the spot: stand still find_look, turn find_step,
        repeat. True once a full turn has been looked at."""
        if self.phase == 'look':
            self.stop()
            if self.now() - self.phase_since >= self.find_look:
                if self.turned > 2.0 * math.pi:
                    return True
                self.last_yaw = pose[2]
                self.step_turned = 0.0
                self.set_phase('turn')
            return False
        change = abs(angle_diff(pose[2], self.last_yaw))
        self.last_yaw = pose[2]
        self.turned += change
        self.step_turned += change
        if self.step_turned >= self.find_step:
            self.stop()
            self.set_phase('look')
        else:
            self.drive(0.0, self.find_turn)
        return False

    # ------------------------------------------------------------------ scouting
    def plan_lookouts(self, start):
        """Lookout points, in visiting order, that together see the arena floor.

        The floor is sampled every 0.25 m (free in the map, outside the bay). A lookout sees a
        floor point within scout_range when the straight line to it crosses no wall or pillar
        in the map. Starting from what the start point sees, points of a 0.5 m grid where the
        robot fits with room to spare are added greedily, each time the one that sees the most
        floor not seen yet, until scout_coverage of the floor is seen (or scout_max_points);
        then they are put in nearest-first order from the start."""
        info = self.map_info
        x0, y0, res = info.origin.position.x, info.origin.position.y, info.resolution
        blocked = (self.grid < 0) | (self.grid >= 65)

        def grid_points(step, room):
            xs = np.arange(x0 + step / 2, x0 + info.width * res, step)
            ys = np.arange(y0 + step / 2, y0 + info.height * res, step)
            pts = [(x, y) for x in xs for y in ys if self.clear(x, y, room)]
            if self.bay is not None:
                pts = [p for p in pts if not (self.bay_frame(p)[0] > -0.1 and abs(self.bay_frame(p)[1]) < 0.7)]
            return np.array(pts)
        floor = grid_points(0.25, 0.12)
        spots = grid_points(0.5, 0.45)

        def seen_from(c):
            d = np.hypot(floor[:, 0] - c[0], floor[:, 1] - c[1])
            near = np.nonzero(d <= self.scout_range)[0]
            t = np.linspace(0.0, 1.0, 40)[None, :, None]
            line = c[None, None, :] + t * (floor[near][:, None, :] - c[None, None, :])
            ix = ((line[..., 0] - x0) / res).astype(int)
            iy = ((line[..., 1] - y0) / res).astype(int)
            ok = ~blocked[iy, ix].any(axis=1)
            out = np.zeros(len(floor), bool)
            out[near[ok]] = True
            return out
        seen = seen_from(np.array(start[:2]))
        views = [seen_from(c) for c in spots]
        chosen = []
        while seen.mean() < self.scout_coverage and len(chosen) < self.scout_max:
            gains = [int((v & ~seen).sum()) for v in views]
            best = int(np.argmax(gains))
            if gains[best] < 0.01 * len(floor):
                break
            chosen.append(tuple(spots[best]))
            seen |= views[best]
        order, here = [], start[:2]
        while chosen:
            nxt = min(chosen, key=lambda c: math.hypot(c[0] - here[0], c[1] - here[1]))
            chosen.remove(nxt)
            order.append(nxt)
            here = nxt
        self.get_logger().info(f'{len(order)} lookout points, seeing {seen.mean() * 100:.0f}% of the floor '
                               f'within {self.scout_range:.1f} m')
        return order

    def found(self, name):
        """The object has been seen (since scouting for it again started, if it was)."""
        return name in self.objects and self.objects[name][2] > self.scout_for.get(name, -1.0)

    def unseen(self):
        return [n for n in self.order if not self.checklist[n] and not self.found(n)]

    def start_scout(self, why, again=None):
        """Scout for the objects not seen yet (again: one object to find anew), LiDAR first."""
        if again is not None:
            self.scout_for[again] = self.now()
            self.rescouted.add(again)
        self.target = None
        self.lookouts = []           # planned only if the LiDAR shows nothing new
        self.scout_i = -1
        self.candidate = None
        self.set_state('SCOUT', f'{why}: {", ".join(self.unseen())} not seen yet')
        self.set_phase('settle')

    def candidates(self):
        """LiDAR objects not named yet, not ignored and not where a named object is. One whose
        centre is within 0.25 m of a wall or pillar in the map is the edge of that wall or
        pillar (the world's spawn rules keep the objects at least 0.45 m from the pillars)."""
        named = [self.objects[n][:2] for n in self.objects if self.found(n)]
        return [(x, y) for x, y in self.unknown
                if self.clear(x, y, 0.25)
                and all(math.hypot(x - a, y - b) > 0.4 for a, b in self.ignored)
                and all(math.hypot(x - a, y - b) > 0.3 for a, b in named)]

    def candidate_named(self):
        """The camera has named the LiDAR object being looked at."""
        c = self.candidate
        return any(self.found(n) and math.hypot(self.objects[n][0] - c[0], self.objects[n][1] - c[1]) < 0.45
                   for n in self.objects)

    def pick_candidate(self, pose):
        """Look at the nearest LiDAR object not named yet; none left: the next lookout point."""
        cands = self.candidates()
        if cands:
            self.candidate = min(cands, key=lambda c: math.hypot(c[0] - pose[0], c[1] - pose[1]))
            self.near_tried = False
            d = math.hypot(self.candidate[0] - pose[0], self.candidate[1] - pose[1])
            self.get_logger().info(f'LiDAR sees something not in the map at ({self.candidate[0]:.2f}, '
                                   f'{self.candidate[1]:.2f}), {d:.1f} m away: turning the camera to it')
            self.set_phase('face')
            return
        if not self.lookouts and self.scout_i < 0:
            self.lookouts = self.plan_lookouts(pose)
            self.publish_lookouts()
            self.get_logger().info(f'the LiDAR shows nothing else, still missing: {", ".join(self.unseen())}: '
                                   f'driving to lookout points')
        self.scout_i += 1
        if self.scout_i >= len(self.lookouts):
            self.finish_scout()
            return
        x, y = self.lookouts[self.scout_i]
        self.get_logger().info(f'lookout {self.scout_i + 1} of {len(self.lookouts)}: ({x:.2f}, {y:.2f})')
        self.send_nav_goal(x, y, math.atan2(y - pose[1], x - pose[0]))
        self.set_phase('drive')

    def view_point(self, obj, pose, dist):
        """A clear point dist from obj, facing it, on the robot's side first; or None."""
        base = math.atan2(pose[1] - obj[1], pose[0] - obj[0])
        for off in (0.0, 0.5, -0.5, 1.0, -1.0, 1.6, -1.6, 2.3, -2.3, math.pi):
            a = base + off
            x, y = obj[0] + dist * math.cos(a), obj[1] + dist * math.sin(a)
            if self.is_clear(x, y, 0.45):
                return x, y, a + math.pi
        return None

    def state_scout(self, pose, elapsed):
        if not self.unseen():
            if self.phase in ('drive', 'go_near'):
                self.cancel_nav()
            self.finish_scout()
            return
        if self.phase == 'settle':                   # stand still: the LiDAR tracks confirm
            self.stop()
            if self.now() - self.phase_since >= self.scout_settle:
                self.pick_candidate(pose)
            return
        if self.phase == 'drive':                    # to a lookout point
            if self.candidates():
                self.cancel_nav()
                self.get_logger().info('the LiDAR shows something new: stopping to look at it')
                self.set_phase('settle')
                return
            if self.nav_result is None and self.now() - self.phase_since < 90.0:
                return
            if self.nav_result != NAV_STATUS_SUCCEEDED:
                self.cancel_nav()
                self.get_logger().warn(f'Nav2 did not reach lookout {self.scout_i + 1} '
                                       f'(status {self.nav_result}): looking from here')
            self.set_phase('settle')
            return
        if self.candidate_named():
            if self.phase == 'go_near':
                self.cancel_nav()
            self.stop()
            self.pick_candidate(pose)
            return
        near = [c for c in self.unknown if math.hypot(c[0] - self.candidate[0], c[1] - self.candidate[1]) < 0.4]
        if near:                                     # follow the LiDAR's latest estimate
            self.candidate = min(near, key=lambda c: math.hypot(c[0] - self.candidate[0], c[1] - self.candidate[1]))
        cx, cy = self.candidate
        dist = math.hypot(cx - pose[0], cy - pose[1])
        if self.phase == 'face':
            err = angle_diff(math.atan2(cy - pose[1], cx - pose[0]), pose[2])
            if abs(err) > self.aim_tolerance and self.now() - self.phase_since < 20.0:
                self.drive(0.0, 1.5 * err)           # claw folded: turning on the spot is safe
                return
            self.stop()
            self.set_phase('look')
            return
        if self.phase == 'look':
            self.stop()
            if self.now() - self.phase_since < self.scout_look:
                return
            if dist <= self.scout_name_range or self.near_tried:
                self.ignored.append(self.candidate)
                self.get_logger().warn(f'the camera does not name the LiDAR object at ({cx:.2f}, {cy:.2f}) '
                                       f'from {dist:.1f} m: not one of the objects, ignored')
                self.pick_candidate(pose)
                return
            goal = self.view_point(self.candidate, pose, 1.4)
            self.near_tried = True
            if goal is None:
                self.set_phase('look')               # nowhere clear near it: one more look, then ignore
                return
            self.get_logger().info(f'too far for the camera ({dist:.1f} m): Nav2 to 1.4 m from it')
            self.send_nav_goal(*goal)
            self.set_phase('go_near')
            return
        if self.phase == 'go_near':
            if self.nav_result is None and self.now() - self.phase_since < 90.0:
                return
            if self.nav_result != NAV_STATUS_SUCCEEDED:
                self.cancel_nav()
                self.get_logger().warn(f'Nav2 did not get near the LiDAR object (status {self.nav_result})')
            self.set_phase('face')

    def finish_scout(self):
        seen = ', '.join(f'{n} ({self.objects[n][0]:.2f}, {self.objects[n][1]:.2f})'
                         for n in self.order if self.found(n))
        missing = self.unseen()
        if missing:
            self.get_logger().warn(f'scouting done, not found: {", ".join(missing)}; found: {seen}')
        else:
            self.get_logger().info(f'scouting done, all found: {seen}')
        if self.scouted:
            self.next_object()          # scouting again mid-mission: straight on
            return
        self.scouted = True
        self.start_open_home()

    def start_open_home(self):
        """Back to the start (open space) to open the claw there, if scouting moved the robot."""
        pose = self.robot_pose()
        if math.hypot(pose[0] - self.home[0], pose[1] - self.home[1]) > 0.15:
            self.send_nav_goal(*self.home)
            self.set_state('GO_HOME_OPEN', 'back to the start to open the claw there')
        else:
            self.open_at_home(pose)

    def state_go_home_open(self, pose, elapsed):
        if self.nav_result is None and elapsed < 120.0:
            return
        if self.nav_result != NAV_STATUS_SUCCEEDED:
            self.cancel_nav()
            self.get_logger().warn(f'Nav2 did not get back to the start (status {self.nav_result}): opening here')
        self.open_at_home(pose)

    def open_at_home(self, pose):
        """Open the claw for the first object, if its swing misses the map and the objects."""
        remaining = [n for n in self.order if not self.checklist[n]]
        if not remaining:
            self.next_object()
            return
        mode = OBJECT_SETTINGS[remaining[0]]['open']
        if self.open_space_clear(pose, self.undelivered(), 'FOLDED', mode):
            self.set_claw(mode)
            self.set_state('OPEN_HOME', f'claw to {mode} at the start, for the {remaining[0]}')
        else:
            self.get_logger().warn('no room to open the claw here: it stays folded until the opening point')
            self.next_object()

    def state_open_home(self, pose, elapsed):
        self.stop()
        if elapsed >= self.claw_wait:
            self.next_object()

    def publish_lookouts(self):
        """The lookout points as small cyan spheres in RViz."""
        mk = Marker()
        mk.header.frame_id = self.map_frame
        mk.ns, mk.id, mk.type = 'lookouts', 0, Marker.SPHERE_LIST
        mk.points = [Point(x=float(x), y=float(y), z=0.05) for x, y in self.lookouts]
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = 0.15
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.0, 0.8, 0.9, 1.0
        self.marker_pub.publish(MarkerArray(markers=[mk]))

    def state_find(self, pose, elapsed):
        """Turn 45 deg, stop and look, repeat; the detector only measures while (nearly) still.
        Not seen after a full turn: scout for it again (once), then FAILED."""
        if self.phase == 'look' and self.fresh(self.target, since=self.phase_since):
            self.stop()
            self.start_stage()
            return
        if not self.look_round(pose):
            return
        if self.target not in self.rescouted:
            self.start_scout(f'{self.target} not seen after a full turn', again=self.target)
        else:
            self.set_state('FAILED', 'object not seen after a full turn, also after scouting again')

    def start_stage(self):
        pose = self.robot_pose()
        x, y, _ = self.objects[self.target]
        if OBJECT_SETTINGS[self.target]['pushed']:
            self.start_ball_stage((x, y))
            return
        if self.claw_mode != 'FOLDED':
            st = OBJECT_SETTINGS[self.target]
            plan = None
            if self.claw_mode == st['open']:
                avoid = self.other_objects() + [(x, y, st['radius'])]
                plan = self.open_travel(pose, self.open_goals_small((x, y)), self.claw_mode, avoid)
            if plan is None:
                self.fold_first('no clear way to the object with the claw open', self.start_stage)
                return
            plan['object'] = (x, y)
            self.start_travel(plan)
            return
        stage = self.open_plan((x, y), pose, self.stage_tries)
        if stage is None:
            self.set_state('FAILED', 'no side of the object to drive in from with the claw open')
            return
        self.stage_object = (x, y)
        self.send_nav_goal(*stage)
        self.set_state('GO_STAGE', f'to ({stage[0]:.2f}, {stage[1]:.2f}), '
                                   f'{math.hypot(stage[0] - x, stage[1] - y):.2f} m from it')

    def start_ball_stage(self, ball):
        """Before planning a push, wait for the sphere to stop rolling (WATCH_BALL); not on the
        first approach, as nothing has touched it since it was seen."""
        self.stop()
        if self.untouched:
            self.plan_ball_stage(ball)
            return
        self.watch = (ball[0], ball[1], self.now())
        self.set_state('WATCH_BALL')

    def state_watch_ball(self, pose, elapsed):
        """Two sightings 3 s apart less than 1.5 cm apart: the sphere is still, plan the push."""
        self.stop()
        if not self.fresh(self.target):
            if self.now() - self.watch[2] > 4.0:
                self.start_find()
            return
        x, y, _ = self.objects[self.target]
        if self.now() - self.watch[2] < 3.0:
            return
        moved = math.hypot(x - self.watch[0], y - self.watch[1])
        if moved < 0.015:
            self.plan_ball_stage((x, y))
        elif elapsed > 30.0:
            self.get_logger().warn(f'the sphere is still rolling ({moved:.2f} m in 3 s): planning anyway')
            self.plan_ball_stage((x, y))
        else:
            self.watch = (x, y, self.now())

    def plan_ball_stage(self, ball):
        """Plan the sphere's next push and drive (claw folded) to the point behind it."""
        leg = self.ball_route_leg(ball)
        if leg == 'in':
            self.checklist[self.target] = True
            self.get_logger().info(f'{self.target} is already inside the bay: crossed off the checklist')
            self.publish_checklist()
            self.next_object()
            return
        if leg is None:
            self.set_state('FAILED', 'no straight-push route for the large sphere')
            return
        self.leg = leg
        self.stage_object = ball
        self.publish_leg_marker()
        ex, ey = leg['end']
        what = (f'into the bay along a {leg["length"]:.2f} m route' if leg['final']
                else f'to ({ex:.2f}, {ey:.2f}) first (no route into the bay from here)')
        if self.claw_mode == 'OPEN_LARGE':
            pose = self.robot_pose()
            plan = None
            if self.ball_plan is not None:           # found just before the claw switch, same spot
                (bx, by), (px, py), plan = self.ball_plan
                if math.hypot(bx - ball[0], by - ball[1]) > 0.03 or math.hypot(px - pose[0], py - pose[1]) > 0.05:
                    plan = None
                self.ball_plan = None
            if plan is None:
                avoid = self.others_to_deliver() + [(ball[0], ball[1], 0.30)]
                plan = self.open_travel(pose, self.open_goals_ball(leg), 'OPEN_LARGE', avoid)
            if plan is not None:
                plan['object'] = ball
                self.start_travel(plan, f'then push it {what}')
                return
        if self.claw_mode != 'FOLDED':
            self.fold_first('no clear way behind the sphere with the claw open',
                            lambda: self.stage_ball_folded(what))
            return
        self.stage_ball_folded(what)

    def stage_ball_folded(self, what):
        """Nav2 (claw folded) to the point behind the sphere."""
        sx, sy, yaw = self.leg['stage']
        self.send_nav_goal(sx, sy, yaw)
        self.set_state('GO_STAGE', f'to ({sx:.2f}, {sy:.2f}), then push it {what}')

    def start_travel(self, plan, note=''):
        """Drive the checked open-claw moves of plan (see open_travel), then AIM."""
        self.travel = plan
        self.stage_object = plan['object']
        self.leg_i = 0
        gx, gy, _ = plan['goal']
        ox, oy = plan['object']
        via = (f', via ({plan["legs"][0][0]:.2f}, {plan["legs"][0][1]:.2f})' if len(plan['legs']) > 1 else '')
        self.set_state('TRAVEL', f'claw open: to ({gx:.2f}, {gy:.2f}), {math.hypot(gx - ox, gy - oy):.2f} m '
                                 f'from it, {plan["length"]:.2f} m in {len(plan["legs"])} straight drive(s){via} '
                                 f'{note}'.strip())
        self.set_phase('turn' if plan['legs'] else 'final')

    def blocked_ahead(self, pose):
        """LiDAR points where the open claw is about to be (not the target itself)."""
        xs, ys = self.scan_points(OPEN_AHEAD.get(self.claw_mode, OPEN_AHEAD['OPEN_LARGE']))
        if len(xs) == 0:
            return False
        tx, ty = self.in_robot_frame(*self.travel['object'], pose)
        far = np.hypot(xs - tx, ys - ty) > OBJECT_SETTINGS[self.target]['radius'] + 0.15
        return int(far.sum()) >= 2

    def state_travel(self, pose, elapsed):
        """Each leg: turn on the spot to its heading (checked way), drive straight to its end;
        then turn to face the object (final) and AIM."""
        t = self.travel
        if elapsed > 120.0:
            self.back_off('the open-claw drive took too long')
            return
        if self.phase == 'final':
            if self.turn_step(pose, t['goal'][2], t['turn2']):
                self.aim_cycles = 0
                self.set_state('AIM')
                self.set_phase('wait_fresh')
            return
        lx, ly, heading, way = t['legs'][self.leg_i]
        if self.phase == 'turn':
            if self.turn_step(pose, heading, way):
                self.set_phase('drive')
            return
        if self.blocked_ahead(pose):
            self.stop()
            self.back_off('the LiDAR sees something in the way of the open claw')
            return
        dx, dy = lx - pose[0], ly - pose[1]
        left = dx * math.cos(heading) + dy * math.sin(heading)   # still to go along the leg
        if left <= 0.02:
            self.stop()
            self.leg_i += 1
            self.set_phase('turn' if self.leg_i < len(t['legs']) else 'final')
            return
        aim = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.15 else heading
        self.drive(min(self.open_speed, 0.04 + 0.5 * left), 1.5 * angle_diff(aim, pose[2]))

    def state_go_stage(self, pose, elapsed):
        if self.nav_result is None:
            return
        if self.nav_result == NAV_STATUS_SUCCEEDED:
            self.aim_cycles = 0
            self.set_state('AIM')
            self.set_phase('wait_fresh')
        else:
            self.stage_tries += 1
            self.get_logger().warn(f'Nav2 did not reach the staging point (status {self.nav_result})')
            if self.stage_tries > 4:
                self.set_state('FAILED', 'could not reach a staging point')
                return
            self.start_stage()

    def state_aim(self, pose, elapsed):
        """Fresh sighting, face the object, and check again before the claw opens."""
        if self.phase != 'turn':
            self.stop()
        if self.phase == 'wait_fresh':
            if self.fresh(self.target, since=self.phase_since):
                x, y, _ = self.objects[self.target]
                moved = math.hypot(x - self.stage_object[0], y - self.stage_object[1])
                if moved > self.restage_distance and self.restages < 2:
                    self.restages += 1
                    self.get_logger().info(f'object is {moved:.2f} m from where it was planned: plan again')
                    self.start_stage()
                    return
                self.set_phase('turn')
            elif self.now() - self.phase_since > 4.0:
                self.get_logger().warn('object not seen from the staging point')
                self.start_find()
            return
        x, y, _ = self.objects[self.target]
        fwd, left = self.in_robot_frame(x, y, pose)
        bearing = math.atan2(left, fwd)
        if self.phase == 'turn':
            if abs(bearing) > self.aim_tolerance:
                self.drive(0.0, 1.5 * bearing)
                return
            self.stop()
            self.set_phase('check')
            return
        # phase 'check': a new sighting taken standing still must still be straight ahead
        if not self.fresh(self.target, since=self.phase_since + 0.2):
            if self.now() - self.phase_since > 4.0:
                self.start_find()
            return
        if abs(bearing) <= self.aim_tolerance:
            # The plan may come from a far-off sighting (scouting): check the real line in with
            # this close-up sighting before the claw opens; not clear: plan again from it.
            already_open = self.claw_mode == OBJECT_SETTINGS[self.target]['open']
            if not OBJECT_SETTINGS[self.target]['pushed'] and not (
                    (already_open or self.open_point_clear((x, y), pose)) and self.line_in_clear((x, y), pose)):
                if self.restages >= 3:
                    self.back_off('the line in to the object is not clear, also after planning again')
                    return
                self.restages += 1
                self.get_logger().warn(f'with the close-up sighting the {self.target} is at ({x:.2f}, {y:.2f}): '
                                       f'the claw would come near a wall, pillar or object from here, plan again')
                self.start_stage()
                return
            if already_open:
                self.get_logger().info(f'camera and LiDAR see the {self.target} {fwd:.2f} m ahead: claw already open')
                self.move_start = pose[:2]
                self.open_distance = math.hypot(x - pose[0], y - pose[1])   # approach travel limit
                self.set_state('APPROACH')
                return
            self.get_logger().info(f'camera and LiDAR see the {self.target} {fwd:.2f} m ahead: opening the claw')
            self.set_claw(OBJECT_SETTINGS[self.target]['open'])
            self.set_state('OPEN')
        elif self.aim_cycles < 3:
            self.aim_cycles += 1
            self.set_phase('turn')
        else:
            self.back_off('could not face the object')

    def state_open(self, pose, elapsed):
        self.stop()
        if elapsed >= self.claw_wait:
            self.move_start = pose[:2]
            x, y, _ = self.objects[self.target]
            self.open_distance = math.hypot(x - pose[0], y - pose[1])   # approach travel limit
            self.set_state('APPROACH')

    def state_approach(self, pose, elapsed):
        """Creep at the nearest LiDAR points between the arms until the object touches the V."""
        xs, ys = self.scan_points(CHANNEL)
        if len(xs) > 0:
            near = xs.min()
            aim_y = ys[xs < near + 0.12].mean()
            if near <= OBJECT_SETTINGS[self.target]['touch_x']:
                self.stop()
                self.set_claw(OBJECT_SETTINGS[self.target]['hold'])
                self.set_state('GRAB', f'object touching the V ({near:.2f} m, {aim_y:+.2f} m)')
                return
            angle = math.atan2(aim_y, near)
        else:
            x, y, _ = self.objects[self.target]           # nothing between the arms yet
            fwd, left = self.in_robot_frame(x, y, pose)
            angle = math.atan2(left, fwd)
            if elapsed > 3.0:
                self.back_off('nothing between the arms')
                return
        if abs(angle) > 0.5 or self.travelled(pose) > self.open_distance + 0.3 or elapsed > 40.0:
            self.back_off(f'approach failed (object {math.degrees(angle):.0f} deg off line)')
            return
        self.drive(self.approach_speed, 1.5 * angle)

    def back_off(self, reason):
        """Give up this attempt: open/fold the claw, back away, try again from another side."""
        self.get_logger().warn(reason)
        self.stop()
        self.set_claw(OBJECT_SETTINGS[self.target]['open'])  # let go of anything in the claw
        self.stage_tries += 1
        self.move_start = None
        self.set_state('RETRY', reason)

    def state_retry(self, pose, elapsed):
        """Back away with the claw open: at least 0.2 m, then on until the claw has room to
        fold (fold_is_clear), at most 1.2 m; then fold and look for the object again."""
        if self.phase is None and self.move_start is None:
            self.move_start = pose[:2]
        if self.phase is None:
            back = self.travelled(pose)
            if back < 0.2 or (not self.fold_is_clear(pose) and back < 1.2):
                if back >= 0.2 and len(self.scan_points(BEHIND)[0]) > 0:
                    self.stop()
                    self.set_state('FAILED', 'something behind the robot, and no room to fold the claw here')
                    return
                self.drive(-0.1, 0.0)
                return
            self.stop()
            if not self.fold_is_clear(pose):
                self.set_state('FAILED', 'no room to fold the claw after backing away 1.2 m')
                return
            self.set_claw('FOLDED')
            self.set_footprint('FOLDED')
            self.set_phase('folding')
        elif self.now() - self.phase_since >= self.claw_wait:
            self.start_find()

    def state_grab(self, pose, elapsed):
        if elapsed < self.claw_wait:
            return
        xs, _ = self.scan_points(CAGE)
        if len(xs) < 2:
            self.back_off('nothing in the claw after closing')
            return
        self.cage_x = float(xs.mean())
        self.move_start = pose[:2]
        self.set_state('NUDGE', f'object in the claw at {self.cage_x:.2f} m')

    def state_nudge(self, pose, elapsed):
        """Drive forward a little: a held object moves with the robot, a loose one stays behind."""
        if self.travelled(pose) < self.nudge_distance and elapsed < 6.0:
            self.drive(0.05, 0.0)
            return
        self.stop()
        if self.phase is None:
            self.set_phase('settle')
            return
        if self.now() - self.phase_since < 0.3:
            return
        xs, _ = self.scan_points(CAGE)
        shift = abs(float(xs.mean()) - self.cage_x) if len(xs) >= 2 else None
        if shift is None or shift > self.nudge_tolerance:
            what = 'gone' if shift is None else f'{shift:.2f} m behind'
            self.back_off(f'object did not move with the robot ({what})')
            return
        self.get_logger().info(f'object moved with the robot (within {shift:.2f} m): it is held')
        if OBJECT_SETTINGS[self.target]['pushed']:
            self.start_push_ball(pose)
            return
        self.set_footprint('HOLD_SMALL')
        lane = OBJECT_SETTINGS[self.target]['lane']
        gx, gy = self.bay_point(-self.lineup_distance, lane)
        self.send_nav_goal(gx, gy, self.bay[2])
        self.set_state('GO_LINEUP', f'to ({gx:.2f}, {gy:.2f})')

    def state_go_lineup(self, pose, elapsed):
        if elapsed < 1.0:
            self.set_footprint('HOLD_SMALL')   # repeat: the costmaps only take new messages
        if self.nav_result is None:
            return
        if self.nav_result == NAV_STATUS_SUCCEEDED:
            self.set_state('PUSH_IN')
        else:
            self.get_logger().warn(f'Nav2 did not reach the line-up point (status {self.nav_result})')
            lane = OBJECT_SETTINGS[self.target]['lane']
            self.send_nav_goal(*self.bay_point(-self.lineup_distance, lane), self.bay[2])
            self.set_state('GO_LINEUP', 'retry')

    def start_push_ball(self, pose):
        """Start following the route with the sphere in the claw."""
        self.path_i = 0
        self.last_held = self.now()
        self.progress = None
        ex, ey = self.leg['end']
        what = 'into the bay' if self.leg['final'] else f'to ({ex:.2f}, {ey:.2f})'
        self.set_state('PUSH_BALL', f'{self.leg["length"]:.2f} m {what}')

    def state_push_ball(self, pose, elapsed):
        """Follow the route, the sphere boxed in by the claw.

        The sphere sits ball_contact ahead of the robot, so it can be steered directly: the
        robot turns so that this point moves along the route (towards it when off to one side).
        A point d ahead of a robot driving at v and turning at w moves at atan(w d / v) to the
        robot's heading, so w = v tan(wanted - heading) / d."""
        path = self.leg['path']
        c, s = math.cos(pose[2]), math.sin(pose[2])
        bx, by = pose[0] + c * self.ball_contact, pose[1] + s * self.ball_contact
        window = path[self.path_i:self.path_i + 40]
        self.path_i += int(np.argmin(np.hypot(window[:, 0] - bx, window[:, 1] - by)))
        x, y, h, _ = path[self.path_i]
        left = -math.sin(h) * (bx - x) + math.cos(h) * (by - y)   # sphere left of the route
        remaining = 0.05 * (len(path) - 1 - self.path_i)     # m along the route
        xs, _ = self.scan_points(CAGE)
        if len(xs) >= 2:
            self.last_held = self.now()
        elif self.now() - self.last_held > 1.0:
            self.back_off('the large sphere is no longer in the claw')
            return
        stalled = False                                # pushing into the objects already in the bay
        if self.progress is None or self.now() - self.progress[0] >= 2.0:
            stalled = (self.leg['final'] and self.progress is not None
                       and self.bay_frame((bx, by))[0] > 0.0      # only once inside the opening
                       and self.progress[1] - remaining < 0.02)
            self.progress = (self.now(), remaining)
        if remaining <= 0.0 or stalled:
            self.stop()
            self.push_end = (self.leg['final'], stalled)
            self.settle = None
            self.set_state('BALL_SETTLE', f'{remaining:+.2f} m from the end of the route')
            return
        if elapsed > 150.0:
            self.back_off('pushing the large sphere took too long')
            return
        speed = self.ball_speed if remaining > 0.15 else 0.05
        wanted = h - math.atan(1.5 * left)
        turn = max(-0.6, min(0.6, angle_diff(wanted, pose[2])))
        self.drive(speed, max(-0.2, min(0.2, speed * math.tan(turn) / self.ball_contact)))

    def state_ball_settle(self, pose, elapsed):
        """Stand still, hooks closed, until the sphere has stopped moving in the claw (its LiDAR
        points move less than 7 mm in 1.5 s), at most 8 s; then let go. Between pushes (sphere
        left in the open) the robot first backs 3 cm so the hooks draw the sphere onto the V."""
        final, stalled = self.push_end
        if not final and elapsed < 1.0:
            self.drive(-0.03, 0.0)
            return
        self.stop()
        xs, _ = self.scan_points(CAGE)
        if len(xs) >= 2:
            x = float(xs.mean())
            if self.settle is None or abs(x - self.settle[0]) >= 0.007:
                self.settle = (x, self.now())
            if self.now() - self.settle[1] < 1.5 and elapsed < 8.0:
                return
        elif elapsed < 2.0:
            return
        if final:
            self.finish_last_push(pose, xs, stalled)
        else:
            self.set_claw('OPEN_LARGE')
            self.set_state('LEG_RELEASE', f'sphere still after {elapsed:.1f} s')

    def finish_last_push(self, pose, xs, stalled):
        """End of the last push: cross the sphere off if it is far enough in, then let go."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        depth, _ = self.bay_frame((pose[0] + c * self.ball_contact, pose[1] + s * self.ball_contact))
        why = 'stopped against the objects in the bay' if stalled else 'end of the push'
        if depth >= self.ball_done_depth and len(xs) >= 2:
            self.checklist[self.target] = True
            self.get_logger().info(f'{self.target} {depth:.2f} m inside the bay ({why}): crossed off the checklist')
        else:
            self.get_logger().warn(f'{self.target} only {depth:.2f} m inside ({why}): stays on the checklist')
        self.publish_checklist()
        self.release_depth = self.bay_frame(pose)[0]
        self.set_claw('OPEN_LARGE')
        self.set_state('RELEASE')

    def state_leg_release(self, pose, elapsed):
        self.stop()
        if elapsed >= self.claw_wait:
            self.move_start = pose[:2]
            self.set_state('LEG_BACK')

    def state_leg_back(self, pose, elapsed):
        """Reverse straight away from the sphere, then fold once the claw's swing is clear."""
        back = self.travelled(pose)
        ball = self.objects.get(self.target)
        avoid = [(ball[0], ball[1], 0.30)] if ball else []
        if back >= self.ball_back and self.claw_sweep_clear(pose, 'OPEN_LARGE', 'FOLDED', avoid):
            self.stop()
            self.set_claw('FOLDED')
            self.set_footprint('FOLDED')
            self.set_state('FOLD')
        elif back > self.ball_back + self.fold_extra:
            self.stop()
            self.set_state('FAILED', 'no room to fold the claw after a push')
        elif back >= self.ball_back and len(self.scan_points(BEHIND)[0]) > 0:
            self.stop()
            self.set_state('FAILED', 'something behind the robot, and no room to fold the claw here')
        elif elapsed > 45.0:
            self.stop()
            self.set_state('FAILED', 'could not back away from the sphere')
        else:
            speed = -0.06 if back < 0.3 else -0.10       # slowly at first: the sphere stays put
            self.drive(speed, -1.5 * angle_diff(pose[2], self.leg['path'][-1][2]))

    def follow_bay_line(self, pose, speed):
        """Drive along the bay's centre line (plus this object's lane), forwards or backwards."""
        depth, left = self.bay_frame(pose)
        lane = OBJECT_SETTINGS[self.target]['lane']
        heading_error = angle_diff(pose[2], self.bay[2])
        # steer back onto the lane (the sign flips when reversing)
        w = -1.5 * heading_error - math.copysign(1.0, speed) * (left - lane)
        self.drive(speed, w)
        return depth

    def state_push_in(self, pose, elapsed):
        depth = self.follow_bay_line(pose, self.push_speed)
        if depth >= self.in_depth:
            self.stop()
            xs, _ = self.scan_points(CAGE)
            if len(xs) >= 2:
                self.checklist[self.target] = True
                self.get_logger().info(f'{self.target} let go inside the bay: crossed off the checklist')
            else:
                self.get_logger().warn(f'{self.target} is no longer in the claw: stays on the checklist')
            self.publish_checklist()
            self.set_claw('OPEN_SMALL')
            self.set_state('RELEASE')
        elif elapsed > 30.0:
            self.stop()
            self.set_state('FAILED', 'could not drive into the bay')

    def state_release(self, pose, elapsed):
        if elapsed >= self.claw_wait:
            self.set_state('BACK_OUT')

    def state_back_out(self, pose, elapsed):
        """Reverse out along the bay line; fold only where the claw's swing hits nothing.

        Folding swings each arm out through its own side, so it must not start near the bay
        walls. Delivered objects are skipped in the check: they are inside the bay, behind its
        walls, and their remembered positions may be old.
        """
        depth, _ = self.bay_frame(pose)
        delivered = [n for n, done in self.checklist.items() if done]
        remaining = [n for n in self.order if not self.checklist[n]]
        out = depth <= -self.lineup_distance + 0.1
        can_fold = out and self.fold_is_clear(pose, delivered)
        if can_fold and remaining and self.room_to_turn(pose) and self.switch_clear(remaining[0], pose):
            self.stop()
            self.ready_for(remaining[0], pose)
        elif can_fold and (not remaining or depth < -self.lineup_distance - self.fold_extra + 0.1
                           or len(self.scan_points(BEHIND)[0]) > 0):
            if remaining:
                self.get_logger().info('no room to turn with the claw open here: folding (fallback)')
            self.stop()
            self.get_logger().info(f'room to fold the claw {-depth:.2f} m in front of the bay: folding')
            self.set_claw('FOLDED')
            self.set_footprint('FOLDED')
            self.set_state('FOLD')
        elif depth < -self.lineup_distance - self.fold_extra:
            self.stop()
            self.set_state('FAILED', 'no room to fold the claw in front of the bay')
        elif depth <= -self.lineup_distance + 0.1 and len(self.scan_points(BEHIND)[0]) > 0:
            self.stop()
            self.set_state('FAILED', 'something behind the robot, and no room to fold the claw here')
        elif elapsed > 45.0:
            self.stop()
            self.set_state('FAILED', 'could not reverse out of the bay')
        else:
            slow = OBJECT_SETTINGS[self.target]['pushed'] and depth > self.release_depth - 0.3
            self.follow_bay_line(pose, -0.05 if slow else -self.push_speed)   # sphere must not follow

    def switch_clear(self, name, pose):
        """The claw can change here to the next object's open mode (or already is in it): its
        swing misses the map (15 cm margin) and the objects still to deliver."""
        mode = OBJECT_SETTINGS[name]['open']
        return mode == self.claw_mode or self.claw_sweep_clear(pose, self.claw_mode, mode,
                                                               self.undelivered(), margin=0.15)

    def ready_for(self, name, pose):
        """Out of the bay with room to turn: keep OPEN_SMALL for a small object, or switch to
        OPEN_LARGE for the large sphere if the claw's swing is clear; otherwise fold."""
        mode = OBJECT_SETTINGS[name]['open']
        if mode == self.claw_mode:
            self.set_state('READY', f'claw stays {mode} for the {name}')
        elif OBJECT_SETTINGS[name]['pushed'] and not self.ball_open_way(name, pose):
            self.get_logger().info(f'no open-claw way to behind the {name} from here: '
                                   f'folding now and going the folded way (fallback)')
            self.set_claw('FOLDED')
            self.set_footprint('FOLDED')
            self.set_state('FOLD')
        elif self.claw_sweep_clear(pose, self.claw_mode, mode, self.undelivered(), margin=0.15):
            self.set_claw(mode)
            self.set_state('READY', f'claw to {mode} for the {name}')
        else:
            self.get_logger().info(f'no room to change the claw to {mode} here: folding (fallback)')
            self.set_claw('FOLDED')
            self.set_footprint('FOLDED')
            self.set_state('FOLD')

    def ball_open_way(self, name, pose):
        """Before switching to OPEN_LARGE: is there an open-claw way from here to behind the
        sphere (as plan_ball_stage will look for)? Kept in ball_plan for plan_ball_stage.
        True when it cannot be judged here (position unknown, already in, no route)."""
        self.ball_plan = None
        known = self.objects.get(name)
        if known is None:
            return True
        ball = (known[0], known[1])
        current, self.target = self.target, name     # the helpers skip the target as "other"
        try:
            leg = self.ball_route_leg(ball)
            if leg is None or leg == 'in':
                return True
            avoid = self.others_to_deliver() + [(ball[0], ball[1], 0.30)]
            plan = self.open_travel(pose, self.open_goals_ball(leg), 'OPEN_LARGE', avoid)
        finally:
            self.target = current
        if plan is None:
            return False
        self.ball_plan = (ball, (pose[0], pose[1]), plan)
        return True

    def state_ready(self, pose, elapsed):
        self.stop()
        if elapsed >= self.claw_wait:
            self.next_object()

    def state_fold(self, pose, elapsed):
        if elapsed < 1.0:
            self.set_footprint('FOLDED')
        if elapsed >= self.claw_wait:
            if self.target and not self.checklist[self.target]:
                self.start_find()          # the large sphere between pushes: find it, plan the next
            else:
                self.next_object()

    def go_home(self):
        """All objects delivered: Nav2 back to the start pose (claw folded, normal outline)."""
        self.send_nav_goal(*self.home)
        self.set_state('GO_HOME', f'all objects delivered, back to the start '
                                  f'({self.home[0]:.2f}, {self.home[1]:.2f})')

    def state_go_home(self, pose, elapsed):
        if self.nav_result is None:
            return
        if self.nav_result == NAV_STATUS_SUCCEEDED:
            self.set_state('DONE', 'all objects on the checklist delivered, back at the start')
            return
        self.home_tries += 1
        self.get_logger().warn(f'Nav2 did not get back to the start (status {self.nav_result})')
        if self.home_tries >= 3:
            self.stop()
            self.set_state('DONE', 'all objects on the checklist delivered (could not get back to the start)')
            return
        self.go_home()

    def state_done(self, pose, elapsed):
        pass

    def state_failed(self, pose, elapsed):
        if elapsed < 1.0:
            self.stop()

    # ------------------------------------------------------------------ RViz
    def publish_markers(self):
        """The bay opening and its way in, as found in the map."""
        bx, by, yaw = self.bay
        arrow = Marker()
        arrow.header.frame_id = self.map_frame
        arrow.ns, arrow.id, arrow.type = 'bay', 0, Marker.ARROW
        arrow.pose.position.x, arrow.pose.position.y = bx, by
        arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.6, 0.08, 0.08
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.8, 0.0, 1.0
        text = Marker()
        text.header.frame_id = self.map_frame
        text.ns, text.id, text.type = 'bay', 1, Marker.TEXT_VIEW_FACING
        text.pose.position.x, text.pose.position.y, text.pose.position.z = bx, by, 0.6
        text.pose.orientation.w = 1.0
        text.scale.z = 0.2
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = 'bay (found in map)'
        self.marker_pub.publish(MarkerArray(markers=[arrow, text]))

    def publish_leg_marker(self):
        """The sphere's route as an orange line, and the staging point behind it."""
        leg = self.leg
        arrow = Marker()
        arrow.header.frame_id = self.map_frame
        arrow.ns, arrow.id, arrow.type = 'push', 0, Marker.LINE_STRIP
        arrow.points = [Point(x=float(x), y=float(y), z=0.05) for x, y, _, _ in leg['path']]
        arrow.pose.orientation.w = 1.0
        arrow.scale.x = 0.04
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.5, 0.0, 1.0
        stage = Marker()
        stage.header.frame_id = self.map_frame
        stage.ns, stage.id, stage.type = 'push', 1, Marker.SPHERE
        stage.pose.position.x, stage.pose.position.y = leg['stage'][0], leg['stage'][1]
        stage.pose.orientation.w = 1.0
        stage.scale.x = stage.scale.y = stage.scale.z = 0.12
        stage.color.r, stage.color.g, stage.color.b, stage.color.a = 1.0, 0.5, 0.0, 1.0
        self.marker_pub.publish(MarkerArray(markers=[arrow, stage]))


def main(args=None):
    rclpy.init(args=args)
    node = Mission()
    try:
        while rclpy.ok() and not (node.finished and time.monotonic() > node.finish_at):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
