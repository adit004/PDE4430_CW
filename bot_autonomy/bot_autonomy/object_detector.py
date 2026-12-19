"""object_detector: finds the three objects using only the robot's own sensors.

How it works:
  1. LiDAR says WHERE. The scan is cut into segments of neighbouring points. A segment is a
     candidate object when
       - it stands in front of what is behind it (the points either side of it are farther away),
       - it is no wider than the large sphere, and
       - most of its points are away from the walls and obstacles of the saved map.
     Each candidate is moved into the map frame (AMCL's estimate, through TF) and becomes a
     "track". A track must be seen again within confirm_time or it is dropped as noise.
  2. The camera says WHAT. The image is split into red, green and blue blobs with HSV colour
     thresholds. Each blob gives a direction (bearing) and a rough distance (where the bottom
     of the blob meets the floor). The track in that direction gets a vote for that colour:
         blue -> large_sphere    red -> small_sphere    green -> cylinder
  3. A confirmed track without a name yet is published on /objects/unknown, so the mission
     knows where to point the camera: the LiDAR sees all round, the camera only ahead.
  4. A track with enough votes for one colour is that object. Its last known position is
     remembered and published, also while the robot is looking somewhere else. The message's
     time stamp says when the object was last seen by BOTH the LiDAR and the camera, so a
     user can tell a fresh position from an old memory. A remembered position is kept until
     the object is seen somewhere else; the mission checks the time stamp before acting on it.

Scans and images wait in a short queue until TF has the robot's pose for their exact time
stamp, and nothing is measured while the robot turns quickly: during fast turns the AMCL
pose lags behind and would put points in the wrong place.

No ground truth is used: only /scan, /camera/image, /camera/camera_info, /map and TF.

Topics:
  subscribes  /scan                   sensor_msgs/LaserScan
              /camera/image           sensor_msgs/Image
              /camera/camera_info     sensor_msgs/CameraInfo
              /map                    nav_msgs/OccupancyGrid (from map_server)
  publishes   /objects/large_sphere   geometry_msgs/PointStamped  object centre, map frame,
                                      stamped with the time it was last seen
              /objects/small_sphere   geometry_msgs/PointStamped
              /objects/cylinder       geometry_msgs/PointStamped
              /objects/unknown        geometry_msgs/PoseArray  LiDAR objects not named yet (the
                                      camera has not seen them): where the mission should look
              /objects/markers        visualization_msgs/MarkerArray  (for RViz)
              /objects/debug_image    sensor_msgs/Image  camera view with the blobs boxed
"""
from collections import deque
import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PointStamped, PoseArray
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# The three objects (from the world README): floor radius and marker colour (r, g, b).
OBJECTS = {
    'large_sphere': {'radius': 0.30, 'rgb': (0.1, 0.3, 0.9)},
    'small_sphere': {'radius': 0.10, 'rgb': (0.9, 0.1, 0.1)},
    'cylinder':     {'radius': 0.10, 'rgb': (0.1, 0.7, 0.2)},
}

# HSV thresholds, OpenCV scale (hue 0-179, saturation and value 0-255).
# Hue ranges are kept narrow so the robot's own teal pusher (hue ~81), orange LiDAR (~15),
# the yellow bay strip (~24) and the pale-blue start pad (saturation ~107) never match.
COLOUR_RANGES = {
    'small_sphere': [((0, 150, 60), (6, 255, 255)), ((172, 150, 60), (179, 255, 255))],  # red
    'cylinder':     [((50, 130, 40), (72, 255, 255))],                                  # green
    'large_sphere': [((105, 160, 40), (125, 255, 255))],                                # blue
}


def yaw_from_quaternion(q):
    """Heading (rad) of a quaternion, assuming the frame is level."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rotation_matrix(q):
    """3x3 rotation matrix of a geometry_msgs Quaternion."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def angle_diff(a, b):
    """Smallest signed difference a - b between two angles (rad)."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def stamp_seconds(stamp):
    """builtin_interfaces/Time -> float seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class Track:
    """One candidate object seen by the LiDAR, kept in the map frame."""

    def __init__(self, track_id, x, y, now):
        self.id = track_id
        self.x, self.y = x, y
        self.hits = 1            # LiDAR segments matched to this track
        self.misses = 0          # scans in a row that looked straight through where it should be
        self.born = now          # seconds
        self.last_lidar = now    # seconds: last LiDAR segment matched to this track
        self.last_camera = 0.0   # seconds: last camera colour vote
        self.votes = {name: 0 for name in OBJECTS}

    def update(self, x, y, alpha, now):
        """Blend in a new LiDAR measurement (alpha = weight of the new one)."""
        self.x += alpha * (x - self.x)
        self.y += alpha * (y - self.y)
        self.hits += 1
        self.misses = 0
        self.last_lidar = now

    def last_seen(self):
        """Time (s) both sensors last saw it: the older of the LiDAR and camera times."""
        return min(self.last_lidar, self.last_camera)

    def label(self, min_votes):
        """Object name if one colour clearly wins, otherwise None."""
        ranked = sorted(self.votes.items(), key=lambda kv: kv[1], reverse=True)
        (best, n_best), (_, n_second) = ranked[0], ranked[1]
        if n_best >= min_votes and n_best >= 2 * n_second:
            return best
        return None


class ObjectDetector(Node):
    """Finds the large sphere, small sphere and cylinder with the LiDAR and camera."""

    def __init__(self):
        super().__init__('object_detector')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.min_range = p('min_range', 0.15).value          # m, ignore closer LiDAR points
        self.max_range = p('max_range', 5.0).value           # m, ignore further LiDAR points
        self.map_clearance = p('map_clearance', 0.15).value  # m, points this close to a map wall are "map"
        self.min_free_fraction = p('min_free_fraction', 0.6).value  # share of a segment's points off the map
        self.segment_gap = p('segment_gap', 0.12).value      # m, max gap between points of one segment
        self.edge_jump = p('edge_jump', 0.10).value          # m, background must be this much farther
        self.min_points = p('min_points', 2).value           # points needed to make a segment
        self.max_width = p('max_width', 0.70).value          # m, wider segments are not objects
        self.match_distance = p('match_distance', 0.40).value  # m, segment-to-track association gate
        self.alpha = p('smoothing', 0.3).value               # weight of each new LiDAR position
        self.max_misses = p('max_misses', 8).value           # see-through scans before a track is dropped
        self.min_hits = p('min_hits', 4).value               # LiDAR hits before a track is confirmed
        self.confirm_time = p('confirm_time', 1.5).value     # s, unconfirmed tracks older than this go
        self.min_votes = p('min_votes', 3).value             # colour votes before a track gets a name
        self.min_blob_area = p('min_blob_area', 40).value    # pixels
        self.bearing_tolerance = p('bearing_tolerance', 0.08).value  # rad, blob-to-track direction gate
        self.range_tolerance = p('range_tolerance', 0.5).value  # m, blob-to-track distance gate
        self.max_turn_rate = p('max_turn_rate', 0.15).value  # rad/s, no measurements when turning faster
        self.tf_wait = p('tf_wait', 0.5).value               # s, how long a scan/image may wait for TF
        self.image_period = p('image_period', 0.15).value    # s, process at most this often

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.bridge = CvBridge()

        self.known = None        # bool image: True where the saved map has a wall/obstacle (grown)
        self.map_info = None
        self.camera_matrix_inv = None
        self.tracks = []
        self.next_id = 0
        self.memory = {}         # object name -> (x, y, last seen) last known position, map frame
        self.scan_queue = deque(maxlen=10)
        self.image_waiting = None
        self.last_image_time = 0.0
        self.last_heading = {}   # sensor frame -> (time, yaw) of the last processed message

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        self.create_subscription(LaserScan, 'scan', self.on_scan_message, 10)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_camera_info, 10)
        self.create_subscription(Image, 'camera/image', self.on_image, 2)

        self.object_pubs = {name: self.create_publisher(PointStamped, f'objects/{name}', 10)
                            for name in OBJECTS}
        self.unknown_pub = self.create_publisher(PoseArray, 'objects/unknown', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'objects/markers', 10)
        self.debug_pub = self.create_publisher(Image, 'objects/debug_image', 2)
        self.create_timer(0.03, self.process_waiting)
        self.create_timer(0.5, self.publish_objects)
        self.get_logger().info('object_detector started: waiting for /map, /scan and /camera/image')

    # ------------------------------------------------------------------ map
    def on_map(self, msg):
        """Keep a grown copy of the map's walls and obstacles to filter LiDAR points."""
        grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        occupied = ((grid >= 65) | (grid < 0)).astype(np.uint8)   # unknown counts as "not free"
        r = max(1, int(round(self.map_clearance / msg.info.resolution)))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        self.known = cv2.dilate(occupied, kernel).astype(bool)
        self.map_info = msg.info
        self.get_logger().info(f'map received: {msg.info.width}x{msg.info.height} cells')

    def is_free(self, x, y):
        """True for map-frame points that are away from every wall and obstacle in the map."""
        info = self.map_info
        ix = np.floor((x - info.origin.position.x) / info.resolution).astype(int)
        iy = np.floor((y - info.origin.position.y) / info.resolution).astype(int)
        inside = (ix >= 0) & (iy >= 0) & (ix < info.width) & (iy < info.height)
        free = np.zeros(x.shape, dtype=bool)
        free[inside] = ~self.known[iy[inside], ix[inside]]
        return free

    # ------------------------------------------------------------------ timing
    def on_scan_message(self, msg):
        """Queue the scan; it is processed once TF has the pose at its time stamp."""
        self.scan_queue.append(msg)

    def process_waiting(self):
        """Handle queued scans and the newest image once TF has the pose at their time stamp."""
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.scan_queue:
            scan = self.scan_queue[0]
            tf = self.transform_at(scan.header)
            if tf is not None:
                self.scan_queue.popleft()
                self.on_scan(scan, tf, now)
            elif now - stamp_seconds(scan.header.stamp) > self.tf_wait:
                self.scan_queue.popleft()      # TF never arrived: skip this scan
            else:
                break                          # wait for TF, keep the order
        image = self.image_waiting
        if image is not None:
            tf = self.transform_at(image.header)
            if tf is not None:
                self.image_waiting = None
                self.process_image(image, tf)
            elif now - stamp_seconds(image.header.stamp) > self.tf_wait:
                self.image_waiting = None

    def transform_at(self, header):
        """Transform map <- sensor frame at the message's time stamp, or None if not there yet."""
        stamp = Time.from_msg(header.stamp)
        if not self.tf_buffer.can_transform(self.map_frame, header.frame_id, stamp):
            return None
        try:
            return self.tf_buffer.lookup_transform(self.map_frame, header.frame_id, stamp)
        except TransformException:
            return None

    def turning_fast(self, frame, stamp, yaw):
        """True when the sensor turned faster than max_turn_rate since its last message."""
        t = stamp_seconds(stamp)
        last = self.last_heading.get(frame)
        self.last_heading[frame] = (t, yaw)
        if last is None or t - last[0] <= 0.0 or t - last[0] > 1.0:
            return True                        # no recent reference yet: wait for one
        return abs(angle_diff(yaw, last[1])) / (t - last[0]) > self.max_turn_rate

    # ------------------------------------------------------------------ LiDAR
    def on_scan(self, msg, tf, now):
        """Find object-like segments in one scan and update the tracks."""
        sx, sy = tf.transform.translation.x, tf.transform.translation.y
        syaw = yaw_from_quaternion(tf.transform.rotation)
        if self.known is None or self.turning_fast(msg.header.frame_id, msg.header.stamp, syaw):
            return

        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = (np.isfinite(ranges) & (ranges > max(msg.range_min, self.min_range))
                 & (ranges < min(msg.range_max, self.max_range)))
        safe = np.where(valid, ranges, 0.0)
        px = sx + safe * np.cos(syaw + angles)
        py = sy + safe * np.sin(syaw + angles)
        free = valid & self.is_free(px, py)

        for seg in self.segments(ranges, valid, px, py):
            if not self.stands_out(seg, ranges, valid):
                continue
            pts = np.column_stack((px[seg], py[seg]))
            width = float(np.hypot(*(pts[-1] - pts[0])))
            if width > self.max_width or free[seg].mean() < self.min_free_fraction:
                continue
            # The LiDAR sees the near side of a round object: move the centre of the visible
            # points back along the viewing direction (2r/pi is the centroid of a half circle).
            mean = pts.mean(axis=0)
            view = mean - (sx, sy)
            view /= max(np.linalg.norm(view), 1e-6)
            radius = min(max(width / 2.0, 0.05), 0.32)
            cx, cy = mean + view * radius * 2.0 / math.pi
            self.associate(cx, cy, stamp_seconds(msg.header.stamp))

        self.look_through(ranges, valid, msg, sx, sy, syaw)
        self.tidy_tracks(now)

    def segments(self, ranges, valid, px, py):
        """Split the scan into runs of neighbouring valid points (lists of indices)."""
        n = len(ranges)
        if not valid.any():
            return []
        runs, run = [], []
        for i in range(n):
            if valid[i] and run and math.hypot(px[i] - px[run[-1]], py[i] - py[run[-1]]) < self.segment_gap:
                run.append(i)
                continue
            if len(run) >= self.min_points:
                runs.append(run)
            run = [i] if valid[i] else []
        if len(run) >= self.min_points:
            runs.append(run)
        # join the last and first runs if they meet across the start/end of the scan
        if len(runs) > 1 and runs[0][0] == 0 and runs[-1][-1] == n - 1 and \
                math.hypot(px[0] - px[n - 1], py[0] - py[n - 1]) < self.segment_gap:
            runs[0] = runs.pop() + runs[0]
        return runs

    def stands_out(self, seg, ranges, valid):
        """True when the points just outside the segment are farther away (or show nothing)."""
        n = len(ranges)
        for end, outside in ((seg[0], (seg[0] - 1) % n), (seg[-1], (seg[-1] + 1) % n)):
            if valid[outside] and ranges[outside] < ranges[end] + self.edge_jump:
                return False
        return True

    def associate(self, x, y, now):
        """Match a segment to the nearest track, or start a new track."""
        best, best_d = None, self.match_distance
        for t in self.tracks:
            d = math.hypot(t.x - x, t.y - y)
            if d < best_d:
                best, best_d = t, d
        if best is None:
            self.tracks.append(Track(self.next_id, x, y, now))
            self.next_id += 1
        else:
            best.update(x, y, self.alpha, now)

    def sees_through(self, x, y, ranges, valid, msg, sx, sy, syaw):
        """True/False: the scan passes (or does not pass) well beyond point (x, y).

        None when the point is too close or too far to judge.
        """
        d = math.hypot(x - sx, y - sy)
        if d < 0.3 or d > 3.0:
            return None
        n = len(ranges)
        bearing = angle_diff(math.atan2(y - sy, x - sx), syaw)
        i = int(round((bearing - msg.angle_min) / msg.angle_increment))
        seen = [ranges[k % n] for k in range(i - 2, i + 3) if valid[k % n]]
        return not seen or min(seen) > d + 0.35

    def look_through(self, ranges, valid, msg, sx, sy, syaw):
        """Count scans that see straight through a track (the object was moved away)."""
        for t in self.tracks:
            if self.sees_through(t.x, t.y, ranges, valid, msg, sx, sy, syaw):
                t.misses += 1

    def tidy_tracks(self, now):
        """Drop noise and moved-away tracks; merge tracks that are really one object."""
        self.tracks = [t for t in self.tracks if t.misses < self.max_misses
                       and (t.hits >= self.min_hits or now - t.born < self.confirm_time)]
        for a in list(self.tracks):
            for b in list(self.tracks):
                if a is b or a not in self.tracks or b not in self.tracks:
                    continue
                if math.hypot(a.x - b.x, a.y - b.y) < 0.25:
                    keep, drop = (a, b) if a.hits >= b.hits else (b, a)
                    for name in OBJECTS:
                        keep.votes[name] += drop.votes[name]
                    keep.hits += drop.hits
                    self.tracks.remove(drop)

    # ------------------------------------------------------------------ camera
    def on_camera_info(self, msg):
        """Store the inverse camera matrix (pixel -> ray in the optical frame)."""
        if self.camera_matrix_inv is None:
            self.camera_matrix_inv = np.linalg.inv(np.array(msg.k, dtype=float).reshape(3, 3))

    def on_image(self, msg):
        """Keep only the newest image; it is processed once TF has the pose at its time."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.camera_matrix_inv is not None and now - self.last_image_time >= self.image_period:
            self.image_waiting = msg
            self.last_image_time = now

    def pixel_ray(self, u, v, rot):
        """Unit ray through pixel (u, v), rotated into the map frame."""
        ray = rot @ (self.camera_matrix_inv @ np.array([u, v, 1.0]))
        return ray / np.linalg.norm(ray)

    def process_image(self, msg, tf):
        """Find red, green and blue blobs and vote for the track each one points at."""
        cam = np.array([tf.transform.translation.x, tf.transform.translation.y,
                        tf.transform.translation.z])
        rot = rotation_matrix(tf.transform.rotation)
        forward = rot @ np.array([0.0, 0.0, 1.0])          # optical z axis = viewing direction
        if self.turning_fast(msg.header.frame_id, msg.header.stamp,
                             math.atan2(forward[1], forward[0])):
            return

        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        height = image.shape[0]
        kernel = np.ones((3, 3), np.uint8)
        debug = image.copy() if self.debug_pub.get_subscription_count() else None

        for name, ranges in COLOUR_RANGES.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for low, high in ranges:
                mask |= cv2.inRange(hsv, np.array(low), np.array(high))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
            for k in range(1, count):
                x, y, w, h, area = stats[k]
                if area < self.min_blob_area:
                    continue
                # Direction of the blob centre, and its half width as an angle.
                u, v = centroids[k]
                centre = self.pixel_ray(u, v, rot)
                left = self.pixel_ray(x, v, rot)
                right = self.pixel_ray(x + w, v, rot)
                bearing = math.atan2(centre[1], centre[0])
                half_width = abs(angle_diff(math.atan2(left[1], left[0]),
                                            math.atan2(right[1], right[0]))) / 2.0
                # Rough distance: where the bottom of the blob meets the floor (z = 0).
                # Not known when the blob is cut off by the bottom of the image.
                floor_dist = None
                if y + h < height - 2:
                    bottom = self.pixel_ray(u, y + h, rot)
                    if bottom[2] < -1e-3:
                        s = -cam[2] / bottom[2]
                        floor_dist = math.hypot(bottom[0] * s, bottom[1] * s)
                track = self.track_in_direction(cam, bearing, half_width, floor_dist,
                                                OBJECTS[name]['radius'])
                if track is not None:
                    track.votes[name] += 1
                    track.last_camera = stamp_seconds(msg.header.stamp)
                if debug is not None:
                    colour = tuple(int(255 * c) for c in reversed(OBJECTS[name]['rgb']))
                    cv2.rectangle(debug, (int(x), int(y)), (int(x + w), int(y + h)), colour, 2)
                    tag = name if track is None else f'{name} #{track.id}'
                    cv2.putText(debug, tag, (int(x), max(12, int(y) - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1)
        if debug is not None:
            out = self.bridge.cv2_to_imgmsg(debug, 'bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)

    def track_in_direction(self, cam, bearing, half_width, floor_dist, radius):
        """The confirmed track a camera blob points at, or None.

        Among the tracks in the blob's direction, take the one whose distance best matches the
        blob's floor distance; without a floor distance, the nearest one (it hides the others).
        """
        best, best_score = None, None
        for t in self.tracks:
            if t.hits < self.min_hits:
                continue
            dist = math.hypot(t.x - cam[0], t.y - cam[1])
            err = abs(angle_diff(math.atan2(t.y - cam[1], t.x - cam[0]), bearing))
            if err > max(self.bearing_tolerance, half_width) or dist > self.max_range:
                continue
            if floor_dist is None:
                score = dist
            else:
                score = abs(dist - (floor_dist + 0.5 * radius))
                if score > self.range_tolerance:
                    continue
            if best is None or score < best_score:
                best, best_score = t, score
        return best

    # ------------------------------------------------------------------ output
    def publish_objects(self):
        """Publish each object's last known position, and markers for every track."""
        stamp = self.get_clock().now().to_msg()
        best = {}
        for t in self.tracks:
            name = t.label(self.min_votes)
            if name is not None and (name not in best or t.votes[name] > best[name].votes[name]):
                best[name] = t
        for name, t in best.items():
            self.memory[name] = (t.x, t.y, t.last_seen())
        for name, (x, y, seen) in self.memory.items():
            msg = PointStamped()
            msg.header.frame_id = self.map_frame
            msg.header.stamp = Time(nanoseconds=int(seen * 1e9)).to_msg()
            msg.point.x, msg.point.y = x, y
            self.object_pubs[name].publish(msg)
        # Confirmed LiDAR tracks without a name (and not where a named object is): something
        # that is not in the map, but the camera has not said what it is yet.
        named_ids = {t.id for t in best.values()}
        unknown = PoseArray()
        unknown.header.frame_id = self.map_frame
        unknown.header.stamp = stamp
        for t in self.tracks:
            if t.hits < self.min_hits or t.id in named_ids or t.label(self.min_votes) is not None:
                continue
            if any(math.hypot(t.x - x, t.y - y) < 0.3 for x, y, _ in self.memory.values()):
                continue
            pose = Pose()
            pose.position.x, pose.position.y = t.x, t.y
            pose.orientation.w = 1.0
            unknown.poses.append(pose)
        self.unknown_pub.publish(unknown)
        self.marker_pub.publish(self.markers(stamp, best))

    def markers(self, stamp, best):
        """RViz markers: a coloured disc + name per known object, grey discs for unknown tracks."""
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        shown = [(name, x, y) for name, (x, y, _) in self.memory.items()]
        named_ids = {t.id for t in best.values()}
        shown += [(None, t.x, t.y) for t in self.tracks
                  if t.hits >= self.min_hits and t.id not in named_ids]
        for i, (name, x, y) in enumerate(shown):
            disc = Marker()
            disc.header.frame_id = self.map_frame
            disc.header.stamp = stamp
            disc.ns, disc.id = 'objects', i
            disc.type = Marker.CYLINDER
            disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = x, y, 0.05
            disc.pose.orientation.w = 1.0
            radius = OBJECTS[name]['radius'] if name else 0.1
            disc.scale.x = disc.scale.y = 2 * radius
            disc.scale.z = 0.1
            r, g, b = OBJECTS[name]['rgb'] if name else (0.6, 0.6, 0.6)
            disc.color.r, disc.color.g, disc.color.b, disc.color.a = r, g, b, 0.8
            markers.markers.append(disc)

            text = Marker()
            text.header = disc.header
            text.ns, text.id = 'labels', i
            text.type = Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, 0.5
            text.pose.orientation.w = 1.0
            text.scale.z = 0.15
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = name if name else '?'
            markers.markers.append(text)
        return markers


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
