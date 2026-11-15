"""GNSS-free dead reckoning with each attitude estimate, and the 2-D top view.

Without GNSS the position comes from dead reckoning: a velocity measured in
body axes is rotated into the world frame with the *estimated* attitude and
integrated (forward Euler, Robot Mobility lecture 5; the constant-velocity
prediction of the ARP tracking lecture):

    p_k+1 = p_k + R(phi^, theta^, psi^) v_b dt                         (NED)

The body velocity v_b stands for an air-data / optical-flow velocity sensor.
In the sim it is the true body-frame displacement (no wind, no sensor error),
so every difference between the tracks comes from the attitude alone. With the
true attitude the track is the true path. An attitude error rotates v_b the
wrong way, and the dead-reckoned track drifts off:

    gyro only : the drifting gyro integrated without correction  -> drifting path
    EKF       : gyro + stereo + magnetometer, drift mitigated     -> approximation of
                                                                     the path without drift

All tracks restart at the true position when the IMU drift is switched on, or
on /nav/reset. The true path before the last restart is the "previous path".

    sub  /ground_truth/odom          nav_msgs/Odometry (gz: ENU world, FLU body)
    sub  /ekf/attitude, /gyro_only/attitude, /imu_drift/bias, /mag_iron/offset
    pub  /nav/topdown/compressed     sensor_msgs/CompressedImage  top view, whole flight
    pub  /nav/topdown_zoom/compressed                              top view around the plane
    pub  /nav/path/{truth,previous,gyro_only,ekf}   nav_msgs/Path (gz world frame, ENU)
    pub  /nav/error                  geometry_msgs/Vector3Stamped  x = gyro-only, y = EKF
                                     horizontal position error [m], z = distance flown [m]
    pub  /gyro_only/reset            std_msgs/Empty  (EKF node: gyro only := EKF attitude)
    srv  /nav/reset                  std_srvs/Trigger
    log  nav_<date>_<time>.csv in log_dir
"""
import csv
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from .frames import ENU_TO_NED, FLU_TO_FRD, euler_to_rotmat, quat_to_rotmat, rotmat_to_euler

# BGR colours, as in the figures of scripts/evaluate.py
BLACK, GREY, WHITE = (0, 0, 0), (190, 190, 190), (255, 255, 255)
BLUE, ORANGE, GRID = (180, 119, 31), (14, 127, 255), (235, 235, 235)
TRACKS = ('truth', 'gyro_only', 'ekf')
LABELS = {'truth': 'true path (now)', 'gyro_only': 'gyro only: drifting path',
          'ekf': 'EKF (stereo + mag): drift removed'}
COLOURS = {'truth': BLACK, 'gyro_only': ORANGE, 'ekf': BLUE}


def nice_step(span, target=6):
    """Grid spacing 1, 2 or 5 x 10^k giving about `target` lines over `span`."""
    raw = max(span, 1e-3) / target
    k = 10 ** math.floor(math.log10(raw))
    return next(m * k for m in (1, 2, 5, 10) if m * k >= raw)


class TopView:
    """Draws tracks in a square image: x = East to the right, y = North up [m]."""

    def __init__(self, size, centre, width):
        self.size, self.c, self.scale = size, np.asarray(centre, float), size / width

    def px(self, en):
        en = np.atleast_2d(en)
        x = self.size / 2 + (en[:, 0] - self.c[0]) * self.scale
        y = self.size / 2 - (en[:, 1] - self.c[1]) * self.scale
        return np.column_stack([x, y]).round().astype(np.int32)

    def grid(self, img):
        width = self.size / self.scale
        step = nice_step(width)
        lo, hi = self.c - width / 2, self.c + width / 2
        for e in np.arange(math.ceil(lo[0] / step) * step, hi[0], step):
            x = self.px([e, 0])[0, 0]
            cv2.line(img, (x, 0), (x, self.size), GRID, 1)
            cv2.putText(img, f'{e:.0f}', (x + 2, self.size - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.35, GREY, 1,
                        cv2.LINE_AA)
        for n in np.arange(math.ceil(lo[1] / step) * step, hi[1], step):
            y = self.px([0, n])[0, 1]
            cv2.line(img, (0, y), (self.size, y), GRID, 1)
            cv2.putText(img, f'{n:.0f}', (2, y - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35, GREY, 1, cv2.LINE_AA)
        # scale bar and north arrow, bottom right
        bar = self.px([0, 0])[0, 0] - self.px([-step, 0])[0, 0]
        x1, y1 = self.size - 20, self.size - 30
        cv2.line(img, (x1 - bar, y1), (x1, y1), BLACK, 2)
        cv2.putText(img, f'{step:g} m', (x1 - bar, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, BLACK, 1,
                    cv2.LINE_AA)
        cv2.arrowedLine(img, (x1 - 10, y1 - 30), (x1 - 10, y1 - 70), BLACK, 2, cv2.LINE_AA, tipLength=0.3)
        cv2.putText(img, 'N', (x1 - 16, y1 - 76), cv2.FONT_HERSHEY_SIMPLEX, 0.5, BLACK, 1, cv2.LINE_AA)

    def polyline(self, img, en, colour, thickness):
        if len(en) > 1:
            cv2.polylines(img, [self.px(en)], False, colour, thickness, cv2.LINE_AA)

    def plane(self, img, en, yaw, colour, size=14):
        """Aircraft symbol at en pointing along the NED yaw (0 = north, clockwise)."""
        fwd = np.array([math.sin(yaw), math.cos(yaw)])
        right = np.array([fwd[1], -fwd[0]])
        s = size / self.scale
        pts = np.array([en + fwd * s, en - fwd * s * 0.6 + right * s * 0.6, en - fwd * s * 0.3,
                        en - fwd * s * 0.6 - right * s * 0.6])
        cv2.fillPoly(img, [self.px(pts)], colour, cv2.LINE_AA)


class NavNode(Node):
    def __init__(self):
        super().__init__('nav')
        par = self.declare_parameter
        self.spacing = par('track_spacing', 2.0).value          # [m] between stored track points
        self.size = par('image_size', 800).value                # [px]
        self.zoom_width = par('zoom_width', 400.0).value        # [m] width of the zoomed view
        self.min_width = par('min_width', 200.0).value          # [m] smallest width of the full view
        self.max_previous = par('max_previous_points', 20000).value
        log_dir = os.path.expanduser(par('log_dir', '~/stereo_attitude_logs').value)
        image_rate = par('image_rate', 2.0).value               # [Hz]

        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime('nav_%Y%m%d_%H%M%S.csv'))
        self.log_file = open(self.log_path, 'w', newline='')
        self.log = csv.writer(self.log_file)
        self.log.writerow(['t', 'reset', 'drift_on', 'iron_on', 'true_e', 'true_n', 'true_u',
                           'gyro_e', 'gyro_n', 'ekf_e', 'ekf_n', 'err_gyro', 'err_ekf', 'distance'])

        self.att = {'gyro_only': None, 'ekf': None}     # latest estimates (roll, pitch, yaw) NED
        self.drift_on = self.iron_on = False
        self.frame = 'map'
        self.last = None              # (t, p_ned, R_true) of the previous odometry sample
        self.true_yaw = 0.0
        self.p = {}                   # current dead-reckoned position per track, NED [m]
        self.tracks = {k: [] for k in TRACKS}     # stored points [E, N, U] since the reset
        self.previous = []                        # true path before the reset [E, N, U]
        self.distance = 0.0
        self.resets = 0
        self.t_reset = None
        self.reset_pending = False
        self.n_odom = 0

        self.create_subscription(Odometry, 'ground_truth/odom', self.on_odom, 50)
        for track in ('gyro_only', 'ekf'):
            topic = 'gyro_only/attitude' if track == 'gyro_only' else 'ekf/attitude'
            self.create_subscription(Vector3Stamped, topic, self.keep(track), 50)
        self.create_subscription(Vector3Stamped, 'imu_drift/bias', self.on_drift, 10)
        self.create_subscription(Vector3Stamped, 'mag_iron/offset', self.on_iron, 10)
        self.pub_full = self.create_publisher(CompressedImage, 'nav/topdown/compressed', 1)
        self.pub_zoom = self.create_publisher(CompressedImage, 'nav/topdown_zoom/compressed', 1)
        self.pub_paths = {k: self.create_publisher(Path, f'nav/path/{k}', 1)
                          for k in TRACKS + ('previous',)}
        self.pub_error = self.create_publisher(Vector3Stamped, 'nav/error', 10)
        self.pub_gyro_reset = self.create_publisher(Empty, 'gyro_only/reset', 10)
        self.create_service(Trigger, 'nav/reset', self.on_reset_service)
        self.create_timer(1.0 / image_rate, self.publish_views)
        self.create_timer(1.0, self.publish_paths)
        self.get_logger().info(f'dead reckoning: logging to {self.log_path}')

    # ---------------------------------------------------------------- inputs
    def keep(self, track):
        def callback(msg):
            first = self.att[track] is None
            self.att[track] = (msg.vector.x, msg.vector.y, msg.vector.z)
            if first and track == 'ekf':
                self.reset_pending = True        # start the tracks once the EKF runs
        return callback

    def on_drift(self, msg):
        on = any(abs(b) > 0 for b in (msg.vector.x, msg.vector.y, msg.vector.z))
        if on and not self.drift_on:
            self.reset_pending = True            # drift switched on: new tracks from here
        self.drift_on = on

    def on_iron(self, msg):
        self.iron_on = any(abs(b) > 0 for b in (msg.vector.x, msg.vector.y, msg.vector.z))

    def on_reset_service(self, _request, response):
        self.reset_pending = True
        response.success = True
        response.message = 'tracks restart at the current position'
        return response

    def reset(self, p_ned):
        self.previous += self.tracks['truth']
        if len(self.previous) > self.max_previous:
            self.previous = self.previous[::2]
        self.p = {k: p_ned.copy() for k in TRACKS}
        point = [p_ned[1], p_ned[0], -p_ned[2]]
        self.tracks = {k: [point] for k in TRACKS}
        self.distance = 0.0
        self.resets += 1
        self.t_reset = self.last[0] if self.last else None
        self.reset_pending = False
        self.pub_gyro_reset.publish(Empty())
        self.get_logger().info(f'tracks restarted (#{self.resets}): drift {"ON" if self.drift_on else "OFF"}')

    # ------------------------------------------------------- dead reckoning
    def on_odom(self, msg):
        self.frame = msg.header.frame_id or self.frame
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        p_ned = ENU_TO_NED @ np.array([pos.x, pos.y, pos.z])
        R_true = ENU_TO_NED @ quat_to_rotmat(q.x, q.y, q.z, q.w) @ FLU_TO_FRD
        self.true_yaw = rotmat_to_euler(R_true)[2]
        last, self.last = self.last, (t, p_ned, R_true)
        if self.reset_pending and self.att['ekf'] is not None:
            self.reset(p_ned)
            return
        if last is None or not self.p or not 0 < t - last[0] < 1.0:
            return

        # The velocity sensor: body-frame displacement since the last sample
        dp_body = last[2].T @ (p_ned - last[1])
        self.p['truth'] = p_ned
        for track in ('gyro_only', 'ekf'):
            if self.att[track] is not None:
                self.p[track] = self.p[track] + euler_to_rotmat(*self.att[track]) @ dp_body
        self.distance += math.hypot(*(p_ned - last[1])[:2])

        u = -p_ned[2]
        if math.dist(self.tracks['truth'][-1][:2], (p_ned[1], p_ned[0])) >= self.spacing:
            for track in TRACKS:
                self.tracks[track].append([self.p[track][1], self.p[track][0], u])

        self.n_odom += 1
        if self.n_odom % 5 == 0:        # 10 Hz of the 50 Hz odometry
            err = {k: math.hypot(*(self.p[k] - p_ned)[:2]) for k in ('gyro_only', 'ekf')}
            out = Vector3Stamped()
            out.header = msg.header
            out.vector.x, out.vector.y, out.vector.z = err['gyro_only'], err['ekf'], self.distance
            self.pub_error.publish(out)
            g, e = self.p['gyro_only'], self.p['ekf']
            self.log.writerow([f'{t:.3f}', self.resets, int(self.drift_on), int(self.iron_on),
                               f'{p_ned[1]:.2f}', f'{p_ned[0]:.2f}', f'{u:.2f}', f'{g[1]:.2f}', f'{g[0]:.2f}',
                               f'{e[1]:.2f}', f'{e[0]:.2f}', f'{err["gyro_only"]:.2f}',
                               f'{err["ekf"]:.2f}', f'{self.distance:.1f}'])

    # --------------------------------------------------------------- outputs
    def publish_paths(self):
        self.log_file.flush()
        stamp = self.get_clock().now().to_msg()
        for name, points in [*self.tracks.items(), ('previous', self.previous)]:
            path = Path()
            path.header.stamp, path.header.frame_id = stamp, self.frame
            for e, n, u in points[-5000:]:
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = e, n, u
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            self.pub_paths[name].publish(path)

    def publish_views(self):
        if not self.p:
            return
        now = {k: np.array([self.p[k][1], self.p[k][0]]) for k in TRACKS}
        current = np.array([pt[:2] for k in TRACKS for pt in self.tracks[k]] + list(now.values()))
        everything = np.vstack([current] + ([np.array(self.previous)[:, :2]] if self.previous else []))
        lo, hi = everything.min(axis=0), everything.max(axis=0)
        full = TopView(self.size, (lo + hi) / 2, max(self.min_width, 1.15 * (hi - lo).max()))
        zoom = TopView(self.size, now['truth'], self.zoom_width)
        for view, pub, title in [(full, self.pub_full, 'whole flight'),
                                 (zoom, self.pub_zoom, f'{self.zoom_width:g} m around the plane')]:
            if pub.get_subscription_count() == 0:
                continue
            ok, png = cv2.imencode('.png', self.draw(view, now, title))
            msg = CompressedImage()
            msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), self.frame
            msg.format, msg.data = 'png', png.tobytes()
            pub.publish(msg)

    def draw(self, view, now, title):
        img = np.full((self.size, self.size, 3), 255, np.uint8)
        view.grid(img)
        if self.previous:
            view.polyline(img, np.array(self.previous)[:, :2], GREY, 3)
        start = np.array(self.tracks['truth'][0][:2])
        cv2.circle(img, tuple(view.px(start)[0]), 5, BLACK, 1, cv2.LINE_AA)
        for track in ('ekf', 'gyro_only', 'truth'):
            pts = np.array([pt[:2] for pt in self.tracks[track]] + [now[track]])
            view.polyline(img, pts, COLOURS[track], 2)
        for track in ('ekf', 'gyro_only'):
            cv2.line(img, tuple(view.px(now['truth'])[0]), tuple(view.px(now[track])[0]),
                     COLOURS[track], 1, cv2.LINE_AA)
            if self.att[track] is not None:
                view.plane(img, now[track], self.att[track][2], COLOURS[track])
        view.plane(img, now['truth'], self.true_yaw, BLACK)

        # legend with the current errors
        err = {k: math.hypot(*(now[k] - now['truth'])) for k in ('gyro_only', 'ekf')}
        dt = (self.last[0] - self.t_reset) if self.last and self.t_reset is not None else 0.0
        lines = [(f'Top view ({title}), x East / y North [m]', BLACK),
                 (f'drift {"ON" if self.drift_on else "OFF"}, iron {"ON" if self.iron_on else "OFF"}, '
                  f'{dt:.0f} s and {self.distance / 1000:.2f} km since the restart', BLACK),
                 (LABELS['truth'], BLACK), ('true path before the restart', GREY),
                 (f'{LABELS["gyro_only"]}  (error {err["gyro_only"]:.1f} m)', ORANGE),
                 (f'{LABELS["ekf"]}  (error {err["ekf"]:.1f} m)', BLUE)]
        cv2.rectangle(img, (6, 6), (470, 14 + 20 * len(lines)), WHITE, -1)
        cv2.rectangle(img, (6, 6), (470, 14 + 20 * len(lines)), GREY, 1)
        for i, (text, colour) in enumerate(lines):
            y = 24 + 20 * i
            if i >= 2:
                cv2.line(img, (14, y - 5), (34, y - 5), colour, 3)
            cv2.putText(img, text, (40 if i >= 2 else 14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, BLACK, 1,
                        cv2.LINE_AA)
        return img

    def destroy_node(self):
        self.log_file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = NavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
