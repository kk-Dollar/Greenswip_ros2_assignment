#!/usr/bin/env python3
"""Module B: perception-to-control node with damping and hardware safety.

Pipeline (30 Hz):  video frame -> HSV green mask -> centroid -> normalised error
                   -> deadband -> P-control -> low-pass filter -> clamp
                   -> turn-dependent speed reduction -> /cmd_vel

Safety layers (independent of the vision pipeline):
  * /manual_override (std_msgs/Bool): True -> immediate explicit zero Twist, autonomy ignored until False.
  * Watchdog: if no camera frame for `watchdog_timeout` s (frames stop, or video ends) -> zero Twist.
    Checked at 20 Hz in its own callback group, so worst case stop latency =
    watchdog_timeout (0.30 s) + check period (0.05 s) = 0.35 s < 0.5 s requirement
    (0.15 s margin for scheduling jitter on a loaded machine; 0.3 s = ~9 missed frames, so no false trips).

Sign convention (REP-103): angular.z > 0 turns LEFT (counter-clockwise).
Target to the right of the image centre -> positive error -> negative angular.z (turn right).
"""
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')
        # --- parameters (limits from the starter file are kept unchanged) ---
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)    # m/s
        self.declare_parameter('max_angular_vel', 0.8)   # rad/s
        self.declare_parameter('kp_angular', 1.2)        # rad/s per unit normalised error
        self.declare_parameter('deadband', 0.08)         # fraction of half-image width (~26 px)
        self.declare_parameter('smoothing_alpha', 0.3)   # EMA weight of the newest command
        self.declare_parameter('min_speed_ratio', 0.2)   # forward speed floor at max turn rate
        self.declare_parameter('min_target_area_px', 300)
        self.declare_parameter('watchdog_timeout', 0.3)  # s without frames before stopping
        self.declare_parameter('publish_debug_image', True)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.v_max = float(p('max_linear_vel'))
        self.w_max = float(p('max_angular_vel'))
        self.kp = float(p('kp_angular'))
        self.deadband = float(p('deadband'))
        self.alpha = float(p('smoothing_alpha'))
        self.min_speed_ratio = float(p('min_speed_ratio'))
        self.min_area = float(p('min_target_area_px'))
        self.wd_timeout = float(p('watchdog_timeout'))
        self.debug_image = bool(p('publish_debug_image'))

        # --- shared state (touched by several callbacks/threads -> protected by a lock) ---
        self.lock = threading.Lock()
        self.override = False
        self.watchdog_tripped = False
        self.last_frame_time = time.monotonic()
        self.w_filtered = 0.0

        # --- I/O ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.img_pub = self.create_publisher(Image, '/vision/debug_image', 1)
        self.bridge = CvBridge()

        video_path = p('video_path')
        self.cap = cv2.VideoCapture(video_path)
        if not self.cap.isOpened():
            self.get_logger().error(f'Cannot open video: {video_path} (watchdog will hold the robot stopped)')
            self.cap = None
        else:
            self.get_logger().info(f'Opened video: {video_path}')

        # Vision runs in one callback group; safety (watchdog + override) in another.
        # With a MultiThreadedExecutor, a slow/blocked frame read can never delay a stop command.
        self.vision_group = MutuallyExclusiveCallbackGroup()
        self.safety_group = MutuallyExclusiveCallbackGroup()
        self.frame_timer = self.create_timer(1.0 / 30.0, self.process_frame, callback_group=self.vision_group)
        self.watchdog_timer = self.create_timer(0.05, self.watchdog_check, callback_group=self.safety_group)
        self.create_subscription(Bool, '/manual_override', self.override_cb, 10,
                                 callback_group=self.safety_group)

        self.get_logger().info(
            f'Limits v_max={self.v_max} m/s, w_max={self.w_max} rad/s | deadband={self.deadband} '
            f'| watchdog={self.wd_timeout}s')

    # ------------------------------------------------------------------ helpers
    def publish_stop(self):
        """Explicit zero Twist. Silence is not a stop: a motor driver keeps its last command."""
        self.cmd_pub.publish(Twist())

    def compute_command(self, error):
        """error in [-1, 1] (negative = target left). Returns (v, w)."""
        # 1) Deadband, continuous version: zero inside +-deadband, then rescaled so the
        #    output starts from 0 at the edge (no step / no chatter when crossing it).
        if abs(error) < self.deadband:
            e = 0.0
        else:
            e = np.sign(error) * (abs(error) - self.deadband) / (1.0 - self.deadband)
        # 2) P-control on heading error; minus sign: target right -> turn right (w < 0).
        w_raw = -self.kp * e
        # 3) Low-pass (exponential moving average) to damp frame-to-frame centroid noise.
        self.w_filtered = self.alpha * w_raw + (1.0 - self.alpha) * self.w_filtered
        w = float(np.clip(self.w_filtered, -self.w_max, self.w_max))
        # 4) Speed modulation: the harder we turn, the slower we drive (floor at min_speed_ratio).
        turn_ratio = abs(w) / self.w_max
        v = self.v_max * max(self.min_speed_ratio, 1.0 - turn_ratio)
        v = float(np.clip(v, 0.0, self.v_max))
        return v, w

    # ---------------------------------------------------------------- callbacks
    def override_cb(self, msg: Bool):
        with self.lock:
            if msg.data and not self.override:
                self.get_logger().warn('MANUAL OVERRIDE ENGAGED -> zero velocity, autonomy ignored')
            elif not msg.data and self.override:
                self.get_logger().info('Manual override released -> autonomy resumed')
            self.override = msg.data
            if msg.data:
                self.w_filtered = 0.0      # resume from rest, no stale steering memory
                self.publish_stop()        # immediately, not at the next frame

    def watchdog_check(self):
        with self.lock:
            age = time.monotonic() - self.last_frame_time
            if age > self.wd_timeout:
                if not self.watchdog_tripped:
                    self.get_logger().warn(
                        f'WATCHDOG: no camera frame for {age:.3f} s -> zero velocity')
                    self.watchdog_tripped = True
                    self.w_filtered = 0.0
                self.publish_stop()        # keep re-asserting zero while frames are missing

    def process_frame(self):
        if self.cap is None:
            return
        ret, frame = self.cap.read()
        if not ret:
            # End of stream / camera failure: stop reading; the watchdog (not this
            # callback) is responsible for bringing the vehicle to a stop.
            self.get_logger().info('Video stream ended / no frame -> watchdog will stop the vehicle')
            self.cap.release()
            self.cap = None
            return

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))
        moments = cv2.moments(mask, binaryImage=True)   # m00 = number of target pixels

        with self.lock:
            self.last_frame_time = time.monotonic()
            if self.watchdog_tripped:
                self.get_logger().info('Camera frames back -> watchdog cleared')
                self.watchdog_tripped = False

            cx, error, v, w_cmd = None, None, 0.0, 0.0
            if self.override:
                state = 'OVERRIDE'
                self.publish_stop()
            elif moments['m00'] < self.min_area:
                state = 'NO TARGET'
                self.w_filtered = 0.0
                self.publish_stop()   # assumption: target lost -> stop (safest default)
            else:
                cx = moments['m10'] / moments['m00']
                error = (cx - w / 2.0) / (w / 2.0)
                v, w_cmd = self.compute_command(error)
                state = 'DEADBAND' if abs(error) < self.deadband else 'TRACKING'
                cmd = Twist()
                cmd.linear.x = v
                cmd.angular.z = w_cmd
                self.cmd_pub.publish(cmd)

        if self.debug_image:
            self.publish_debug(frame, cx, error, v, w_cmd, state)

    def publish_debug(self, frame, cx, error, v, w_cmd, state):
        h, w, _ = frame.shape
        db = int(self.deadband * w / 2)
        cv2.rectangle(frame, (w // 2 - db, 0), (w // 2 + db, h), (255, 255, 0), 1)  # deadband zone
        cv2.line(frame, (w // 2, 0), (w // 2, h), (200, 200, 200), 1)
        if cx is not None:
            cv2.line(frame, (int(cx), 0), (int(cx), h), (0, 0, 255), 2)
        colour = (0, 0, 255) if state in ('OVERRIDE', 'NO TARGET') else (0, 255, 0)
        cv2.putText(frame, state, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, colour, 2)
        err_txt = f'{error:+.2f}' if error is not None else '--'
        cv2.putText(frame, f'err {err_txt}  v {v:.2f} m/s  w {w_cmd:+.2f} rad/s',
                    (10, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        self.img_pub.publish(msg)


def main():
    rclpy.init()
    node = VisionControlNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_stop()   # best effort: leave the robot stopped on shutdown
            executor.shutdown()
            node.destroy_node()
        except (Exception, KeyboardInterrupt):
            pass                  # context may already be shut down by Ctrl-C
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
