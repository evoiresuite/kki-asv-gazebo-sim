#!/usr/bin/env python3
"""Node misi KKI ASV (robot darat): spline lewat tengah gerbang merah-hijau,
pure pursuit, foto di kotak biru/hijau, docking. ROS 2 + Gazebo Harmonic."""
import math, os, time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, TransformStamped, Point
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

from course import START_POSE, SEGMENTS
from planner import catmull_rom, pure_pursuit, wrap, PoseTracker
from course import FIELD, PAIRS, BOX_BLUE, BOX_GREEN, BOX_SIZE, DOCK_WALL, DOCK_BALLS

HSV = {"green": ((40, 80, 40), (85, 255, 255)), "blue": ((100, 120, 40), (130, 255, 255))}


class Mission(Node):
    def __init__(self):
        super().__init__("kki_mission")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_img = self.create_publisher(Image, "/dashboard/image", 1)
        self.declare_parameter("pose_topic", "/ground_truth")
        self.tracker = PoseTracker(START_POSE, (FIELD[0] / 2, FIELD[1] / 2))
        self.last_log = 0.0
        self.create_subscription(Odometry, self.get_parameter("pose_topic").value, self.on_odom, 10)
        self.create_subscription(Image, "/camera/image_raw", self.on_img, 1)
        self.pose = None
        self.img = None
        self.seg = 0
        self.path = None
        self.idx = 0
        self.state = "WAIT_ODOM"
        self.t0 = None
        self.out = os.path.expanduser("~/kki_photos")
        os.makedirs(self.out, exist_ok=True)
        # --- RViz ---
        self.tfb = TransformBroadcaster(self)
        self.pub_field = self.create_publisher(MarkerArray, "/field_markers", 1)
        self.pub_robot = self.create_publisher(MarkerArray, "/robot_markers", 1)
        self.pub_plan = self.create_publisher(Path, "/plan", 1)
        self.pub_trail = self.create_publisher(Path, "/trail", 1)
        self.plan = Path(); self.plan.header.frame_id = "map"
        self.trail = Path(); self.trail.header.frame_id = "map"
        self.last_trail = (0.0, 0.0)
        for pts, _, _ in SEGMENTS:                      # seluruh rute (3 segmen)
            for (x, y) in catmull_rom(pts):
                self.plan.poses.append(self.pose_stamped(x, y))
        self.create_timer(1.0, self.pub_static)         # lapangan + rencana jalur
        self.create_timer(0.1, self.pub_dynamic)        # robot + jejak + TF
        self.gui = True
        for name, pos in (("Kamera robot", (0, 0)), ("FOTO blue", (660, 0)), ("FOTO green", (660, 340))):
            cv2.namedWindow(name, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(name, 640, 480) if name == "Kamera robot" else cv2.resizeWindow(name, 400, 300)
            cv2.moveWindow(name, *pos)
        self.create_timer(0.05, self.loop)
        self.create_timer(0.07, self.show)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        first = self.tracker.mode is None
        self.pose = self.tracker.update(m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        if first:
            self.get_logger().info(f"mode pose: {self.tracker.mode} | pose awal lapangan: "
                                   f"{[round(a, 2) for a in self.pose]}")

    # ---------------- RViz ----------------
    def c2w(self, x, y):
        """koordinat lapangan -> koordinat tengah (sama seperti Gazebo)"""
        return x - FIELD[0] / 2, y - FIELD[1] / 2

    def pose_stamped(self, x, y, yaw=0.0):
        p = PoseStamped(); p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = self.c2w(x, y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def mk(self, mid, kind, x, y, z, sx, sy, sz, rgb, ns="field", frame="map"):
        m = Marker()
        m.header.frame_id = frame
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 1.0
        return m

    def pub_static(self):
        arr = MarkerArray()
        n = [0]

        def add(kind, xy, z, size, rgb):
            arr.markers.append(self.mk(n[0], kind, *self.c2w(*xy), z, *size, rgb))
            n[0] += 1

        for red, grn in PAIRS:
            add(Marker.SPHERE, red, 0.2, (0.4, 0.4, 0.4), (0.9, 0.0, 0.0))
            add(Marker.SPHERE, grn, 0.2, (0.4, 0.4, 0.4), (0.0, 0.7, 0.0))
        add(Marker.CUBE, BOX_BLUE, BOX_SIZE / 2, (BOX_SIZE,) * 3, (0.0, 0.1, 1.0))
        add(Marker.CUBE, BOX_GREEN, BOX_SIZE / 2, (BOX_SIZE,) * 3, (0.0, 0.7, 0.0))
        add(Marker.CUBE, DOCK_WALL, 0.25, (0.2, 1.6, 0.5), (0.8, 0.8, 0.8))
        for b in DOCK_BALLS:
            add(Marker.SPHERE, b, 0.08, (0.16, 0.16, 0.16), (0.0, 0.1, 1.0))
        edge = self.mk(n[0], Marker.LINE_STRIP, 0.0, 0.0, 0.01, 0.08, 0.0, 0.0, (1.0, 1.0, 1.0))
        for cx, cy in ((0, 0), (FIELD[0], 0), (FIELD[0], FIELD[1]), (0, FIELD[1]), (0, 0)):
            p = Point(); p.x, p.y = self.c2w(cx, cy); edge.points.append(p)
        arr.markers.append(edge)
        self.pub_field.publish(arr)
        self.pub_plan.publish(self.plan)

    def pub_dynamic(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        wx, wy = self.c2w(x, y)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "map", "base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = wx, wy, 0.08
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tfb.sendTransform(t)
        arr = MarkerArray()
        arr.markers.append(self.mk(0, Marker.CUBE, 0.0, 0.0, 0.03, 0.5, 0.3, 0.1,
                                   (1.0, 0.5, 0.0), "robot", "base_link"))
        arr.markers.append(self.mk(1, Marker.CUBE, 0.25, 0.0, 0.03, 0.1, 0.1, 0.12,
                                   (0.0, 0.0, 0.0), "robot", "base_link"))
        txt = self.mk(2, Marker.TEXT_VIEW_FACING, wx, wy, 0.9, 0.0, 0.0, 0.4,
                      (1.0, 1.0, 1.0), "robot", "map")
        txt.text = f"{self.state} seg{min(self.seg + 1, len(SEGMENTS))}"
        arr.markers.append(txt)
        self.pub_robot.publish(arr)
        if math.dist((x, y), self.last_trail) > 0.1:      # jejak asli robot
            self.trail.poses.append(self.pose_stamped(x, y, yaw))
            self.last_trail = (x, y)
        self.pub_trail.publish(self.trail)

    def on_img(self, m):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        self.img = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)

    def drive(self, v, w):
        t = Twist(); t.linear.x = float(v); t.angular.z = float(w); self.pub.publish(t)

    def check_box(self, img, color):
        """Nilai seperti IMH/IMB: ada kotak (4 sudut) + warna sesuai."""
        mask = cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), *[np.array(v) for v in HSV[color]])
        cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cs:
            return False, 0, None
        c = max(cs, key=cv2.contourArea)
        sq = len(cv2.approxPolyDP(c, 0.04 * cv2.arcLength(c, True), True)) == 4
        return sq, int(cv2.contourArea(c)), cv2.boundingRect(c)

    def annotate(self, img, title=None):
        img = img.copy()
        res = {}
        for color, bgr in (("green", (0, 255, 0)), ("blue", (255, 0, 0))):
            sq, area, r = self.check_box(img, color)
            res[color] = (sq, area)
            if r and area > 300:
                x, y, w, h = r
                cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 255), 2)
                cv2.putText(img, f"{color} kotak={sq}", (x, max(15, y - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        if title:
            cv2.putText(img, title, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        return img, res

    def show(self):
        if self.img is None or not self.gui:
            return
        try:
            vis, _ = self.annotate(self.img, f"LIVE | {self.state} seg{self.seg + 1}")
            cv2.imshow("Kamera robot", vis)
            cv2.waitKey(1)
        except cv2.error:
            self.gui = False
            self.get_logger().warn("cv2.imshow gagal, pakai: ros2 run rqt_image_view rqt_image_view")

    def take_photo(self, act):
        color = "green" if act == "photo_green" else "blue"
        if self.img is None:
            self.get_logger().warn("belum ada gambar kamera"); return
        img = self.img.copy()
        vis, res = self.annotate(img, f"FOTO {color.upper()}")
        sq, area = res[color]
        fn = f"{self.out}/{act}_{int(time.time())}.png"
        cv2.imwrite(fn, img)
        cv2.imwrite(fn.replace(".png", "_anotasi.png"), vis)
        if self.gui:
            try:
                cv2.imshow(f"FOTO {color}", vis)
                cv2.waitKey(1)
            except cv2.error:
                self.gui = False
        m = Image(); m.height, m.width, m.encoding = img.shape[0], img.shape[1], "bgr8"
        m.step = img.shape[1] * 3; m.data = img.tobytes(); self.pub_img.publish(m)
        self.get_logger().info(f"FOTO {color}: kotak={sq} area={area}px -> {fn}")

    def loop(self):
        if self.pose is None:
            return
        if self.state == "WAIT_ODOM":
            self.state = "NAV"
        if self.state == "DONE":
            self.drive(0, 0); return
        pts, stop, act = SEGMENTS[self.seg]
        if self.state == "NAV":
            if self.path is None:
                self.path = catmull_rom(pts); self.idx = 0
                self.get_logger().info(f"Segmen {self.seg + 1}: {len(self.path)} titik jalur")
            v, w, self.idx, done = pure_pursuit(self.pose, self.path, self.idx,
                                                vmax=0.3 if act == "dock" else 0.8)
            self.drive(v, w)
            if time.time() - self.last_log > 2.0:
                self.last_log = time.time()
                err = min(math.dist(self.pose[:2], pt) for pt in self.path)
                self.get_logger().info(f"seg{self.seg + 1} pos=({self.pose[0]:.1f},{self.pose[1]:.1f}) "
                                       f"yaw={math.degrees(self.pose[2]):.0f} error_jalur={err:.2f} m")
            if done:
                self.state = "ALIGN"
        elif self.state == "ALIGN":
            err = wrap(stop[2] - self.pose[2])
            self.drive(0, max(-1.0, min(1.0, 1.5 * err)))
            if abs(err) < 0.05:
                self.drive(0, 0); self.t0 = time.time(); self.state = "ACT"
        elif self.state == "ACT":
            self.drive(0, 0)
            if time.time() - self.t0 > 1.5:
                if act and act.startswith("photo"):
                    self.take_photo(act)
                self.seg += 1; self.path = None
                if self.seg >= len(SEGMENTS):
                    self.get_logger().info("SELESAI: docking berhasil"); self.state = "DONE"
                else:
                    self.state = "NAV"


def main():
    rclpy.init(); rclpy.spin(Mission()); rclpy.shutdown()


if __name__ == "__main__":
    main()
