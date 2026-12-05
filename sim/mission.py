#!/usr/bin/env python3
"""Миссия: поиск опор, осмотр изоляторов, публикация в /insulators, возврат и посадка.
Эталонные данные генератора здесь не используются."""
import collections
import json
import math

import numpy as np
import rospy
import tf2_ros
from clover import srv
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf.transformations import quaternion_matrix

import vision

SAFE_Z = 2.2                  # выше опор
LOOK_Z = 0.9                  # высота осмотра
SCAN = [(2, 2), (6.5, 2), (11, 2), (11, 6.5), (6.5, 6.5), (2, 6.5), (2, 11), (6.5, 11), (11, 11)]


class Abort(Exception):
    pass


class Mission:
    def __init__(self):
        rospy.init_node("lep_inspection")
        self.stop = False
        self.towers = []              # {"id", "obs": [(xy, n, дальность)]}
        self.records = {}
        self.image = None
        self.bridge = CvBridge()
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf)
        for name in ("navigate", "get_telemetry"):
            rospy.wait_for_service(name)
        self.navigate = rospy.ServiceProxy("navigate", srv.Navigate)
        self.telemetry = rospy.ServiceProxy("get_telemetry", srv.GetTelemetry)
        self.land = rospy.ServiceProxy("land", Trigger)
        self.pub = rospy.Publisher("/insulators", String, queue_size=100)
        rospy.Subscriber("/mission/stop", Empty, lambda _: setattr(self, "stop", True))
        info = rospy.wait_for_message("front_camera/camera_info", CameraInfo, timeout=15)
        self.K = np.array(info.K, np.float64).reshape(3, 3)
        self.D = np.array(info.D, np.float64)
        rospy.Subscriber("front_camera/image_raw", Image, lambda m: setattr(self, "image", m), queue_size=1)
        rospy.Timer(rospy.Duration(1.0), lambda _: self.publish())

    def publish(self):
        for key in sorted(list(self.records)):
            self.pub.publish(String(json.dumps(self.records[key], ensure_ascii=False)))

    def check(self):
        if self.stop or rospy.is_shutdown():
            raise Abort()

    def fly(self, x, y, z, yaw=float("nan"), frame="aruco_map", speed=0.8, arm=False, timeout=60):
        self.check()
        res = self.navigate(x=x, y=y, z=z, yaw=yaw, speed=speed, frame_id=frame, auto_arm=arm)
        if not res.success:
            raise RuntimeError(res.message)
        start = rospy.get_time()
        while rospy.get_time() - start < timeout:
            self.check()
            t = self.telemetry(frame_id="navigate_target")
            if math.sqrt(t.x ** 2 + t.y ** 2 + t.z ** 2) < 0.15:
                return
            rospy.sleep(0.2)
        raise RuntimeError("точка не достигнута")

    def frame(self):
        """Свежий кадр и положение камеры в момент съёмки."""
        self.check()
        after = rospy.Time.now()
        while True:
            msg = rospy.wait_for_message("front_camera/image_raw", Image, timeout=10)
            if msg.header.stamp >= after:
                break
        try:
            tr = self.tf.lookup_transform("aruco_map", "front_camera_optical",
                                          msg.header.stamp, rospy.Duration(1.0)).transform
        except tf2_ros.TransformException as e:
            rospy.logwarn_throttle(5, str(e))
            return None
        q, p = tr.rotation, tr.translation
        R = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
        return self.bridge.imgmsg_to_cv2(msg, "bgr8"), R, np.array([p.x, p.y, p.z])

    def observe(self, frames):
        for _ in range(frames):
            f = self.frame()
            if f is None:
                continue
            img, R, t = f
            for corners in vision.find_plates(img):
                res = vision.tower_from_plate(corners, self.K, self.D, R, t)
                if res is None:
                    continue
                xy, n = res
                dist = float(np.linalg.norm(xy - t[:2]))
                if dist > 7 or not (-0.5 < xy[0] < 13.5 and -0.5 < xy[1] < 13.5):
                    continue
                near = [w for w in self.towers if np.linalg.norm(self.estimate(w)[0] - xy) < 0.9]
                if near:
                    near[0]["obs"].append((xy, n, dist))
                else:
                    self.towers.append({"id": len(self.towers) + 1, "obs": [(xy, n, dist)]})
                    rospy.loginfo("найдена опора %d: %.2f %.2f", len(self.towers), *xy)

    @staticmethod
    def estimate(tower):
        """Медиана по самым близким наблюдениям."""
        obs = sorted(tower["obs"], key=lambda o: o[2])
        obs = obs[:max(5, len(obs) // 4)]
        xy = np.median([o[0] for o in obs], axis=0)
        n = np.median([o[1] for o in obs], axis=0)
        return xy, n / np.linalg.norm(n)

    def confirmed(self):
        good = [w for w in self.towers if len(w["obs"]) >= 3]
        return sorted(good, key=lambda w: -len(w["obs"]))[:3]

    def search(self):
        for x, y in SCAN:
            self.fly(x, y, SAFE_Z)
            for k in range(8):
                self.fly(x, y, SAFE_Z, yaw=k * math.pi / 4)
                rospy.sleep(1.0)
                self.observe(3)
            if len(self.confirmed()) == 3:
                return

    def search_along_line(self):
        """Вторая попытка: опоры стоят в линию, а таблички смотрят вдоль неё.
        Смотрим вдоль направления найденных опор с обеих сторон."""
        visited = []
        for tower in list(self.confirmed()):
            xy, n = self.estimate(tower)
            side = np.array([-n[1], n[0]])
            for reach in (3.0, -3.0, 6.0, -6.0):
                for shift in (1.2, -1.2):
                    p = np.clip(xy + n * reach + side * shift, 0.3, 12.7)
                    if any(np.linalg.norm(p - q) < 1.0 for q in visited):
                        continue
                    visited.append(p)
                    back = xy - p                      # сначала в сторону известной опоры
                    base = math.atan2(back[1], back[0])
                    for turn in (0.0, 0.7, -0.7, math.pi, math.pi - 0.7, math.pi + 0.7):
                        self.fly(p[0], p[1], SAFE_Z, yaw=base + turn)
                        rospy.sleep(1.0)
                        self.observe(4)
                    if len(self.confirmed()) == 3:
                        return

    def ordered(self):
        """Опоры по порядку вдоль линии, первой идёт ближняя к старту крайняя."""
        towers = self.confirmed()
        if len(towers) < 2:
            return towers
        pos = lambda w: self.estimate(w)[0]
        ends = max(((a, b) for a in towers for b in towers),
                   key=lambda p: np.linalg.norm(pos(p[0]) - pos(p[1])))
        first = min(ends, key=lambda w: np.linalg.norm(pos(w)))
        return sorted(towers, key=lambda w: np.linalg.norm(pos(w) - pos(first)))

    def inspect(self, tower, others):
        xy, n = self.estimate(tower)
        gaps = [np.linalg.norm(self.estimate(o)[0] - xy) for o in others if o is not tower]
        d = max(1.15, min([1.5] + [g - 0.8 for g in gaps]))
        votes = collections.defaultdict(collections.Counter)
        for attempt in range(2):                      # подлёт и уточнение
            view = xy + n * (d + 0.15)              # камера вынесена вперёд
            yaw = vision.yaw_to(n)
            self.fly(view[0], view[1], SAFE_Z, yaw)
            self.fly(view[0], view[1], LOOK_Z, yaw, speed=0.4)
            rospy.sleep(3.0)
            self.observe(12)
            xy, n = self.estimate(tower)
            for _ in range(10):
                f = self.frame()
                if f is None:
                    continue
                img, R, t = f
                for number, color in vision.insulator_colors(img, xy, n, self.K, self.D, R, t).items():
                    votes[number][color] += 1
            self.save(tower, votes)
            self.fly(view[0], view[1], SAFE_Z, yaw, speed=0.4)
            if len(votes) == 4:
                break
            votes.clear()

    def save(self, tower, votes):
        xy = self.estimate(tower)[0]
        for number, count in votes.items():
            color = count.most_common(1)[0][0]
            self.records[(tower["id"], number)] = {
                "tower_id": tower["id"], "x": round(float(xy[0]), 3), "y": round(float(xy[1]), 3),
                "number": number, "color": color, "state": vision.STATES[color]}
        self.publish()

    def run(self):
        airborne = False
        try:
            airborne = True
            self.fly(0, 0, 1.2, frame="body", arm=True, speed=0.5)
            rospy.sleep(3)
            self.fly(0.5, 0.5, SAFE_Z)
            self.search()
            if len(self.confirmed()) < 3:
                self.search_along_line()
            line = self.ordered()
            rospy.loginfo("опор для осмотра: %d", len(line))
            for tower in line:
                self.inspect(tower, line)
            self.fly(0, 0, SAFE_Z)
            self.fly(0, 0, 1.0, speed=0.4)
            rospy.sleep(3)
        except Abort:
            rospy.logwarn("миссия прервана, посадка")
        finally:
            if airborne and not rospy.is_shutdown():
                self.land()
                while self.telemetry().armed and not rospy.is_shutdown():
                    rospy.sleep(0.5)
            self.publish()
            rospy.loginfo("миссия завершена, записей: %d", len(self.records))
            rospy.sleep(3)


if __name__ == "__main__":
    Mission().run()
