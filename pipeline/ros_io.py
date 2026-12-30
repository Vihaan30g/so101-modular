"""The pipeline's connection to ROS: read the camera, and ask the task node to pick and place."""
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import CollisionObject
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from shape_msgs.msg import Mesh, MeshTriangle
from so101_interfaces.action import PickPlace
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def to_pose(T):
    p = Pose(); p.position.x, p.position.y, p.position.z = map(float, T[:3, 3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, Rotation.from_matrix(T[:3, :3]).as_quat())
    return p


def to_object(name, hull):
    """Solid object whose origin is the middle of its bounding box, axes parallel to the base."""
    v = np.array(hull["vertices"]); c = (v.min(0) + v.max(0)) / 2; T = np.eye(4); T[:3, 3] = c
    o = CollisionObject(); o.header.frame_id = "base_link"; o.id = name; o.operation = CollisionObject.ADD; o.pose = to_pose(T)
    m = Mesh(vertices=[Point(x=float(x), y=float(y), z=float(z)) for x, y, z in v - c],
             triangles=[MeshTriangle(vertex_indices=t) for t in hull["triangles"]])
    o.meshes, o.mesh_poses = [m], [Pose()]
    return o


class RosIO:
    def __init__(self):
        rclpy.init()
        self.node = Node("so101_pipeline", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self.node)
        self.client = ActionClient(self.node, PickPlace, "pick_place")
        self.executor = SingleThreadedExecutor(); self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True); self.running = True; self.thread.start()

    def _spin(self):
        while self.running and rclpy.ok():
            try:
                self.executor.spin_once(timeout_sec=0.2)
            except Exception as e:                                  # e.g. a subscription removed while it was being read
                if self.running: print(f"  (ROS: {type(e).__name__}: {e}; continuing)", flush=True)

    def close(self):
        self.running = False; self.thread.join(5)
        self.executor.shutdown(); self.node.destroy_node(); rclpy.try_shutdown()

    def _wait(self, future, timeout, what):
        done = threading.Event(); future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise self._failed(f"timeout: {what}")
        return future.result()

    @staticmethod
    def _failed(text):
        from __main__ import StageFailed
        return StageFailed(text)

    def joints(self):
        """Current joint angles by name."""
        got = {}; done = threading.Event()
        sub = self.node.create_subscription(JointState, "/joint_states", lambda m: (got.update(zip(m.name, m.position)), done.set()), 5)
        ok = done.wait(10.0); self.node.destroy_subscription(sub)
        if not ok: raise self._failed("no joint states. Is the simulation running?")
        return got

    def capture(self, timeout=20.0):
        """One colour image and one depth image with the same time stamp, taken after this call. Metres, optical frame."""
        got, done, start = {}, threading.Event(), []

        def store(kind):
            def cb(m):
                key = (m.header.stamp.sec, m.header.stamp.nanosec); start.append(key)
                if key == min(start): return                    # the first image may show an older moment
                got.setdefault(key, {})[kind] = m
                if len(got[key]) == 3 and "all" not in got: got["all"] = got[key]; done.set()
            return cb
        subs = [self.node.create_subscription(t, topic, store(k), 5)      # reliable: lost pieces of an image are sent again
                for k, t, topic in (("rgb", Image, "/camera/color"), ("depth", Image, "/camera/depth"), ("info", CameraInfo, "/camera/camera_info"))]
        ok = done.wait(timeout)
        for s in subs: self.node.destroy_subscription(s)
        if not ok:
            raise self._failed("no camera images. Is the simulation running?")
        m = got["all"]; h, w = m["rgb"].height, m["rgb"].width
        assert m["rgb"].encoding == "rgb8" and m["depth"].encoding == "32FC1", (m["rgb"].encoding, m["depth"].encoding)
        rgb = np.frombuffer(m["rgb"].data, np.uint8).reshape(h, w, 3)
        depth = np.frombuffer(m["depth"].data, np.float32).reshape(h, w).copy(); depth[~np.isfinite(depth)] = 0
        t = self.tf.lookup_transform("base_link", "camera_optical_frame", Time(), rclpy.duration.Duration(seconds=5.0)).transform
        T = np.eye(4); T[:3, :3] = Rotation.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]).as_matrix()
        T[:3, 3] = t.translation.x, t.translation.y, t.translation.z
        return rgb, depth, np.array(m["info"].k).reshape(3, 3), T

    def recover(self):
        """Open the hand and drive home. Returns True when the arm is home."""
        c = self.node.create_client(Trigger, "recover")
        if not c.wait_for_service(10.0): raise self._failed("the task node is not running (./so101 logs ros)")
        return self._wait(c.call_async(Trigger.Request()), 60, "recover").success

    def pick_place(self, grasps, costs, target, obstacles, places, timeout, execute):
        g = PickPlace.Goal(); g.grasps.header.frame_id = "base_link"; g.grasps.poses = [to_pose(T) for T in grasps]
        g.costs = [float(c) for c in costs]; g.target = to_object("target", target)
        g.obstacles = [to_object(f"obstacle_{i}", h) for i, h in enumerate(obstacles)]
        g.places = [Point(x=float(x), y=float(y)) for x, y in places]; g.plan_timeout = float(timeout); g.execute = execute
        if not self.client.wait_for_server(10.0):
            raise self._failed("the task node is not running (./so101 logs ros)")
        handle = self._wait(self.client.send_goal_async(g), 10, "task node did not answer")
        if not handle.accepted:
            raise self._failed("the task node refused the request; it may be busy")
        try:
            r = self._wait(handle.get_result_async(), timeout + 180, "pick and place").result
        except BaseException:
            handle.cancel_goal_async(); raise
        return dict(success=r.success, message=r.message, grasp=r.grasp_index, plan_seconds=r.plan_seconds, execute_seconds=r.execute_seconds,
                    stages=dict(name=list(r.stage_names), solutions=list(map(int, r.stage_solutions)), failures=list(map(int, r.stage_failures)),
                                comment=list(r.stage_comments)))
