"""Asynchronous grasp pose cache, run as its own process:

    cd high_level && python3 src/grasp/grasp_cache.py

A background loop runs YOLO on the latest RealSense and ZED-right frames
(read from ROS topics). When an object has stayed still for STABLE_FRAMES
frames and has moved more than RECOMPUTE_DIST from where its grasp was last
computed, a worker thread recomputes its grasp with the same chain as
ActionExecutor.action_perceive + action_grasp:

    SAM (box prompt) -> mask pixels + depth -> world points -> z filter
    -> preprocess_pointcloud -> compute_obb -> GraspGeneration.final_compute_poses

Services (type action_interfaces/srv/FetchSegCloud, field target_label):
  /grasp_cache/get         target_label = class. Checks the cached center
                           against the latest detection, recomputes if they
                           disagree, writes the result to EXPORT_DIR and
                           returns the .npz path in `message`.
  /grasp_cache/set_active  target_label = comma separated classes of the plan
                           being executed ("" clears). Active classes are not
                           recomputed in the background (the arm is handling
                           them); /grasp_cache/get still works for them.

1.main.py talks to it through src/grasp/grasp_cache_client.py.
"""
import os
import sys
from pathlib import Path

_HIGH_LEVEL = Path(__file__).resolve().parents[2]
if __name__ == "__main__":
    # Model paths in the project are relative to high_level/
    os.chdir(_HIGH_LEVEL)
for _p in (str(_HIGH_LEVEL), str(_HIGH_LEVEL / "src")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import threading
import time
import traceback
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np
import open3d as o3d
from ultralytics import YOLO

from src.pixel_world.pixel_and_world import pixels_to_world_realsense, pixels_to_world_right
from src.execute.utils import filter_out_pcd_by_z, preprocess_pointcloud
from src.grasp.bounding_box import compute_obb
from src.grasp.grasp_generation import GraspGeneration
from src.VLM_agent.OwlViT_FastSAM_SAM import mask_realsense, YOLO_MODEL_PATH, YOLO_CONF


# ---------------- Parameters ----------------
DETECT_PERIOD = 0.2       # s, one YOLO pass over both cameras (~5 Hz)
STABLE_FRAMES = 5         # N consecutive detections needed to call an object still
STABLE_EPS = 0.005        # m, max distance of those detections from their mean
RECOMPUTE_DIST = 0.02     # m, still object moved this far from the cached center -> recompute
CHECK_TOL = 0.02          # m, get: latest detection vs cached center tolerance
MAX_DET_AGE = 1.0         # s, get: a detection older than this counts as not visible
DEPTH_PATCH = 2           # half size of the depth patch around the box center
ACTIVE_TIMEOUT = 600.0    # s, safety: active classes unlock by themselves if main never clears them
Z_FILTER_THRESHOLD = 0.01 # m, same as ActionExecutor.z_filter_threshold

EXPORT_DIR = Path("/tmp/grasp_cache")
GET_SERVICE = "/grasp_cache/get"
ACTIVE_SERVICE = "/grasp_cache/set_active"

# Each class is perceived by exactly one camera, as in action_perceive
CAMERAS = {
    "zedr": {
        "rgb": "/zedr/zed_node/rgb/image_rect_color",
        "depth": "/zedr/zed_node/depth/depth_registered",
        "depth_scale": 1.0,                 # already meters
        "to_world": pixels_to_world_right,
        "mask": None,
        "classes": {"banana", "tomato", "sponge"},
    },
    "realsense": {
        "rgb": "/camera/camera/color/image_raw",
        "depth": "/camera/camera/aligned_depth_to_color/image_raw",
        "depth_scale": 0.001,               # mm -> m, as image_saver does
        "to_world": pixels_to_world_realsense,
        "mask": mask_realsense,
        "classes": {"detergent bottle", "juice", "ketchup bottle"},
    },
}


@dataclass
class Detection:
    cls: str
    cam: str
    box: tuple                 # (x1, y1, x2, y2) pixels
    center: np.ndarray         # world xyz of the box center
    bgr: np.ndarray            # full frame, unmasked
    depth: np.ndarray          # meters
    t: float                   # time.monotonic() when detected


@dataclass
class GraspCacheEntry:
    cls: str
    det_center: np.ndarray     # detection center the grasp was computed from
    points: np.ndarray         # object point cloud (world)
    colors: np.ndarray
    center_world_points: np.ndarray  # (1, 3), seg center pixel in world
    poses: tuple               # pose1_pos, pose1_orn, pose2_pos, pose2_orn
    obj_mesh: object = None
    gripper_meshes: object = None
    t: float = field(default_factory=time.monotonic)

    def export(self, out_dir: Path) -> str:
        """Write the entry as <cls>.npz (+ meshes as .ply) and return the npz path."""
        out_dir.mkdir(parents=True, exist_ok=True)
        stem = self.cls.replace(" ", "_")
        obj_path = gripper_path = ""
        if self.obj_mesh is not None and self.gripper_meshes is not None:
            obj_path = str(out_dir / f"{stem}_object.ply")
            gripper_path = str(out_dir / f"{stem}_gripper.ply")
            combined = o3d.geometry.TriangleMesh()
            for m in self.gripper_meshes:
                combined += m
            o3d.io.write_triangle_mesh(obj_path, self.obj_mesh)
            o3d.io.write_triangle_mesh(gripper_path, combined)
        p1, o1, p2, o2 = self.poses
        npz_path = out_dir / f"{stem}.npz"
        tmp = out_dir / f".{stem}.tmp.npz"
        np.savez(tmp, cls=self.cls, points=self.points, colors=self.colors,
                 center_world_points=self.center_world_points,
                 pose1_pos=np.asarray(p1), pose1_orn=np.asarray(o1),
                 pose2_pos=np.asarray(p2), pose2_orn=np.asarray(o2),
                 obj_mesh_path=obj_path, gripper_mesh_path=gripper_path)
        os.replace(tmp, npz_path)
        return str(npz_path)


class GraspCache:
    def __init__(self, sam_segmenter, z_filter_threshold=Z_FILTER_THRESHOLD):
        self._sam = sam_segmenter
        self._z_thr = z_filter_threshold
        self._yolo = YOLO(YOLO_MODEL_PATH)
        self._cls_to_cam = {c: cam for cam, cfg in CAMERAS.items() for c in cfg["classes"]}

        self._lock = threading.Lock()            # guards the state below
        self._compute_lock = threading.Lock()    # one grasp computation at a time
        self._cond = threading.Condition(self._lock)
        self._msgs = {}          # cam -> (rgb_msg, depth_msg)
        self._last_stamp = {}    # cam -> stamp of the last processed frame
        self._latest = {}        # cls -> Detection
        self._history = {c: deque(maxlen=STABLE_FRAMES) for c in self._cls_to_cam}
        self._entries = {}       # cls -> GraspCacheEntry
        self._failed = {}        # cls -> center where computation failed (no retry until it moves)
        self._pending = set()
        self._computing = set()
        self._active = set()
        self._active_until = 0.0
        self._stop = threading.Event()

    # ---------------- public ----------------
    def start(self):
        self._start_ros()
        threading.Thread(target=self._detect_loop, daemon=True, name="grasp_cache_detect").start()
        threading.Thread(target=self._worker_loop, daemon=True, name="grasp_cache_worker").start()
        print("🟢 Grasp cache started.")

    def stop(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()

    def set_active(self, targets):
        with self._cond:
            self._active = {t for t in targets if t in self._cls_to_cam}
            self._active_until = time.monotonic() + ACTIVE_TIMEOUT
            self._pending -= self._active
            for c in self._active:
                self._history[c].clear()
        print(f"🔒 Grasp cache: active (no background recompute) = {sorted(self._active) or 'none'}")

    def get(self, target) -> Optional[GraspCacheEntry]:
        """Return a grasp for target that matches the latest detection, or None
        (not a cached class, not visible, or computation failed)."""
        if target not in self._cls_to_cam:
            return None
        with self._compute_lock:
            with self._lock:
                det = self._latest.get(target)
                entry = self._entries.get(target)
            if det is None or time.monotonic() - det.t > MAX_DET_AGE:
                print(f"⚠️ Grasp cache: '{target}' not detected recently.")
                return None
            if entry is not None:
                dist = float(np.linalg.norm(det.center - entry.det_center))
                if dist <= CHECK_TOL:
                    print(f"⚡ Grasp cache hit for '{target}' (offset {dist*100:.1f} cm).")
                    return entry
                print(f"🔄 Grasp cache stale for '{target}' (offset {dist*100:.1f} cm), recomputing.")
            else:
                print(f"🔄 Grasp cache miss for '{target}', computing now.")
            return self._compute(det)

    # ---------------- ROS ----------------
    def _start_ros(self):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.callback_groups import ReentrantCallbackGroup
        from sensor_msgs.msg import Image
        from message_filters import Subscriber, ApproximateTimeSynchronizer
        from cv_bridge import CvBridge
        from action_interfaces.srv import FetchSegCloud

        if not rclpy.ok():
            rclpy.init()
        self._bridge = CvBridge()
        self._node = rclpy.create_node("grasp_cache")
        self._syncs = []
        for cam, cfg in CAMERAS.items():
            rgb_sub = Subscriber(self._node, Image, cfg["rgb"])
            depth_sub = Subscriber(self._node, Image, cfg["depth"])
            sync = ApproximateTimeSynchronizer([rgb_sub, depth_sub], queue_size=10, slop=0.1)
            sync.registerCallback(lambda rgb, depth, cam=cam: self._on_frame(cam, rgb, depth))
            self._syncs.append((rgb_sub, depth_sub, sync))

        # get may take seconds (sync recompute); keep it off the image callbacks
        group = ReentrantCallbackGroup()
        self._node.create_service(FetchSegCloud, GET_SERVICE, self._srv_get, callback_group=group)
        self._node.create_service(FetchSegCloud, ACTIVE_SERVICE, self._srv_set_active, callback_group=group)

        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(self._node)
        threading.Thread(target=executor.spin, daemon=True, name="grasp_cache_ros").start()

    def _srv_get(self, request, response):
        target = request.target_label.strip()
        entry = self.get(target)
        if entry is None:
            response.success = False
            response.message = f"no grasp for '{target}'"
            return response
        try:
            response.message = entry.export(EXPORT_DIR)
            response.success = True
        except Exception as e:
            traceback.print_exc()
            response.success = False
            response.message = f"export failed: {e}"
        return response

    def _srv_set_active(self, request, response):
        targets = [t.strip() for t in request.target_label.split(",") if t.strip()]
        self.set_active(targets)
        response.success = True
        response.message = ",".join(sorted(self._active))
        return response

    def _on_frame(self, cam, rgb_msg, depth_msg):
        # Only keep the messages, conversion happens at detection rate
        with self._lock:
            self._msgs[cam] = (rgb_msg, depth_msg)

    # ---------------- detection ----------------
    def _detect_loop(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            for cam in CAMERAS:
                try:
                    self._detect_once(cam)
                except Exception:
                    traceback.print_exc()
            time.sleep(max(0.0, DETECT_PERIOD - (time.monotonic() - t0)))

    def _detect_once(self, cam):
        cfg = CAMERAS[cam]
        with self._lock:
            msgs = self._msgs.get(cam)
        if msgs is None:
            return
        rgb_msg, depth_msg = msgs
        stamp = (rgb_msg.header.stamp.sec, rgb_msg.header.stamp.nanosec)
        if self._last_stamp.get(cam) == stamp:
            return
        self._last_stamp[cam] = stamp

        bgr = self._bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
        depth = self._bridge.imgmsg_to_cv2(depth_msg, "passthrough").astype(np.float32) * cfg["depth_scale"]
        yolo_img = cfg["mask"](bgr.copy()) if cfg["mask"] else bgr

        result = self._yolo(yolo_img, conf=YOLO_CONF, verbose=False)[0]
        names = result.names
        best = {}  # cls -> (conf, box); highest confidence per class, as detect_and_segment does
        for box, conf, c in zip(result.boxes.xyxy.cpu().numpy(),
                                result.boxes.conf.cpu().numpy(),
                                result.boxes.cls.cpu().numpy()):
            name = names[int(c)].lower()
            if name in cfg["classes"] and (name not in best or conf > best[name][0]):
                best[name] = (conf, box)

        now = time.monotonic()
        for cls in cfg["classes"]:
            det = None
            if cls in best:
                x1, y1, x2, y2 = (int(v) for v in best[cls][1])
                center = self._box_center_world(cfg, depth, x1, y1, x2, y2)
                if center is not None:
                    det = Detection(cls, cam, (x1, y1, x2, y2), center, bgr, depth, now)
            self._update_track(cls, det)

    @staticmethod
    def _box_center_world(cfg, depth, x1, y1, x2, y2):
        h, w = depth.shape[:2]
        u = min(max((x1 + x2) // 2, 0), w - 1)
        v = min(max((y1 + y2) // 2, 0), h - 1)
        patch = depth[max(v - DEPTH_PATCH, 0):v + DEPTH_PATCH + 1,
                      max(u - DEPTH_PATCH, 0):u + DEPTH_PATCH + 1]
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size == 0:
            return None
        world, _ = cfg["to_world"](np.array([[u, v]]), np.array([np.median(valid)]))
        return np.asarray(world)[0]

    def _is_active(self, cls):
        return cls in self._active and time.monotonic() < self._active_until

    def _needs_compute(self, cls, center):
        """Caller holds _lock."""
        if cls in self._computing or self._is_active(cls):
            return False
        entry = self._entries.get(cls)
        if entry is not None and np.linalg.norm(center - entry.det_center) <= RECOMPUTE_DIST:
            return False  # unchanged
        failed = self._failed.get(cls)
        if failed is not None and np.linalg.norm(center - failed) <= RECOMPUTE_DIST:
            return False  # already failed here, wait until it moves
        return True

    def _update_track(self, cls, det):
        with self._cond:
            hist = self._history[cls]
            if det is None:
                hist.clear()  # a missed frame breaks the "still" streak
                return
            self._latest[cls] = det
            hist.append(det.center)
            if len(hist) < STABLE_FRAMES:
                return
            pts = np.stack(hist)
            mean = pts.mean(axis=0)
            if np.max(np.linalg.norm(pts - mean, axis=1)) > STABLE_EPS:
                return  # still moving
            if cls not in self._pending and self._needs_compute(cls, mean):
                self._pending.add(cls)
                self._cond.notify()

    # ---------------- computation ----------------
    def _worker_loop(self):
        while not self._stop.is_set():
            with self._cond:
                while not self._pending and not self._stop.is_set():
                    self._cond.wait()
                if self._stop.is_set():
                    return
                cls = self._pending.pop()
                det = self._latest.get(cls)
            with self._compute_lock:
                with self._lock:
                    # Re-check: get() or an earlier job may have handled it meanwhile
                    if det is None or not self._needs_compute(cls, det.center):
                        continue
                print(f"🔧 Grasp cache: precomputing '{cls}' in background.")
                self._compute(det)

    def _compute(self, det: Detection) -> Optional[GraspCacheEntry]:
        """Caller holds _compute_lock. Records failures so the gate does not retry the same spot."""
        with self._lock:
            self._computing.add(det.cls)
        entry = None
        try:
            entry = self._compute_grasp(det)  # catches its own exceptions
        finally:
            with self._lock:
                self._computing.discard(det.cls)
                self._pending.discard(det.cls)
                if entry is not None:
                    self._failed.pop(det.cls, None)
                    self._entries[det.cls] = entry
                else:
                    self._failed[det.cls] = det.center
                    self._entries.pop(det.cls, None)  # an old grasp from another position is no longer valid
        return entry

    def _compute_grasp(self, det: Detection) -> Optional[GraspCacheEntry]:
        """Same chain as action_perceive (single camera) + action_grasp."""
        try:
            t0 = time.monotonic()
            cfg = CAMERAS[det.cam]
            masks = self._sam.segment_with_boxes(det.bgr, [det.box], multimask_output=False)
            if masks is None or len(masks) == 0:
                return None
            ys, xs = np.where(masks[0] > 0)
            if len(xs) == 0:
                print(f"❌ Grasp cache: empty SAM mask for '{det.cls}'.")
                return None

            rgb = cv2.cvtColor(det.bgr, cv2.COLOR_BGR2RGB)
            depths = det.depth[ys, xs]
            ok = np.isfinite(depths) & (depths > 0)
            xs, ys, depths = xs[ok], ys[ok], depths[ok]
            if len(xs) == 0:
                print(f"❌ Grasp cache: no valid depth in the mask of '{det.cls}'.")
                return None
            points, colors = cfg["to_world"](np.stack([xs, ys], axis=1), depths, rgb_img=rgb)

            cu, cv_ = int(xs.mean()), int(ys.mean())
            center_world_points, _ = cfg["to_world"](np.array([[cu, cv_]]), np.array([det.depth[cv_, cu]]))

            valid = ~np.isnan(points).any(axis=1)
            points, colors = filter_out_pcd_by_z(points[valid], colors[valid], self._z_thr)
            if len(points) == 0:
                return None
            pcd = preprocess_pointcloud(points, colors, voxel_size=0.005, nb_points=10, radius=0.02)
            points = np.asarray(pcd.points)
            colors = np.asarray(pcd.colors)
            if len(points) == 0:
                return None

            _, rotation_matrix, center = compute_obb(points)
            gen = GraspGeneration(use_anygrasp=False)
            gen.bbox_center = center
            gen.bbox_rotation_matrix = rotation_matrix
            p1, o1, p2, o2, _, _ = gen.final_compute_poses(
                points, colors, visualize=False, grasp_type='otherthings', save_dir=None)
            if p1 is None or o1 is None or p2 is None or o2 is None:
                print(f"❌ Grasp cache: no valid grasp for '{det.cls}'.")
                return None

            print(f"✅ Grasp cache: '{det.cls}' ready in {time.monotonic() - t0:.2f} s.")
            return GraspCacheEntry(
                cls=det.cls,
                det_center=det.center,
                points=points,
                colors=colors,
                center_world_points=np.asarray(center_world_points).reshape(1, 3),
                poses=(p1, o1, p2, o2),
                obj_mesh=getattr(gen, "last_obj_mesh", None),
                gripper_meshes=getattr(gen, "last_best_grasp_mesh", None),
            )
        except Exception:
            traceback.print_exc()
            return None


def main():
    import rclpy
    from src.VLM_agent.OwlViT_FastSAM_SAM import build_sam_segmenter

    rclpy.init()
    cache = GraspCache(build_sam_segmenter())
    cache.start()
    print(f"🟢 Services: {GET_SERVICE}, {ACTIVE_SERVICE}. Ctrl+C to quit.")
    try:
        while rclpy.ok():
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        cache.stop()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
