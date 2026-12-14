"""Client for the standalone grasp cache (src/grasp/grasp_cache.py).

If the cache process is not running, get() returns None quickly and
ActionExecutor falls back to its own perception + grasp computation.
rclpy must be initialized before creating the client.
"""
import threading

import numpy as np
import open3d as o3d

from src.grasp.grasp_generation import save_grasp_meshes

GET_SERVICE = "/grasp_cache/get"
ACTIVE_SERVICE = "/grasp_cache/set_active"
WAIT_SERVICE_SEC = 3.0    # first DDS discovery of the cache services takes ~2 s
GET_TIMEOUT_SEC = 30.0     # covers a synchronous recompute (~5-12 s)
ACTIVE_TIMEOUT_SEC = 2.0


class CachedGrasp:
    """Same fields ActionExecutor uses from GraspCacheEntry."""

    def __init__(self, npz_path):
        d = np.load(npz_path, allow_pickle=False)
        self.cls = str(d["cls"])
        self.points = d["points"]
        self.colors = d["colors"]
        self.center_world_points = d["center_world_points"]
        self.poses = (d["pose1_pos"], d["pose1_orn"], d["pose2_pos"], d["pose2_orn"])
        self._obj_mesh_path = str(d["obj_mesh_path"])
        self._gripper_mesh_path = str(d["gripper_mesh_path"])

    def save_meshes(self, save_dir, file_prefix=""):
        if save_dir is None or not self._obj_mesh_path or not self._gripper_mesh_path:
            return
        obj = o3d.io.read_triangle_mesh(self._obj_mesh_path)
        gripper = o3d.io.read_triangle_mesh(self._gripper_mesh_path)
        save_grasp_meshes(save_dir, file_prefix, obj, [gripper])


class GraspCacheClient:
    def __init__(self, node_name="grasp_cache_client"):
        import rclpy
        from action_interfaces.srv import FetchSegCloud

        self._rclpy = rclpy
        self._srv_type = FetchSegCloud
        self._node = rclpy.create_node(node_name)
        self._get = self._node.create_client(FetchSegCloud, GET_SERVICE)
        self._set_active = self._node.create_client(FetchSegCloud, ACTIVE_SERVICE)
        self._lock = threading.Lock()  # the node is spun only inside _call

    def _call(self, client, text, timeout):
        with self._lock:
            if not client.wait_for_service(timeout_sec=WAIT_SERVICE_SEC):
                return None
            req = self._srv_type.Request()
            req.target_label = text
            future = client.call_async(req)
            self._rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
            if not future.done():
                future.cancel()
                return None
            return future.result()

    def get(self, target):
        """CachedGrasp for target, or None (cache not running, not visible, or failed)."""
        res = self._call(self._get, target, GET_TIMEOUT_SEC)
        if res is None:
            print("⚠️ Grasp cache not reachable, using the online pipeline.")
            return None
        if not res.success:
            print(f"⚠️ Grasp cache: {res.message}")
            return None
        try:
            return CachedGrasp(res.message)
        except Exception as e:
            print(f"⚠️ Grasp cache: cannot read {res.message}: {e}")
            return None

    def set_active(self, targets):
        """Classes the current plan handles; [] when the plan is finished."""
        targets = sorted({t for t in targets if t})
        res = self._call(self._set_active, ",".join(targets), ACTIVE_TIMEOUT_SEC)
        if res is None:
            print("⚠️ Grasp cache not reachable (set_active).")
