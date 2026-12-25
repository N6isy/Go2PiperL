"""可插拔 6-DoF 抓取后端抽象接口（同时预留板端 TensorRT 神经抓取 HTTP 客户端）。"""
from __future__ import annotations

from abc import ABC, abstractmethod
import json
import urllib.request
import numpy as np

from .models import GraspCandidate6DoF, LocalPointCloudScene


class BaseGrasp6DoFGenerator(ABC):
    """6-DoF 抓取候选生成器统一接口（所有后端共享下游安全与运动学过滤栈）。"""

    @abstractmethod
    def generate(self, scene: LocalPointCloudScene) -> list[GraspCandidate6DoF]:
        raise NotImplementedError


class RemoteTrtGraspBackend(BaseGrasp6DoFGenerator):
    """板端宿主机 TensorRT 神经 6-DoF 抓取服务客户端（未来对接 VGN / Contact-GraspNet TRT）。"""

    def __init__(
        self,
        url: str = "http://127.0.0.1:18871",
        *,
        pregrasp_distance_m: float = 0.08,
        lift_distance_m: float = 0.10,
        timeout_s: float = 2.5,
    ) -> None:
        self.url = url.rstrip("/")
        self.pregrasp_distance_m = float(pregrasp_distance_m)
        self.lift_distance_m = float(lift_distance_m)
        self.timeout_s = float(timeout_s)

    def is_healthy(self) -> bool:
        try:
            with urllib.request.urlopen(f"{self.url}/health", timeout=0.35) as resp:
                return bool(json.loads(resp.read().decode("utf-8")).get("ready"))
        except Exception:
            return False

    def generate(self, scene: LocalPointCloudScene) -> list[GraspCandidate6DoF]:
        payload = json.dumps(
            dict(
                points_base=scene.object_points_base.astype(np.float32).tolist(),
                normals_base=scene.object_normals_base.astype(np.float32).tolist(),
                plane_normal=scene.support_plane_normal.tolist(),
                plane_offset=float(scene.support_plane_offset),
            )
        ).encode("utf-8")
        req = urllib.request.Request(
            f"{self.url}/predict_grasps",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            doc = json.loads(resp.read().decode("utf-8"))
        if not doc.get("ok"):
            raise RuntimeError(str(doc.get("error", "remote 6-DoF grasp backend failed")))

        out: list[GraspCandidate6DoF] = []
        pn = scene.support_plane_normal
        for item in doc.get("grasps", []):
            tcp = np.asarray(item["tcp_pose"], dtype=np.float64)
            pre = tcp.copy()
            pre[:3, 3] = tcp[:3, 3] - self.pregrasp_distance_m * tcp[:3, 2]
            lift = tcp.copy()
            lift[:3, 3] = tcp[:3, 3] + self.lift_distance_m * pn
            width = float(item["width_m"])
            opening = min(0.092, max(width + 0.016, 0.045))
            out.append(
                GraspCandidate6DoF(
                    tcp_pose=tcp,
                    pregrasp_pose=pre,
                    lift_pose=lift,
                    width_m=width,
                    approach_opening_m=opening,
                    close_target_m=max(0.0, width - 0.010),
                    score=float(item["score"]),
                    contact_p1_base=np.asarray(item.get("contact_p1", tcp[:3, 3]), dtype=np.float64),
                    contact_p2_base=np.asarray(item.get("contact_p2", tcp[:3, 3]), dtype=np.float64),
                    grasp_mode=str(item.get("grasp_mode", "neural_6dof")),
                    approach_tilt_deg=float(item.get("approach_tilt_deg", 0.0)),
                    backend=str(doc.get("backend", "remote_trt_6dof")),
                )
            )
        return out
