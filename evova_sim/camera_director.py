"""시연용 카메라 연출 (Unity Cinemachine처럼 스크립트로 카메라를 움직임).

뷰포트 카메라를 프레임마다 직접 움직임. 연출 중에 사용자가 마우스로 뷰포트를 움직이면 바로 멈추고 손으로 넘김.
시나리오는 Director 메서드가 돌려주는 단계를 yield하는 제너레이터 함수임 (camera_scenarios.py 참고).

카메라 위치는 기준 좌표계(frame)에 대한 상대값으로 다룸.
- "world": 장면 좌표
- "slot": 차량 자리(/World/CarSlot). 자리를 옮기면 같이 따라감
- "vehicle": 우리 차. 주행 중에는 물리 엔진의 현재 위치와 방향을 씀
"""

import builtins
import json
import math
import os
from dataclasses import dataclass

import omni.kit.app
import omni.timeline
import omni.usd
from omni.kit.viewport.utility.camera_state import ViewportCameraState
from omni.physx import get_physx_interface
from pxr import Gf, Usd, UsdGeom

SLOT_PATH = "/World/CarSlot"
CONTROLLER_KEY = "_evova_cruise_controller"
DIRECTOR_KEY = "_evova_camera_director"
SHOTS_FILE = os.path.join("scenes", "camera_shots.json")

# 사용자가 뷰포트를 움직였다고 볼 카메라 위치 차이 (m)
USER_TAKEOVER_M = 0.05
STOPPED_KMH = 0.5


@dataclass
class Pose:
    """기준 좌표계(frame)에 대한 카메라 위치(eye)와 바라보는 점(target)."""

    frame: str
    eye: tuple
    target: tuple

    def to_dict(self):
        return {"frame": self.frame, "eye": list(self.eye), "target": list(self.target)}

    @staticmethod
    def from_dict(d):
        return Pose(d["frame"], tuple(d["eye"]), tuple(d["target"]))


def _smoothstep(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3 - 2 * t)


def _lerp(a, b, t):
    return a + (b - a) * t


class Director:
    def __init__(self, project_root):
        self.project_root = project_root
        self._steps = None
        self._step = None
        self._sub = None
        self._last_eye = None
        self.on_status = None

    # --- 좌표계 ---

    def _stage(self):
        return omni.usd.get_context().get_stage()

    def _controller(self):
        return getattr(builtins, CONTROLLER_KEY, None)

    def frame_matrix(self, frame):
        if frame == "world":
            return Gf.Matrix4d(1.0)
        if frame == "slot":
            slot = self._stage().GetPrimAtPath(SLOT_PATH)
            return UsdGeom.Xformable(slot).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        if frame == "vehicle":
            return self._vehicle_matrix()
        raise ValueError(f"Unknown frame {frame!r}")

    def _vehicle_matrix(self):
        controller = self._controller()
        if controller is None:
            return Gf.Matrix4d(1.0)
        if omni.timeline.get_timeline_interface().is_playing():
            result = get_physx_interface().get_rigidbody_transformation(controller.vehicle_path)
            if result and result.get("ret_val"):
                p, r = result["position"], result["rotation"]  # 회전은 (x, y, z, w)
                m = Gf.Matrix4d(1.0)
                m.SetRotate(Gf.Quatd(r[3], r[0], r[1], r[2]))
                m.SetTranslateOnly(Gf.Vec3d(p[0], p[1], p[2]))
                return m
        prim = self._stage().GetPrimAtPath(controller.vehicle_path)
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    def resolve(self, pose):
        m = self.frame_matrix(pose.frame)
        return m.Transform(Gf.Vec3d(*pose.eye)), m.Transform(Gf.Vec3d(*pose.target))

    def to_local(self, frame, eye, target):
        inv = self.frame_matrix(frame).GetInverse()
        e, t = inv.Transform(Gf.Vec3d(*eye)), inv.Transform(Gf.Vec3d(*target))
        return Pose(frame, tuple(e), tuple(t))

    # --- 뷰포트 카메라 ---

    def camera(self):
        state = ViewportCameraState()
        return Gf.Vec3d(state.position_world), Gf.Vec3d(state.target_world)

    def _set_camera(self, eye, target):
        state = ViewportCameraState()
        state.set_position_world(Gf.Vec3d(eye), False)
        state.set_target_world(Gf.Vec3d(target), True)
        self._last_eye = Gf.Vec3d(eye)

    # --- 저장된 시점 ---

    def _shots_path(self):
        return os.path.join(self.project_root, SHOTS_FILE)

    def load_shots(self):
        path = self._shots_path()
        if not os.path.exists(path):
            return {}
        with open(path, encoding="utf-8") as f:
            return {k: Pose.from_dict(v) for k, v in json.load(f).items()}

    def save_shot(self, key, frame="slot"):
        """지금 뷰포트 시점을 frame 기준으로 저장함."""
        shots = self.load_shots()
        eye, target = self.camera()
        shots[key] = self.to_local(frame, eye, target)
        with open(self._shots_path(), "w", encoding="utf-8") as f:
            json.dump({k: v.to_dict() for k, v in sorted(shots.items())}, f, indent=2)
        return shots[key]

    def shot(self, key, default=None):
        return self.load_shots().get(key, default)

    # --- 재생 ---

    def play(self, scenario):
        """scenario(director) 제너레이터를 재생함. 이전 연출은 멈춤."""
        self.stop()
        self._steps = scenario(self)
        self._step = None
        self._last_eye = None
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._sub = stream.create_subscription_to_pop(self._on_update, name="evova camera director")

    @property
    def playing(self):
        return self._sub is not None

    def stop(self, reason=None):
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
        self._steps = None
        self._step = None
        if reason and self.on_status:
            self.on_status(reason)

    def _on_update(self, event):
        dt = event.payload.get("dt", 1.0 / 60.0)
        # 마지막으로 놓은 위치에서 벗어났으면 사용자가 뷰포트를 움직인 것으로 보고 손으로 넘김
        if self._last_eye is not None and (self.camera()[0] - self._last_eye).GetLength() > USER_TAKEOVER_M:
            self.stop("Camera: manual")
            return
        while True:
            if self._step is None:
                try:
                    self._step = next(self._steps)
                except StopIteration:
                    self.stop("Camera: done")
                    return
                self._step.begin(self)
            if self._step.update(self, dt):
                self._step = None
                continue
            return

    # --- 시나리오에서 쓰는 단계 ---

    def move_to(self, pose, seconds=1.0):
        """pose(Pose 또는 저장된 시점 이름)로 부드럽게 이동함. 대상이 움직여도 따라감."""
        if isinstance(pose, str):
            pose = self.shot(pose)
        return _MoveTo(pose, seconds) if pose else _Wait(seconds=0.0)

    def follow(self, frame="vehicle", eye=(-8.0, 0.0, 3.0), target=(6.0, 0.0, 0.5), smooth=0.3, until=None):
        """frame을 따라감. smooth는 따라붙는 데 걸리는 시간 상수(초)이고 클수록 느긋함."""
        return _Follow(Pose(frame, eye, target), smooth, until)

    def wait(self, seconds=None, until=None):
        return _Wait(seconds, until)

    def orbit(self, frame="slot", center=(0.0, 0.0, 0.7), degrees=30.0, seconds=4.0):
        """frame 기준 center를 중심으로 지금 카메라를 수직축 둘레로 돌림."""
        return _Orbit(frame, center, degrees, seconds)

    # --- 조건 ---

    def vehicle_position(self):
        return self._vehicle_matrix().ExtractTranslation()

    def near_slot(self, meters):
        def cond():
            slot = self.frame_matrix("slot").ExtractTranslation()
            return (self.vehicle_position() - slot).GetLength() < meters

        return cond

    def vehicle_stopped(self, seconds):
        state = {"since": None, "moved": False}

        def cond():
            controller = self._controller()
            if controller is None:
                return True
            speed = controller.speed_kmh
            if speed > 5.0:
                state["moved"] = True
            if not state["moved"] or speed > STOPPED_KMH:
                state["since"] = None
                return False
            now = omni.kit.app.get_app().get_time_since_start_s()
            state["since"] = state["since"] or now
            return now - state["since"] >= seconds

        return cond


class _MoveTo:
    def __init__(self, pose, seconds):
        self.pose, self.seconds = pose, max(seconds, 1e-3)

    def begin(self, d):
        self.from_eye, self.from_target = d.camera()
        self.t = 0.0

    def update(self, d, dt):
        self.t += dt
        k = _smoothstep(self.t / self.seconds)
        eye, target = d.resolve(self.pose)
        d._set_camera(_lerp(self.from_eye, eye, k), _lerp(self.from_target, target, k))
        return self.t >= self.seconds


class _Follow:
    def __init__(self, pose, smooth, until):
        self.pose, self.smooth, self.until = pose, max(smooth, 1e-3), until

    def begin(self, d):
        self.eye, self.target = d.camera()

    def update(self, d, dt):
        eye, target = d.resolve(self.pose)
        k = 1.0 - math.exp(-dt / self.smooth)
        self.eye = _lerp(self.eye, eye, k)
        self.target = _lerp(self.target, target, k)
        d._set_camera(self.eye, self.target)
        return bool(self.until and self.until())


class _Wait:
    def __init__(self, seconds=None, until=None):
        self.seconds, self.until = seconds, until

    def begin(self, d):
        self.t = 0.0

    def update(self, d, dt):
        self.t += dt
        if self.until is not None:
            return bool(self.until())
        return self.t >= (self.seconds or 0.0)


class _Orbit:
    def __init__(self, frame, center, degrees, seconds):
        self.frame, self.center, self.degrees, self.seconds = frame, center, degrees, max(seconds, 1e-3)

    def begin(self, d):
        self.eye, _ = d.camera()
        self.t = 0.0

    def update(self, d, dt):
        self.t += dt
        center = d.frame_matrix(self.frame).Transform(Gf.Vec3d(*self.center))
        angle = math.radians(self.degrees * _smoothstep(self.t / self.seconds))
        rel = self.eye - center
        rotated = Gf.Vec3d(
            rel[0] * math.cos(angle) - rel[1] * math.sin(angle),
            rel[0] * math.sin(angle) + rel[1] * math.cos(angle),
            rel[2],
        )
        d._set_camera(center + rotated, center)
        return self.t >= self.seconds


def get_director(project_root):
    """앱 전체에서 하나만 쓰는 연출기. 모듈을 다시 불러오면 새로 만듦."""
    old = getattr(builtins, DIRECTOR_KEY, None)
    if old is not None:
        old.stop()
    director = Director(project_root)
    setattr(builtins, DIRECTOR_KEY, director)
    return director
