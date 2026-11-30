"""시연용 카메라 연출 (Unity Cinemachine처럼 스크립트로 카메라를 움직임).

뷰포트 카메라를 프레임마다 직접 움직임. 연출 중에 사용자가 마우스로 뷰포트를 움직이면 바로 멈추고 손으로 넘김.
시나리오는 단계(step) 목록이고, 단계 정의는 camera_scenarios.py의 JSON 형식을 따름.

카메라 위치는 기준 좌표계(frame)에 대한 상대값으로 다룸.
- "world": 장면 좌표
- "slot": 3DGS 자리(/World/SplatSlot). 자리를 옮기면 같이 따라감
- "vehicle": 우리 차. 주행 중에는 물리 엔진의 현재 위치와 방향을 씀

시간은 타임라인이 재생 중이면 시뮬레이션 시간, 멈춰 있으면 demo_clock(평소에는 실제 시간, 녹화 중에는 녹화 시간)으로 셈.
주행 장면은 차의 움직임과 맞고, 타임라인을 멈춘 채 하는 Load와 Build의 연출도 진행됨.
"""

import builtins
import math
from dataclasses import dataclass

import omni.kit.app
import omni.timeline
import omni.usd
from omni.kit.viewport.utility.camera_state import ViewportCameraState
from omni.physx import get_physx_interface
from pxr import Gf, Usd, UsdGeom

from . import demo_clock

SLOT_PATH = "/World/SplatSlot"
CONTROLLER_KEY = "_evova_cruise_controller"
DIRECTOR_KEY = "_evova_camera_director"
FRAMES = ("slot", "vehicle", "world")
# orbit 단계의 회전축 (기준 좌표계 방향). z는 옆으로 돌고, slot의 x(차 길이 방향)는 위아래로 넘어감.
ORBIT_AXES = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}

# 사용자가 뷰포트를 움직였다고 볼 카메라 위치 차이 (m)
USER_TAKEOVER_M = 0.05
STOPPED_KMH = 0.5
MOVING_KMH = 5.0


@dataclass
class Pose:
    """기준 좌표계(frame)에 대한 카메라 위치(eye)와 바라보는 점(target)."""

    frame: str
    eye: tuple
    target: tuple

    def to_dict(self):
        return {
            "frame": self.frame,
            "eye": [round(v, 4) for v in self.eye],
            "target": [round(v, 4) for v in self.target],
        }

    @staticmethod
    def from_dict(d):
        return Pose(d["frame"], tuple(d["eye"]), tuple(d["target"]))


def _smoothstep(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3 - 2 * t)


def _lerp(a, b, t):
    return a + (b - a) * t


def _hermite(times, points, t):
    """키프레임 시각(times)과 점(points)을 지나는 매끄러운 곡선 위의 점.

    가운데 키프레임에서는 앞뒤 키프레임 방향으로 지나가고, 처음과 끝에서는 천천히 출발하고 천천히 멈춤.
    """
    n = len(points)
    if n == 1 or t <= times[0]:
        return points[0]
    if t >= times[-1]:
        return points[-1]
    i = max(k for k in range(n - 1) if times[k] <= t)
    h = max(times[i + 1] - times[i], 1e-6)
    u = (t - times[i]) / h

    def tangent(k):
        if k in (0, n - 1):
            return points[k] * 0.0
        return (points[k + 1] - points[k - 1]) / max(times[k + 1] - times[k - 1], 1e-6)

    m0, m1 = tangent(i) * h, tangent(i + 1) * h
    u2, u3 = u * u, u * u * u
    return (
        points[i] * (2 * u3 - 3 * u2 + 1) + m0 * (u3 - 2 * u2 + u) + points[i + 1] * (-2 * u3 + 3 * u2) + m1 * (u3 - u2)
    )


class Director:
    def __init__(self, project_root):
        self.project_root = project_root
        self._steps = None
        self._step = None
        self._sub = None
        self._last_eye = None
        self._last_sim_time = None
        self._last_clock = None
        self.on_status = None
        self.manual = False  # 마지막 연출을 사용자가 뷰포트를 움직여 멈췄는지
        # 시나리오에서 이름으로 부르는 함수들 (이름 → 인자 없는 함수). 제어판이 채움.
        self.scripts = {}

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

    def convert(self, pose, frame):
        """pose를 지금 월드 위치 그대로 다른 기준 좌표계 값으로 바꿈."""
        return self.to_local(frame, *self.resolve(pose))

    # --- 뷰포트 카메라 ---

    def camera(self):
        state = ViewportCameraState()
        return Gf.Vec3d(state.position_world), Gf.Vec3d(state.target_world)

    def current_pose(self, frame):
        """지금 뷰포트 시점을 frame 기준 값으로 돌려줌 (편집 창의 Set from view)."""
        return self.to_local(frame, *self.camera())

    def _set_camera(self, eye, target):
        state = ViewportCameraState()
        state.set_position_world(Gf.Vec3d(eye), False)
        state.set_target_world(Gf.Vec3d(target), True)
        self._last_eye = Gf.Vec3d(eye)

    def go_to(self, pose):
        """연출 없이 바로 pose로 옮김 (편집 창의 Go to)."""
        self.stop()
        eye, target = self.resolve(pose)
        self._set_camera(eye, target)

    # --- 재생 ---

    @property
    def playing(self):
        return self._sub is not None

    def play_spec(self, spec):
        """JSON 형식 시나리오({"steps": [...]})를 재생함. 이전 연출은 멈춤."""
        steps = list(spec.get("steps", []))

        def scenario(_director):
            for step in steps:
                yield self.build_step(step)

        self.play(scenario)

    def play(self, scenario):
        """scenario(director) 제너레이터를 재생함. 이전 연출은 멈춤."""
        self.stop()
        self._steps = scenario(self)
        self._step = None
        self._last_eye = None
        self._last_sim_time = None
        self._last_clock = None
        self.manual = False
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._sub = stream.create_subscription_to_pop(self._on_update, name="evova camera director")

    def stop(self, reason=None):
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
        self._steps = None
        self._step = None
        if reason and self.on_status:
            self.on_status(reason)

    def call(self, name):
        """시나리오에 적힌 이름의 함수를 부름. 없는 이름이거나 실패하면 상태 줄에 알림."""
        if not name:
            return
        fn = self.scripts.get(name)
        if fn is None:
            if self.on_status:
                self.on_status(f"Camera: unknown script '{name}'")
            return
        try:
            fn()
        except Exception as exc:  # noqa: BLE001 — 연출은 계속하고 실패만 알림
            if self.on_status:
                self.on_status(f"Camera: script '{name}' failed ({exc})")

    def _step_dt(self, event):
        timeline = omni.timeline.get_timeline_interface()
        if not timeline.is_playing():
            self._last_sim_time = None
            now = demo_clock.now()
            last, self._last_clock = self._last_clock, now
            return 0.0 if last is None else max(0.0, now - last)
        self._last_clock = None
        now = timeline.get_current_time()
        last, self._last_sim_time = self._last_sim_time, now
        # 재생을 막 시작했거나 처음으로 되감기면 이번 프레임은 시간이 흐르지 않은 것으로 봄
        if last is None or now < last:
            return 0.0
        return now - last

    def _on_update(self, event):
        dt = self._step_dt(event)
        # 마지막으로 놓은 위치에서 벗어났으면 사용자가 뷰포트를 움직인 것으로 보고 손으로 넘김
        if self._last_eye is not None and (self.camera()[0] - self._last_eye).GetLength() > USER_TAKEOVER_M:
            self.stop("Camera: manual")
            self.manual = True
            return
        while True:
            if self._step is None:
                try:
                    self._step = next(self._steps)
                except StopIteration:
                    self.stop("Camera: done")
                    return
                self._step.begin(self)
                if not self.playing:
                    return  # 단계 시작 때 부른 함수가 연출을 멈춤
            if self._step.update(self, dt):
                self._step = None
                dt = 0.0
                continue
            return

    # --- 단계 ---

    def build_step(self, spec):
        """JSON 단계 정의를 실행할 단계 객체로 만듦."""
        kind = spec["type"]
        call = spec.get("call")
        if kind == "move":
            step = _MoveTo(Pose.from_dict(spec["pose"]), spec.get("seconds", 1.0))
        elif kind == "keyframes":
            keys = [(k["time"], Pose.from_dict(k["pose"]), k.get("call")) for k in spec.get("keys", [])]
            step = _Keyframes(keys)
        elif kind == "tour":
            # 코드에서만 만드는 단계 (camera_scenarios.STEP_TYPES에는 없음): {"keys": [{"time", "pose"}, ...]}
            step = _Tour([(k["time"], Pose.from_dict(k["pose"])) for k in spec.get("keys", [])])
        elif kind == "follow":
            until = self.condition(spec.get("until"))
            step = _Follow(Pose.from_dict(spec["pose"]), spec.get("smooth", 0.3), until)
        elif kind == "wait":
            step = _Wait(spec.get("seconds"), self.condition(spec.get("until")))
        elif kind == "orbit":
            step = _Orbit(
                spec["frame"],
                spec["center"],
                spec.get("degrees", 30.0),
                spec.get("seconds", 4.0),
                spec.get("axis", "z"),
            )
        else:
            raise ValueError(f"Unknown step type {kind!r}")
        return _WithCall(step, call) if call else step

    def condition(self, spec):
        """{"near_slot": m} 또는 {"vehicle_stopped": s} 조건을 함수로 만듦. 없으면 None."""
        if not spec:
            return None
        (name, value), *_ = spec.items()
        if name == "near_slot":
            return self.near_slot(value)
        if name == "vehicle_stopped":
            return self.vehicle_stopped(value)
        raise ValueError(f"Unknown condition {name!r}")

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
            # 조건을 보기 전에 이미 부딪혀 멈췄을 수 있으므로, 목표 속도가 0이면(주행 끝) 움직였던 것으로 봄
            if speed > MOVING_KMH or controller.target_kmh <= 0.0:
                state["moved"] = True
            if not state["moved"] or speed > STOPPED_KMH:
                state["since"] = None
                return False
            # 녹화 중에는 실제 시간이 영상보다 느리게 흐르므로 demo_clock으로 셈
            now = demo_clock.now()
            state["since"] = state["since"] or now
            return now - state["since"] >= seconds

        return cond


class _WithCall:
    """단계를 시작할 때 이름의 함수를 먼저 부름."""

    def __init__(self, step, call):
        self.step, self.call = step, call

    def begin(self, d):
        d.call(self.call)
        self.step.begin(d)

    def update(self, d, dt):
        return self.step.update(d, dt)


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


class _Keyframes:
    """시각별 키프레임을 매끄러운 곡선으로 이어서 움직임. 키프레임에 적힌 함수는 그 시각을 지날 때 한 번 부름.

    첫 키프레임이 0초보다 뒤면 지금 카메라 위치에서 출발함.
    키프레임마다 기준 좌표계가 달라도 되고, 기준(예: 우리 차)이 움직이면 곡선도 같이 따라감.
    """

    def __init__(self, keys):
        self.keys = sorted(keys, key=lambda k: k[0])

    def begin(self, d):
        self.t = 0.0
        self.fired = set()
        self.start = None
        if not self.keys or self.keys[0][0] > 0.0:
            eye, target = d.camera()
            self.start = Pose("world", tuple(eye), tuple(target))

    def update(self, d, dt):
        self.t += dt
        for i, (time, _pose, call) in enumerate(self.keys):
            if call and i not in self.fired and self.t >= time:
                self.fired.add(i)
                d.call(call)
        if not self.keys:
            return True
        keys = ([(0.0, self.start, None)] if self.start else []) + self.keys
        times = [k[0] for k in keys]
        resolved = [d.resolve(k[1]) for k in keys]
        eye = _hermite(times, [r[0] for r in resolved], self.t)
        target = _hermite(times, [r[1] for r in resolved], self.t)
        d._set_camera(eye, target)
        return self.t >= times[-1]


def _orbit_coords(eye, target, azimuth_near=None):
    """카메라를 바라보는 점 기준 (점 x, y, z, 방위각, 앙각, log 거리)로 나타냄.

    azimuth_near가 있으면 방위각을 그 값에서 ±π 안으로 맞춰서, 보간이 먼 쪽으로 한 바퀴 돌지 않게 함.
    """
    rel = eye - target
    distance = max(rel.GetLength(), 1e-6)
    azimuth = math.atan2(rel[1], rel[0])
    if azimuth_near is not None:
        azimuth += 2 * math.pi * round((azimuth_near - azimuth) / (2 * math.pi))
    elevation = math.asin(max(-1.0, min(1.0, rel[2] / distance)))
    return Gf.Vec3d(target), Gf.Vec3d(azimuth, elevation, math.log(distance))


def _from_orbit(target, angles):
    azimuth, elevation, log_distance = angles
    distance = math.exp(log_distance)
    rel = Gf.Vec3d(
        math.cos(azimuth) * math.cos(elevation), math.sin(azimuth) * math.cos(elevation), math.sin(elevation)
    )
    return target + rel * distance, target


class _Tour:
    """키프레임 시점들을 바라보는 점 둘레의 곡선으로 이어서 움직임 (코드에서 쓰는 연출, 편집 창에는 없음).

    바라보는 점은 곡선으로, 카메라는 그 점 기준 방위각, 앙각, 거리를 곡선으로 보간함.
    그래서 시점 사이를 직선으로 가로지르지 않고 대상 둘레를 돌아 들어가며, 가운데 키프레임에서 멈추지 않고 흘러감.
    첫 키프레임이 0초보다 뒤면 지금 카메라 위치에서 출발함.
    """

    def __init__(self, keys):
        self.keys = sorted(keys, key=lambda k: k[0])

    def begin(self, d):
        self.t = 0.0
        keys = [(time, *d.resolve(pose)) for time, pose in self.keys]
        if not keys or keys[0][0] > 0.0:
            keys.insert(0, (0.0, *d.camera()))
        self.times = [k[0] for k in keys]
        self.targets, self.angles = [], []
        azimuth = None
        for _time, eye, target in keys:
            point, angles = _orbit_coords(eye, target, azimuth)
            azimuth = angles[0]
            self.targets.append(point)
            self.angles.append(angles)

    def update(self, d, dt):
        self.t += dt
        target = _hermite(self.times, self.targets, self.t)
        d._set_camera(*_from_orbit(target, _hermite(self.times, self.angles, self.t)))
        return self.t >= self.times[-1]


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
    def __init__(self, frame, center, degrees, seconds, axis="z"):
        self.frame, self.center, self.degrees, self.seconds = frame, center, degrees, max(seconds, 1e-3)
        self.axis = ORBIT_AXES[axis]

    def begin(self, d):
        self.eye, _ = d.camera()
        self.t = 0.0

    def update(self, d, dt):
        self.t += dt
        frame = d.frame_matrix(self.frame)
        center = frame.Transform(Gf.Vec3d(*self.center))
        axis = frame.TransformDir(Gf.Vec3d(*self.axis)).GetNormalized()
        angle = self.degrees * _smoothstep(self.t / self.seconds)
        rotated = Gf.Rotation(axis, angle).TransformDir(self.eye - center)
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
