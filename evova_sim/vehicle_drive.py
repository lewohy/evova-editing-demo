"""PhysX Vehicle을 목표 속도(km/h)로 몰아주는 컨트롤러와 차 위 속도 표시.

컨트롤러는 앱 전체에 하나만 두고 builtins에 보관함. replace_controller로 새로 만들면 이전 것은 정리됨.
장면을 다시 열어도 동작하도록 페달 속성은 물리 스텝마다 차량 경로로 다시 찾음.
"""

import builtins
import math

import omni.kit.app
import omni.timeline
import omni.ui as ui
import omni.usd
from omni.kit.viewport.utility import get_active_viewport_window
from omni.physx import get_physx_interface
from omni.ui import color as cl
from omni.ui import scene as sc
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

# 목표 속도 유지용 PI 제어. 비례만 쓰면 목표 아래에서 멈춰서(40km/h 목표에 35km/h) 적분을 더함.
ACCEL_KP = 0.2  # 목표 속도와 1km/h 차이당 페달 값
ACCEL_KI = 0.1  # 1km/h 차이가 1초 쌓일 때마다 더하는 페달 값
BRAKE_GAIN = 0.1
BRAKE_MARGIN_KMH = 2.0
# 이 시간 안에 이만큼 넘게 갑자기 느려지면 부딪힌 것으로 보고 페달을 떼고 브레이크를 밟음.
# 그러지 않으면 부딪힌 뒤에도 목표 속도를 맞추려고 계속 밀고 감 (3DGS 차가 움직일 때 끝없이 밀림).
IMPACT_DROP_KMH = 15.0
IMPACT_WINDOW_S = 0.25
# 자동 주행 출발 위치 (왼쪽 차선). 3DGS 차는 오른쪽 차선에 있어서, 잡티가 이 차선까지 들어온 충돌체에만 부딪힘.
DRIVE_START_POSITION = (-40.0, 1.5, 0.85)
# 출발할 때 이미 이 속도(km/h)로 달리게 함. 0부터 올리면 목표 속도까지 갈 거리가 길어짐.
DRIVE_LAUNCH_KMH = 50.0
# 주행 중 고정 단. 자동 변속기는 1단에서 시작해서 50km/h면 엔진이 최대 회전수를 넘고, 한 단 바꾸는 데 2초씩 걸림.
# 3단은 50km/h부터 바퀴가 헛돌며 엔진이 최대 회전수에 묶이고, 4단은 50km/h에서 80km/h까지 한 단으로 감.
# Stop하면 자동 변속으로 돌림.
DRIVE_GEAR = 4
AUTOMATIC_GEAR = 255  # PhysxVehicleControllerAPI targetGear의 자동 변속 값
STEER_SIGN = -1.0  # 조향이 반대로 돌면 1.0으로 바꿈
LABEL_HEIGHT = 2.5  # 차량 원점 위 높이 (m)
LABEL_SIZE = 28  # 픽셀
LABEL_COLOR = "#FFE000"

CONTROLLER_KEY = "_evova_cruise_controller"
OVERLAY_KEY = "_evova_speed_overlay"
# 예전 vehicle_control.py가 남긴 객체 (정리용)
LEGACY_KEYS = ("_vehicle_control_window", "_vehicle_control_sub", "_vehicle_speed_overlay")


def find_vehicle_path(stage):
    for prim in stage.Traverse():
        if prim.HasAPI(PhysxSchema.PhysxVehicleControllerAPI):
            return str(prim.GetPath())
    raise RuntimeError("No PhysX vehicle found. Create one with Create > Physics > Vehicle")


def _controller_attrs(vehicle):
    controller = PhysxSchema.PhysxVehicleControllerAPI(vehicle)

    # PhysX 버전에 따라 속성 이름이 달라서 있는 쪽을 씀
    def get_attr(*names):
        for name in names:
            getter = getattr(controller, f"Get{name}Attr", None)
            if getter:
                attr = getter()
                if attr and attr.IsValid():
                    return attr
        return None

    accel = get_attr("Accelerator")
    brake = get_attr("Brake0", "Brake")
    steer = get_attr("Steer")
    if accel is None or brake is None:
        return None
    return accel, brake, steer, get_attr("SteerLeft"), get_attr("SteerRight")


class CruiseController:
    """물리 스텝마다 현재 속도를 재서 가속 페달과 브레이크로 목표 속도를 맞춤."""

    def __init__(self, vehicle_path):
        self.vehicle_path = vehicle_path
        self.target_kmh = 0.0
        self.steer = 0.0
        self.speed_kmh = 0.0
        self.position = None
        self._prev = None
        self._integral = 0.0
        self._history = []  # 최근 (시각, 속도). 충돌 감지용.
        self._time = 0.0
        self.impact = False
        self.launch_kmh = None  # 출발 첫 스텝에 바퀴를 돌려 둘 속도. 돌린 뒤에는 None.
        self._sub = None
        self._listeners = []

    def start(self):
        self._sub = get_physx_interface().subscribe_physics_step_events(self._on_step)

    def shutdown(self):
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
        self._listeners.clear()

    def add_listener(self, fn):
        """물리 스텝마다 fn(controller)를 부름 (UI 갱신용)."""
        self._listeners.append(fn)

    def reset_motion(self):
        self._prev = None
        self._integral = 0.0
        self._history = []
        self.impact = False
        self.speed_kmh = 0.0

    def _detect_impact(self, dt):
        self._time += dt
        self._history.append((self._time, self.speed_kmh))
        while self._history[0][0] < self._time - IMPACT_WINDOW_S:
            self._history.pop(0)
        peak = max(speed for _, speed in self._history)
        if self.target_kmh > 0.0 and peak - self.speed_kmh > IMPACT_DROP_KMH:
            self.impact = True
            self.target_kmh = 0.0

    def _attrs(self):
        # 장면을 다시 열면 이전 prim과 속성 핸들이 만료되므로, 매번 현재 장면에서 다시 찾음
        stage = omni.usd.get_context().get_stage()
        vehicle = stage.GetPrimAtPath(self.vehicle_path) if stage else None
        if not vehicle or not vehicle.IsValid():
            return None
        return _controller_attrs(vehicle)

    def _spin_wheels(self):
        """출발 첫 스텝에 바퀴를 차 속도에 맞춰 돌림 (서 있는 바퀴가 차를 끌어 세우지 않게)."""
        stage = omni.usd.get_context().get_stage()
        vehicle = stage.GetPrimAtPath(self.vehicle_path)
        physx = get_physx_interface()
        for wheel in vehicle.GetChildren():
            if wheel.HasAPI(PhysxSchema.PhysxVehicleWheelAttachmentAPI):
                radius = PhysxSchema.PhysxVehicleWheelAPI(wheel).GetRadiusAttr().Get()
                physx.set_wheel_rotation_speed(str(wheel.GetPath()), self.launch_kmh / 3.6 / radius)
        self.launch_kmh = None

    def _on_step(self, dt):
        if dt <= 0:
            return
        attrs = self._attrs()
        if attrs is None:
            self._prev = None
            return
        accel_attr, brake_attr, steer_attr, steer_left_attr, steer_right_attr = attrs
        if self.launch_kmh is not None:
            self._spin_wheels()
        result = get_physx_interface().get_rigidbody_transformation(self.vehicle_path)
        if not result or not result.get("ret_val"):
            return
        pos = result["position"]
        prev, self._prev = self._prev, pos
        self.position = pos
        if prev is None:
            return
        self.speed_kmh = math.dist(pos, prev) / dt * 3.6
        self._detect_impact(dt)

        error = self.target_kmh - self.speed_kmh
        if self.target_kmh <= 0.0:
            self._integral = 0.0
            accel_attr.Set(0.0)
            brake_attr.Set(1.0)
        elif error > -BRAKE_MARGIN_KMH:
            pedal = ACCEL_KP * error + ACCEL_KI * self._integral
            # 페달이 끝까지 밟힌 동안은 적분을 쌓지 않음 (목표에 닿은 뒤 넘치지 않게)
            if pedal < 1.0 or error < 0.0:
                self._integral = max(0.0, self._integral + error * dt)
            accel_attr.Set(max(0.0, min(1.0, pedal)))
            brake_attr.Set(0.0)
        else:
            accel_attr.Set(0.0)
            brake_attr.Set(min(1.0, -error * BRAKE_GAIN))

        steer = self.steer * STEER_SIGN
        if steer_attr:
            steer_attr.Set(steer)
        elif steer_left_attr and steer_right_attr:
            steer_left_attr.Set(max(steer, 0.0))
            steer_right_attr.Set(max(-steer, 0.0))

        for fn in list(self._listeners):
            fn(self)


def _cleanup_legacy():
    window = getattr(builtins, "_vehicle_control_window", None)
    if window:
        window.destroy()
    sub = getattr(builtins, "_vehicle_control_sub", None)
    if sub:
        sub.unsubscribe()
    overlay = getattr(builtins, "_vehicle_speed_overlay", None)
    if overlay:
        viewport_window, scene_view = overlay
        viewport_window.viewport_api.remove_scene_view(scene_view)
        scene_view.scene.clear()
    for key in LEGACY_KEYS:
        if hasattr(builtins, key):
            delattr(builtins, key)


def replace_controller(stage):
    """이전 컨트롤러와 속도 표시를 정리하고 새 컨트롤러를 만들어 돌림."""
    _cleanup_legacy()
    old = getattr(builtins, CONTROLLER_KEY, None)
    if old:
        old.shutdown()
    remove_speed_overlay()
    controller = CruiseController(find_vehicle_path(stage))
    controller.start()
    setattr(builtins, CONTROLLER_KEY, controller)
    return controller


def remove_controller():
    controller = getattr(builtins, CONTROLLER_KEY, None)
    if controller:
        controller.shutdown()
        delattr(builtins, CONTROLLER_KEY)


def remove_speed_overlay():
    overlay = getattr(builtins, OVERLAY_KEY, None)
    if overlay:
        viewport_window, scene_view, *rest = overlay
        for sub in rest:
            sub.unsubscribe()
        viewport_window.viewport_api.remove_scene_view(scene_view)
        scene_view.scene.clear()
        delattr(builtins, OVERLAY_KEY)


def vehicle_position(controller):
    """차의 현재 위치. Play 중에는 물리 엔진 값을, 멈춰 있으면 장면에 저장된 위치를 씀."""
    if omni.timeline.get_timeline_interface().is_playing():
        result = get_physx_interface().get_rigidbody_transformation(controller.vehicle_path)
        if result and result.get("ret_val"):
            return tuple(result["position"])
    # 장면을 여는 동안에는 몇 프레임 동안 열린 장면이 없음
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(controller.vehicle_path) if stage else None
    if not prim:
        return None
    return tuple(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())


def attach_speed_overlay(controller):
    """차 위에 현재 속도 라벨을 띄움. 카메라를 항상 바라보고 화면상 크기가 일정함."""
    remove_speed_overlay()
    viewport_window = get_active_viewport_window()
    with viewport_window.get_frame("evova_speed_overlay"):
        scene_view = sc.SceneView()
        with scene_view.scene:
            label_xform = sc.Transform()
            with label_xform:
                with sc.Transform(look_at=sc.Transform.LookAt.CAMERA, scale_to=sc.Space.SCREEN):
                    text = sc.Label("0 km/h", alignment=ui.Alignment.CENTER, color=cl(LABEL_COLOR), size=LABEL_SIZE)
    viewport_window.viewport_api.add_scene_view(scene_view)

    # 물리 스텝이 아니라 화면 프레임마다 옮김. 멈춘 상태에서 차가 출발 위치로 돌아가도 라벨이 따라감.
    def update(_event):
        p = vehicle_position(controller)
        if p is None:
            return
        playing = omni.timeline.get_timeline_interface().is_playing()
        text.text = f"{controller.speed_kmh if playing else 0.0:.0f} km/h"
        label_xform.transform = sc.Matrix44.get_translation_matrix(p[0], p[1], p[2] + LABEL_HEIGHT)

    stream = omni.kit.app.get_app().get_update_event_stream()
    sub = stream.create_subscription_to_pop(update, name="evova speed overlay")
    setattr(builtins, OVERLAY_KEY, (viewport_window, scene_view, sub))


def on_next_update(fn):
    """다음 앱 업데이트에서 fn을 한 번 부름 (타임라인 정지 직후 재생처럼 프레임을 넘겨야 하는 작업용)."""
    holder = {}

    def run(_event):
        holder["sub"].unsubscribe()
        fn()

    holder["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(run)


def set_target_gear(vehicle, gear):
    PhysxSchema.PhysxVehicleControllerAPI(vehicle).GetTargetGearAttr().Set(gear)


def _set_start_velocity(stage, vehicle, kmh):
    """Play를 누를 때 차가 +X로 kmh만큼 달리고 있게 함. 장면 파일에 남지 않게 세션 레이어에 씀."""
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdPhysics.RigidBodyAPI(vehicle).CreateVelocityAttr().Set(Gf.Vec3f(kmh / 3.6, 0.0, 0.0))


def restart_drive(controller, target_kmh):
    """장면을 처음 상태로 되돌린 뒤 같은 조건으로 다시 출발함 (Before/After 비교용)."""
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    controller.reset_motion()
    controller.launch_kmh = DRIVE_LAUNCH_KMH
    controller.target_kmh = target_kmh
    controller.steer = 0.0

    # 타임라인 정지는 다음 업데이트에 장면 값을 Play 전으로 되돌리므로, 출발 상태는 그 뒤에 씀
    def launch():
        stage = omni.usd.get_context().get_stage()
        vehicle = stage.GetPrimAtPath(controller.vehicle_path)
        vehicle.GetAttribute("xformOp:translate").Set(Gf.Vec3f(*DRIVE_START_POSITION))
        _set_start_velocity(stage, vehicle, DRIVE_LAUNCH_KMH)
        set_target_gear(vehicle, DRIVE_GEAR)
        timeline.play()

    on_next_update(launch)


def stop_drive(controller):
    controller.target_kmh = 0.0
    controller.steer = 0.0
    omni.timeline.get_timeline_interface().stop()
    controller.launch_kmh = None
    controller.reset_motion()

    # 출발 상태가 남아 있으면 Start 없이 Play만 눌러도 차가 달려 나감. 정지가 끝난 뒤에 지움 (restart_drive 참고).
    def clear():
        stage = omni.usd.get_context().get_stage()
        vehicle = stage.GetPrimAtPath(controller.vehicle_path) if stage else None
        # 그 사이에 다시 출발했으면 출발 상태를 그대로 둠
        if vehicle and controller.launch_kmh is None:
            _set_start_velocity(stage, vehicle, 0.0)
            set_target_gear(vehicle, AUTOMATIC_GEAR)

    on_next_update(clear)
