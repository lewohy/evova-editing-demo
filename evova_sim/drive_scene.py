"""주행 장면 (Drive Scene Demo): 곧은 도로의 왼쪽 차선을 달리는 우리 차가 오른쪽 차선에 선 3DGS 차를 지나감.

3DGS 차의 충돌체가 잡티 때문에 왼쪽 차선까지 들어오면 우리 차가 부딪힘. 부딪히지 않으면 지나간 뒤 멈춤.

build()는 Reset이 부르며, 장면을 모두 지운 뒤 도로, 바닥, 조명, 우리 차, 빈 3DGS 자리까지 만듦 (3DGS Load 직전 상태).
도로는 보이기만 하고, 충돌은 숨긴 Ground Plane이 담당함.
우리 차는 Vehicle Wizard로 만든 것을 scenes/drive_vehicle.usda에 두고 복사함.
Controls는 제어판의 주행 줄(속도, Start, Stop)과 주행 컨트롤러를 맡음.
"""

import json
import os

import omni.timeline
import omni.ui as ui
from pxr import Gf, PhysxSchema, Usd, UsdGeom

from . import camera_scenarios, demo_clock, scene_base, splat_target, vehicle_drive

NAME = "drive"
TITLE = "Drive Scene Demo"
SCENE_FILE = os.path.join("scenes", "drive.usda")
VEHICLE_TEMPLATE = os.path.join("scenes", "drive_vehicle.usda")
VEHICLE_PRIMS = ("/World/WizardSharedVehicleData", "/World/WizardVehicle1")

SITE = splat_target.Site(
    data_dir=os.path.join("data", "drive"),
    position=(60.0, -1.5, 0.0),
    yaw_deg=180.0,
    marker_size=(5.0, 2.0, 1.5),
    object_length_m=5.0,
)

# 도로
ROAD_PATH = "/World/Road"
ROAD_LENGTH = 200.0
ROAD_WIDTH = 8.0
GRASS_WIDTH = 20.0
LINE_WIDTH = 0.15
LINE_THICKNESS = 0.002
DASH_LENGTH = 3.0
DASH_GAP = 3.0
ASPHALT_COLOR = (0.15, 0.15, 0.15)
GRASS_COLOR = (0.2, 0.4, 0.15)
EDGE_LINE_COLOR = (0.9, 0.9, 0.9)
CENTER_LINE_COLOR = (0.95, 0.8, 0.1)

# 물리 (PhysX Vehicle은 스텝이 잘아야 바퀴가 안정적임)
PHYSICS_STEPS_PER_SECOND = 120

# 주행 속도 기본값. 제어판에서 바꾼 값은 DRIVE_SETTINGS_FILE에 저장되어 다음에 열 때도 쓰임.
DRIVE_SPEED_KMH = 80.0
DRIVE_SETTINGS_FILE = os.path.join("scenes", "drive_settings.json")
# 주행은 이 속도를 넘었다가 거의 멈추면(충돌 등) 끝난 것으로 봄
DRIVE_MOVING_KMH = 5.0
DRIVE_STOPPED_KMH = 0.5
DRIVE_START_TIMEOUT_S = 10.0
# 부딪히지 않고 3DGS 자리를 이만큼(m) 지나면 브레이크를 밟아 주행을 끝냄
DRIVE_PASS_END_M = 8.0

# 자리 기준 카메라 시점 (m). 자리 +X가 3DGS 차의 길이 방향임.
_move, _pose = camera_scenarios.move, camera_scenarios.pose
CAMERA = camera_scenarios.ScenarioSet(
    file=os.path.join("scenes", "drive_camera_scenarios.json"),
    buttons={
        "reset": "Reset",
        "load_raw": "Load Raw",
        "load_edited": "Load Edited",
        "build": "Build",
        "toggle": "Show / Hide",
        "start": "Start",
    },
    defaults={
        "reset": {"steps": [_move("slot", (30.0, -22.0, 12.0), (0.0, 0.0, 0.5), 1.5)]},
        "load_raw": {"steps": [_move("slot", (9.0, -7.0, 3.5), (0.0, 0.0, 0.7))]},
        "load_edited": {"steps": [_move("slot", (9.0, -7.0, 3.5), (0.0, 0.0, 0.7))]},
        "build": {"steps": [_move("slot", (7.0, -5.0, 2.5), (1.0, 0.0, 0.7))]},
        "toggle": {"steps": [_move("slot", (7.0, -5.0, 2.5), (1.0, 0.0, 0.7), 0.8)]},
        # 출발 시점 → 레이싱 게임처럼 뒤에서 추격 → 가까워지면 오른쪽 뒤 위로 → 멈춘 뒤 위를 지나 왼쪽 앞으로
        "start": {
            "steps": [
                _move("vehicle", (-9.0, 0.0, 3.5), (8.0, 0.0, 0.5), 1.0),
                {
                    "type": "follow",
                    "pose": _pose("vehicle", (-9.0, 0.0, 3.5), (8.0, 0.0, 0.5)),
                    "smooth": 0.35,
                    "until": {"near_slot": 30.0},
                },
                _move("slot", (12.0, 6.5, 4.0), (2.5, -2.0, 0.8), 1.0),
                {"type": "wait", "until": {"vehicle_stopped": 1.0}},
                # 충돌 지점 위를 지나 왼쪽 앞에서 충돌 지점을 보는 시점으로 감
                {
                    "type": "keyframes",
                    "keys": [
                        {"time": 3.0, "pose": _pose("slot", (5.1, -0.35, 13.0), (1.9, -2.4, 0.8))},
                        {"time": 6.0, "pose": _pose("slot", (-1.78, -7.19, 3.81), (1.36, -2.8, 0.8))},
                    ],
                },
            ]
        },
    },
)
# Record 버튼이 차례로 누르는 버튼 (제어판 버튼 키, 끝난 뒤 기다릴 초). Raw로 한 번, Edited로 한 번 달림.
RECORD_STEPS = (
    ("load_raw", 1.5),
    ("build", 1.5),
    ("start", 2.0),
    ("load_edited", 1.5),
    ("build", 1.5),
    ("start", 2.0),
)


# --- 장면 만들기 ---


def _box(stage, path, size, pos, color):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(cube)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetScale(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return cube


def build_road(stage):
    UsdGeom.Xform.Define(stage, ROAD_PATH)
    _box(stage, f"{ROAD_PATH}/Asphalt", (ROAD_LENGTH, ROAD_WIDTH, 0.1), (0, 0, -0.05), ASPHALT_COLOR)
    for side, sign in (("L", 1), ("R", -1)):
        grass_y = sign * (ROAD_WIDTH / 2 + GRASS_WIDTH / 2)
        _box(stage, f"{ROAD_PATH}/Grass{side}", (ROAD_LENGTH, GRASS_WIDTH, 0.1), (0, grass_y, -0.06), GRASS_COLOR)
        line_y = sign * (ROAD_WIDTH / 2 - 0.3)
        _box(
            stage,
            f"{ROAD_PATH}/EdgeLine{side}",
            (ROAD_LENGTH, LINE_WIDTH, LINE_THICKNESS),
            (0, line_y, LINE_THICKNESS / 2),
            EDGE_LINE_COLOR,
        )
    x = -ROAD_LENGTH / 2 + DASH_LENGTH / 2
    i = 0
    while x < ROAD_LENGTH / 2:
        _box(
            stage,
            f"{ROAD_PATH}/CenterLine_{i}",
            (DASH_LENGTH, LINE_WIDTH, LINE_THICKNESS),
            (x, 0, LINE_THICKNESS / 2),
            CENTER_LINE_COLOR,
        )
        x += DASH_LENGTH + DASH_GAP
        i += 1


def build_physics_scene(stage):
    prim = scene_base.add_physics_scene(stage)
    PhysxSchema.PhysxSceneAPI.Apply(prim).CreateTimeStepsPerSecondAttr(PHYSICS_STEPS_PER_SECOND)
    context = PhysxSchema.PhysxVehicleContextAPI.Apply(prim)
    context.CreateUpdateModeAttr(PhysxSchema.Tokens.velocityChange)
    context.CreateVerticalAxisAttr(PhysxSchema.Tokens.posZ)
    context.CreateLongitudinalAxisAttr(PhysxSchema.Tokens.posX)


def build(stage, project_root, keep=()):
    """장면을 모두 지우고 도로, 바닥, 조명, 우리 차, 빈 3DGS 자리를 만듦.

    keep의 prim은 남김 (scene_base.clear_stage).
    """
    scene_base.clear_stage(stage, keep)
    scene_base.add_default_light(stage)
    scene_base.add_sun(stage)
    build_physics_scene(stage)
    scene_base.add_ground(stage, visible=False)
    build_road(stage)
    scene_base.copy_template(stage, project_root, VEHICLE_TEMPLATE, VEHICLE_PRIMS)
    # 우리 차는 출발 위치에 둠
    vehicle = stage.GetPrimAtPath(vehicle_drive.find_vehicle_path(stage))
    vehicle.GetAttribute("xformOp:translate").Set(Gf.Vec3f(*vehicle_drive.DRIVE_START_POSITION))
    splat_target.ensure_slot(stage, SITE)


# --- 주행 속도 저장 ---


def load_drive_speed(project_root):
    """저장해 둔 주행 속도(km/h). 파일이 없거나 값이 잘못되었으면 기본값을 씀."""
    try:
        with open(os.path.join(project_root, DRIVE_SETTINGS_FILE), encoding="utf-8") as f:
            speed = float(json.load(f)["speed_kmh"])
    except (OSError, ValueError, KeyError, TypeError):
        return DRIVE_SPEED_KMH
    return speed if speed > 0 else DRIVE_SPEED_KMH


def save_drive_speed(project_root, speed_kmh):
    with open(os.path.join(project_root, DRIVE_SETTINGS_FILE), "w", encoding="utf-8") as f:
        json.dump({"speed_kmh": speed_kmh}, f, indent=2)


# --- 제어판의 주행 줄 ---


class Controls:
    """속도 입력, Start, Stop과 주행 컨트롤러. 제어판(scene_panel.Panel)이 창을 그리는 중에 만듦."""

    STATUS = (("drive", "Drive: stopped"),)

    def __init__(self, panel):
        self.panel = panel
        self.drive = {"active": False, "moved": False, "started": 0.0, "end_x": float("inf")}
        self.controller = None
        self._attach_controller()

        with ui.HStack(height=26, spacing=6):
            ui.Label("Drive", width=70)
            self.speed_model = panel.lock(ui.FloatField(width=60)).model
            self.speed_model.set_value(load_drive_speed(panel.project_root))
            self.speed_model.add_value_changed_fn(self._on_speed_changed)
            ui.Label("km/h", width=40)
            panel.camera_button("Start", "start", self.on_start)
            ui.Button("Stop", clicked_fn=self.on_stop)

        # 카메라 시나리오에서 이름으로 부르는 함수들
        self.scripts = {"start_drive": self.on_start, "stop_drive": self.stop_drive}

    def _attach_controller(self):
        try:
            self.controller = vehicle_drive.replace_controller(self.panel.stage())
        except RuntimeError:
            # 우리 차가 없는 장면 (Reset을 누르면 만듦)
            self.controller = None
            self.panel.status("drive", "Drive: no vehicle in the scene (press Reset)")
            return
        vehicle_drive.attach_speed_overlay(self.controller)
        self.controller.add_listener(self._on_step)

    def _on_speed_changed(self, model):
        # 입력 중에 잠깐 0이 될 수 있으므로 0 이하는 저장만 건너뜀
        if model.as_float > 0:
            save_drive_speed(self.panel.project_root, model.as_float)

    def _on_step(self, c):
        drive = self.drive
        if drive["active"]:
            if c.speed_kmh > DRIVE_MOVING_KMH:
                drive["moved"] = True
            elif drive["moved"] and c.speed_kmh < DRIVE_STOPPED_KMH:
                drive["active"] = False
            if c.target_kmh > 0.0 and c.position is not None and c.position[0] > drive["end_x"]:
                c.target_kmh = 0.0
        x = c.position[0] if c.position is not None else 0.0
        self.panel.status("drive", f"Drive: {c.speed_kmh:5.1f} / {c.target_kmh:.0f} km/h, x = {x:6.2f} m")

    def running(self):
        drive = self.drive
        if not drive["active"]:
            return False
        elapsed = demo_clock.now() - drive["started"]
        # 출발 직후 한 프레임은 타임라인이 아직 멈춰 있음
        if elapsed > 1.0 and not omni.timeline.get_timeline_interface().is_playing():
            drive["active"] = False
        elif not drive["moved"] and elapsed > DRIVE_START_TIMEOUT_S:
            drive["active"] = False
        return drive["active"]

    def on_start(self):
        if self.controller is None:
            return None
        model = self.speed_model
        speed = model.as_float if model.as_float > 0 else load_drive_speed(self.panel.project_root)
        model.set_value(speed)
        vehicle_drive.restart_drive(self.controller, speed)
        slot = self.panel.stage().GetPrimAtPath(splat_target.SLOT_PATH)
        slot_x = (
            UsdGeom.Xformable(slot).ComputeLocalToWorldTransform(Usd.TimeCode.Default())[3][0]
            if slot
            else SITE.position[0]
        )
        end_x = slot_x + DRIVE_PASS_END_M
        self.drive.update(active=True, moved=False, started=demo_clock.now(), end_x=end_x)
        return self.running

    def stop_drive(self):
        # on_stop은 카메라 연출까지 멈추므로, 시나리오 안에서는 주행만 멈춤
        self.drive["active"] = False
        if self.controller:
            vehicle_drive.stop_drive(self.controller)

    def on_stop(self):
        self.panel.cancel_task()
        self.stop_drive()

    def before_reset(self):
        self.stop_drive()

    def before_record(self):
        self.stop_drive()

    def after_reset(self):
        # 우리 차 prim을 새로 만들었으므로 컨트롤러도 새로 붙임
        self._attach_controller()
        if self.controller:
            self.panel.status("drive", "Drive: stopped")

    def shutdown(self):
        vehicle_drive.remove_controller()
        vehicle_drive.remove_speed_overlay()
