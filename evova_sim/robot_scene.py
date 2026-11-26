"""로봇 장면 (Robot Scene Demo): Franka 팔이 3DGS 물체의 충돌체 표면을 손끝으로 짚음.

build()는 Reset이 부르며, 장면을 모두 지운 뒤 바닥, 조명, Franka, 빈 3DGS 자리까지 만듦 (3DGS Load 직전 상태).
Touch는 손끝을 물체 위에서 곧게 내리다가 충돌체에 막히면 그 높이를 알려 줌.
Raw 충돌체는 허공의 floater에서 먼저 막히거나 구멍으로 더 내려가고, Edited는 물체 표면에서 멈추는 것을 비교함.
"""

import os

import omni.physx
import omni.timeline
import omni.ui as ui
from pxr import Gf, PhysxSchema, Usd, UsdGeom

from . import camera_scenarios, robot_arm, scene_base, splat_target

NAME = "robot"
TITLE = "Robot Scene Demo"
SCENE_FILE = os.path.join("scenes", "robot.usda")

# Franka는 원점에 두고, 3DGS 물체는 팔 앞쪽 바닥에 둠
ROBOT_PATH = "/World/Franka"
FRANKA_ASSET = "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
SITE = splat_target.Site(
    data_dir=os.path.join("data", "robot"),
    position=(0.5, 0.0, 0.0),
    yaw_deg=0.0,
    marker_size=(0.3, 0.3, 0.3),
    object_length_m=0.3,
)
PHYSICS_STEPS_PER_SECOND = 120

# 짚기 동작 (m, 초)
APPROACH_HEIGHT_M = 0.45  # 자리 바닥에서 이 높이 위로 먼저 감
APPROACH_S = 2.0
SETTLE_S = 0.3  # 접근이 끝나고 팔이 멈출 때까지 기다림
DESCEND_SPEED_M_S = 0.05
FLOOR_TARGET_M = -0.02  # 목표는 바닥보다 조금 아래까지 내림 (아무것도 없으면 바닥에 닿음)
# 내리는 동안 드라이브가 명령을 따라가느라 손끝이 1cm쯤 뒤처지므로, 위치 차이가 아니라 속도로 막힘을 판정함.
# 내리기 시작하고 SPEED_UP_S가 지난 뒤, 최근 SPEED_WINDOW_S 동안의 실제 손끝 속도가
# 명령 속도의 BLOCKED_SPEED_RATIO보다 느리면 막힌 것임.
SPEED_UP_S = 0.5
SPEED_WINDOW_S = 0.1
BLOCKED_SPEED_RATIO = 0.2
PRESS_DEPTH_M = 0.005  # 닿은 뒤에는 표면을 이만큼만 눌러서 버팀
FLOOR_EPS_M = 0.005  # 닿은 높이가 이보다 낮으면 바닥에 닿은 것임
# 손가락 끝은 기구학의 손끝 점(TCP)보다 이만큼 아래에 있음 (바닥과 20cm 상자를 짚어 잰 값)
FINGER_BELOW_TCP_M = 0.009
HOME_S = 2.0
IK_STEP_ITERATIONS = 10
MAX_IK_ERROR_M = 0.01

# 손이 아래를 보는 방향 (준비 자세의 손 방향)
DOWN = robot_arm.fk(robot_arm.HOME)[:3, :3]

_move = camera_scenarios.move
CAMERA = camera_scenarios.ScenarioSet(
    file=os.path.join("scenes", "robot_camera_scenarios.json"),
    buttons={
        "reset": "Reset",
        "load_raw": "Load Raw",
        "load_edited": "Load Edited",
        "build": "Build",
        "toggle": "Show / Hide",
        "touch": "Touch",
        "home": "Home",
    },
    # 자리 기준 (m). 로봇은 자리에서 -X 쪽으로 0.5m에 있음.
    defaults={
        "reset": {"steps": [_move("slot", (1.5, -1.6, 1.1), (-0.25, 0.0, 0.35), 1.5)]},
        "load_raw": {"steps": [_move("slot", (0.7, -0.7, 0.45), (0.0, 0.0, 0.12))]},
        "load_edited": {"steps": [_move("slot", (0.7, -0.7, 0.45), (0.0, 0.0, 0.12))]},
        "build": {"steps": [_move("slot", (0.55, -0.55, 0.4), (0.0, 0.0, 0.1))]},
        "toggle": {"steps": [_move("slot", (0.55, -0.55, 0.4), (0.0, 0.0, 0.1), 0.8)]},
        "touch": {"steps": [_move("slot", (0.35, -0.95, 0.45), (-0.05, 0.0, 0.2))]},
        "home": {"steps": [_move("slot", (1.5, -1.6, 1.1), (-0.25, 0.0, 0.35), 1.5)]},
    },
)


# --- 장면 만들기 ---


def franka_url():
    from isaacsim.storage.native import get_assets_root_path

    root = get_assets_root_path()
    if not root:
        raise RuntimeError("Isaac Sim assets root not found (check the network or the assets setting)")
    return root + FRANKA_ASSET


def build(stage, project_root):
    """장면을 모두 지우고 바닥, 조명, Franka, 빈 3DGS 자리를 만듦."""
    scene_base.clear_stage(stage)
    scene_base.add_default_light(stage)
    scene_base.add_sun(stage)
    physics = scene_base.add_physics_scene(stage)
    PhysxSchema.PhysxSceneAPI.Apply(physics).CreateTimeStepsPerSecondAttr(PHYSICS_STEPS_PER_SECOND)
    scene_base.add_ground(stage, visible=True)
    robot = UsdGeom.Xform.Define(stage, ROBOT_PATH).GetPrim()
    robot.GetReferences().AddReference(franka_url())
    robot_arm.Arm(stage, ROBOT_PATH).set_pose(robot_arm.HOME)
    splat_target.ensure_slot(stage, SITE)


# --- 동작 ---


def _smoothstep(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


class _JointMove:
    """관절 각도를 seconds 동안 부드럽게 바꿈. status는 시작할 때, done_status는 끝날 때 상태 줄에 씀."""

    def __init__(self, q_from, q_to, seconds, status=None, done_status=None):
        self.q_from, self.q_to, self.seconds = q_from, q_to, seconds
        self.status, self.done_status = status, done_status
        self.t = 0.0

    def update(self, controls, dt):
        if self.t == 0.0 and self.status:
            controls.panel.status("robot", self.status)
        self.t += dt
        k = _smoothstep(self.t / self.seconds)
        controls.arm.set_targets(self.q_from + (self.q_to - self.q_from) * k)
        if self.t < self.seconds:
            return False
        if self.done_status:
            controls.panel.status("robot", self.done_status)
        return True


class _Descend:
    """손끝을 곧게 내리다가 막히면 그 자리를 살짝 누른 채 멈춤."""

    def __init__(self, xy, z_from, z_to, slot_z, q):
        self.xy, self.z, self.z_to, self.slot_z, self.q = xy, z_from, z_to, slot_z, q
        self.t = 0.0
        self.history = []  # 내리기 시작한 뒤 (시각, 실제 손끝 높이)

    def _go(self, controls, z):
        self.q, _ = robot_arm.ik((*self.xy, z), DOWN, self.q, IK_STEP_ITERATIONS)
        controls.arm.set_targets(self.q)

    def update(self, controls, dt):
        self.t += dt
        tip = controls.arm.measured_tcp()
        if tip is None:
            return False
        if self.t < SETTLE_S:
            return False
        if not self.history:
            controls.panel.status("robot", "Robot: descending...")
        descend_t = self.t - SETTLE_S
        self.history.append((descend_t, float(tip[2])))
        while self.history[0][0] < descend_t - SPEED_WINDOW_S:
            self.history.pop(0)
        if descend_t >= SPEED_UP_S and self.z > self.z_to:
            (t0, z0), (t1, z1) = self.history[0], self.history[-1]
            speed = (z0 - z1) / max(t1 - t0, 1e-6)
            if speed < DESCEND_SPEED_M_S * BLOCKED_SPEED_RATIO:
                self._go(controls, z1 - PRESS_DEPTH_M)
                controls.report_touch(controls.arm.to_world(tip)[2] - FINGER_BELOW_TCP_M - self.slot_z)
                return True
        if self.z <= self.z_to:
            controls.panel.status("robot", "Robot: reached the lowest target without contact")
            return True
        self.z = max(self.z - DESCEND_SPEED_M_S * dt, self.z_to)
        self._go(controls, self.z)
        return False


class Controls:
    """Touch, Home, Stop과 팔 동작. 제어판(scene_panel.Panel)이 창을 그리는 중에 만듦."""

    STATUS = (("robot", "Robot: ready"),)

    def __init__(self, panel):
        self.panel = panel
        self.motions = []
        self.arm = None
        self._attach_arm()
        physx = omni.physx.get_physx_interface()
        self._sub = physx.subscribe_physics_step_events(self._on_physics_step)

        with ui.HStack(height=26, spacing=6):
            ui.Label("Robot", width=70)
            panel.camera_button("Touch", "touch", self.on_touch)
            panel.camera_button("Home", "home", self.on_home)
            ui.Button("Stop", clicked_fn=self.on_stop)

        # 카메라 시나리오에서 이름으로 부르는 함수들
        self.scripts = {"robot_touch": self.on_touch, "robot_home": self.on_home}

    def _attach_arm(self):
        try:
            self.arm = robot_arm.Arm(self.panel.stage(), ROBOT_PATH)
        except RuntimeError as exc:
            self.arm = None
            self.panel.status("robot", f"Robot: {exc} (press Reset)")

    def _on_physics_step(self, dt):
        while self.motions:
            if not self.motions[0].update(self, dt):
                return
            self.motions.pop(0)
            dt = 0.0

    def running(self):
        return bool(self.motions)

    def _slot(self):
        slot = self.panel.stage().GetPrimAtPath(splat_target.SLOT_PATH)
        return UsdGeom.Xformable(slot).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()

    def report_touch(self, height_m):
        if height_m < FLOOR_EPS_M:
            self.panel.status("robot", "Robot: touched the floor (no object surface)")
        else:
            self.panel.status("robot", f"Robot: touched a surface {height_m * 100:.1f} cm above the floor")

    def _ensure_playing(self):
        """멈춰 있으면 준비 자세에서 재생을 시작함. 재생 중이었는지 돌려줌."""
        timeline = omni.timeline.get_timeline_interface()
        if timeline.is_playing():
            return True
        self.arm.set_pose(robot_arm.HOME)
        timeline.play()
        return False

    def on_touch(self):
        if self.arm is None:
            self._attach_arm()
            if self.arm is None:
                return None
        self.motions = []
        self._ensure_playing()
        slot = self._slot()
        above = self.arm.to_base(slot + Gf.Vec3d(0.0, 0.0, APPROACH_HEIGHT_M))
        start = self.arm.command.copy()
        q_above, error = robot_arm.ik(above, DOWN, start)
        if error > MAX_IK_ERROR_M:
            self.panel.status("robot", "Robot: the slot is out of reach (move the slot closer)")
            return None
        floor = self.arm.to_base(slot)[2] + FLOOR_TARGET_M
        self.motions = [
            _JointMove(start, q_above, APPROACH_S, "Robot: moving above the object..."),
            _Descend(above[:2], above[2], floor, slot[2], q_above),
        ]
        return self.running

    def on_home(self):
        if self.arm is None:
            return None
        if not omni.timeline.get_timeline_interface().is_playing():
            self.motions = []
            self.arm.set_pose(robot_arm.HOME)
            self.panel.status("robot", "Robot: ready")
            return None
        self.motions = [
            _JointMove(self.arm.command.copy(), robot_arm.HOME.copy(), HOME_S, "Robot: going home...", "Robot: ready")
        ]
        return self.running

    def stop_robot(self):
        self.motions = []
        # stop()은 다음 프레임에 적용되므로 바로 적용함 (곧이어 Touch를 누르면 재생 중으로 보여 다시 재생하지 않음)
        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        timeline.commit()
        if self.arm is not None:
            self.arm.set_pose(robot_arm.HOME)
        self.panel.status("robot", "Robot: ready")

    def on_stop(self):
        self.panel.cancel_task()
        self.stop_robot()

    def before_reset(self):
        self.stop_robot()

    def after_reset(self):
        self._attach_arm()
        self.panel.status("robot", "Robot: ready")

    def shutdown(self):
        self.motions = []
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
