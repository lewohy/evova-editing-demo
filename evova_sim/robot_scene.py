"""로봇 장면 (Robot Scene Demo): Franka 팔이 3DGS 물체를 집어 옮기거나 표면을 손끝으로 짚음.

build()는 Reset이 부르며, 장면을 모두 지운 뒤 바닥, 조명, Franka, 빈 3DGS 자리까지 만듦 (3DGS Load 직전 상태).
Pick은 손가락을 벌린 채 물체 위에서 곧게 내려가 집을 높이에서 손가락을 닫고, 물체를 들어 옆으로 옮겨 내려놓음.
Raw 충돌체는 floater 때문에 물체보다 부풀어서 손이 집을 높이에 닿기 전에 허공에서 막히고, Edited는 집어 옮김.
Touch는 손가락을 오므리고 내려서 막힌 높이를 알려 줌.
실제 3DGS가 없으면 Sample 줄의 버튼이 Isaac Sim 샘플 에셋으로 raw/edited ply를 만듦 (sample_splat).

내릴 때는 손가락과 손바닥 아래로 광선을 쏴서 가장 가까운 충돌체까지 거리를 재고, 멀면 빠르게, 가까우면 천천히 내림.
"""

import os

import carb
import omni.physx
import omni.timeline
import omni.ui as ui
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

from . import camera_scenarios, robot_arm, sample_splat, scene_base, splat_target

NAME = "robot"
TITLE = "Robot Scene Demo"
SCENE_FILE = os.path.join("scenes", "robot.usda")

# Franka는 원점에 두고, 3DGS 물체는 팔 앞쪽 바닥에 둠
ROBOT_PATH = "/World/Franka"
FRANKA_ASSET = "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
# 충돌체 크기는 손바닥만 한 물체에 맞춤. alpha는 4.5cm 두께 상자 안이 채워지도록 두께의 절반보다 크게 둠.
SITE = splat_target.Site(
    data_dir=os.path.join("data", "robot"),
    position=(0.5, 0.0, 0.0),
    yaw_deg=0.0,
    marker_size=(0.1, 0.05, 0.18),
    object_length_m=0.18,
    collider_alpha_m=0.04,
    collider_voxel_m=0.01,
    collider_downsample_m=0.008,
)
PHYSICS_STEPS_PER_SECOND = 120
# 흰 로봇이 잘 보이도록 바닥은 어두운 무광 회색으로 두고, 흰색이 날아가지 않게 조명을 주행 장면보다 낮춤
GROUND_COLOR = (0.05, 0.055, 0.065)
LIGHT_EXPOSURE = -2.0
SUN_INTENSITY = 300.0

# 집는 물체: 3DGS와 충돌체를 같이 담은 Target을 키네마틱 강체로 두고, 집은 동안 손을 따라 옮김.
# 충돌체가 삼각형 메시라 동적 강체로는 못 쓰고, 키네마틱은 됨.
OBJECT_PATH = splat_target.TARGET_PATH

# 내리기 (m, 초)
APPROACH_HEIGHT_M = 0.45  # Touch는 자리 바닥에서 이 높이 위로 먼저 감
APPROACH_S = 2.0
SETTLE_S = 0.3  # 접근이 끝나고 팔이 멈출 때까지 기다림
# 내리는 속도 = 가장 가까운 충돌체(또는 목표 높이)까지 거리 x SLOWDOWN_PER_S, 최소와 최대 사이로 자름
DESCEND_MAX_SPEED_M_S = 0.25
DESCEND_MIN_SPEED_M_S = 0.03
DESCEND_SLOWDOWN_PER_S = 2.5
FLOOR_TARGET_M = -0.02  # Touch 목표는 바닥보다 조금 아래까지 내림 (아무것도 없으면 바닥에 닿음)
# 내리는 동안 드라이브가 명령을 따라가느라 손끝이 뒤처지므로, 위치 차이가 아니라 속도로 막힘을 판정함.
# 내리기 시작하고 SPEED_UP_S가 지난 뒤, 최근 SPEED_WINDOW_S 동안의 실제 손끝 속도가
# 지금 내리려는 속도의 BLOCKED_SPEED_RATIO보다 느리면 막힌 것임.
SPEED_UP_S = 0.5
SPEED_WINDOW_S = 0.1
BLOCKED_SPEED_RATIO = 0.2
REACH_TOLERANCE_M = 0.01  # 목표 높이에서 이만큼 안쪽에서 멈추면 막힌 것이 아니라 닿은 것으로 봄
PRESS_DEPTH_M = 0.005  # 닿은 뒤에는 표면을 이만큼만 눌러서 버팀
FLOOR_EPS_M = 0.005  # 닿은 높이가 이보다 낮으면 바닥에 닿은 것임
# 손가락 끝은 기구학의 손끝 점(TCP)보다 이만큼 아래에 있음 (바닥과 20cm 상자를 짚어 잰 값)
FINGER_BELOW_TCP_M = 0.009
# 손바닥 아랫면은 TCP보다 이만큼 위에 있음 (TCP에서 위로 광선을 쏴서 잰 값)
PALM_ABOVE_TCP_M = 0.038
# 거리 재는 광선: 손가락 안쪽 면에서 바깥으로 이만큼 떨어진 곳(손가락 가운데)과 손바닥 가운데에서 아래로 쏨
FINGER_RAY_OUT_M = 0.01
RAY_START_GAP_M = 0.002  # 손 자신에 맞지 않도록 이만큼 아래에서 쏨
RAY_LENGTH_M = 1.0
HOME_S = 2.0
IK_STEP_ITERATIONS = 10
MAX_IK_ERROR_M = 0.01

# 집어 옮기기 (자리 바닥 기준 m, 초). 상자 윗면(17.6cm)에서 손가락이 3.5cm쯤 내려간 곳을 집음.
# 이때 손바닥은 윗면보다 1cm쯤 위에 있음.
GRASP_TCP_HEIGHT_M = 0.15
PICK_ABOVE_M = 0.2  # 집을 높이보다 이만큼 위에서 내려가기 시작함
GRIP_CLOSE_S = 0.6
FINGER_CONTACT_MIN_M = 0.005  # 닫은 뒤 손가락이 가운데에서 이만큼 넘게 떨어져 멈췄으면 물체를 잡은 것임
LIFT_M = 0.12
LIFT_S = 1.0
CARRY_OFFSET_M = (0.0, 0.25)  # 자리에서 이만큼 옆에 내려놓음
CARRY_S = 1.5
PUT_DOWN_S = 1.0
RELEASE_WAIT_S = 0.6
RETRACT_S = 1.0
# 손가락 관절 (panda_finger_joint2는 joint1을 따라 움직임). 값은 손가락 하나가 가운데에서 떨어진 거리.
FINGER_JOINT = "panda_hand/panda_finger_joint1"
FINGER_TARGET_ATTR = "drive:linear:physics:targetPosition"
FINGER_OPEN_M = 0.04
FINGER_CLOSED_M = 0.0
FINGERS = ("panda_leftfinger", "panda_rightfinger")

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
        "pick": "Pick",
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
        "pick": {"steps": [_move("slot", (0.45, -0.9, 0.45), (-0.05, 0.12, 0.12))]},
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


def ensure_object_body(stage):
    """3DGS와 충돌체를 담은 Target을 키네마틱 강체로 둠 (재생 전에 불러야 물리가 강체로 읽음)."""
    prim = stage.GetPrimAtPath(OBJECT_PATH)
    if not prim:
        return False
    if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
        UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(True)
    return True


def reset_object(stage):
    """옮긴 물체를 자리로 되돌림 (Target에는 변환이 없는 것이 처음 상태임)."""
    prim = stage.GetPrimAtPath(OBJECT_PATH)
    if prim:
        UsdGeom.Xformable(prim).ClearXformOpOrder()


def build(stage, project_root):
    """장면을 모두 지우고 바닥, 조명, Franka, 빈 3DGS 자리를 만듦."""
    scene_base.clear_stage(stage)
    scene_base.add_default_light(stage, exposure=LIGHT_EXPOSURE)
    scene_base.add_sun(stage, intensity=SUN_INTENSITY)
    physics = scene_base.add_physics_scene(stage)
    PhysxSchema.PhysxSceneAPI.Apply(physics).CreateTimeStepsPerSecondAttr(PHYSICS_STEPS_PER_SECOND)
    scene_base.add_ground(stage, visible=True, matte_color=GROUND_COLOR)
    robot = UsdGeom.Xform.Define(stage, ROBOT_PATH).GetPrim()
    robot.GetReferences().AddReference(franka_url())
    robot_arm.Arm(stage, ROBOT_PATH).set_pose(robot_arm.HOME)
    splat_target.ensure_slot(stage, SITE)
    ensure_object_body(stage)


# --- 동작 ---


def _smoothstep(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


class _JointMove:
    """관절 각도를 seconds 동안 부드럽게 바꿈. status는 시작할 때, done_status는 끝날 때 상태 줄에 씀.

    q_from이 None이면 이 동작을 시작할 때의 명령 각도에서 출발함.
    """

    def __init__(self, q_from, q_to, seconds, status=None, done_status=None):
        self.q_from, self.q_to, self.seconds = q_from, q_to, seconds
        self.status, self.done_status = status, done_status
        self.t = 0.0

    def update(self, controls, dt):
        if self.t == 0.0:
            if self.q_from is None:
                self.q_from = controls.arm.command.copy()
            if self.status:
                controls.panel.status("robot", self.status)
        self.t += dt
        k = _smoothstep(self.t / self.seconds)
        controls.arm.set_targets(self.q_from + (self.q_to - self.q_from) * k)
        if self.t < self.seconds:
            return False
        if self.done_status:
            controls.panel.status("robot", self.done_status)
        return True


class _Linear:
    """손끝을 이 동작을 시작할 때의 명령 위치에서 target(로봇 바닥 기준)까지 seconds 동안 곧게 옮김."""

    def __init__(self, target, seconds, status=None):
        self.target, self.seconds, self.status = target, seconds, status
        self.t = 0.0
        self.start = self.q = None

    def update(self, controls, dt):
        if self.start is None:
            self.q = controls.arm.command.copy()
            self.start = robot_arm.fk(self.q)[:3, 3]
            if self.status:
                controls.panel.status("robot", self.status)
        self.t += dt
        k = _smoothstep(self.t / self.seconds)
        self.q, _ = robot_arm.ik(self.start + (self.target - self.start) * k, DOWN, self.q, IK_STEP_ITERATIONS)
        controls.arm.set_targets(self.q)
        return self.t >= self.seconds


class _Do:
    """action(controls)를 한 번 부르고 wait_s만큼 기다림 (손가락이 닫히는 시간 등).

    action이 동작 목록을 돌려주면 남은 동작을 그것으로 바꿈 (결과에 따라 다음 동작을 고를 때 씀).
    """

    def __init__(self, action, wait_s=0.0, status=None):
        self.action, self.wait_s, self.status = action, wait_s, status
        self.t = None

    def update(self, controls, dt):
        if self.t is None:
            if self.status:
                controls.panel.status("robot", self.status)
            following = self.action(controls)
            if following is not None:
                controls.motions[1:] = following
            self.t = 0.0
        self.t += dt
        return self.t >= self.wait_s


class _Descend:
    """손끝을 곧게 내리다가 막히면 그 자리를 살짝 누른 채 멈춤. z_to에 닿으면 거기서 멈춤.

    속도는 손 아래 가장 가까운 충돌체나 z_to까지의 거리에 비례함 (멀면 빠르고 닿기 직전에는 천천히).
    끝나면 result에 ("blocked" 또는 "reached", 실제 손끝 위치)를 남김. q가 None이면 시작할 때의 명령 각도에서 출발함.
    """

    def __init__(self, xy, z_from, z_to, q=None, status="Robot: descending..."):
        self.xy, self.z, self.z_to, self.q = xy, z_from, z_to, q
        self.status = status
        self.t = 0.0
        self.speed = DESCEND_MIN_SPEED_M_S
        self.history = []  # 내리기 시작한 뒤 (시각, 실제 손끝 높이)
        self.result = None

    def _go(self, controls, z):
        self.q, _ = robot_arm.ik((*self.xy, z), DOWN, self.q, IK_STEP_ITERATIONS)
        controls.arm.set_targets(self.q)

    def update(self, controls, dt):
        if self.q is None:
            self.q = controls.arm.command.copy()
        self.t += dt
        tip = controls.arm.measured_tcp()
        if tip is None:
            return False
        if self.t < SETTLE_S:
            return False
        if not self.history:
            controls.panel.status("robot", self.status)
        descend_t = self.t - SETTLE_S
        z_now = float(tip[2])
        self.history.append((descend_t, z_now))
        while self.history[0][0] < descend_t - SPEED_WINDOW_S:
            self.history.pop(0)
        if descend_t >= SPEED_UP_S:
            (t0, z0), (t1, z1) = self.history[0], self.history[-1]
            if (z0 - z1) / max(t1 - t0, 1e-6) < self.speed * BLOCKED_SPEED_RATIO:
                if z1 - self.z_to < REACH_TOLERANCE_M:
                    self.result = ("reached", tip)
                else:
                    self._go(controls, z1 - PRESS_DEPTH_M)
                    self.result = ("blocked", tip)
                return True
        gap = min(controls.clearance(), z_now - self.z_to)
        self.speed = min(max(gap * DESCEND_SLOWDOWN_PER_S, DESCEND_MIN_SPEED_M_S), DESCEND_MAX_SPEED_M_S)
        self.z = max(self.z - self.speed * dt, self.z_to)
        self._go(controls, self.z)
        return False


class Controls:
    """Pick, Touch, Home, Stop과 팔 동작, 샘플 3DGS 만들기. 제어판(scene_panel.Panel)이 창을 그리는 중에 만듦."""

    STATUS = (("robot", "Robot: ready"),)

    def __init__(self, panel):
        self.panel = panel
        self.motions = []
        self.arm = None
        self.finger_target = FINGER_OPEN_M
        self.held = None  # 집은 동안 (손 기준 물체 자세, 물체 부모의 월드 역행렬)
        self._sub = None
        self._attach_arm()

        with ui.HStack(height=26, spacing=6):
            ui.Label("Robot", width=70)
            panel.camera_button("Pick", "pick", self.on_pick)
            panel.camera_button("Touch", "touch", self.on_touch)
            panel.camera_button("Home", "home", self.on_home)
            ui.Button("Stop", clicked_fn=self.on_stop)
        with ui.HStack(height=26, spacing=6):
            ui.Label("Sample", width=70)
            panel.lock(ui.Button(f"Make sample 3DGS ({sample_splat.LABEL})", clicked_fn=self.on_make_sample))

        # 카메라 시나리오에서 이름으로 부르는 함수들
        self.scripts = {"robot_pick": self.on_pick, "robot_touch": self.on_touch, "robot_home": self.on_home}
        # 창을 그리다 실패하면 구독이 풀리지 않고 남으므로 마지막에 구독함
        physx = omni.physx.get_physx_interface()
        self._sub = physx.subscribe_physics_step_events(self._on_physics_step)

    def _attach_arm(self):
        try:
            self.arm = robot_arm.Arm(self.panel.stage(), ROBOT_PATH)
        except RuntimeError as exc:
            self.arm = None
            self.panel.status("robot", f"Robot: {exc} (press Reset)")

    def _on_physics_step(self, dt):
        self._follow_hand()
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

    def _height(self, tip):
        """손끝(로봇 바닥 기준)이 자리 바닥에서 얼마나 높은지 (m)."""
        return self.arm.to_world(tip)[2] - self._slot()[2]

    def clearance(self):
        """손가락 끝과 손바닥 아랫면에서 아래로 가장 가까운 충돌체까지 거리 (m). 아무것도 없으면 RAY_LENGTH_M."""
        pose = self.arm.hand_pose()
        if pose is None:
            return RAY_LENGTH_M
        position, rotation = pose
        side, down = rotation.GetRow(1), rotation.GetRow(2)  # 손가락은 손의 Y축으로 벌어지고, 손의 Z축이 아래를 봄
        tcp = position + down * robot_arm.TCP_OFFSET
        finger_tip = tcp + down * (FINGER_BELOW_TCP_M + RAY_START_GAP_M)
        offset = side * (self.finger_target + FINGER_RAY_OUT_M)
        origins = (finger_tip + offset, finger_tip - offset, tcp - down * (PALM_ABOVE_TCP_M - RAY_START_GAP_M))
        query = omni.physx.get_physx_scene_query_interface()
        nearest = RAY_LENGTH_M
        for origin in origins:
            hit = query.raycast_closest(carb.Float3(*origin), carb.Float3(0.0, 0.0, -1.0), RAY_LENGTH_M)
            if hit and hit.get("hit"):
                nearest = min(nearest, hit["distance"])
        return nearest

    def _ensure_playing(self):
        """멈춰 있으면 준비 자세에서 재생을 시작함. 재생 중이었는지 돌려줌."""
        timeline = omni.timeline.get_timeline_interface()
        if timeline.is_playing():
            return True
        self.arm.set_pose(robot_arm.HOME)
        timeline.play()
        return False

    def _ready(self):
        if self.arm is None:
            self._attach_arm()
        return self.arm is not None

    # --- 짚기 ---

    def on_touch(self):
        if not self._ready():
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
        descend = _Descend(above[:2], above[2], floor, q_above)
        self.motions = [
            # 손가락을 오므려서 손가락 끝으로 짚음 (벌리면 좁은 물체를 사이에 두고 손바닥이 먼저 닿음)
            _Do(lambda c: c.set_fingers(FINGER_CLOSED_M)),
            _JointMove(start, q_above, APPROACH_S, "Robot: moving above the object..."),
            descend,
            _Do(lambda _c: self.report_touch(descend.result)),
        ]
        return self.running

    def report_touch(self, result):
        kind, tip = result
        if kind == "reached":
            self.panel.status("robot", "Robot: reached the lowest target without contact")
            return
        height_m = self._height(tip) - FINGER_BELOW_TCP_M
        if height_m < FLOOR_EPS_M:
            self.panel.status("robot", "Robot: touched the floor (no object surface)")
        else:
            self.panel.status("robot", f"Robot: touched a surface {height_m * 100:.1f} cm above the floor")

    # --- 집어 옮기기 ---

    def set_fingers(self, offset_m):
        self.finger_target = float(offset_m)
        joint = self.panel.stage().GetPrimAtPath(f"{ROBOT_PATH}/{FINGER_JOINT}")
        if joint:
            joint.GetAttribute(FINGER_TARGET_ATTR).Set(self.finger_target)

    def _body_pose(self, path):
        """재생 중 강체의 월드 자세 (Gf.Matrix4d). 읽지 못하면 None."""
        result = omni.physx.get_physx_interface().get_rigidbody_transformation(path)
        if not result or not result.get("ret_val"):
            return None
        p, r = result["position"], result["rotation"]  # 회전은 (x, y, z, w)
        m = Gf.Matrix4d().SetRotate(Gf.Quatd(r[3], r[0], r[1], r[2]))
        return m.SetTranslateOnly(Gf.Vec3d(p[0], p[1], p[2]))

    def _finger_gap(self):
        poses = [self._body_pose(f"{ROBOT_PATH}/{name}") for name in FINGERS]
        if None in poses:
            return None
        return (poses[0].ExtractTranslation() - poses[1].ExtractTranslation()).GetLength()

    def _hand_links(self):
        return [Sdf.Path(f"{ROBOT_PATH}/{name}") for name in (robot_arm.HAND_LINK, *FINGERS)]

    def hold(self, opening_m):
        """물체를 지금 손에 대한 자세 그대로 손을 따라 움직이게 함.

        키네마틱 물체는 밀리지 않으므로, 쥔 채로 두면 손가락이 물체를 밀고 물체가 다시 손을 따라가며 손이 비틀어짐.
        그래서 손가락을 닿은 자리에 멈추고 손과 물체의 충돌을 거름.
        """
        stage = self.panel.stage()
        hand = self._body_pose(f"{ROBOT_PATH}/{robot_arm.HAND_LINK}")
        prim = stage.GetPrimAtPath(OBJECT_PATH)
        if hand is None or not prim:
            return
        self.set_fingers(opening_m)
        UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets(self._hand_links())
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        world = cache.GetLocalToWorldTransform(prim)
        parent_inverse = cache.GetLocalToWorldTransform(prim.GetParent()).GetInverse()
        op = UsdGeom.Xformable(prim).MakeMatrixXform()
        op.Set(world * parent_inverse)
        self.held = (world * hand.GetInverse(), parent_inverse, op)  # Gf는 행 벡터 방식이라 물체 = 로컬 x 손

    def _follow_hand(self):
        if not self.held:
            return
        hand = self._body_pose(f"{ROBOT_PATH}/{robot_arm.HAND_LINK}")
        if hand is None:
            return
        local, parent_inverse, op = self.held
        op.Set(local * hand * parent_inverse)

    def release(self, _controls=None):
        self.held = None
        self.set_fingers(FINGER_OPEN_M)

    def _unfilter(self):
        """hold가 건 손과 물체의 충돌 거르기를 풂 (멈춘 뒤에 다음 재생을 위해)."""
        prim = self.panel.stage().GetPrimAtPath(OBJECT_PATH)
        if prim and prim.HasAPI(UsdPhysics.FilteredPairsAPI):
            UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().ClearTargets(True)

    def on_pick(self):
        """손가락을 벌리고 물체 위에서 내려가 집고, 들어서 옆으로 옮겨 내려놓음. 내려가다 막히면 집지 못하고 물러남."""
        if not self._ready():
            return None
        stage = self.panel.stage()
        if not splat_target.shown_variant(stage):
            self.panel.status("robot", "Robot: load a 3DGS first")
            return None
        # 팔과 물체를 처음 자리로 되돌리고 시작함 (물체 강체는 재생 전에 붙여야 함)
        self.stop_robot()
        ensure_object_body(stage)
        self._ensure_playing()
        slot = self._slot()
        grasp = self.arm.to_base(slot + Gf.Vec3d(0.0, 0.0, GRASP_TCP_HEIGHT_M))
        above = grasp + (0.0, 0.0, PICK_ABOVE_M)
        lifted = grasp + (0.0, 0.0, LIFT_M)
        carried = lifted + (*CARRY_OFFSET_M, 0.0)
        put_down = grasp + (*CARRY_OFFSET_M, 0.0)
        q_above, error_above = robot_arm.ik(above, DOWN, self.arm.command)
        _q, error_put = robot_arm.ik(put_down, DOWN, q_above)
        if max(error_above, error_put) > MAX_IK_ERROR_M:
            self.panel.status("robot", "Robot: the object is out of reach (move the slot closer)")
            return None
        descend = _Descend(above[:2], above[2], grasp[2], status="Robot: lowering the gripper around the object...")
        state = {}

        def after_descend(_c):
            kind, tip = descend.result
            if kind == "blocked":
                gap_cm = (self._height(tip) - GRASP_TCP_HEIGHT_M) * 100
                return [
                    _Do(
                        lambda _c: None,
                        RELEASE_WAIT_S,
                        f"Robot: blocked {gap_cm:.1f} cm above the grasp point (collider bigger than the object)",
                    ),
                    _Linear(above, RETRACT_S),
                    _Do(
                        lambda _c: self.panel.status(
                            "robot", f"Robot: could not grasp - blocked {gap_cm:.1f} cm above the grasp point"
                        )
                    ),
                ]
            state["open_gap"] = self._finger_gap()
            return [
                _Do(lambda c: c.set_fingers(FINGER_CLOSED_M), GRIP_CLOSE_S, "Robot: closing the gripper..."),
                _Do(after_close),
            ]

        def after_close(_c):
            gap = self._finger_gap()
            if state.get("open_gap") is None or gap is None:
                return []
            opening = FINGER_OPEN_M - (state["open_gap"] - gap) / 2
            if opening < FINGER_CONTACT_MIN_M:
                return [
                    _Do(lambda c: c.set_fingers(FINGER_OPEN_M), RELEASE_WAIT_S, "Robot: the gripper closed on nothing"),
                    _Linear(above, RETRACT_S),
                ]
            self.hold(opening)
            moved_cm = (CARRY_OFFSET_M[0] ** 2 + CARRY_OFFSET_M[1] ** 2) ** 0.5 * 100
            return [
                _Linear(lifted, LIFT_S, f"Robot: grasped the object ({opening * 200:.1f} cm wide), lifting..."),
                _Linear(carried, CARRY_S, "Robot: carrying the object..."),
                _Linear(put_down, PUT_DOWN_S, "Robot: putting the object down..."),
                _Do(lambda _c: None, SETTLE_S),
                _Do(self.release, RELEASE_WAIT_S),
                _Linear(carried, RETRACT_S),
                _Do(
                    lambda _c: self.panel.status("robot", f"Robot: picked up the object and moved it {moved_cm:.0f} cm")
                ),
            ]

        self.motions = [
            _Do(lambda c: c.set_fingers(FINGER_OPEN_M)),
            _JointMove(None, q_above, APPROACH_S, "Robot: moving above the object..."),
            descend,
            _Do(after_descend),
        ]
        return self.running

    # --- 샘플 3DGS ---

    def on_make_sample(self):
        if sample_splat.exists(self.panel.project_root, SITE):
            self.panel.status("splat", f"3DGS: {sample_splat.NAME}.ply already exists in raw/ and edited/")
            return
        try:
            written = sample_splat.generate(self.panel.project_root, SITE)
        except Exception as exc:  # noqa: BLE001 — 실패 원인을 상태 줄에 보여주기 위함
            self.panel.status("splat", f"3DGS: making the sample failed ({exc})")
            return
        self.panel.on_refresh()
        self.panel.status("splat", f"3DGS: wrote {written} sample .ply (select {sample_splat.NAME} and Load)")

    def on_home(self):
        if self.arm is None:
            return None
        if not omni.timeline.get_timeline_interface().is_playing():
            self.motions = []
            self.arm.set_pose(robot_arm.HOME)
            self.panel.status("robot", "Robot: ready")
            return None
        self.release()
        self.motions = [
            _JointMove(self.arm.command.copy(), robot_arm.HOME.copy(), HOME_S, "Robot: going home...", "Robot: ready")
        ]
        return self.running

    def stop_robot(self):
        self.motions = []
        self.held = None
        # stop()은 다음 프레임에 적용되므로 바로 적용함 (곧이어 Touch를 누르면 재생 중으로 보여 다시 재생하지 않음)
        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        timeline.commit()
        reset_object(self.panel.stage())
        self._unfilter()
        self.set_fingers(FINGER_OPEN_M)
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
        self.held = None
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
