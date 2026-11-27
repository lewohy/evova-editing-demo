"""로봇 장면 (Robot Scene Demo): Franka 팔이 3DGS 물체의 충돌체 위에 블록을 내려놓거나 표면을 손끝으로 짚음.

build()는 Reset이 부르며, 장면을 모두 지운 뒤 바닥, 조명, Franka, 블록, 빈 3DGS 자리까지 만듦 (3DGS Load 직전 상태).
Place는 바닥의 블록을 집어 물체 위로 옮기고, 곧게 내리다가 블록이 충돌체에 막히면 놓음.
Raw 충돌체는 허공의 floater가 보이지 않는 혹을 만들어 블록이 허공에 걸리고, Edited는 물체 윗면에 놓이는 것을 비교함.
Touch는 손끝만 내려서 막힌 높이를 알려 줌.
실제 3DGS가 없으면 Sample 줄의 버튼이 Isaac Sim 샘플 에셋으로 raw/edited ply를 만듦 (sample_splat).
"""

import os

import omni.physx
import omni.timeline
import omni.ui as ui
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from . import camera_scenarios, robot_arm, sample_splat, scene_base, splat_target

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
# 흰 로봇이 잘 보이도록 바닥은 어두운 무광 회색으로 두고, 흰색이 날아가지 않게 조명을 주행 장면보다 낮춤
GROUND_COLOR = (0.05, 0.055, 0.065)
LIGHT_EXPOSURE = -2.0
SUN_INTENSITY = 300.0

# 옮길 블록 (m, kg). 자리 옆 바닥에서 시작함.
BLOCK_PATH = "/World/Block"
BLOCK_MATERIAL_PATH = "/World/Looks/EvovaBlock"
BLOCK_SIZE_M = 0.04
BLOCK_MASS_KG = 0.05
BLOCK_START = (0.4, -0.3, BLOCK_SIZE_M / 2)
BLOCK_COLOR = (1.0, 0.35, 0.05)
GRIP_PATH = "/World/BlockGrip"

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

# 블록 옮기기 (m, 초). 손끝 점(TCP)을 블록 가운데 높이에 두고 손가락을 닫음.
PICK_ABOVE_M = 0.12  # 블록 위 이 높이에서 곧게 내려가 집음
PICK_DESCEND_S = 1.2
GRIP_CLOSE_S = 0.5
LIFT_S = 1.0
RELEASE_WAIT_S = 0.8
RETRACT_S = 1.5
# 손가락 관절 (panda_finger_joint2는 joint1을 따라 움직임). 값은 손가락 하나가 가운데에서 떨어진 거리.
FINGER_JOINT = "panda_hand/panda_finger_joint1"
FINGER_TARGET_ATTR = "drive:linear:physics:targetPosition"
FINGER_OPEN_M = 0.04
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
        "touch": "Touch",
        "place": "Place",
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
        "place": {"steps": [_move("slot", (0.45, -0.85, 0.35), (-0.05, -0.1, 0.1))]},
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


def add_block(stage):
    """주황색 블록 (동적 강체). 손가락과는 부딪치지 않게 해서 집을 때 떨리지 않게 함."""
    material = UsdShade.Material.Define(stage, BLOCK_MATERIAL_PATH)
    shader = UsdShade.Shader.Define(stage, f"{BLOCK_MATERIAL_PATH}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*BLOCK_COLOR))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")

    cube = UsdGeom.Cube.Define(stage, BLOCK_PATH)
    cube.CreateSizeAttr(BLOCK_SIZE_M)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*BLOCK_COLOR)])
    UsdGeom.XformCommonAPI(cube).SetTranslate(Gf.Vec3d(*BLOCK_START))
    prim = cube.GetPrim()
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(BLOCK_MASS_KG)
    fingers = [Sdf.Path(f"{ROBOT_PATH}/{name}") for name in FINGERS]
    UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets(fingers)


def build(stage, project_root):
    """장면을 모두 지우고 바닥, 조명, Franka, 블록, 빈 3DGS 자리를 만듦."""
    scene_base.clear_stage(stage)
    scene_base.add_default_light(stage, exposure=LIGHT_EXPOSURE)
    scene_base.add_sun(stage, intensity=SUN_INTENSITY)
    physics = scene_base.add_physics_scene(stage)
    PhysxSchema.PhysxSceneAPI.Apply(physics).CreateTimeStepsPerSecondAttr(PHYSICS_STEPS_PER_SECOND)
    scene_base.add_ground(stage, visible=True, matte_color=GROUND_COLOR)
    robot = UsdGeom.Xform.Define(stage, ROBOT_PATH).GetPrim()
    robot.GetReferences().AddReference(franka_url())
    robot_arm.Arm(stage, ROBOT_PATH).set_pose(robot_arm.HOME)
    add_block(stage)
    splat_target.ensure_slot(stage, SITE)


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
    """action(controls)를 한 번 부르고 wait_s만큼 기다림 (손가락이 닫히는 시간 등)."""

    def __init__(self, action, wait_s=0.0, status=None):
        self.action, self.wait_s, self.status = action, wait_s, status
        self.t = None

    def update(self, controls, dt):
        if self.t is None:
            if self.status:
                controls.panel.status("robot", self.status)
            self.action(controls)
            self.t = 0.0
        self.t += dt
        return self.t >= self.wait_s


class _Descend:
    """손끝을 곧게 내리다가 막히면 그 자리를 살짝 누른 채 멈추고 on_blocked(controls, 손끝)을 부름.

    q가 None이면 이 동작을 시작할 때의 명령 각도에서 출발함.
    """

    def __init__(self, xy, z_from, z_to, q=None, on_blocked=None, status="Robot: descending..."):
        self.xy, self.z, self.z_to, self.q = xy, z_from, z_to, q
        self.on_blocked, self.status = on_blocked, status
        self.t = 0.0
        self.history = []  # 내리기 시작한 뒤 (시각, 실제 손끝 높이)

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
        self.history.append((descend_t, float(tip[2])))
        while self.history[0][0] < descend_t - SPEED_WINDOW_S:
            self.history.pop(0)
        if descend_t >= SPEED_UP_S and self.z > self.z_to:
            (t0, z0), (t1, z1) = self.history[0], self.history[-1]
            speed = (z0 - z1) / max(t1 - t0, 1e-6)
            if speed < DESCEND_SPEED_M_S * BLOCKED_SPEED_RATIO:
                self._go(controls, z1 - PRESS_DEPTH_M)
                if self.on_blocked:
                    self.on_blocked(controls, tip)
                return True
        if self.z <= self.z_to:
            controls.panel.status("robot", "Robot: reached the lowest target without contact")
            return True
        self.z = max(self.z - DESCEND_SPEED_M_S * dt, self.z_to)
        self._go(controls, self.z)
        return False


class Controls:
    """Place, Touch, Home, Stop과 팔 동작, 샘플 3DGS 만들기. 제어판(scene_panel.Panel)이 창을 그리는 중에 만듦."""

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
            panel.camera_button("Place", "place", self.on_place)
            panel.camera_button("Touch", "touch", self.on_touch)
            panel.camera_button("Home", "home", self.on_home)
            ui.Button("Stop", clicked_fn=self.on_stop)
        with ui.HStack(height=26, spacing=6):
            ui.Label("Sample", width=70)
            panel.lock(ui.Button("Make sample 3DGS (Isaac cracker box)", clicked_fn=self.on_make_sample))

        # 카메라 시나리오에서 이름으로 부르는 함수들
        self.scripts = {"robot_place": self.on_place, "robot_touch": self.on_touch, "robot_home": self.on_home}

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

    def report_touch(self, controls, tip):
        height_m = self.arm.to_world(tip)[2] - FINGER_BELOW_TCP_M - self._slot()[2]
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
            _Descend(above[:2], above[2], floor, q_above, on_blocked=self.report_touch),
        ]
        return self.running

    # --- 블록 옮기기 ---

    def set_fingers(self, offset_m):
        joint = self.panel.stage().GetPrimAtPath(f"{ROBOT_PATH}/{FINGER_JOINT}")
        if joint:
            joint.GetAttribute(FINGER_TARGET_ATTR).Set(float(offset_m))

    def _body_pose(self, path):
        """재생 중 강체의 월드 자세 (Gf.Matrix4d). 읽지 못하면 None."""
        result = omni.physx.get_physx_interface().get_rigidbody_transformation(path)
        if not result or not result.get("ret_val"):
            return None
        p, r = result["position"], result["rotation"]  # 회전은 (x, y, z, w)
        m = Gf.Matrix4d().SetRotate(Gf.Quatd(r[3], r[0], r[1], r[2]))
        return m.SetTranslateOnly(Gf.Vec3d(p[0], p[1], p[2]))

    def grip(self, _controls=None):
        """손과 블록을 지금 자세 그대로 고정 관절로 묶음 (마찰로 집는 것보다 옮기는 중에 미끄러지지 않음)."""
        hand_path = f"{ROBOT_PATH}/{robot_arm.HAND_LINK}"
        hand, block = self._body_pose(hand_path), self._body_pose(BLOCK_PATH)
        if hand is None or block is None:
            return
        local = block * hand.GetInverse()  # Gf는 행 벡터 방식이라 블록 = 로컬 x 손
        joint = UsdPhysics.FixedJoint.Define(self.panel.stage(), GRIP_PATH)
        joint.CreateBody0Rel().SetTargets([hand_path])
        joint.CreateBody1Rel().SetTargets([BLOCK_PATH])
        joint.CreateLocalPos0Attr(Gf.Vec3f(local.ExtractTranslation()))
        rot = local.ExtractRotationQuat()
        joint.CreateLocalRot0Attr(Gf.Quatf(rot.GetReal(), Gf.Vec3f(rot.GetImaginary())))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1.0))
        # 로봇 관절 묶음(articulation)에 넣지 않고 따로 푸는 관절로 둠
        joint.CreateExcludeFromArticulationAttr(True)

    def release(self, _controls=None):
        joint = UsdPhysics.FixedJoint.Get(self.panel.stage(), GRIP_PATH)
        if joint:
            joint.CreateJointEnabledAttr().Set(False)
        self.set_fingers(FINGER_OPEN_M)

    def remove_grip(self):
        """멈춘 뒤에 고정 관절을 지움 (다음 재생에서 처음 자리의 블록과 손이 묶이지 않도록)."""
        stage = self.panel.stage()
        if stage.GetPrimAtPath(GRIP_PATH):
            stage.RemovePrim(GRIP_PATH)

    def report_place(self, _controls=None):
        pose = self._body_pose(BLOCK_PATH)
        if pose is None:
            return
        height_m = pose.ExtractTranslation()[2] - BLOCK_SIZE_M / 2 - self._slot()[2]
        if height_m < FLOOR_EPS_M:
            self.panel.status("robot", "Robot: placed the block on the floor (no object surface)")
        else:
            self.panel.status("robot", f"Robot: placed the block {height_m * 100:.1f} cm above the floor")

    def on_place(self):
        """블록을 집어 물체 위로 옮기고, 내리다가 블록이 막히면 놓음."""
        if self.arm is None:
            self._attach_arm()
            if self.arm is None:
                return None
        stage = self.panel.stage()
        if not stage.GetPrimAtPath(BLOCK_PATH):
            self.panel.status("robot", "Robot: no block in the scene (press Reset)")
            return None
        # 블록과 팔을 처음 자리로 되돌리고 시작함
        self.stop_robot()
        self._ensure_playing()
        block = self.arm.to_base(BLOCK_START)
        above_block = block + (0.0, 0.0, PICK_ABOVE_M)
        slot = self._slot()
        above_slot = self.arm.to_base(slot + Gf.Vec3d(0.0, 0.0, APPROACH_HEIGHT_M))
        q_block, error_block = robot_arm.ik(above_block, DOWN, self.arm.command)
        q_slot, error_slot = robot_arm.ik(above_slot, DOWN, q_block)
        if max(error_block, error_slot) > MAX_IK_ERROR_M:
            self.panel.status("robot", "Robot: the block or the slot is out of reach")
            return None
        # 아무것도 없으면 블록 바닥이 바닥에 닿을 때까지 내려감
        lowest = self.arm.to_base(slot)[2] + BLOCK_SIZE_M / 2 + FLOOR_TARGET_M
        self.motions = [
            _Do(lambda c: c.set_fingers(FINGER_OPEN_M)),
            _JointMove(None, q_block, APPROACH_S, "Robot: moving to the block..."),
            _Linear(block, PICK_DESCEND_S),
            _Do(lambda c: c.set_fingers(BLOCK_SIZE_M / 2), GRIP_CLOSE_S, "Robot: picking up the block..."),
            _Do(self.grip),
            _Linear(above_block, LIFT_S),
            _JointMove(None, q_slot, APPROACH_S, "Robot: carrying the block above the object..."),
            _Descend(above_slot[:2], above_slot[2], lowest, status="Robot: lowering the block..."),
            _Do(self.release, RELEASE_WAIT_S, "Robot: releasing the block..."),
            _Linear(above_slot, RETRACT_S),
            _Do(self.report_place),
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
        # stop()은 다음 프레임에 적용되므로 바로 적용함 (곧이어 Touch를 누르면 재생 중으로 보여 다시 재생하지 않음)
        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        timeline.commit()
        self.remove_grip()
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
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
