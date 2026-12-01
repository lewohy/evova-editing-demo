"""로봇 장면 (Robot Scene Demo): 분리수거장의 쓰레기 더미에서 Franka 팔이 3DGS 물체를 하나씩 집어 분류함에 넣음.

더미는 물체 묶음(splat_target 참고)이고, 물체마다 3DGS와 충돌체가 따로 있음.
물체 정보(분류, 깨지는지)는 묶음 폴더의 pile.json에 있음 (sample_splat 참고).
build()는 Reset이 부르며, 장면을 모두 지운 뒤 바닥, 조명, Franka, 분류함, 빈 3DGS 자리까지 만듦 (3DGS Load 직전 상태).
data/robot/factory.usdz가 있으면 공장 창고를 배경으로 두고(evova_sim/background.py), 로봇은 컨베이어 옆 작업대 위에 둠.
배경과 작업대는 보이기만 하고, 충돌은 숨긴 Ground Plane(작업대 윗면 높이)이 담당함.
배경이 없으면 작업대 없이 어두운 회색 바닥을 보임.

Sort는 지금 보이는 variant의 충돌체 표면으로 물체마다 집을 곳을 정함 (grasp.plan).
로봇은 충돌체를 물체로 알고 움직이므로, raw 충돌체가 틀리면 집을 곳도 틀림.
물체마다 손가락을 벌린 채 집을 곳 위에서 곧게 내려가 손가락을 닫고, 들어서 그 분류의 상자에 넣음.
손가락이 멈춘 폭을 실제 물체(같은 이름의 edited 3DGS 표면)에서 손가락이 멈춰야 할 폭과 비교해서 결과를 정함.
- 내려가다 막힘: 충돌체가 손이 지나갈 자리까지 부풀어 손이 허공에서 막힘.
- 손가락 사이에 실제 물체가 없음: 물체 위에 뜬 floater를 물체로 알고 쥠 (집지 못함).
- 실제 폭보다 넓게 멈춤: 충돌체 보풀을 쥔 것이라 덜 쥐어짐. 들고 가다 미끄러져 떨어지고, 깨지는 물체면 깨짐.
- 실제 폭보다 좁게 멈춤: 충돌체에 빈 곳(비치는 유리 등)이 있어 손가락이 물체 표면을 지나 닫힘. 깨지는 물체면 깨짐.
Raw 충돌체는 floater와 빈 곳 때문에 여러 물체에서 실패하고, Edited는 모두 분류함에 넣음.
집을 곳 계산과 동작에는 무작위 요소가 없어서, 같은 3DGS와 충돌체면 매번 같은 결과가 나옴.
물체는 3DGS와 충돌체를 담은 키네마틱 강체이고, 집은 동안 손을 따라 움직임.
실제 3DGS가 없으면 Sample 줄의 버튼이 샘플 더미를 만듦 (sample_splat).
따로 찍은 물체 ply로 더미를 만드는 버튼도 있음 (capture_pile).

내릴 때는 손가락과 손바닥 아래로 광선을 쏴서 가장 가까운 충돌체까지 거리를 재고, 멀면 빠르게, 가까우면 천천히 내림.
"""

import math
import os

import carb
import numpy as np
import omni.physx
import omni.timeline
import omni.ui as ui
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from . import (
    background,
    camera_scenarios,
    capture_pile,
    grasp,
    robot_arm,
    sample_splat,
    scene_base,
    splat_collider,
    splat_target,
)

NAME = "robot"
TITLE = "Robot Scene Demo"
SCENE_FILE = os.path.join("scenes", "robot.usda")
# 물체가 작아서 볼록 껍질로는 빈 곳이 메워지고 잡티로 부풀기만 하므로, 모양이 살아남는 alpha를 기본으로 둠
COLLIDER_METHOD = "alpha"

# Franka는 원점에 두고, 쓰레기 더미는 팔 앞쪽 바닥에 둠
ROBOT_PATH = "/World/Franka"
FRANKA_ASSET = "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
# 충돌체 크기는 손바닥만 한 물체에 맞춤. alpha는 병 안쪽이 채워지도록 병 반지름(3cm)보다 크게 둠.
SITE = splat_target.Site(
    data_dir=os.path.join("data", "robot"),
    position=(0.5, 0.0, 0.0),
    yaw_deg=0.0,
    marker_size=(0.48, 0.42, 0.05),
    object_length_m=0.4,
    collider_alpha_m=0.04,
    collider_voxel_m=0.01,
    collider_downsample_m=0.008,
)
PHYSICS_STEPS_PER_SECOND = 120
# 배경 (다른 툴에서 만든 공장 창고). 파일은 Y 위이고 바닥 높이가 1.5임.
# 로봇과 분류함, 더미는 작업대 위에 둠. 작업대 윗면이 장면 높이 0(충돌 평면)이라
# 로봇 장면의 값은 그대로 두고 공장만 작업대 높이만큼 내림.
# 작업대 자리(FACTORY_SPOT_XZ, 파일 x, z)는 주 컨베이어 끝에 90도로 이어진 롤러 컨베이어의 끝(파일 x = -4.35)이고,
# 컨베이어 끝이 작업대 옆면에 닿음.
# 카메라가 +X, -Y 쪽에서 보므로, 90도 돌려 카메라가 건물 안쪽(주 컨베이어와 지게차 쪽)을 보게 함.
# 반대로 두면 카메라가 건물 끝 너머 빈 곳을 봄.
# 해가 지붕을 지나 들어와 철골 그림자가 줄무늬로 지므로, 4m보다 높이 뜬 메시는 그림자를 만들지 않게 함.
FACTORY_FILE = os.path.join("data", "robot", "factory.usdz")
FACTORY_FLOOR_Y = 1.5
FACTORY_SPOT_XZ = (-5.4, 18.6)
FACTORY_YAW_DEG = 90.0
TABLE_HEIGHT_M = 0.75
BACKGROUND = background.from_y_up(
    FACTORY_FILE,
    floor_y=FACTORY_FLOOR_Y + TABLE_HEIGHT_M,
    spot_xz=FACTORY_SPOT_XZ,
    yaw_deg=FACTORY_YAW_DEG,
    shadowless_above_m=4.0,
)
# 작업대 (장면 m). 윗면이 로봇 받침, 분류함, 더미를 모두 담음.
TABLE_PATH = "/World/Table"
TABLE_X_M = (-0.4, 0.9)
TABLE_Y_M = (-0.95, 0.95)
TABLE_TOP_THICKNESS_M = 0.05
TABLE_LEG_M = 0.06
TABLE_LEG_INSET_M = 0.05
TABLE_SHELF_Z_M = -0.6  # 다리 사이 아래 선반 높이
TABLE_TOP_COLOR = (0.33, 0.35, 0.37)  # 철판 윗면
TABLE_FRAME_COLOR = (0.08, 0.2, 0.42)  # 파란 철제 프레임
TABLE_ROUGHNESS = 0.5
# 흰 로봇이 잘 보이도록 바닥은 어두운 무광 회색으로 두고, 흰색이 날아가지 않게 조명을 주행 장면보다 낮춤
GROUND_COLOR = (0.05, 0.055, 0.065)
LIGHT_EXPOSURE = -2.0
SUN_INTENSITY = 300.0

# 분류함: 분류 → (이름, 월드 위치 x, y). 상자는 길이 방향이 Y축임.
BINS_PATH = "/World/Bins"
BIN_ASSET = "/Isaac/Props/KLT_Bin/small_KLT_visual_collision.usd"
BIN_HALF_HEIGHT_M = 0.073  # 에셋 원점이 상자 가운데라 이만큼 올려 바닥에 둠
# 에셋 상자(20 x 30cm)는 부츠와 장갑(26~28cm)을 나란히 넣기에 작아서 가로세로만 키움 (높이 15cm는 그대로)
BIN_SCALE = 1.7
BINS = {
    "glass": ("Glass", (0.13, 0.52)),
    "can": ("Can", (0.13, -0.52)),
    "plastic": ("Plastic", (0.48, -0.52)),
    "textile": ("Textile", (0.48, 0.52)),
}
BIN_FLOOR_M = 0.02  # 상자 안 바닥 높이
# 상자 안쪽 반폭 (x, y m). 에셋 안쪽(약 17 x 27cm)에 BIN_SCALE을 곱함.
BIN_INNER_HALF_M = (0.087 * BIN_SCALE, 0.136 * BIN_SCALE)
# 같은 상자에 넣는 물체의 가운데 자리 (상자 가운데 기준 x, y m).
# 긴 물체가 길이 방향(Y)으로 나란히 눕도록 폭 방향으로 벌림.
BIN_SPOTS_M = ((-0.08, 0.0), (0.08, 0.0), (0.0, 0.0), (-0.08, 0.12), (0.08, -0.12))
# 내려놓을 때 손 방향 후보. 물체가 상자 안쪽을 가장 덜 넘고, 그다음 폭 방향(X)으로 가장 좁게 놓이는 방향을 고름.
# 폭이 1cm 안으로 같으면 앞의 것을 씀.
# 앞의 두 방향은 손가락을 상자 폭 방향(X)으로 두어 손가락 사이에 쥔 긴 물체가 길이 방향(Y)으로 놓이게 함.
PUT_DOWN_YAWS_DEG = (90.0, -90.0, *(float(y) for y in range(-165, 180, 15) if abs(y) != 90))
FIT_STEP_M = 0.01
CATEGORY_ORDER = ("glass", "can", "plastic", "textile")  # 유리부터 골라냄

# 내리기 (m, 초)
SETTLE_S = 0.3  # 이동이 끝나고 팔이 멈출 때까지 기다림
# 내리는 속도 = 가장 가까운 충돌체(또는 목표 높이)까지 거리 x SLOWDOWN_PER_S, 최소와 최대 사이로 자름
DESCEND_MAX_SPEED_M_S = 0.25
DESCEND_MIN_SPEED_M_S = 0.03
DESCEND_SLOWDOWN_PER_S = 2.5
# 내리는 동안 드라이브가 명령을 따라가느라 손끝이 뒤처지므로, 위치 차이가 아니라 속도로 막힘을 판정함.
# 내리기 시작하고 SPEED_UP_S가 지난 뒤, 최근 SPEED_WINDOW_S 동안의 실제 손끝 속도가
# 지금 내리려는 속도의 BLOCKED_SPEED_RATIO보다 느리면 막힌 것임.
SPEED_UP_S = 0.5
SPEED_WINDOW_S = 0.1
BLOCKED_SPEED_RATIO = 0.2
REACH_TOLERANCE_M = 0.01  # 목표 높이에서 이만큼 안쪽에서 멈추면 막힌 것이 아니라 닿은 것으로 봄
PRESS_DEPTH_M = 0.005  # 막힌 뒤에는 표면을 이만큼만 눌러서 버팀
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
MAX_IK_ROTATION_ERROR_DEG = 3.0  # 손 방향이 이보다 덜 돌면 닿지 않는 것으로 봄

# 옮기기 (월드 높이 m, 초)
TRAVEL_Z_M = 0.4  # 물체 사이와 상자로 옮길 때 손끝 높이 (든 물체가 상자 벽 위로 지나감)
PICK_ABOVE_M = 0.15  # 집을 곳보다 이만큼 위(또는 TRAVEL_Z_M 중 높은 곳)에서 내려가기 시작함
TRAVEL_S = 1.5
GRIP_CLOSE_S = 0.6
LIFT_S = 1.0
PUT_DOWN_S = 1.0
DROP_CLEARANCE_M = 0.01  # 상자 바닥에서 이만큼 위에서 놓음
RELEASE_WAIT_S = 0.6
RETRACT_S = 0.8
# 손가락이 멈춘 폭과 실제 폭의 차이가 이만큼 넘으면 덜 쥐었거나(넓음) 물체를 지나 닫힌 것(좁음)임
LOOSE_TOLERANCE_M = 0.004
CRUSH_TOLERANCE_M = 0.006
SLIP_AFTER = 0.4  # 덜 쥔 물체는 상자로 가는 길의 이 비율에서 미끄러져 떨어짐
EMPTY_GRIP_M = 0.005  # 손가락이 이보다 좁게 닫히면 아무것도 쥐지 않은 것임
GRAVITY_M_S2 = 9.81
# 손가락 관절 (panda_finger_joint2는 joint1을 따라 움직임). 값은 손가락 하나가 가운데에서 떨어진 거리.
FINGER_JOINT = "panda_hand/panda_finger_joint1"
FINGER_TARGET_ATTR = "drive:linear:physics:targetPosition"
FINGER_OPEN_M = 0.04
FINGER_CLOSED_M = 0.0
FINGERS = ("panda_leftfinger", "panda_rightfinger")

# 손이 아래를 보는 방향 (준비 자세의 손 방향). 이때 손가락은 월드 Y축으로 벌어짐.
DOWN = robot_arm.fk(robot_arm.HOME)[:3, :3]

# 충돌체를 만들 때(Shift + Build) 함께 만드는 물체들로 카메라를 옮겨 보여주는 시점.
# 바라보는 방향(위에서 본 물체에서 카메라 쪽 각도)은 로봇이 없는 앞쪽(+X)과 더미 바깥쪽 사이를 먼저 고름.
# 그 방향에서 다른 물체가 시선을 가리면 OBJECT_VIEW_AZIMUTHS_DEG 중 가리지 않는 가장 가까운 방향으로 바꿈.
OBJECT_VIEW_PITCH_DEG = 40.0
# 카메라 거리 = 보여줄 물체들의 크기(대각선) x OBJECT_VIEW_DISTANCE_PER_SIZE, 최소 OBJECT_VIEW_MIN_DISTANCE_M
OBJECT_VIEW_DISTANCE_PER_SIZE = 1.8
OBJECT_VIEW_MIN_DISTANCE_M = 0.35
OBJECT_VIEW_AZIMUTHS_DEG = tuple(range(-120, 121, 15))  # 0도가 +X. 로봇이 있는 -X 쪽은 팔이 가려서 뺌.
OBJECT_VIEW_FRONT_XY = (1.0, -1.0)  # 기본 방향 (Build 시나리오와 같은 쪽)
OBJECT_VIEW_CENTER_M = 0.1  # 더미 가운데에서 이보다 가까운 물체는 바깥쪽이 없으므로 기본 방향으로 봄
OBJECT_VIEW_CLEARANCE_M = 0.02  # 다른 물체 점이 시선에서 이만큼 안쪽에 있으면 가린 것으로 봄
OBJECT_VIEW_SAMPLE_POINTS = 4000  # 가림 검사에 쓰는 다른 물체의 점 수 (물체마다)
OBJECT_VIEW_PERCENTILE = 1.0  # 물체 크기를 잴 때 양 끝에서 이 백분율의 점은 뺌

_move = camera_scenarios.move
CAMERA = camera_scenarios.ScenarioSet(
    file=os.path.join("scenes", "robot_camera_scenarios.json"),
    buttons={
        "reset": "Reset",
        "load_raw": "Load Raw",
        "load_edited": "Load Edited",
        "build": "Build",
        "toggle": "Show / Hide",
        "sort": "Sort",
        "home": "Home",
    },
    # 자리(더미 가운데) 기준 (m). 로봇은 자리에서 -X 쪽으로 0.5m에 있음.
    defaults={
        "reset": {"steps": [_move("slot", (1.5, -1.6, 1.1), (-0.25, 0.0, 0.25), 1.5)]},
        "load_raw": {"steps": [_move("slot", (0.75, -0.75, 0.6), (0.0, 0.0, 0.05))]},
        "load_edited": {"steps": [_move("slot", (0.75, -0.75, 0.6), (0.0, 0.0, 0.05))]},
        "build": {"steps": [_move("slot", (0.6, -0.6, 0.5), (0.0, 0.0, 0.05))]},
        "toggle": {"steps": [_move("slot", (0.6, -0.6, 0.5), (0.0, 0.0, 0.05), 0.8)]},
        "sort": {"steps": [_move("slot", (0.9, -1.1, 0.9), (-0.2, 0.0, 0.1))]},
        "home": {"steps": [_move("slot", (1.5, -1.6, 1.1), (-0.25, 0.0, 0.25), 1.5)]},
    },
)
# Record 버튼이 차례로 누르는 버튼 (제어판 버튼 키, 끝난 뒤 기다릴 초). Raw로 한 번, Edited로 한 번 분류함.
RECORD_STEPS = (
    ("load_raw", 1.5),
    ("build", 1.5),
    ("sort", 2.0),
    ("load_edited", 1.5),
    ("build", 1.5),
    ("sort", 2.0),
)


# --- 장면 만들기 ---


def object_paths(stage):
    """두 variant의 물체 prim 경로들."""
    return [p for variant in splat_target.VARIANTS for p in splat_target.object_paths(stage, variant)]


def ensure_object_bodies(stage):
    """더미의 물체마다 3DGS와 충돌체를 담은 prim을 키네마틱 강체로 둠 (재생 전에 불러야 물리가 강체로 읽음).

    예전에는 3DGS 자리 전체(Target)가 강체였음. 강체 안에 강체를 둘 수 없으므로 지움.
    """
    target = stage.GetPrimAtPath(splat_target.TARGET_PATH)
    if target and target.HasAPI(UsdPhysics.RigidBodyAPI):
        target.RemoveAPI(UsdPhysics.RigidBodyAPI)
    for path in object_paths(stage):
        prim = stage.GetPrimAtPath(path)
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(True)


def reset_objects(stage):
    """옮긴 물체를 더미 자리로 되돌리고 손과의 충돌 거르기를 풂 (물체 prim에는 변환이 없는 것이 처음 상태임)."""
    for path in object_paths(stage):
        prim = stage.GetPrimAtPath(path)
        UsdGeom.Xformable(prim).ClearXformOpOrder()
        if prim.HasAPI(UsdPhysics.FilteredPairsAPI):
            UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().ClearTargets(True)


def _box(stage, path, x, y, z, material):
    """(최소, 최대) 범위 x, y, z를 채우는 상자."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(cube)
    xf.SetTranslate(Gf.Vec3d(*((a + b) / 2 for a, b in (x, y, z))))
    xf.SetScale(Gf.Vec3f(*(b - a for a, b in (x, y, z))))
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)


def _matte(stage, name, color):
    material = UsdShade.Material.Define(stage, f"{TABLE_PATH}/Looks/{name}")
    shader = UsdShade.Shader.Define(stage, f"{TABLE_PATH}/Looks/{name}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(TABLE_ROUGHNESS)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def build_table(stage):
    """작업대: 윗면(높이 0까지), 네 다리, 아래 선반. 보이기만 하고 충돌은 높이 0의 충돌 평면이 맡음."""
    UsdGeom.Xform.Define(stage, TABLE_PATH)
    top = _matte(stage, "Top", TABLE_TOP_COLOR)
    frame = _matte(stage, "Frame", TABLE_FRAME_COLOR)
    (x0, x1), (y0, y1) = TABLE_X_M, TABLE_Y_M
    _box(stage, f"{TABLE_PATH}/Top", (x0, x1), (y0, y1), (-TABLE_TOP_THICKNESS_M, 0.0), top)
    leg_z = (-TABLE_HEIGHT_M, -TABLE_TOP_THICKNESS_M)
    i = TABLE_LEG_INSET_M
    for n, (lx, ly) in enumerate(((x0 + i, y0 + i), (x0 + i, y1 - i), (x1 - i, y0 + i), (x1 - i, y1 - i))):
        h = TABLE_LEG_M / 2
        _box(stage, f"{TABLE_PATH}/Leg{n}", (lx - h, lx + h), (ly - h, ly + h), leg_z, frame)
    shelf_z = (TABLE_SHELF_Z_M - TABLE_TOP_THICKNESS_M / 2, TABLE_SHELF_Z_M + TABLE_TOP_THICKNESS_M / 2)
    _box(stage, f"{TABLE_PATH}/Shelf", (x0 + i, x1 - i), (y0 + i, y1 - i), shelf_z, frame)


def build_bins(stage):
    for category, (label, (x, y)) in BINS.items():
        prim = UsdGeom.Xform.Define(stage, f"{BINS_PATH}/{label}").GetPrim()
        prim.GetReferences().AddReference(scene_base.asset_url(BIN_ASSET))
        UsdGeom.XformCommonAPI(prim).SetTranslate(Gf.Vec3d(x, y, BIN_HALF_HEIGHT_M))
        UsdGeom.XformCommonAPI(prim).SetScale(Gf.Vec3f(BIN_SCALE, BIN_SCALE, 1.0))
        prim.SetCustomDataByKey("evova:category", category)
        # 에셋의 상자 메시는 충돌 근사가 감싸는 직육면체(boundingCube)라 속이 꽉 찬 덩어리로 부딪힘.
        # 그러면 납작한 물체를 내려놓는 손가락이 상자 윗면에 걸리므로, 메시 모양 그대로 부딪히게 함.
        # 상자는 움직이지 않아서 삼각형 메시 그대로 써도 됨.
        for part in Usd.PrimRange(prim):
            if part.HasAPI(UsdPhysics.MeshCollisionAPI):
                UsdPhysics.MeshCollisionAPI(part).GetApproximationAttr().Set(UsdPhysics.Tokens.none)


def build(stage, project_root, keep=()):
    """장면을 모두 지우고 바닥, 조명, Franka, 분류함, 빈 3DGS 자리를 만듦.

    keep의 prim은 남김 (scene_base.clear_stage).
    """
    scene_base.clear_stage(stage, keep)
    scene_base.add_default_light(stage, exposure=LIGHT_EXPOSURE)
    scene_base.add_sun(stage, intensity=SUN_INTENSITY)
    physics = scene_base.add_physics_scene(stage)
    PhysxSchema.PhysxSceneAPI.Apply(physics).CreateTimeStepsPerSecondAttr(PHYSICS_STEPS_PER_SECOND)
    # 배경이 있으면 배경 바닥이 보이고, 회색 바닥은 겹쳐 깜빡이지 않게 숨김
    has_background = background.build(stage, project_root, BACKGROUND)
    scene_base.add_ground(stage, visible=not has_background, matte_color=GROUND_COLOR)
    if has_background:
        build_table(stage)
    robot = UsdGeom.Xform.Define(stage, ROBOT_PATH).GetPrim()
    robot.GetReferences().AddReference(scene_base.asset_url(FRANKA_ASSET))
    robot_arm.Arm(stage, ROBOT_PATH).set_pose(robot_arm.HOME)
    build_bins(stage)
    splat_target.ensure_slot(stage, SITE)


# --- 충돌체 만들 때 카메라 ---


def _splat_world_points(stage, splat_path):
    """splat의 불투명한 가우시안 중심점들 (월드 좌표, N x 3)."""
    prim = stage.GetPrimAtPath(splat_path)
    positions = np.asarray(prim.GetAttribute("positions").Get(), dtype=np.float64)
    opacities = np.asarray(prim.GetAttribute("opacities").Get(), dtype=np.float64)
    points = positions[opacities >= splat_collider.DEFAULT_OPACITY_MIN]
    m = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    return points @ m[:3, :3] + m[3, :3]


def _blocked(eye, target, points):
    """eye에서 target까지 시선에서 OBJECT_VIEW_CLEARANCE_M 안쪽에 points 중 하나라도 있는지."""
    if len(points) == 0:
        return False
    line = target - eye
    t = np.clip((points - eye) @ line / (line @ line), 0.0, 1.0)
    return bool((np.linalg.norm(points - (eye + t[:, None] * line), axis=1) < OBJECT_VIEW_CLEARANCE_M).any())


def object_view(stage, splat_paths, indices):
    """물체 묶음에서 indices번 물체들이 함께 잘 보이는 카메라 (eye, target) 월드 좌표. 제어판이 충돌체를 만들 때 부름.

    각 물체의 가운데와 윗부분을 보는 시선을 나머지 물체가 가리지 않는 방향을 고름. 무작위 요소가 없음.
    """
    shown = [_splat_world_points(stage, splat_paths[i]) for i in indices]
    shown = [p for p in shown if len(p)]
    if not shown:
        return None
    ranges = [
        (np.percentile(p, OBJECT_VIEW_PERCENTILE, axis=0), np.percentile(p, 100.0 - OBJECT_VIEW_PERCENTILE, axis=0))
        for p in shown
    ]
    lo, hi = np.min([r[0] for r in ranges], axis=0), np.max([r[1] for r in ranges], axis=0)
    target = (lo + hi) / 2
    distance = max(float(np.linalg.norm(hi - lo)) * OBJECT_VIEW_DISTANCE_PER_SIZE, OBJECT_VIEW_MIN_DISTANCE_M)
    others = [_splat_world_points(stage, path) for k, path in enumerate(splat_paths) if k not in indices]
    others = [p[:: max(1, len(p) // OBJECT_VIEW_SAMPLE_POINTS)] for p in others]
    others = np.concatenate(others) if others else np.zeros((0, 3))

    preferred = np.array(OBJECT_VIEW_FRONT_XY, dtype=np.float64)
    preferred /= np.linalg.norm(preferred)
    outward = target[:2] - np.array(SITE.position[:2])
    if np.linalg.norm(outward) > OBJECT_VIEW_CENTER_M:
        preferred += outward / np.linalg.norm(outward)
    preferred_deg = math.degrees(math.atan2(preferred[1], preferred[0]))
    pitch = math.radians(OBJECT_VIEW_PITCH_DEG)
    sights = [s for a, b in ranges for s in ((a + b) / 2, np.array(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, b[2])))]

    def eye_at(azimuth_deg):
        a = math.radians(azimuth_deg)
        return target + distance * np.array(
            (math.cos(a) * math.cos(pitch), math.sin(a) * math.cos(pitch), math.sin(pitch))
        )

    order = sorted(OBJECT_VIEW_AZIMUTHS_DEG, key=lambda a: (abs(a - preferred_deg), a))
    clear = [a for a in order if not any(_blocked(eye_at(a), s, others) for s in sights)]
    eye = eye_at(clear[0] if clear else order[0])
    return tuple(float(v) for v in eye), tuple(float(v) for v in target)


# --- 동작 ---


def _smoothstep(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def _footprint(rel, turn_deg):
    """집은 점 기준 물체 점들(N x 2)을 손과 함께 turn_deg 돌렸을 때 범위의 (가운데, 반폭)."""
    a = math.radians(turn_deg)
    rotation = np.array(((math.cos(a), -math.sin(a)), (math.sin(a), math.cos(a))))
    turned = rel @ rotation.T
    lo, hi = turned.min(axis=0), turned.max(axis=0)
    return (lo + hi) / 2, (hi - lo) / 2


def _fit_key(half):
    """내려놓을 방향의 우선순위: 상자 안쪽을 넘는 길이, 그다음 폭 방향(X) 반폭 (1cm 단위).

    폭 방향으로 좁게 놓아야 같은 상자의 다른 물체와 나란히 들어감.
    """
    overflow = float(np.maximum(np.asarray(half) - BIN_INNER_HALF_M, 0.0).sum())
    return overflow, round(float(half[0]) / FIT_STEP_M)


def hand_rotation(yaw_deg):
    """손이 아래를 보고 월드 Z축으로 yaw_deg만큼 돈 방향 (손가락은 (-sin, cos) 방향으로 벌어짐)."""
    a = math.radians(yaw_deg)
    rz = np.array(((math.cos(a), -math.sin(a), 0.0), (math.sin(a), math.cos(a), 0.0), (0.0, 0.0, 1.0)))
    return rz @ DOWN


class _JointMove:
    """관절 각도를 이 동작을 시작할 때의 명령 각도에서 q_to까지 seconds 동안 부드럽게 바꿈."""

    def __init__(self, q_to, seconds, status=None, done_status=None):
        self.q_to, self.seconds = q_to, seconds
        self.status, self.done_status = status, done_status
        self.q_from = None
        self.t = 0.0

    def update(self, controls, dt):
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
    """손끝을 이 동작을 시작할 때의 명령 위치에서 target(로봇 바닥 기준)까지 seconds 동안 곧게 옮김.

    손 방향은 손이 아래를 보고 yaw_deg만큼 돈 방향으로 함께 바꿈 (시작할 때의 방향에서).
    """

    def __init__(self, target, yaw_deg, seconds, status=None):
        self.target, self.yaw, self.seconds, self.status = np.asarray(target), yaw_deg, seconds, status
        self.t = 0.0
        self.start = self.q = None

    def update(self, controls, dt):
        if self.start is None:
            self.q = controls.arm.command.copy()
            self.start = robot_arm.fk(self.q)[:3, 3]
            self.yaw_from = controls.yaw
            if self.status:
                controls.panel.status("robot", self.status)
        self.t += dt
        k = _smoothstep(self.t / self.seconds)
        controls.yaw = self.yaw_from + (self.yaw - self.yaw_from) * k
        position = self.start + (self.target - self.start) * k
        self.q, _ = robot_arm.ik(position, hand_rotation(controls.yaw), self.q, IK_STEP_ITERATIONS)
        controls.arm.set_targets(self.q)
        return self.t >= self.seconds


class _Do:
    """action(controls)를 한 번 부르고 wait_s만큼 기다림 (손가락이 닫히는 시간 등).

    action이 동작 목록을 돌려주면 그것을 다음 동작으로 끼워 넣음 (결과에 따라 다음 동작을 고를 때 씀).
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
                controls.motions[1:1] = following
            self.t = 0.0
        self.t += dt
        return self.t >= self.wait_s


class _Descend:
    """손끝을 곧게 내리다가 막히면 그 자리를 살짝 누른 채 멈춤. z_to에 닿으면 거기서 멈춤.

    속도는 손 아래 가장 가까운 충돌체나 z_to까지의 거리에 비례함 (멀면 빠르고 닿기 직전에는 천천히).
    끝나면 result에 ("blocked" 또는 "reached", 실제 손끝 위치)를 남김. 시작할 때의 명령 각도와 높이에서 출발함.
    """

    def __init__(self, xy, z_to, status):
        self.xy, self.z_to, self.status = xy, z_to, status
        self.q = self.z = None
        self.t = 0.0
        self.speed = DESCEND_MIN_SPEED_M_S
        self.history = []  # 내리기 시작한 뒤 (시각, 실제 손끝 높이)
        self.result = None

    def _go(self, controls, z):
        self.q, _ = robot_arm.ik((*self.xy, z), hand_rotation(controls.yaw), self.q, IK_STEP_ITERATIONS)
        controls.arm.set_targets(self.q)

    def update(self, controls, dt):
        if self.q is None:
            self.q = controls.arm.command.copy()
            self.z = float(robot_arm.fk(self.q)[2, 3])
        self.t += dt
        tip = controls.arm.measured_tcp()
        if tip is None or self.t < SETTLE_S:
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


class _Fall:
    """놓친 물체를 중력으로 distance_m만큼 떨어뜨림 (키네마틱 물체라 물리 엔진이 떨어뜨리지 않음)."""

    def __init__(self, op, start, parent_inverse, distance_m):
        self.op, self.start, self.parent_inverse, self.distance = op, start, parent_inverse, distance_m
        self.t = 0.0

    def update(self, _controls, dt):
        self.t += dt
        drop = min(0.5 * GRAVITY_M_S2 * self.t**2, self.distance)
        # Gf는 행 벡터 방식이라 물체 월드 = 로컬 x 부모 월드. 월드에서 아래로 옮긴 뒤 다시 로컬로 바꿈.
        world = self.start * Gf.Matrix4d().SetTranslate(Gf.Vec3d(0.0, 0.0, -drop))
        self.op.Set(world * self.parent_inverse)
        return drop >= self.distance


class Controls:
    """Sort, Home, Stop과 팔 동작, 샘플 더미 만들기. 제어판(scene_panel.Panel)이 창을 그리는 중에 만듦."""

    STATUS = (("robot", "Robot: ready"),)

    def __init__(self, panel):
        self.panel = panel
        self.motions = []
        self.arm = None
        self.finger_target = FINGER_OPEN_M
        self.yaw = 0.0  # 지금 명령 중인 손 방향 (hand_rotation)
        self.held = None  # 집은 동안 (물체 경로, 손 기준 물체 자세, 물체 부모의 월드 역행렬, 변환 op)
        self.results = []  # 이번 Sort의 (물체 정보, 결과)
        self._sub = None
        self._attach_arm()

        with ui.HStack(height=26, spacing=6):
            ui.Label("Robot", width=70)
            panel.camera_button("Sort", "sort", self.on_sort)
            panel.camera_button("Home", "home", self.on_home)
            ui.Button("Stop", clicked_fn=self.on_stop)
        with ui.HStack(height=26, spacing=6):
            ui.Label("Sample", width=70)
            panel.lock(ui.Button(f"Make sample 3DGS ({sample_splat.LABEL})", clicked_fn=self.on_make_sample))
            panel.lock(ui.Button(f"Make {capture_pile.LABEL}", clicked_fn=self.on_make_captured))

        # 카메라 시나리오에서 이름으로 부르는 함수들
        self.scripts = {"robot_sort": self.on_sort, "robot_home": self.on_home}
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

    def say(self, text):
        self.panel.status("robot", f"Robot: {text}")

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
        timeline = omni.timeline.get_timeline_interface()
        if not timeline.is_playing():
            self.arm.set_pose(robot_arm.HOME)
            timeline.play()

    def _ready(self):
        # 장면을 다시 열면 예전 장면의 prim을 쥐고 있으므로 다시 찾음
        if self.arm is None or not self.arm.valid():
            self._attach_arm()
        return self.arm is not None

    # --- 손가락과 든 물체 ---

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

    def hold(self, path, opening_m):
        """물체를 지금 손에 대한 자세 그대로 손을 따라 움직이게 함.

        키네마틱 물체는 밀리지 않으므로, 쥔 채로 두면 손가락이 물체를 밀고 물체가 다시 손을 따라가며 손이 비틀어짐.
        그래서 손가락을 닿은 자리에 멈추고 손과 물체의 충돌을 거름.
        """
        stage = self.panel.stage()
        hand = self._body_pose(f"{ROBOT_PATH}/{robot_arm.HAND_LINK}")
        prim = stage.GetPrimAtPath(path)
        if hand is None or not prim:
            return
        self.set_fingers(opening_m)
        UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets(self._hand_links())
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        world = cache.GetLocalToWorldTransform(prim)
        parent_inverse = cache.GetLocalToWorldTransform(prim.GetParent()).GetInverse()
        op = UsdGeom.Xformable(prim).MakeMatrixXform()
        op.Set(world * parent_inverse)
        self.held = (path, world * hand.GetInverse(), parent_inverse, op)  # 물체 = 로컬 x 손

    def _follow_hand(self):
        if not self.held:
            return
        hand = self._body_pose(f"{ROBOT_PATH}/{robot_arm.HAND_LINK}")
        if hand is None:
            return
        _path, local, parent_inverse, op = self.held
        op.Set(local * hand * parent_inverse)

    def release(self, _controls=None):
        self.held = None
        self.set_fingers(FINGER_OPEN_M)

    def slip(self, distance_m):
        """든 물체를 놓쳐서 distance_m 아래로 떨어지게 함. 떨어지는 동작 목록을 돌려줌."""
        if not self.held:
            return []
        path, _local, parent_inverse, op = self.held
        self.held = None
        start = op.Get() * parent_inverse.GetInverse()
        return [_Fall(op, start, parent_inverse, distance_m)]

    # --- 분류 ---

    def _pile(self):
        """지금 보이는 더미의 (묶음 이름, 물체들 [(prim 경로, 정보 dict)]) (분류 순서). 더미가 아니면 None."""
        stage = self.panel.stage()
        shown = splat_target.shown_variant(stage)
        name = splat_target.loaded_name(stage, shown) if shown else None
        if not name or not splat_target.is_group(self.panel.project_root, SITE, shown, name):
            return None
        folder = os.path.join(splat_target.variant_dir(self.panel.project_root, SITE, shown), name)
        info = splat_target.load_pile(folder)
        paths = set(splat_target.object_paths(stage, shown))
        objects = []
        for obj, data in info.items():
            path = f"{splat_target.align_path(shown)}/{splat_target.object_prim_name(obj)}"
            if path in paths and data.get("category") in BINS:
                objects.append((path, {"name": obj, **data}))
        order = {c: i for i, c in enumerate(CATEGORY_ORDER)}
        return name, sorted(objects, key=lambda item: order.get(item[1]["category"], len(order)))

    def _slot_matrix(self):
        slot = self.panel.stage().GetPrimAtPath(splat_target.SLOT_PATH)
        return UsdGeom.Xformable(slot).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    @staticmethod
    def _transform(points, matrix):
        """점들(N x 3)에 Gf 행렬(행 벡터 방식)을 적용함."""
        m = np.array(matrix)
        return points @ m[:3, :3] + m[3, :3]

    def _collider_points(self, path):
        """물체 충돌체 표면의 월드 좌표 점들. 충돌체가 없으면 None."""
        mesh_prim = self.panel.stage().GetPrimAtPath(
            f"{path}/{splat_target.COLLIDER_NAME}/{splat_collider.COLLIDER_MESH_NAME}"
        )
        if not mesh_prim or not mesh_prim.IsActive():
            return None
        mesh = UsdGeom.Mesh(mesh_prim)
        vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        triangles = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)  # 충돌체는 모두 삼각형임
        world = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(mesh_prim)
        return grasp.mesh_points(self._transform(vertices, world), triangles)

    def _truth_points(self, pile_name, path, info):
        """같은 물체의 edited 3DGS 표면(실제 물체)의 월드 좌표 점들. edited 묶음이 없으면 None.

        edited ply를 파일에서 바로 읽으므로 edited를 불러오지 않아도 됨.
        edited의 좌표 보정을 지금 보이는 variant의 Align 대신 넣어서 같은 자리에 놓음.
        """
        root = self.panel.project_root
        ply_path = splat_target.object_files(root, SITE, "edited", pile_name, info["name"])[0]
        alignment = splat_target.load_alignment(splat_target.asset_files(root, SITE, "edited", pile_name)[2])
        if not os.path.exists(ply_path) or alignment is None:
            return None
        positions, opacities = splat_target.read_ply_points(ply_path)
        # 충돌체와 같은 불투명도 기준으로 표면을 봄 (pile.json의 물체별 설정)
        opacity_min = float(info.get("collider", {}).get("opacity_min", splat_collider.DEFAULT_OPACITY_MIN))
        points = positions[opacities >= opacity_min]
        stage = self.panel.stage()
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        splat = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(f"{path}/{splat_target.SPLAT_PRIM_NAME}"))
        align_prim = stage.GetPrimAtPath(Sdf.Path(path).GetParentPath())
        align = cache.GetLocalToWorldTransform(align_prim)
        variant_root = cache.GetLocalToWorldTransform(align_prim.GetParent())
        # Gf는 행 벡터 방식이라 월드 = splat 로컬 x (Align 아래 변환) x edited 보정 x variant 자리
        to_world = splat * align.GetInverse() * splat_target.alignment_matrix(alignment) * variant_root
        return self._transform(points, to_world)

    def on_sort(self):
        """더미의 물체를 하나씩 집어 분류함에 넣음."""
        if not self._ready():
            return None
        stage = self.panel.stage()
        if not splat_target.shown_variant(stage):
            self.say("load a 3DGS pile first")
            return None
        pile = self._pile()
        if pile is None:
            self.say("the loaded 3DGS is not a pile (load a folder with pile.json)")
            return None
        pile_name, objects = pile
        if not objects:
            self.say("no objects with a known category in pile.json")
            return None
        # 팔과 물체를 처음 자리로 되돌리고 시작함 (물체 강체는 재생 전에 붙여야 함)
        self.stop_robot()
        seen = [self._collider_points(path) for path, _info in objects]
        if all(points is None for points in seen):
            self.say("build the colliders first (the robot finds grasps on them)")
            return None
        ensure_object_bodies(stage)
        self._ensure_playing()
        floor_z = float(self._slot_matrix().ExtractTranslation()[2])
        self.results = []
        spots = {}
        self.motions = []
        for (path, info), points in zip(objects, seen, strict=True):
            label = info.get("label", info["name"])
            plan = grasp.plan(points, floor_z) if points is not None else None
            if plan is None:
                self.motions.append(self._skip(info, "unseen", f"could not find the {label} in its collider"))
                continue
            if plan.width_m > grasp.MAX_GRIP_WIDTH_M:
                text = f"the {label} looks {plan.width_m * 100:.1f} cm wide - too wide to grasp"
                self.motions.append(self._skip(info, "skipped", text))
                continue
            truth = self._truth_points(pile_name, path, info)
            spot = spots.get(info["category"], 0)
            spots[info["category"]] = spot + 1
            motions = self._plan_object(path, info, plan, truth, floor_z, spot, points)
            if motions is None:
                return None
            self.motions.extend(motions)
        self.motions.append(_Do(lambda _c: self._report()))
        self.motions.append(_JointMove(robot_arm.HOME.copy(), HOME_S))
        return self.running

    @staticmethod
    def _reachable_yaw(points, yaws, q):
        """points(로봇 바닥 기준)를 차례로 손이 닿는 첫 손 방향. 모두 안 되면 None."""
        for yaw in yaws:
            if Controls._reach(points, yaw, q) is not None:
                return yaw
        return None

    @staticmethod
    def _reach(points, yaw, q):
        """q에서 출발해 points(로봇 바닥 기준)를 차례로 yaw 방향으로 닿은 뒤의 관절 각도. 닿지 않으면 None.

        IK는 위치 오차만 돌려주고, 손목 관절 한계에 걸리면 위치는 맞아도 손이 덜 돌아감. 그래서 방향도 따로 봄.
        """
        rotation = hand_rotation(yaw)
        for point in points:
            q, error = robot_arm.ik(point, rotation, q)
            reached = robot_arm.fk(q)[:3, :3]
            turn = math.degrees(math.acos(min(max((np.trace(reached.T @ rotation) - 1.0) / 2.0, -1.0), 1.0)))
            if error > MAX_IK_ERROR_M or turn > MAX_IK_ROTATION_ERROR_DEG:
                return None
        return q

    def _skip(self, info, kind, text):
        """집으러 가지 않는 물체의 결과를 차례가 오면 남기는 동작."""

        def record(_c):
            self.results.append((info, kind))
            self.say(text)

        return _Do(record, RELEASE_WAIT_S)

    def _plan_object(self, path, info, plan, truth, floor_z, spot, points):
        """물체 하나를 plan(충돌체로 정한 집을 곳)대로 집어 상자에 넣는 동작 목록. 손이 닿지 않으면 알리고 None.

        truth는 실제 물체 표면 점 (edited). 손가락을 닫은 뒤 그 표면에서 손가락이 멈춰야 할 폭과 비교함.
        없으면 충돌체가 맞다고 보고 plan의 폭과 비교함.
        points는 충돌체 표면 점이고, 상자 안에서 물체가 차지할 자리를 잴 때 씀.
        """
        label = info.get("label", info["name"])
        grasp_world = Gf.Vec3d(*plan.position)
        yaw = plan.yaw_deg
        real = grasp.gap_at(truth, plan) if truth is not None else plan.width_m  # None이면 손가락 사이에 물체가 없음
        truth_top = float(truth[:, 2].max()) if truth is not None and len(truth) else None
        grasp_base = self.arm.to_base(grasp_world)
        above = grasp_base + (0.0, 0.0, max(PICK_ABOVE_M, TRAVEL_Z_M - grasp_world[2]))
        bin_label, (bx, by) = BINS[info["category"]]
        spot_xy = np.array(BIN_SPOTS_M[spot % len(BIN_SPOTS_M)])
        drop_z = BIN_FLOOR_M + DROP_CLEARANCE_M + (grasp_world[2] - floor_z)
        # 물체가 상자 안에서 차지할 자리: 집은 점 기준 물체 점들을 손이 돈 만큼 돌린 범위.
        # 긴 쪽이 상자 길이 방향(Y)으로 가는 손 방향을 먼저 보고, 범위 가운데가 상자 안 자리에 오도록 놓음.
        rel = points[:, :2] - (grasp_world[0], grasp_world[1])
        candidates = sorted(PUT_DOWN_YAWS_DEG, key=lambda y: _fit_key(_footprint(rel, y - yaw)[1]))

        def bin_targets(grasp_xy):
            spot_world = Gf.Vec3d(bx + grasp_xy[0], by + grasp_xy[1], 0.0)
            return (
                self.arm.to_base(spot_world + Gf.Vec3d(0.0, 0.0, TRAVEL_Z_M)),
                self.arm.to_base(spot_world + Gf.Vec3d(0.0, 0.0, drop_z)),
            )

        # 손가락은 양쪽이 같아서 180도 돌린 방향으로 잡아도 같음.
        # 집는 방향은 내려놓을 방향에서 덜 돌아가는 쪽을 먼저 봄.
        # 내려놓을 방향마다, 물체가 벽 안에 들도록 자리를 안쪽으로 당기고 범위 가운데가 그 자리에 오게 옮긴 곳에
        # 손이 닿는지 봄. 어느 방향도 안 되면 집은 점을 처음 자리에 놓는 첫 방향을 씀.
        flipped = yaw - 180.0 if yaw > 0 else yaw + 180.0
        chosen = None
        for bin_yaw in candidates:
            pick = self._reachable_yaw(
                (above, grasp_base), sorted((yaw, flipped), key=lambda y: abs(y - bin_yaw)), self.arm.command
            )
            if pick is None:
                break
            center, half = _footprint(rel, bin_yaw - pick)
            room = np.maximum(np.array(BIN_INNER_HALF_M) - half, 0.0)
            targets = bin_targets(np.clip(spot_xy, -room, room) - center)
            # 팔은 물체를 집은 자세에서 출발해 상자로 가므로, 그 자세에서 이어서 손목이 돌 수 있는지 봄
            q_pick = self._reach((above, grasp_base), pick, self.arm.command)
            if self._reach((above, *targets), bin_yaw, q_pick) is not None:
                chosen = (pick, bin_yaw, targets)
                break
        if chosen is None:
            bin_yaw = self._reachable_yaw(bin_targets(spot_xy), candidates, robot_arm.HOME)
            yaws = sorted((yaw, flipped), key=lambda y: abs(y - (bin_yaw or 0.0)))
            chosen = (self._reachable_yaw((above, grasp_base), yaws, self.arm.command), bin_yaw, bin_targets(spot_xy))
        yaw, bin_yaw, (bin_above, put_down) = chosen
        if None in (yaw, bin_yaw):
            self.say(f"the {label} or its bin is out of reach")
            return None
        descend = _Descend(grasp_base[:2], grasp_base[2], f"Robot: lowering the gripper around the {label}...")
        state = {}

        def result(kind, text):
            self.results.append((info, kind))
            self.say(text)

        def after_descend(_c):
            kind, tip = descend.result
            if kind == "blocked":
                gap_cm = (self.arm.to_world(tip)[2] - grasp_world[2]) * 100
                return [
                    _Do(lambda _c: result("blocked", f"blocked {gap_cm:.1f} cm above the {label}"), RELEASE_WAIT_S),
                    _Linear(above, yaw, RETRACT_S),
                ]
            state["open_gap"] = self._finger_gap()
            return [
                _Do(lambda c: c.set_fingers(FINGER_CLOSED_M), GRIP_CLOSE_S, f"Robot: closing on the {label}..."),
                _Do(after_close),
            ]

        def after_close(_c):
            gap = self._finger_gap()
            if state.get("open_gap") is None or gap is None:
                return []
            width = 2 * FINGER_OPEN_M - (state["open_gap"] - gap)  # 손가락 사이 폭
            fragile = info.get("fragile", False)
            if real is None:
                # 충돌체로 정한 곳의 손가락 사이에 실제 물체가 없음 (물체 위에 뜬 floater를 쥠)
                fingertip_z = grasp_world[2] - FINGER_BELOW_TCP_M
                if width < EMPTY_GRIP_M:
                    text = f"missed the {label} - nothing between the fingers"
                elif truth_top is not None and fingertip_z > truth_top:
                    text = (
                        f"closed on floaters {(fingertip_z - truth_top) * 100:.1f} cm above the {label} "
                        "- nothing to lift"
                    )
                else:
                    text = f"closed on floaters beside the {label} - nothing to lift"
                return [
                    _Do(lambda _c: result("missed", text), RELEASE_WAIT_S),
                    _Do(lambda c: c.set_fingers(FINGER_OPEN_M), RELEASE_WAIT_S),
                    _Linear(above, yaw, RETRACT_S),
                ]
            if width < real - CRUSH_TOLERANCE_M:
                # 충돌체에 빈 곳이 있어 손가락이 물체 표면을 지나 닫힘
                verb = "broke" if fragile else "crushed"
                return [
                    _Do(
                        lambda _c: result(
                            "broken" if fragile else "crushed",
                            f"{verb} the {label} - fingers closed to {width * 100:.1f} cm on a "
                            f"{real * 100:.1f} cm object (hole in the collider)",
                        ),
                        RELEASE_WAIT_S,
                    ),
                    _Do(lambda c: c.set_fingers(FINGER_OPEN_M), RELEASE_WAIT_S),
                    _Linear(above, yaw, RETRACT_S),
                ]
            self.hold(path, width / 2)
            lifted = [_Linear(above, yaw, LIFT_S, f"Robot: lifting the {label}...")]
            if width > real + LOOSE_TOLERANCE_M:
                # 충돌체 보풀을 쥐어서 물체를 덜 쥠. 옮기다가 미끄러져 떨어짐.
                slip_at = above + (bin_above - above) * SLIP_AFTER
                fall = (self.arm.to_world(slip_at)[2]) - grasp_world[2]
                end = "broken" if fragile else "dropped"
                text = (
                    f"the {label} slipped and {'broke' if fragile else 'fell'} - gripped floaters at "
                    f"{width * 100:.1f} cm, the object is {real * 100:.1f} cm"
                )
                return [
                    *lifted,
                    _Linear(
                        slip_at, yaw, TRAVEL_S * SLIP_AFTER, f"Robot: carrying the {label} to the {bin_label} bin..."
                    ),
                    _Do(lambda c: c.slip(fall)),
                    _Do(lambda c: c.set_fingers(FINGER_OPEN_M)),
                    _Do(lambda _c: result(end, text), RELEASE_WAIT_S),
                ]
            return [
                *lifted,
                _Linear(bin_above, bin_yaw, TRAVEL_S, f"Robot: carrying the {label} to the {bin_label} bin..."),
                _Linear(put_down, bin_yaw, PUT_DOWN_S),
                _Do(lambda _c: None, SETTLE_S),
                _Do(self.release, RELEASE_WAIT_S),
                _Linear(bin_above, bin_yaw, RETRACT_S),
                _Do(
                    lambda _c: result(
                        "sorted",
                        f"put the {label} in the {bin_label} bin - gripped at {width * 100:.1f} cm, "
                        f"the object is {real * 100:.1f} cm",
                    )
                ),
            ]

        return [
            _Do(lambda c: c.set_fingers(FINGER_OPEN_M)),
            _Linear(above, yaw, TRAVEL_S, f"Robot: moving to the {label}..."),
            descend,
            _Do(after_descend),
        ]

    def _report(self):
        counts = {}
        for _info, kind in self.results:
            counts[kind] = counts.get(kind, 0) + 1
        glass = [kind for info, kind in self.results if info["category"] == "glass"]
        sorted_glass = glass.count("sorted")
        failures = ", ".join(f"{n} {kind}" for kind, n in counts.items() if kind != "sorted")
        summary = f"sorted {counts.get('sorted', 0)}/{len(self.results)} (glass {sorted_glass}/{len(glass)})"
        self.say(f"{summary} - {failures}" if failures else f"{summary} - all objects in their bins")

    # --- 샘플 3DGS ---

    def on_make_sample(self):
        if sample_splat.exists(self.panel.project_root, SITE):
            self.panel.status("splat", f"3DGS: {sample_splat.NAME} already exists in raw/ and edited/")
            return
        try:
            written = sample_splat.generate(self.panel.project_root, SITE)
        except Exception as exc:  # noqa: BLE001 — 실패 원인을 상태 줄에 보여주기 위함
            self.panel.status("splat", f"3DGS: making the sample failed ({exc})")
            return
        self.panel.on_refresh()
        self.panel.status("splat", f"3DGS: wrote {written} sample pile(s) (select {sample_splat.NAME} and Load)")

    def on_make_captured(self):
        root = self.panel.project_root
        if not capture_pile.exists(root, SITE) and not capture_pile.sources_ready(root, SITE):
            names = ", ".join(f"{obj.source}.ply" for obj in capture_pile.OBJECTS)
            self.panel.status(
                "splat", f"3DGS: put {names} in edited/ first (noisy copies with the same names go in raw/)"
            )
            return
        # 물체마다 수십만 개 가우시안을 옮기므로 몇 초 걸림. 그동안 창이 멈추지 않게 스레드에서 돌림.
        result = {}
        self.panel.status("splat", f"3DGS: making {capture_pile.NAME}...")

        def work():
            result["written"], result["too_wide"] = capture_pile.generate(root, SITE)

        def finished(error):
            if error is not None:
                self.panel.status("splat", f"3DGS: making {capture_pile.NAME} failed ({error})")
                return
            self.panel.on_refresh()
            if not result["written"]:
                # 이미 있는 묶음은 ply를 그대로 두고 pile.json(물체 정보와 충돌체 설정)만 다시 씀
                self.panel.status("splat", f"3DGS: updated pile.json of {capture_pile.NAME} (Build again to apply)")
                return
            note = f"; too wide to grasp: {', '.join(result['too_wide'])}" if result["too_wide"] else ""
            self.panel.status(
                "splat", f"3DGS: wrote {result['written']} pile(s) (select {capture_pile.NAME} and Load){note}"
            )

        splat_target.run_in_background(work, finished)

    def on_home(self):
        if not self._ready():
            return None
        if not omni.timeline.get_timeline_interface().is_playing():
            self.motions = []
            self.arm.set_pose(robot_arm.HOME)
            self.say("ready")
            return None
        self.release()
        self.motions = [_JointMove(robot_arm.HOME.copy(), HOME_S, "Robot: going home...", "Robot: ready")]
        return self.running

    def stop_robot(self):
        self.motions = []
        self.held = None
        self.yaw = 0.0
        # stop()은 다음 프레임에 적용되므로 바로 적용함 (곧이어 Sort를 누르면 재생 중으로 보여 다시 재생하지 않음)
        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        timeline.commit()
        reset_objects(self.panel.stage())
        self.set_fingers(FINGER_OPEN_M)
        if self._ready():
            self.arm.set_pose(robot_arm.HOME)
            self.say("ready")

    def on_stop(self):
        self.panel.cancel_task()
        self.stop_robot()

    def before_reset(self):
        self.stop_robot()

    def before_record(self):
        """녹화 시작 전: 팔을 멈추고 물체를 더미 자리로 되돌림."""
        self.stop_robot()

    def after_reset(self):
        self._attach_arm()
        self.say("ready")

    def shutdown(self):
        self.motions = []
        self.held = None
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
