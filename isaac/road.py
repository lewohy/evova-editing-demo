"""연습용 직선 도로를 만듦.

도로는 보이기만 하고, 충돌은 숨긴 Ground Plane과 장애물이 담당함.
같은 경로를 다시 쓰므로 여러 번 실행해도 결과가 같음.
"""

import omni.usd
from omni.physx.scripts import physicsUtils
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

ROAD_PATH = "/World/Road"
OBSTACLE_PATH = "/World/Obstacle"
GROUND_PATH = "/World/GroundPlane"
PHYSICS_SCENE_PATH = "/World/PhysicsScene"
SUN_PATH = "/World/Sun"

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
OBSTACLE_COLOR = (0.8, 0.2, 0.2)

OBSTACLE_SIZE = (1.0, 2.0, 1.0)
OBSTACLE_POSITION = (100.0, -2.0, 0.5)
SUN_INTENSITY = 1000.0


def box(stage, path, size, pos, color, collide):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(cube)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetScale(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    prim = cube.GetPrim()
    if collide or prim.HasAPI(UsdPhysics.CollisionAPI):
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(collide)
    return cube


def build_road(stage):
    UsdGeom.Xform.Define(stage, ROAD_PATH)
    box(stage, f"{ROAD_PATH}/Asphalt", (ROAD_LENGTH, ROAD_WIDTH, 0.1), (0, 0, -0.05), ASPHALT_COLOR, False)
    for side, sign in (("L", 1), ("R", -1)):
        grass_y = sign * (ROAD_WIDTH / 2 + GRASS_WIDTH / 2)
        box(stage, f"{ROAD_PATH}/Grass{side}", (ROAD_LENGTH, GRASS_WIDTH, 0.1), (0, grass_y, -0.06), GRASS_COLOR, False)
        line_y = sign * (ROAD_WIDTH / 2 - 0.3)
        box(
            stage,
            f"{ROAD_PATH}/EdgeLine{side}",
            (ROAD_LENGTH, LINE_WIDTH, LINE_THICKNESS),
            (0, line_y, LINE_THICKNESS / 2),
            EDGE_LINE_COLOR,
            False,
        )

    x = -ROAD_LENGTH / 2 + DASH_LENGTH / 2
    i = 0
    while x < ROAD_LENGTH / 2:
        box(
            stage,
            f"{ROAD_PATH}/CenterLine_{i}",
            (DASH_LENGTH, LINE_WIDTH, LINE_THICKNESS),
            (x, 0, LINE_THICKNESS / 2),
            CENTER_LINE_COLOR,
            False,
        )
        x += DASH_LENGTH + DASH_GAP
        i += 1


def ensure_ground(stage):
    # 도로 표면 높이(0)에 무한 충돌 평면을 둠.
    # 회색 바닥은 도로와 겹쳐 깜빡이므로 숨김.
    if not stage.GetPrimAtPath(GROUND_PATH):
        physicsUtils.add_ground_plane(stage, GROUND_PATH, "Z", 25.0, Gf.Vec3f(0.0), Gf.Vec3f(0.5))
    UsdGeom.Imageable(stage.GetPrimAtPath(GROUND_PATH)).MakeInvisible()


def ensure_scene_and_light(stage):
    if not stage.GetPrimAtPath(PHYSICS_SCENE_PATH):
        UsdPhysics.Scene.Define(stage, PHYSICS_SCENE_PATH)
    if not stage.GetPrimAtPath(SUN_PATH):
        sun = UsdLux.DistantLight.Define(stage, SUN_PATH)
        sun.CreateIntensityAttr(SUN_INTENSITY)
        UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(-45, 0, 30))


def main():
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    build_road(stage)
    box(stage, OBSTACLE_PATH, OBSTACLE_SIZE, OBSTACLE_POSITION, OBSTACLE_COLOR, True)
    ensure_ground(stage)
    ensure_scene_and_light(stage)
    print("Road ready")


main()
