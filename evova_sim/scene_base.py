"""데모 장면을 처음부터 만들 때 두 장면(주행, 로봇)이 같이 쓰는 부분.

제어판의 Reset이 clear_stage로 장면의 모든 요소를 지운 뒤, 장면 모듈이 이 함수들로 바닥과 조명을 다시 만듦.
"""

import os

from omni.physx.scripts import physicsUtils
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

WORLD_PATH = "/World"
PHYSICS_SCENE_PATH = "/World/PhysicsScene"
GROUND_PATH = "/World/GroundPlane"
GROUND_MATERIAL_PATH = "/World/Looks/EvovaGround"
GROUND_ROUGHNESS = 0.85
SUN_PATH = "/World/Sun"
ENVIRONMENT_PATH = "/Environment"
DEFAULT_LIGHT_PATH = "/Environment/defaultLight"

# 지우지 않는 최상위 prim. Kit이 쓰는 렌더 설정과 뷰포트 카메라임.
KEEP_ROOT_PRIMS = ("Render",)
KEEP_ROOT_PREFIX = "OmniverseKit"

# Isaac Sim이 새 장면에 만드는 기본 조명과 같은 값 (지금까지 녹화한 밝기를 유지함)
DEFAULT_LIGHT_INTENSITY = 3000.0
DEFAULT_LIGHT_EXPOSURE = 1.5
DEFAULT_LIGHT_ANGLE = 1.0
DEFAULT_LIGHT_ORIENT = (0.6532814824381883, 0.27059805007309856, 0.27059805007309856, 0.6532814824381883)
SUN_INTENSITY = 1000.0
SUN_ROTATE_XYZ = (-45.0, 0.0, 30.0)
# 타임라인이 끝에 닿아 처음으로 돌아가면 물리가 처음 상태로 돌아가므로, 끝을 아주 멀리 둠
TIME_CODES_PER_SECOND = 60
END_TIME_CODE = 1000000
GROUND_SIZE = 25.0
GROUND_COLOR = (0.5, 0.5, 0.5)


def clear_stage(stage):
    """장면의 모든 요소를 지우고 단위(m, Z 위쪽)와 /World, 물리 장면만 남김.

    물리 장면까지 지웠다가 다시 만들면 Isaac Sim이 재생할 때 기본 /PhysicsScene을 하나 더 만들어서,
    두 물리 장면이 번갈아 스텝을 돌아 스텝 시간이 1/60초와 1/120초로 오락가락함.
    그래서 물리 장면 prim은 남겨 두고 값만 다시 씀.
    """
    with Sdf.ChangeBlock():
        for prim in stage.GetPseudoRoot().GetChildren():
            name = prim.GetName()
            if name in KEEP_ROOT_PRIMS or name.startswith(KEEP_ROOT_PREFIX) or prim.GetPath() == WORLD_PATH:
                continue
            stage.RemovePrim(prim.GetPath())
        world = stage.GetPrimAtPath(WORLD_PATH)
        for child in world.GetChildren() if world else ():
            if child.GetPath() != PHYSICS_SCENE_PATH:
                stage.RemovePrim(child.GetPath())
        # 재생했던 장면은 세션 레이어에도 /World 아래 값이 남아서, 루트 레이어에서 지워도 타입 없는 빈 prim으로 남음.
        # 그러면 다시 만들 때 이미 있는 것으로 보고 위치를 쓰지 않으므로 세션 레이어의 값도 지움.
        session = stage.GetSessionLayer()
        world_spec = session.GetPrimAtPath(WORLD_PATH)
        with Usd.EditContext(stage, session):
            for child in list(world_spec.nameChildren) if world_spec else ():
                if child.path != PHYSICS_SCENE_PATH:
                    stage.RemovePrim(child.path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(TIME_CODES_PER_SECOND)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(END_TIME_CODE)
    world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
    stage.SetDefaultPrim(world)


def add_default_light(stage, exposure=DEFAULT_LIGHT_EXPOSURE):
    light = UsdLux.DistantLight.Define(stage, DEFAULT_LIGHT_PATH)
    light.CreateIntensityAttr(DEFAULT_LIGHT_INTENSITY)
    light.CreateExposureAttr(exposure)
    light.CreateAngleAttr(DEFAULT_LIGHT_ANGLE)
    UsdGeom.Xformable(light).AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*DEFAULT_LIGHT_ORIENT))


def add_sun(stage, intensity=SUN_INTENSITY):
    sun = UsdLux.DistantLight.Define(stage, SUN_PATH)
    sun.CreateIntensityAttr(intensity)
    UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(*SUN_ROTATE_XYZ))


def add_physics_scene(stage):
    return UsdPhysics.Scene.Define(stage, PHYSICS_SCENE_PATH).GetPrim()


def add_ground(stage, visible, matte_color=None):
    """높이 0에 무한 충돌 평면을 둠. visible이면 회색 바닥도 보임.

    matte_color를 주면 그 색의 무광 재질을 입힘 (재질이 없으면 기본 재질이라 어두운 색을 줘도 밝게 보임).
    """
    color = matte_color or GROUND_COLOR
    physicsUtils.add_ground_plane(stage, GROUND_PATH, "Z", GROUND_SIZE, Gf.Vec3f(0.0), Gf.Vec3f(*color))
    if matte_color:
        material = UsdShade.Material.Define(stage, GROUND_MATERIAL_PATH)
        shader = UsdShade.Shader.Define(stage, f"{GROUND_MATERIAL_PATH}/Shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*matte_color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(GROUND_ROUGHNESS)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(GROUND_PATH)).Bind(material)
    ground = UsdGeom.Imageable(stage.GetPrimAtPath(GROUND_PATH))
    if visible:
        ground.MakeVisible()
    else:
        ground.MakeInvisible()


def copy_template(stage, project_root, template_file, paths):
    """템플릿 .usda의 prim들을 같은 경로로 장면에 복사함 (Vehicle Wizard 결과처럼 코드로 만들기 어려운 부분용).

    템플릿은 장면 파일과 같은 scenes/ 폴더에 두므로 안의 상대 경로(에셋 참조)가 그대로 맞음.
    """
    source = Sdf.Layer.FindOrOpen(os.path.join(project_root, template_file))
    if source is None:
        raise FileNotFoundError(template_file)
    source.Reload()
    target = stage.GetRootLayer()
    for path in paths:
        Sdf.CopySpec(source, path, target, path)
