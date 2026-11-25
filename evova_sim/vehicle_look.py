"""Vehicle Wizard 차량의 겉모습을 실사 자동차 모델로 바꿈.

물리(차체 강체, 바퀴, 서스펜션)는 그대로 쓰고, 보이는 부분만 모델로 바꿈.
- 차체: 차량 prim 아래 Look으로 모델 전체를 참조하고, 바퀴 부품은 비활성화함
- 바퀴: 각 바퀴 prim 아래 Look으로 모델을 참조하고, 그 바퀴만 남김 (PhysX가 바퀴 prim을 돌리므로 같이 굴러감)
- Wizard의 상자 차체와 원통 바퀴는 숨김
충돌 판정이 겉모습과 맞도록 바퀴 위치와 차체 충돌 상자를 모델 치수에 맞춤.

모델 재질이 모델 안의 /World/Looks에 있어서, 일부만 참조하면 재질 연결이 끊김.
그래서 항상 모델 전체를 참조하고 필요 없는 부품만 비활성화함.
"""

import os
from dataclasses import dataclass

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom

VEHICLE_PATH = "/World/WizardVehicle1/Vehicle"
LOOK_NAME = "Look"
MODEL_NAME = "Model"
CHASSIS_RENDER = "ChassisRender"
CHASSIS_COLLISION = "ChassisCollision"
WHEEL_RENDER = "Render"

# 모델 좌표계: Y-up, 앞쪽 +Z, 왼쪽 +X, 미터 단위. 차량 좌표계(앞 +X, 왼쪽 +Y, 위 +Z)로 (x, y, z) → (z, x, y).
# rotateXYZ는 X, Y, Z 순서로 돌림: X 90도 → (x, -z, y), Z 90도 → (z, x, y).
MODEL_TO_VEHICLE_ROTATE_XYZ = (90.0, 0.0, 90.0)
# 차량 원점은 바닥에서 0.85m 위 (Wizard 기본 높이)
VEHICLE_ORIGIN_HEIGHT_M = 0.85
SUSPENSION_FRAME_Z = -0.325
WHEEL_REST_Z = -0.5


@dataclass
class CarModel:
    """자동차 모델의 부품 경로와 치수 (모델 좌표, m)."""

    asset: str
    rig: str  # 모델 파일의 기본 prim(/World) 기준 경로. 참조하면 /World가 Model이 되므로 /World를 빼고 적음
    body: str
    wheels: tuple  # Wizard 바퀴 순서: 앞왼쪽, 앞오른쪽, 뒤왼쪽, 뒤오른쪽
    tire_key: str  # 바퀴 부품 중 타이어 메시 경로에 들어 있는 글자 (회전축과 중심 계산용)
    length_z: tuple  # 앞뒤 범위 (min, max)
    body_width: float
    body_height: tuple  # 아래, 위 (바닥 기준)


GENERIC_SEDAN = CarModel(
    asset="data/assets/generic_sedan_car.usd",
    rig="/root/GLTF_SceneRootNode/Car_Rig_187",
    body="DEF_Body_120",
    wheels=("DEF_Wheel_Ft_L_124", "DEF_Wheel_Ft_R_128", "DEF_Wheel_Bk_L_132", "DEF_Wheel_Bk_R_136"),
    tire_key="tire",
    length_z=(-2.49, 2.49),
    body_width=1.9,
    body_height=(0.25, 1.45),
)

WHEEL_PRIMS = ("LeftWheel1References", "RightWheel1References", "LeftWheel2References", "RightWheel2References")


@dataclass
class WheelGeometry:
    center: Gf.Vec3d  # 모델 좌표
    straighten: Gf.Rotation  # 바퀴 축을 모델 +X(차축 방향)로 맞추는 회전 (모델에서 꺾여 있는 앞바퀴를 폄)


def wheel_geometry(asset_file, model):
    """타이어 메시 점들로 바퀴마다 중심과 회전축을 구함.

    모델에 따라 앞바퀴가 조향된 채로 만들어져 있어서(이 세단은 26.4도), 축을 펴지 않으면 굴러갈 때 흔들림.
    중심은 타이어 범위의 가운데, 축은 점 분포에서 가장 얇은 방향(PCA 최소 고유벡터)임.
    """
    stage = Usd.Stage.Open(asset_file)
    root = stage.GetDefaultPrim().GetPath()
    result = []
    for wheel in model.wheels:
        part = stage.GetPrimAtPath(f"{root}{model.rig}/{wheel}")
        meshes = [p for p in Usd.PrimRange(part) if p.IsA(UsdGeom.Mesh)]
        tires = [p for p in meshes if model.tire_key in str(p.GetPath()).lower()] or meshes
        chunks = []
        for mesh in tires:
            m = np.array(UsdGeom.Xformable(mesh).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
            v = np.asarray(UsdGeom.Mesh(mesh).GetPointsAttr().Get(), dtype=np.float64)
            chunks.append((np.c_[v, np.ones(len(v))] @ m)[:, :3])
        pts = np.concatenate(chunks)
        center = (pts.min(axis=0) + pts.max(axis=0)) / 2
        _, vecs = np.linalg.eigh(np.cov((pts - pts.mean(axis=0)).T))
        axle = vecs[:, 0] if vecs[0, 0] >= 0 else -vecs[:, 0]
        result.append(
            WheelGeometry(
                center=Gf.Vec3d(*center.tolist()),
                straighten=Gf.Rotation(Gf.Vec3d(*axle.tolist()), Gf.Vec3d(1.0, 0.0, 0.0)),
            )
        )
    return result


def _model_to_vehicle(mid_z, x, y, z):
    """모델 좌표 한 점을 차량 좌표로. 앞뒤 바퀴 중간(mid_z)을 차량 원점에 맞춤."""
    return Gf.Vec3d(z - mid_z, x, y - VEHICLE_ORIGIN_HEIGHT_M)


def _reference_model(stage, prim_path, asset_path, keep_paths, all_part_paths):
    """prim_path 아래 Model에 모델 전체를 참조하고 keep_paths 밖의 부품은 비활성화함.

    모델 최상위 prim에는 변환기가 넣은 축 회전이 있어서, 그 prim에 직접 변환을 쓰면 덮어써짐.
    그래서 변환은 prim_path(Look)에 쓰고 참조는 한 단계 아래 Model에 둠.
    """
    prim = UsdGeom.Xform.Define(stage, prim_path).GetPrim()
    # 예전 구조(Look에 직접 참조)와 그때 남긴 부품 끄기 항목을 지움
    prim.GetReferences().ClearReferences()
    for child in prim.GetAllChildren():
        if child.GetName() != MODEL_NAME:
            stage.RemovePrim(child.GetPath())
    model_path = f"{prim_path}/{MODEL_NAME}"
    model = stage.DefinePrim(model_path)
    refs = model.GetReferences()
    refs.ClearReferences()
    refs.AddReference(asset_path)
    for part in all_part_paths:
        child = stage.GetPrimAtPath(f"{model_path}{part}")
        if child:
            child.SetActive(part in keep_paths)
    return prim


def _set_ops(prim, rotate_xyz, translate_before):
    """점에 적용되는 순서: translate_before(모델 좌표) → 회전. 최종 위치는 부모 기준."""
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate_xyz))
    xf.AddTranslateOp().Set(translate_before)


def _set_wheel_ops(prim, rotate_xyz, wheel):
    """점에 적용되는 순서: 바퀴 중심을 원점으로 → 축 펴기 → 모델 축을 차량 축으로."""
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate_xyz))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(wheel.straighten.GetQuat())
    xf.AddTranslateOp().Set(-wheel.center)


def apply_look(stage, project_root, model=GENERIC_SEDAN, vehicle_path=VEHICLE_PATH):
    vehicle = stage.GetPrimAtPath(vehicle_path)
    if not vehicle:
        raise RuntimeError(f"Vehicle not found: {vehicle_path}")
    root_dir = os.path.dirname(stage.GetRootLayer().realPath)
    asset_path = os.path.relpath(os.path.join(project_root, model.asset), root_dir).replace(os.sep, "/")
    _ensure_z_up(os.path.join(project_root, model.asset))

    parts = [f"{model.rig}/{model.body}"] + [f"{model.rig}/{w}" for w in model.wheels]
    rotate = MODEL_TO_VEHICLE_ROTATE_XYZ
    wheels = wheel_geometry(os.path.join(project_root, model.asset), model)
    mid_z = (wheels[0].center[2] + wheels[2].center[2]) / 2

    # 차체: 바닥과 앞뒤 중간을 차량 원점에 맞춤
    body = _reference_model(stage, f"{vehicle_path}/{LOOK_NAME}", asset_path, {parts[0]}, parts)
    _set_ops(body, rotate, Gf.Vec3d(0.0, -VEHICLE_ORIGIN_HEIGHT_M, -mid_z))

    # 바퀴: 바퀴 중심을 바퀴 prim 원점에 맞추고 축을 펴서, 바퀴 prim과 같이 흔들림 없이 돌게 함
    for wheel_prim_name, part, wheel in zip(WHEEL_PRIMS, parts[1:], wheels, strict=True):
        wheel_prim = stage.GetPrimAtPath(f"{vehicle_path}/{wheel_prim_name}")
        look = _reference_model(stage, f"{wheel_prim.GetPath()}/{LOOK_NAME}", asset_path, {part}, parts)
        _set_wheel_ops(look, rotate, wheel)

        # 물리 바퀴 위치를 모델 바퀴 위치로 옮김
        pos = _model_to_vehicle(mid_z, *wheel.center)
        wheel_prim.GetAttribute("physxVehicleWheelAttachment:suspensionFramePosition").Set(
            Gf.Vec3f(pos[0], pos[1], SUSPENSION_FRAME_Z)
        )
        wheel_prim.GetAttribute("xformOp:translate").Set(Gf.Vec3f(pos[0], pos[1], WHEEL_REST_Z))
        render = stage.GetPrimAtPath(f"{wheel_prim.GetPath()}/{WHEEL_RENDER}")
        if render:
            UsdGeom.Imageable(render).MakeInvisible()

    # Wizard 상자 차체를 숨기고, 충돌 상자를 모델 차체 크기에 맞춤
    chassis_render = stage.GetPrimAtPath(f"{vehicle_path}/{CHASSIS_RENDER}")
    if chassis_render:
        UsdGeom.Imageable(chassis_render).MakeInvisible()
    collision = stage.GetPrimAtPath(f"{vehicle_path}/{CHASSIS_COLLISION}")
    if collision:
        front = _model_to_vehicle(mid_z, 0.0, model.body_height[0], model.length_z[1])
        back = _model_to_vehicle(mid_z, 0.0, model.body_height[1], model.length_z[0])
        center = (front + back) / 2
        size = Gf.Vec3f(abs(front[0] - back[0]), model.body_width, abs(back[2] - front[2]))
        # Wizard 충돌 상자는 한 변 2m 큐브를 배율로 늘린 것이라 배율은 크기의 절반임
        collision.GetAttribute("xformOp:scale").Set(size / 2)
        collision.GetAttribute("xformOp:translate").Set(Gf.Vec3f(center))
    return body


def _ensure_z_up(asset_file):
    """모델 파일의 축 메타데이터를 장면과 같은 Z-up으로 맞춤 (실제 회전은 apply_look이 함).

    메타데이터가 장면과 다르면 Kit의 단위/축 자동 보정이 끼어들 수 있어서 맞춰 둠.
    """
    layer = Sdf.Layer.FindOrOpen(asset_file)
    if layer is None:
        raise RuntimeError(f"Car model not found: {asset_file}")
    stage = Usd.Stage.Open(layer)
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        layer.Save()
