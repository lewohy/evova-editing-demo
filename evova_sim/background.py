"""다른 툴에서 Three.js USDZExporter로 내보낸 배경(.usdz)을 장면에 붙임 (주행 장면의 도로, 로봇 장면의 공장).

내보낸 파일은 Y축이 위임. 장면마다 Setting으로 Z축이 위가 되게 돌리고 옮김 (from_y_up 참고).
파일은 그대로 두고 장면에서 덮어쓰는 값으로 아래를 고침.
- 재질이 Root 밖의 /Materials에 있어서 Root만 참조하면 재질 연결이 끊김. /Materials를 따로 참조하고 연결을 다시 걺.
- 단색 재질은 색이 메시의 displayColor에만 있고 흰 금속으로 내보내짐. displayColor를 읽어 색으로 쓰고 금속을 끔.
- 하늘 반구처럼 빛나는 재질의 메시가 장면을 덮으면 해와 하늘 조명을 가림. 빛나는 재질의 메시는 그림자를 만들지 않게 함.
- 실내 배경은 해가 지붕 위 철골 그림자를 바닥에 줄무늬로 드리움. Setting.shadowless_above_m보다 높이 떠 있는 메시
  (지붕, 철골, 천장 조명)는 그림자를 만들지 않게 해서 실내 조명처럼 고르게 비춤.
모두 보이기만 하고 충돌은 없음. 장면은 숨기거나 보이는 Ground Plane(높이 0) 위에서 움직임.
"""

import math
import os
from dataclasses import dataclass

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

PATH = "/World/Background"
FILE_ROOT = "/Root"
FILE_MATERIALS = "/Materials"
MATERIALS_NAME = "Materials"
BINDING = "material:binding"
SURFACE_SHADER = "PreviewSurface"
COLOR_READER = "DisplayColor"


@dataclass(frozen=True)
class Setting:
    """배경 파일과 장면에 놓는 변환. 파일 좌표를 rotate_xyz_deg로 돌린 뒤 translate만큼 옮김."""

    file: str  # 프로젝트 기준 경로
    rotate_xyz_deg: tuple
    translate: tuple
    shadowless_above_m: float | None = None  # 메시 아랫면이 이 높이(장면 m)보다 높으면 그림자를 만들지 않음


def from_y_up(file, floor_y, spot_xz=(0.0, 0.0), yaw_deg=0.0, shadowless_above_m=None):
    """Y가 위인 파일을 Z가 위로 세우고, 파일 바닥의 한 점 (x, z)를 장면 원점에, 바닥 높이 floor_y를 높이 0에 맞춤.

    세우면 파일의 +X가 장면의 +X, 파일의 +Z가 장면의 -Y가 되고, 그다음 Z축으로 yaw_deg만큼 더 돌림.
    """
    a = math.radians(yaw_deg)
    x, y = spot_xz[0], -spot_xz[1]
    rotated = (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))
    return Setting(file, (90.0, 0.0, yaw_deg), (-rotated[0], -rotated[1], -floor_y), shadowless_above_m)


def _fix_materials(stage, prim, layer):
    """Root 밖을 가리키던 재질 연결을 장면 안의 /Materials 참조로 다시 걸고, 단색과 하늘 재질을 고침."""
    for p in Usd.PrimRange(prim):
        # 참조 밖을 가리키는 연결은 합성할 때 빠지므로 파일에 적힌 연결을 읽음
        spec = layer.GetRelationshipAtPath(f"{FILE_ROOT}{str(p.GetPath())[len(PATH) :]}.{BINDING}")
        targets = list(spec.targetPathList.GetAddedOrExplicitItems()) if spec else []
        if not targets or not str(targets[0]).startswith(f"{FILE_MATERIALS}/"):
            continue
        material = Sdf.Path(f"{PATH}/{MATERIALS_NAME}{str(targets[0])[len(FILE_MATERIALS) :]}")
        p.GetRelationship(BINDING).SetTargets([material])
        shader = UsdShade.Shader(stage.GetPrimAtPath(material.AppendChild(SURFACE_SHADER)))
        if not shader:
            continue
        # 각 Object 아래 Geometry 메시 하나가 있음
        for mesh in [c for c in p.GetChildren() if c.IsA(UsdGeom.Mesh)] or [p]:
            primvars = UsdGeom.PrimvarsAPI(mesh)
            emissive = shader.GetInput("emissiveColor")
            if emissive and emissive.HasConnectedSource():
                primvars.CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
            display = primvars.GetPrimvar("displayColor")
            diffuse = shader.GetInput("diffuseColor")
            if display and display.HasValue() and diffuse and not diffuse.HasConnectedSource():
                reader = UsdShade.Shader.Define(stage, material.AppendChild(COLOR_READER))
                reader.CreateIdAttr("UsdPrimvarReader_float3")
                reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
                diffuse.ConnectToSource(reader.CreateOutput("result", Sdf.ValueTypeNames.Float3))
                shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)


def _disable_high_shadows(stage, prim, height):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    for p in Usd.PrimRange(prim):
        if p.IsA(UsdGeom.Mesh) and cache.ComputeWorldBound(p).ComputeAlignedRange().GetMin()[2] > height:
            UsdGeom.PrimvarsAPI(p).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)


def build(stage, project_root, setting):
    """배경 파일을 PATH에 참조하고 장면 좌표에 맞춤. 파일이 없으면 False."""
    path = os.path.join(project_root, setting.file)
    layer = Sdf.Layer.FindOrOpen(path) if os.path.isfile(path) else None
    if layer is None:
        return False
    root_dir = os.path.dirname(stage.GetRootLayer().realPath)
    asset = os.path.relpath(path, root_dir).replace(os.sep, "/")

    prim = UsdGeom.Xform.Define(stage, PATH).GetPrim()
    prim.GetReferences().AddReference(asset, FILE_ROOT)
    xform = UsdGeom.Xformable(prim)
    xform.AddTranslateOp().Set(Gf.Vec3d(*setting.translate))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*setting.rotate_xyz_deg))
    stage.DefinePrim(f"{PATH}/{MATERIALS_NAME}").GetReferences().AddReference(asset, FILE_MATERIALS)
    _fix_materials(stage, prim, layer)
    if setting.shadowless_above_m is not None:
        _disable_high_shadows(stage, prim, setting.shadowless_above_m)
    return True
