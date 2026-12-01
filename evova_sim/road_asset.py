"""주행 장면의 배경을 다른 툴에서 만든 파일(data/drive/road.usdz)로 붙임.

파일은 Three.js USDZExporter로 내보낸 것으로 Y축이 위이고, 도로가 Z축을 따라 놓이며 도로 윗면 높이가 ROAD_TOP_Y임.
장면에서는 파일의 Z를 X(주행 방향), X를 Y, Y를 Z로 돌리고 도로 윗면을 높이 0에 맞춤.
그러면 파일의 x < 0 쪽(보도)이 3DGS 차가 선 오른쪽 차선 옆에 옴.
파일은 그대로 두고 장면에서 덮어쓰는 값으로 아래를 고침.
- 재질이 Root 밖의 /Materials에 있어서 Root만 참조하면 재질 연결이 끊김. /Materials를 따로 참조하고 연결을 다시 걺.
- 단색 재질은 색이 메시의 displayColor에만 있고 흰 금속으로 내보내짐. displayColor를 읽어 색으로 쓰고 금속을 끔.
- 하늘은 장면 전체를 덮는 반구 메시라 해와 하늘 조명을 가림. 빛나는 재질의 메시는 그림자를 만들지 않게 함.
모두 보이기만 하고 충돌은 없음. 주행은 숨긴 Ground Plane(높이 0) 위에서 함.
"""

import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

FILE = os.path.join("data", "drive", "road.usdz")
PATH = "/World/Background"
FILE_ROOT = "/Root"
FILE_MATERIALS = "/Materials"
MATERIALS_NAME = "Materials"
BINDING = "material:binding"
SURFACE_SHADER = "PreviewSurface"
COLOR_READER = "DisplayColor"
# 파일 좌표(Y 위, Z 주행 방향)를 장면 좌표(Z 위, X 주행 방향)로 돌리는 각도와 파일의 도로 윗면 높이
ROTATE_XYZ_DEG = (90.0, 0.0, 90.0)
ROAD_TOP_Y = 57.86


def exists(project_root):
    return os.path.isfile(os.path.join(project_root, FILE))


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


def build(stage, project_root):
    """배경 파일을 PATH에 참조하고 장면 좌표에 맞춤. 파일이 없으면 False."""
    path = os.path.join(project_root, FILE)
    layer = Sdf.Layer.FindOrOpen(path) if os.path.isfile(path) else None
    if layer is None:
        return False
    root_dir = os.path.dirname(stage.GetRootLayer().realPath)
    asset = os.path.relpath(path, root_dir).replace(os.sep, "/")

    prim = UsdGeom.Xform.Define(stage, PATH).GetPrim()
    prim.GetReferences().AddReference(asset, FILE_ROOT)
    xform = UsdGeom.Xformable(prim)
    xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -ROAD_TOP_Y))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*ROTATE_XYZ_DEG))
    stage.DefinePrim(f"{PATH}/{MATERIALS_NAME}").GetReferences().AddReference(asset, FILE_MATERIALS)
    _fix_materials(stage, prim, layer)
    return True
