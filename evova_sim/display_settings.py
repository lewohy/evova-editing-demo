"""충돌체 표시(면, 와이어프레임, 생성 과정의 점과 빛나는 선)의 색과 굵기 설정.

설정은 장면마다 scenes/<장면>_display_settings.json에 저장해서 녹화할 때마다 같은 모양이 나오게 함.
장면마다 물체 크기가 달라서 (차와 작은 상자) 와이어 굵기 같은 값을 따로 둠.
apply()는 재질과 장면의 와이어프레임에 설정을 바로 반영함.
"""

import builtins
import json
import os
from dataclasses import asdict, dataclass, fields

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

SETTINGS_FILE = os.path.join("scenes", "{scene}_display_settings.json")
CURRENT_KEY = "_evova_display_settings"
WIRE_NAME = "Wire"
SEARCH_ROOT = "/World/SplatSlot"

FILL_MATERIAL_PATH = "/World/Looks/EvovaCollider"
WIRE_MATERIAL_PATH = "/World/Looks/EvovaColliderWire"
MDL = "OmniPBR.mdl"
MDL_MATERIAL = "OmniPBR"
FILL_EMISSIVE_INTENSITY = 300.0
# 3D 와이어는 발광만으로 색을 내므로, 고른 색 밝기가 그대로 나오도록 세게 둠 (8000이면 도로에 빛이 번짐)
WIRE_EMISSIVE_INTENSITY = 4000.0
# 충돌체를 만드는 과정에 보이는 메시 꼭짓점.
# 와이어 꼭짓점처럼 와이어 재질로 그리고, 크기는 와이어 굵기(3D는 mm, 기즈모는 px)의 배수임.
POINT_WIDTH_SCALE = 2.0
# 생성 과정에서 정점에 새로 이어진 선의 네온 빛. 정점에서 바깥으로 단계를 나눠, 정점 쪽은 흰빛이 섞인 빛 색으로 굵게,
# 바깥으로 갈수록 와이어 색에 가깝고 가늘게 그림 (그라데이션).
# 반투명하게 옅어지게 하면 밝은 배경(흰 차) 위에서 오히려 어둡고 탁하게 보여서, 색과 굵기로만 바꿈.
GLOW_MATERIAL_PATH = "/World/Looks/EvovaColliderGlow"
# 정점 쪽 단계부터 (흰색 섞는 비율, 와이어 색 섞는 비율, 와이어 굵기의 배수)
GLOW_LEVELS = ((0.35, 0.0, 1.6), (0.0, 0.0, 1.4), (0.0, 0.4, 1.2), (0.0, 0.75, 1.0))
GLOW_EMISSIVE_INTENSITY = WIRE_EMISSIVE_INTENSITY  # 더 세면 색이 날아가 흰색으로 보임
NO_SHADOW_PRIMVAR = "doNotCastShadows"


@dataclass
class DisplaySettings:
    fill_color: tuple = (1.0, 0.2, 0.8)
    fill_opacity: float = 0.25
    wire_visible: bool = True
    wire_color: tuple = (1.0, 0.35, 0.9)
    # "gizmo": 화면 픽셀 굵기의 단색 디버그 선 (기즈모 느낌, Movie Capture에는 안 찍힐 수 있음)
    # "mesh": 장면 안의 실제 3D 선 (굵기는 mm, Movie Capture에 찍힘)
    wire_style: str = "gizmo"
    wire_width_px: float = 2.0
    wire_width_mm: float = 15.0
    glow_color: tuple = (0.3, 0.95, 1.0)


def current():
    """지금 적용 중인 설정. 제어판이 set_current로 정하고, 없으면 기본값을 씀."""
    return getattr(builtins, CURRENT_KEY, None) or DisplaySettings()


def set_current(settings):
    setattr(builtins, CURRENT_KEY, settings)


def settings_path(project_root, scene):
    return os.path.join(project_root, SETTINGS_FILE.format(scene=scene))


def load(project_root, scene):
    path = settings_path(project_root, scene)
    if not os.path.exists(path):
        return DisplaySettings()
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    known = {f.name for f in fields(DisplaySettings)}
    values = {k: tuple(v) if isinstance(v, list) else v for k, v in data.items() if k in known}
    return DisplaySettings(**values)


def save(project_root, scene, settings):
    with open(settings_path(project_root, scene), "w", encoding="utf-8") as f:
        json.dump(asdict(settings), f, indent=2)


# --- 재질 ---


def _omnipbr(stage, path):
    material = UsdShade.Material.Define(stage, path)
    shader_path = f"{path}/Shader"
    existing = UsdShade.Shader(stage.GetPrimAtPath(shader_path))
    if existing and existing.GetIdAttr().Get():
        # 예전 UsdPreviewSurface 셰이더가 남아 있으면 지우고 다시 만듦 (RTX는 그 opacity를 무시함)
        stage.RemovePrim(shader_path)
    shader = UsdShade.Shader.Define(stage, shader_path)
    shader.SetSourceAsset(MDL, "mdl")
    shader.SetSourceAssetSubIdentifier(MDL_MATERIAL, "mdl")
    out = shader.ConnectableAPI()
    material.CreateSurfaceOutput("mdl").ConnectToSource(out, "out")
    material.CreateDisplacementOutput("mdl").ConnectToSource(out, "out")
    material.CreateVolumeOutput("mdl").ConnectToSource(out, "out")
    return material, shader


def _set_inputs(shader, inputs):
    for name, (type_name, value) in inputs.items():
        shader.CreateInput(name, type_name).Set(value)


def ensure_fill_material(stage, settings):
    material, shader = _omnipbr(stage, FILL_MATERIAL_PATH)
    color = Gf.Vec3f(*settings.fill_color)
    _set_inputs(
        shader,
        {
            "diffuse_color_constant": (Sdf.ValueTypeNames.Color3f, color),
            "enable_opacity": (Sdf.ValueTypeNames.Bool, True),
            "opacity_constant": (Sdf.ValueTypeNames.Float, float(settings.fill_opacity)),
            "enable_emission": (Sdf.ValueTypeNames.Bool, True),
            "emissive_color": (Sdf.ValueTypeNames.Color3f, color),
            "emissive_intensity": (Sdf.ValueTypeNames.Float, FILL_EMISSIVE_INTENSITY),
        },
    )
    return material


def ensure_wire_material(stage, settings):
    """3D 와이어 재질. 빛을 받는 성분을 모두 끄고 발광만 남겨서, 기즈모처럼 명암 없는 평평한 단색으로 보이게 함."""
    material, shader = _omnipbr(stage, WIRE_MATERIAL_PATH)
    color = Gf.Vec3f(*settings.wire_color)
    black = Gf.Vec3f(0.0, 0.0, 0.0)
    _set_inputs(
        shader,
        {
            "diffuse_color_constant": (Sdf.ValueTypeNames.Color3f, black),
            "albedo_brightness": (Sdf.ValueTypeNames.Float, 0.0),
            "specular_level": (Sdf.ValueTypeNames.Float, 0.0),
            "metallic_constant": (Sdf.ValueTypeNames.Float, 0.0),
            "reflection_roughness_constant": (Sdf.ValueTypeNames.Float, 1.0),
            "enable_emission": (Sdf.ValueTypeNames.Bool, True),
            "emissive_color": (Sdf.ValueTypeNames.Color3f, color),
            "emissive_intensity": (Sdf.ValueTypeNames.Float, WIRE_EMISSIVE_INTENSITY),
        },
    )
    return material


def _ensure_emissive(stage, path, color, intensity, opacity):
    """발광만으로 색을 내는 재질 (와이어 재질과 같은 방식, opacity가 1보다 작으면 반투명)."""
    material, shader = _omnipbr(stage, path)
    black = Gf.Vec3f(0.0, 0.0, 0.0)
    _set_inputs(
        shader,
        {
            "diffuse_color_constant": (Sdf.ValueTypeNames.Color3f, black),
            "albedo_brightness": (Sdf.ValueTypeNames.Float, 0.0),
            "specular_level": (Sdf.ValueTypeNames.Float, 0.0),
            "enable_opacity": (Sdf.ValueTypeNames.Bool, opacity < 1.0),
            "opacity_constant": (Sdf.ValueTypeNames.Float, float(opacity)),
            "enable_emission": (Sdf.ValueTypeNames.Bool, True),
            "emissive_color": (Sdf.ValueTypeNames.Color3f, Gf.Vec3f(*color)),
            "emissive_intensity": (Sdf.ValueTypeNames.Float, intensity),
        },
    )
    return material


def glow_material_path(level):
    return f"{GLOW_MATERIAL_PATH}{level}"


def glow_level_color(settings, level):
    white, wire, _width = GLOW_LEVELS[level]
    color = np.array(settings.glow_color, dtype=np.float64)
    color = color + (1.0 - color) * white
    color = color + (np.array(settings.wire_color) - color) * wire
    return tuple(float(c) for c in color)


def ensure_glow_materials(stage, settings):
    """빛나는 선의 단계별 재질."""
    for level in range(len(GLOW_LEVELS)):
        _ensure_emissive(
            stage, glow_material_path(level), glow_level_color(settings, level), GLOW_EMISSIVE_INTENSITY, 1.0
        )


def material(stage, path, ensure_fn):
    """재질이 있으면 그대로 쓰고, 없을 때만 만듦.

    바인딩은 세션 레이어(미리보기)에서도 하는데, 그때 재질 값까지 쓰면 세션 쪽 값이 이겨서 나중에 바꾼 설정이 안 먹힘.
    """
    prim = stage.GetPrimAtPath(path)
    if prim:
        return UsdShade.Material(prim)
    return ensure_fn(stage, current())


# --- 와이어프레임 ---


def mesh_edges(face_counts, face_indices):
    """면 목록에서 겹치지 않는 모서리 (E, 2) 꼭짓점 인덱스를 뽑음."""
    face_counts = np.asarray(face_counts)
    face_indices = np.asarray(face_indices)
    if len(face_counts) == 0:
        return np.zeros((0, 2), dtype=np.int64)
    starts = np.concatenate([[0], np.cumsum(face_counts)[:-1]])
    edges = []
    for n in np.unique(face_counts):
        rows = starts[face_counts == n][:, None] + np.arange(n)[None, :]
        faces = face_indices[rows]
        for k in range(n):
            edges.append(np.stack([faces[:, k], faces[:, (k + 1) % n]], axis=1))
    edges = np.sort(np.concatenate(edges), axis=1)
    return np.unique(edges, axis=0)


def set_wire(curves_prim, vertices, face_counts, face_indices):
    """BasisCurves에 메시 모서리를 선분들로 씀."""
    edges = mesh_edges(face_counts, face_indices)
    vertices = np.asarray(vertices, dtype=np.float32)
    set_segments(curves_prim, vertices[edges[:, 0]], vertices[edges[:, 1]])


def set_segments(curves_prim, starts, ends):
    """BasisCurves에 선분들(시작점, 끝점 배열)을 씀."""
    curves = UsdGeom.BasisCurves(curves_prim)
    curves.CreateTypeAttr().Set(UsdGeom.Tokens.linear)
    points = np.empty((len(starts) * 2, 3), dtype=np.float32)
    points[0::2] = starts
    points[1::2] = ends
    curves.CreatePointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
    curves.CreateCurveVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(starts), 2, dtype=np.int32)))
    if len(points):
        curves.CreateExtentAttr().Set([Gf.Vec3f(*points.min(axis=0).tolist()), Gf.Vec3f(*points.max(axis=0).tolist())])


def _world_scale(prim):
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return float(np.mean([m.GetRow3(i).GetLength() for i in range(3)])) or 1.0


def style_wire(stage, curves_prim, settings):
    """와이어 굵기(실제 mm), 재질, 그림자, 보임 여부를 맞춤. 굵기는 부모 배율을 되돌려서 적용함."""
    curves = UsdGeom.BasisCurves(curves_prim)
    width = settings.wire_width_mm / 1000.0 / _world_scale(curves_prim)
    curves.CreateWidthsAttr().Set([float(width)])
    curves.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    UsdShade.MaterialBindingAPI.Apply(curves_prim).Bind(material(stage, WIRE_MATERIAL_PATH, ensure_wire_material))
    UsdGeom.PrimvarsAPI(curves_prim).CreatePrimvar(NO_SHADOW_PRIMVAR, Sdf.ValueTypeNames.Bool).Set(True)
    # 3D 선은 mesh 방식일 때만 보임. gizmo 방식은 gizmo_wires가 이 선의 점을 읽어 디버그 선으로 따로 그림.
    img = UsdGeom.Imageable(curves_prim)
    if settings.wire_visible and settings.wire_style == "mesh":
        img.MakeVisible()
    else:
        img.MakeInvisible()
    mark_gizmo_dirty()


def mark_gizmo_dirty():
    # gizmo_wires가 이 모듈을 불러오므로 순환을 피하려고 함수 안에서 불러옴
    from . import gizmo_wires

    gizmo_wires.mark_dirty()


def apply(stage, settings):
    """재질과 장면의 모든 충돌체 와이어프레임에 설정을 반영함."""
    ensure_fill_material(stage, settings)
    ensure_wire_material(stage, settings)
    ensure_glow_materials(stage, settings)
    root = stage.GetPrimAtPath(SEARCH_ROOT)
    if root:
        for prim in Usd.PrimRange(root):
            if prim.IsA(UsdGeom.BasisCurves) and prim.GetName().endswith(WIRE_NAME):
                style_wire(stage, prim, settings)
    mark_gizmo_dirty()
