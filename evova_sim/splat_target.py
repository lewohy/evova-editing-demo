"""장면의 3DGS 자리(placeholder)에 3DGS 원본(raw)과 편집본(edited)을 불러와 배치함.

자리 위치, 표시 상자 크기, 데이터 폴더는 장면마다 다르므로 Site로 받음 (주행 장면은 차, 로봇 장면은 작은 물체).

구조:
    /World/SplatSlot                    사용자가 옮기고 돌리는 자리 (위치와 방향)
        Marker                          3DGS가 안 보일 때 보이는 물체 크기 반투명 상자 (충돌 없음)
        Target
            raw | edited                대기 위치(땅 아래)와 자리 사이를 오가는 이동만 가짐
                Align                   ply 좌표 보정 (배율, 위쪽 축 → Z, 길이 방향 → +X, 중심과 바닥 → 원점)
                    Splat               변환된 splat .usdc 참조
                    Collider            splat_collider가 붙이는 충돌체
                    <물체>              물체 묶음(폴더)이면 Splat과 Collider 대신 물체마다 이 prim을 둠
                        Splat
                        Collider

3DGS는 숨기거나 비활성화했다가 다시 보이게 하면 렌더러가 데이터를 처음부터 만들어서 5초쯤 걸림.
그래서 두 3DGS를 모두 불러 둔 채 안 쓰는 쪽을 땅 아래로 치워 두고, 바꿀 때는 위치만 옮겨서 바로 바뀌게 함.

ply는 <Site.data_dir>/<variant>/<이름>.ply에 둠.
여러 물체를 한 번에 다룰 때는 <Site.data_dir>/<variant>/<이름>/ 폴더에 물체마다 ply를 하나씩 둠 (물체 묶음).
묶음의 ply는 모두 같은 좌표계(한 번에 찍은 장면)여서 보정값 하나를 같이 씀.
좌표 보정값은 ply나 폴더 옆의 <이름>.align.json에 둠. 없으면 가우시안 분포로 추정해서 만듦.
"""

import builtins
import json
import os
import threading
from dataclasses import asdict, dataclass

import numpy as np
import omni.kit.app
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdShade

from . import splat_collider

VARIANTS = ("raw", "edited")
COLLIDER_NAME = "Collider"
SLOT_PATH = "/World/SplatSlot"
MARKER_PATH = f"{SLOT_PATH}/Marker"
TARGET_PATH = f"{SLOT_PATH}/Target"
LEGACY_TARGET_PATH = "/World/Target"
LEGACY_VISUAL_PATH = f"{TARGET_PATH}/Visual"
NAME_KEY = "evova:splatName"

SPLAT_SUFFIX = "_splat.usdc"
ALIGN_SUFFIX = ".align.json"
# 물체 묶음의 물체 정보 파일과, 그 안에서 물체마다 충돌체 설정을 덮어쓸 수 있는 키 ("collider" 아래)
PILE_FILE = "pile.json"
COLLIDER_KEYS = ("alpha_m", "opacity_min")
SPLAT_PRIM_NAME = "Splat"
SPLAT_UP_AXIS = "Z"  # 메타데이터만 장면과 맞춤 (점 좌표는 원본 축 그대로)
# 변환 중에는 이 이름으로 쓰고 끝나면 바꿔서, 쓰다 만 .usdc를 불러오지 않게 함
CONVERTING_SUFFIX = "_splat.converting.usdc"
# 변환 중인 .usdc 경로 → 끝나면 부를 콜백들. 모듈을 다시 불러와도 유지되도록 builtins에 둠.
CONVERTING_KEY = "_evova_converting"
# ply 속성 형식 → numpy 형식
PLY_TYPES = {"float": "f4", "float32": "f4", "double": "f8", "uchar": "u1", "uint8": "u1", "int": "i4", "uint": "u4"}
# 불투명도를 로짓 대신 0~1 값으로 담는 ply의 속성 이름과, 로짓으로 바꿀 때 0과 1에서 띄우는 값
LINEAR_OPACITY = "opacity_linear"
LINEAR_OPACITY_EPS = 1e-6

# 안 쓰는 3DGS를 치워 두는 위치 (자리 기준, m)
PARK_OFFSET = (0.0, 0.0, -1000.0)
# 새 3DGS를 렌더러가 처음 그리기까지 걸리는 시간 (RTX, 가우시안 31만 개 기준 실측 약 5초)
RENDER_WARMUP_S = 5.5

# 자동 추정에 쓰는 값
CORE_OPACITY_MIN = 0.7
EXTENT_PERCENTILES = (0.5, 99.5)

# 자리 표시
MARKER_MATERIAL_PATH = "/World/Looks/EvovaSlotMarker"
MARKER_COLOR = (0.2, 0.8, 1.0)
MARKER_OPACITY = 0.15


@dataclass(frozen=True)
class Site:
    """장면별 3DGS 자리 설정.

    data_dir: 프로젝트 기준 데이터 폴더 (그 아래 raw/, edited/에 ply를 둠)
    position, yaw_deg: 자리를 새로 만들 때의 위치(m)와 방향(도)
    marker_size: 3DGS가 없을 때 보이는 상자 크기 (m)
    object_length_m: 보정값을 자동 추정할 때 물체의 긴 쪽 길이를 이 값에 맞춤
    collider_*: 충돌체 계산 크기 (m). 기본값은 차 크기 물체에 맞춘 값이라 작은 물체는 줄여야 모양이 살아남음.
    """

    data_dir: str
    position: tuple
    yaw_deg: float
    marker_size: tuple
    object_length_m: float
    collider_alpha_m: float = splat_collider.DEFAULT_ALPHA_M
    collider_voxel_m: float = splat_collider.DEFAULT_VOXEL_SIZE_M
    collider_downsample_m: float = splat_collider.DEFAULT_DOWNSAMPLE_M


def variant_root(variant):
    return f"{TARGET_PATH}/{variant}"


def align_path(variant):
    return f"{variant_root(variant)}/Align"


def splat_path(variant):
    return f"{align_path(variant)}/{SPLAT_PRIM_NAME}"


def object_prim_name(name):
    """물체 ply 이름으로 만든 prim 이름 (prim 이름에는 -를 못 씀)."""
    return Tf.MakeValidIdentifier(name)


def splat_paths(stage, variant):
    """variant에 불린 splat prim 경로들. ply 하나면 Align/Splat 하나, 물체 묶음이면 물체마다 하나."""
    align = stage.GetPrimAtPath(align_path(variant))
    if not align:
        return []
    single = align.GetChild(SPLAT_PRIM_NAME)
    if single:
        return [str(single.GetPath())]
    return [str(c.GetPath().AppendChild(SPLAT_PRIM_NAME)) for c in align.GetChildren() if c.GetChild(SPLAT_PRIM_NAME)]


def unload_other_variants(stage, variant):
    """variant가 아닌 3DGS prim을 세션 레이어에서 끔 (녹화용).

    장면을 연 직후 첫 프레임을 그리기 전에 부르면 그 3DGS는 GPU에 올라가지 않음.
    같은 장면에서 다시 켜면 렌더러가 검게 그리므로, 되돌릴 때는 장면 파일을 다시 엶.
    Load와 Build가 물체 prim을 다시 정의하므로 3DGS prim만 끄고 그 위 prim은 둠.
    """
    paths = [path for v in VARIANTS if v != variant for path in splat_paths(stage, v)]
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path in paths:
            stage.GetPrimAtPath(path).SetActive(False)


def object_paths(stage, variant):
    """물체 묶음의 물체 prim 경로들 (물체 이름 순). ply 하나만 불렸으면 빈 목록."""
    parents = (str(Sdf.Path(p).GetParentPath()) for p in splat_paths(stage, variant))
    return [p for p in parents if p != align_path(variant)]


def collider_paths(stage, variant):
    return [str(Sdf.Path(p).GetParentPath().AppendChild(COLLIDER_NAME)) for p in splat_paths(stage, variant)]


@dataclass
class Alignment:
    """ply 좌표를 차량 자리 좌표로 맞추는 값. up은 "y_down"(COLMAP 카메라 좌표계) 또는 "y_up"."""

    up: str
    center_x: float
    center_z: float
    ground_y: float
    heading_deg: float
    scale: float


def variant_dir(project_root, site, variant):
    return os.path.join(project_root, site.data_dir, variant)


def _ply_names(folder):
    if not os.path.isdir(folder):
        return []
    return sorted(os.path.splitext(f)[0] for f in os.listdir(folder) if f.lower().endswith(".ply"))


def list_plys(project_root, site, variant):
    """불러올 수 있는 이름들: ply 파일과, ply가 든 폴더(물체 묶음)."""
    folder = variant_dir(project_root, site, variant)
    if not os.path.isdir(folder):
        return []
    # 이름에 .이 든 폴더는 쓰는 중인 묶음이라 뺌 (sample_splat 참고)
    groups = [n for n in os.listdir(folder) if "." not in n and _ply_names(os.path.join(folder, n))]
    return sorted(set(_ply_names(folder)) | set(groups))


def is_group(project_root, site, variant, name):
    return os.path.isdir(os.path.join(variant_dir(project_root, site, variant), name))


def load_pile(folder):
    """물체 묶음 폴더의 pile.json (물체 이름 → 정보). 없으면 빈 dict."""
    path = os.path.join(folder, PILE_FILE)
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as f:
        return json.load(f)["objects"]


def collider_overrides(stage, project_root, site, variant):
    """지금 불린 물체 묶음에서 splat 경로 → pile.json의 물체별 충돌체 설정 ({COLLIDER_KEYS 중 일부}).

    물체마다 모양과 3DGS 품질이 달라서 Site의 충돌체 설정이 모두에 맞지는 않음.
    예를 들어 비치는 페트병은 불투명도 기준을 낮추고, 얇은 부분이 있는 신발은 alpha를 줄임.
    """
    name = loaded_name(stage, variant)
    if not name or not is_group(project_root, site, variant, name):
        return {}
    pile = load_pile(os.path.join(variant_dir(project_root, site, variant), name))
    overrides = {}
    for obj, info in pile.items():
        settings = {k: float(v) for k, v in info.get("collider", {}).items() if k in COLLIDER_KEYS}
        if settings:
            overrides[f"{align_path(variant)}/{object_prim_name(obj)}/{SPLAT_PRIM_NAME}"] = settings
    return overrides


def group_objects(project_root, site, variant, name):
    """물체 묶음 폴더 안의 물체 ply 이름들."""
    return _ply_names(os.path.join(variant_dir(project_root, site, variant), name))


def asset_files(project_root, site, variant, name):
    """(ply, 변환된 .usdc, 보정 파일). 물체 묶음이면 ply와 .usdc 자리는 쓰지 않고 보정 파일만 씀."""
    base = os.path.join(variant_dir(project_root, site, variant), name)
    return base + ".ply", base + SPLAT_SUFFIX, base + ALIGN_SUFFIX


def object_files(project_root, site, variant, name, obj):
    """물체 묶음 안의 물체 하나의 (ply, 변환된 .usdc)."""
    base = os.path.join(variant_dir(project_root, site, variant), name, obj)
    return base + ".ply", base + SPLAT_SUFFIX


# --- 좌표 보정 ---


def estimate_alignment(positions, opacities, length_m, up="y_down"):
    """불투명한 가우시안 분포로 중심, 바닥, 길이 방향, 배율을 추정함. 위쪽 방향은 추정하지 않고 up을 따름.

    배율은 긴 쪽 길이가 length_m이 되도록 정함.
    """
    core = positions[opacities >= CORE_OPACITY_MIN]
    if len(core) < 100:
        core = positions
    lo, hi = EXTENT_PERCENTILES
    ground_y = float(np.percentile(core[:, 1], hi if up == "y_down" else lo))

    xz = core[:, [0, 2]].astype(np.float64)
    center = xz.mean(axis=0)
    w, v = np.linalg.eigh(np.cov((xz - center).T))
    major = v[:, int(np.argmax(w))]
    heading = float(np.degrees(np.arctan2(major[1], major[0])))
    along = (xz - center) @ major
    length = float(np.percentile(along, hi) - np.percentile(along, lo))
    return Alignment(
        up=up,
        center_x=float(center[0]),
        center_z=float(center[1]),
        ground_y=ground_y,
        heading_deg=heading,
        scale=length_m / length if length > 0 else 1.0,
    )


def load_alignment(path):
    if not os.path.exists(path):
        return None
    with open(path, encoding="utf-8") as f:
        return Alignment(**json.load(f))


def save_alignment(path, alignment):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(asdict(alignment), f, indent=2)


def apply_alignment(stage, variant, alignment):
    # 점에 적용되는 순서: 중심과 바닥을 원점으로 이동 → 위쪽 축을 Z로 회전 → 길이 방향을 +X로 회전 → 배율
    y_down = alignment.up == "y_down"
    align = UsdGeom.Xform.Define(stage, align_path(variant))
    align.ClearXformOpOrder()
    align.AddScaleOp().Set(Gf.Vec3f(alignment.scale))
    align.AddRotateZOp().Set(-alignment.heading_deg if y_down else alignment.heading_deg)
    align.AddRotateXOp().Set(-90.0 if y_down else 90.0)
    align.AddTranslateOp(opSuffix="center").Set(Gf.Vec3d(-alignment.center_x, -alignment.ground_y, -alignment.center_z))


def alignment_matrix(alignment):
    """apply_alignment가 Align prim에 거는 변환 (Gf.Matrix4d, 행 벡터 방식).

    장면에 불리지 않은 ply의 점을 옮길 때 씀.
    """
    stage = Usd.Stage.CreateInMemory()
    apply_alignment(stage, VARIANTS[0], alignment)
    return UsdGeom.Xformable(stage.GetPrimAtPath(align_path(VARIANTS[0]))).GetLocalTransformation()


def splat_arrays(stage, variant):
    """불린 모든 splat의 위치와 불투명도 (물체 묶음이면 모두 이어 붙임. 묶음은 좌표계가 같음)."""
    prims = [stage.GetPrimAtPath(p) for p in splat_paths(stage, variant)]
    positions = np.concatenate([np.asarray(p.GetAttribute("positions").Get(), dtype=np.float64) for p in prims])
    opacities = np.concatenate([np.asarray(p.GetAttribute("opacities").Get(), dtype=np.float64) for p in prims])
    return positions, opacities


def flip(stage, project_root, site, variant, name, alignment):
    """위쪽 방향을 뒤집어 다시 배치하고 보정 파일에 저장함. 바닥 높이는 반대쪽 끝으로 다시 잡음."""
    up = "y_up" if alignment.up == "y_down" else "y_down"
    estimated = estimate_alignment(*splat_arrays(stage, variant), site.object_length_m, up)
    new = Alignment(**{**asdict(alignment), "up": up, "ground_y": estimated.ground_y})
    apply_alignment(stage, variant, new)
    save_alignment(asset_files(project_root, site, variant, name)[2], new)
    return new


# --- 3DGS 자리 ---


def _ensure_marker_material(stage):
    material = UsdShade.Material.Define(stage, MARKER_MATERIAL_PATH)
    shader = UsdShade.Shader.Define(stage, f"{MARKER_MATERIAL_PATH}/Shader")
    shader.SetSourceAsset("OmniPBR.mdl", "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*MARKER_COLOR))
    shader.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("opacity_constant", Sdf.ValueTypeNames.Float).Set(MARKER_OPACITY)
    out = shader.ConnectableAPI()
    material.CreateSurfaceOutput("mdl").ConnectToSource(out, "out")
    material.CreateDisplacementOutput("mdl").ConnectToSource(out, "out")
    material.CreateVolumeOutput("mdl").ConnectToSource(out, "out")
    return material


def ensure_slot(stage, site):
    """3DGS 자리를 만듦. 예전 구조(/World/Target, Target/Visual)가 있으면 위치와 방향만 넘겨받고 지움."""
    if not stage.GetPrimAtPath(SLOT_PATH):
        position, yaw = site.position, site.yaw_deg
        legacy = stage.GetPrimAtPath(LEGACY_TARGET_PATH)
        if legacy:
            translate, rotate, _, _, _ = UsdGeom.XformCommonAPI(legacy).GetXformVectors(Usd.TimeCode.Default())
            position, yaw = tuple(translate), rotate[2]
        slot = UsdGeom.Xform.Define(stage, SLOT_PATH)
        xf = UsdGeom.XformCommonAPI(slot)
        xf.SetTranslate(Gf.Vec3d(*position))
        xf.SetRotate(Gf.Vec3f(0.0, 0.0, yaw))
    for old in (LEGACY_TARGET_PATH, LEGACY_VISUAL_PATH):
        if stage.GetPrimAtPath(old):
            stage.RemovePrim(old)
    target = stage.GetPrimAtPath(TARGET_PATH)
    if target:
        # 예전에는 Target에 배율과 비활성화를 썼음. 지금은 변형 없이 항상 활성 상태로 둠.
        target.SetActive(True)
        UsdGeom.Xformable(target).ClearXformOpOrder()
    UsdGeom.Xform.Define(stage, TARGET_PATH)

    marker = UsdGeom.Cube.Define(stage, MARKER_PATH)
    marker.CreateSizeAttr(1.0)
    marker_xf = UsdGeom.XformCommonAPI(marker)
    marker_xf.SetTranslate(Gf.Vec3d(0.0, 0.0, site.marker_size[2] / 2))
    marker_xf.SetScale(Gf.Vec3f(*site.marker_size))
    UsdShade.MaterialBindingAPI.Apply(marker.GetPrim()).Bind(_ensure_marker_material(stage))
    splat_collider.disable_shadows(marker.GetPrim())


def loaded_name(stage, variant):
    prim = stage.GetPrimAtPath(variant_root(variant))
    return prim.GetCustomDataByKey(NAME_KEY) if prim else None


def shown_variant(stage):
    for variant in VARIANTS:
        prim = stage.GetPrimAtPath(variant_root(variant))
        if prim and loaded_name(stage, variant):
            # PhysX가 orient를 덧붙이면 XformCommonAPI로는 못 읽으므로 속성을 직접 읽음 (_set_translate 참고)
            translate = prim.GetAttribute("xformOp:translate").Get() or (0.0, 0.0, 0.0)
            if abs(translate[2] - PARK_OFFSET[2]) > 1.0:
                return variant
    return None


def deactivate_colliders(stage):
    for variant in VARIANTS:
        for path in collider_paths(stage, variant):
            prim = stage.GetPrimAtPath(path)
            if prim:
                prim.SetActive(False)


def _set_translate(prim, offset):
    """prim의 translate 값만 바꿈.

    움직이는 3DGS 차(target_physics)를 재생하면 PhysX가 orient 변환을 덧붙이는데,
    XformCommonAPI는 orient가 있는 prim을 다루지 못하고 조용히 실패해서 translate 속성을 직접 씀.
    """
    xformable = UsdGeom.Xformable(prim)
    for op in xformable.GetOrderedXformOps():
        if op.GetOpName() == "xformOp:translate":
            value = op.Get()
            op.Set(type(value)(*offset) if value is not None else Gf.Vec3d(*offset))
            return
    xformable.AddTranslateOp().Set(Gf.Vec3d(*offset))


def show(stage, variant):
    """variant를 자리로 올리고 나머지는 땅 아래로 치움. None이면 모두 치우고 자리 상자를 보임.

    위치만 옮기므로 렌더러가 데이터를 다시 만들지 않아 바로 바뀜. 이전 충돌체는 모두 뺌 (Build로 다시 만듦).
    """
    deactivate_colliders(stage)
    for v in VARIANTS:
        prim = stage.GetPrimAtPath(variant_root(v))
        if prim:
            _set_translate(prim, (0.0, 0.0, 0.0) if v == variant else PARK_OFFSET)
    marker = UsdGeom.Imageable(stage.GetPrimAtPath(MARKER_PATH))
    if variant:
        marker.MakeInvisible()
    else:
        marker.MakeVisible()


# --- 불러오기 ---


def read_ply_vertices(ply_path):
    """ply의 정점 속성을 구조체 배열로 읽음 (이진 little endian만 읽음)."""
    with open(ply_path, "rb") as f:
        header = []
        while not header or header[-1] != "end_header":
            line = f.readline()
            if not line:
                raise RuntimeError(f"{ply_path}: no end_header")
            header.append(line.decode("ascii").strip())
        if "format binary_little_endian 1.0" not in header:
            raise RuntimeError(f"{ply_path}: only binary little endian ply is supported")
        fields, count = [], 0
        for line in header:
            words = line.split()
            if words[:2] == ["element", "vertex"]:
                count = int(words[2])
            elif words[0] == "property":
                fields.append((words[2], "<" + PLY_TYPES[words[1]]))
        return np.frombuffer(f.read(), dtype=np.dtype(fields), count=count)


def opacity_logits(data):
    """정점 배열의 불투명도를 로짓으로 돌려줌. 대부분의 ply는 로짓(opacity)으로 담지만,
    압축했다 푼 ply 중에는 0~1 값(opacity_linear)으로 담고 양자화 때문에 범위를 조금 벗어나는 것도 있음.
    """
    if "opacity" in data.dtype.names:
        return data["opacity"].astype(np.float64)
    linear = np.clip(data[LINEAR_OPACITY].astype(np.float64), LINEAR_OPACITY_EPS, 1.0 - LINEAR_OPACITY_EPS)
    return np.log(linear / (1.0 - linear))


def read_ply_points(ply_path):
    """3DGS ply의 (위치 N x 3, 불투명도 0~1) 배열. 장면에 불리지 않은 ply를 읽을 때 씀."""
    data = read_ply_vertices(ply_path)
    positions = np.column_stack([data[axis] for axis in "xyz"]).astype(np.float64)
    opacities = 1.0 / (1.0 + np.exp(-opacity_logits(data)))
    return positions, opacities


def convert(ply_path, usdc_path):
    from omni.kit.converter.gsplat import read_ply, write_gaussian_splat_usd

    data = read_ply(ply_path)
    vertices = read_ply_vertices(ply_path)
    if "opacity" not in vertices.dtype.names:
        # 변환기는 opacity가 없으면 모두 0(반투명)으로 두므로, 0~1 값을 로짓으로 바꿔 넣음
        data.opacities = opacity_logits(vertices).astype(np.float32)
    del vertices
    temp_path = usdc_path[: -len(SPLAT_SUFFIX)] + CONVERTING_SUFFIX
    write_gaussian_splat_usd(data, temp_path, source_file=ply_path, prim_name=SPLAT_PRIM_NAME, up_axis=SPLAT_UP_AXIS)
    os.replace(temp_path, usdc_path)


def run_in_background(work, on_finished):
    """work()를 스레드에서 돌리고, 끝나면 메인 스레드에서 on_finished(error)를 부름."""
    result = {}

    def run():
        try:
            work()
        except Exception as exc:  # noqa: BLE001 — 실패 원인을 UI에 보여주기 위함
            result["error"] = exc
        result["done"] = True

    threading.Thread(target=run, daemon=True).start()
    holder = {}

    def poll(_event):
        if result.get("done"):
            holder["sub"].unsubscribe()
            on_finished(result.get("error"))

    holder["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(poll)


def _sources(project_root, site, variant, name):
    """불러올 (prim 경로, ply, .usdc) 목록. ply 하나면 Align/Splat 하나, 물체 묶음이면 물체마다 하나."""
    if not is_group(project_root, site, variant, name):
        ply_path, usdc_path, _ = asset_files(project_root, site, variant, name)
        return [(splat_path(variant), ply_path, usdc_path)]
    return [
        (
            f"{align_path(variant)}/{object_prim_name(obj)}/{SPLAT_PRIM_NAME}",
            *object_files(project_root, site, variant, name, obj),
        )
        for obj in group_objects(project_root, site, variant, name)
    ]


def prepare(stage, project_root, site, variant, name, fallback_alignment, on_status, on_done):
    """<site.data_dir>/<variant>/<name>.ply(또는 물체 묶음 폴더 <name>/)를 불러 둠.

    이미 같은 이름이 불려 있으면 아무것도 안 함.

    새로 불러오면 땅 아래 대기 위치에 둠 (보이는 중이던 variant면 자리에 그대로 둠).
    .usdc가 없으면 백그라운드에서 변환함.
    있으면 다시 변환하지 않음 (참조 중인 파일을 덮어쓰면 Isaac Sim이 튕길 수 있음).
    보정값은 <name>.align.json → fallback_alignment → 자동 추정 순서로 정하고, 자동 추정이면 파일로 남김.
    on_done(alignment or None, fresh)는 메인 스레드에서 불림. fresh는 렌더러가 새로 그려야 하는지 여부임.
    """
    align_file = asset_files(project_root, site, variant, name)[2]
    sources = _sources(project_root, site, variant, name)

    def place():
        ensure_slot(stage, site)
        root = stage.GetPrimAtPath(variant_root(variant))
        if not root:
            root = UsdGeom.Xform.Define(stage, variant_root(variant)).GetPrim()
            UsdGeom.XformCommonAPI(root).SetTranslate(Gf.Vec3d(*PARK_OFFSET))
        fresh = loaded_name(stage, variant) != name
        if fresh:
            # 이전 3DGS와 충돌체를 모두 지움 (ply 하나와 물체 묶음 사이를 바꿀 때 구조가 다름)
            align = stage.GetPrimAtPath(align_path(variant))
            for child in align.GetAllChildren() if align else ():
                stage.RemovePrim(child.GetPath())
            root_dir = os.path.dirname(stage.GetRootLayer().realPath)
            for path, _ply, usdc_path in sources:
                splat = stage.DefinePrim(path)
                refs = splat.GetReferences()
                refs.ClearReferences()
                refs.AddReference(os.path.relpath(usdc_path, root_dir).replace(os.sep, "/"))
            root.SetCustomDataByKey(NAME_KEY, name)

        alignment = load_alignment(align_file) or fallback_alignment
        if alignment is None:
            alignment = estimate_alignment(*splat_arrays(stage, variant), site.object_length_m)
            save_alignment(align_file, alignment)
        apply_alignment(stage, variant, alignment)
        # 물체 묶음의 물체 prim은 Splat을 정의할 때 타입 없이 저절로 생기는데, 그러면 변환이 무시됨.
        # 집어 옮길 때 변환을 쓰므로 Xform으로 정의함 (예전에 불러 저장한 장면도 고쳐짐).
        for path, _ply, _usdc in sources:
            parent = Sdf.Path(path).GetParentPath()
            if parent != Sdf.Path(align_path(variant)):
                UsdGeom.Xform.Define(stage, parent)
        on_done(alignment, fresh)

    missing = [(ply, usdc) for _path, ply, usdc in sources if not os.path.exists(usdc)]
    if sources and not missing:
        place()
        return
    absent = [ply for ply, _usdc in missing if not os.path.exists(ply)]
    if not sources or absent:
        shown = os.path.relpath(absent[0], project_root) if absent else f"{site.data_dir}/{variant}/{name}"
        on_status(f"missing {shown.replace(os.sep, '/')}")
        on_done(None, False)
        return

    on_status(f"converting {name} ({len(missing)} .ply)..." if len(sources) > 1 else f"converting {name}.ply...")

    def finished(error):
        if error:
            on_status(f"convert failed: {error}")
            on_done(None, False)
        else:
            place()

    # 같은 파일을 변환 중이면 새로 변환하지 않고 끝나기를 기다림
    key = asset_files(project_root, site, variant, name)[1]
    converting = builtins.__dict__.setdefault(CONVERTING_KEY, {})
    if key in converting:
        converting[key].append(finished)
        return
    converting[key] = [finished]

    def all_finished(error):
        for callback in converting.pop(key, []):
            callback(error)

    def convert_all():
        for ply, usdc in missing:
            convert(ply, usdc)

    run_in_background(convert_all, all_finished)
