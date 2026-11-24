"""장면의 차량 자리(placeholder)에 3DGS를 불러와 배치함.

구조:
    /World/CarSlot                  사용자가 옮기고 돌리는 자리 (위치와 방향)
        Marker                      3DGS가 없을 때 보이는 차 크기 반투명 상자 (충돌 없음)
        Target                      ply 단위를 미터로 바꾸는 배율
            Visual                  ply 좌표 보정 (중심과 바닥 → 원점, 위쪽 축 → Z, 길이 방향 → +X)
                Splat               변환된 splat .usdc 참조
                Collider            splat_collider가 붙이는 충돌체

ply마다 좌표 보정값은 ply 옆의 <이름>.align.json에 둠. 없으면 가우시안 분포로 추정해서 만듦.
"""

import json
import os
import threading
from dataclasses import asdict, dataclass

import numpy as np
import omni.kit.app
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

VARIANTS = ("raw", "edited")
SLOT_PATH = "/World/CarSlot"
MARKER_PATH = f"{SLOT_PATH}/Marker"
TARGET_PATH = f"{SLOT_PATH}/Target"
VISUAL_PATH = f"{TARGET_PATH}/Visual"
SPLAT_PATH = f"{VISUAL_PATH}/Splat"
COLLIDER_PATH = f"{VISUAL_PATH}/Collider"
LEGACY_TARGET_PATH = "/World/Target"

SPLAT_SUFFIX = "_splat.usdc"
ALIGN_SUFFIX = ".align.json"
SPLAT_PRIM_NAME = "Splat"
SPLAT_UP_AXIS = "Z"  # 메타데이터만 장면과 맞춤 (점 좌표는 원본 축 그대로)

# 자동 추정에 쓰는 값
CAR_LENGTH_M = 5.0
CORE_OPACITY_MIN = 0.7
EXTENT_PERCENTILES = (0.5, 99.5)

# 차량 자리 표시
SLOT_DEFAULT_POSITION = (60.0, -1.5, 0.0)
SLOT_DEFAULT_YAW_DEG = 180.0
MARKER_SIZE = (CAR_LENGTH_M, 2.0, 1.5)
MARKER_MATERIAL_PATH = "/World/Looks/EvovaSlotMarker"
MARKER_COLOR = (0.2, 0.8, 1.0)
MARKER_OPACITY = 0.15


@dataclass
class Alignment:
    """ply 좌표를 차량 자리 좌표로 맞추는 값. up은 "y_down"(COLMAP 카메라 좌표계) 또는 "y_up"."""

    up: str
    center_x: float
    center_z: float
    ground_y: float
    heading_deg: float
    scale: float


def list_plys(project_root, variant):
    folder = os.path.join(project_root, "data", variant)
    if not os.path.isdir(folder):
        return []
    return sorted(os.path.splitext(f)[0] for f in os.listdir(folder) if f.lower().endswith(".ply"))


def asset_files(project_root, variant, name):
    folder = os.path.join(project_root, "data", variant)
    base = os.path.join(folder, name)
    return base + ".ply", base + SPLAT_SUFFIX, base + ALIGN_SUFFIX


# --- 좌표 보정 ---


def estimate_alignment(positions, opacities, up="y_down"):
    """불투명한 가우시안 분포로 중심, 바닥, 길이 방향, 배율을 추정함. 위쪽 방향은 추정하지 않고 up을 따름."""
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
        scale=CAR_LENGTH_M / length if length > 0 else 1.0,
    )


def load_alignment(path):
    if not os.path.exists(path):
        return None
    with open(path, encoding="utf-8") as f:
        return Alignment(**json.load(f))


def save_alignment(path, alignment):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(asdict(alignment), f, indent=2)


def flipped(alignment, positions, opacities):
    """위쪽 방향을 뒤집은 보정값. 바닥 높이는 반대쪽 끝으로 다시 잡음."""
    up = "y_up" if alignment.up == "y_down" else "y_down"
    estimated = estimate_alignment(positions, opacities, up)
    return Alignment(**{**asdict(alignment), "up": up, "ground_y": estimated.ground_y})


def apply_alignment(stage, alignment):
    target = UsdGeom.Xform.Define(stage, TARGET_PATH)
    target.ClearXformOpOrder()
    target.AddScaleOp().Set(Gf.Vec3f(alignment.scale))

    # 점에 적용되는 순서: 중심과 바닥을 원점으로 이동 → 위쪽 축을 Z로 회전 → 길이 방향을 +X로 회전
    y_down = alignment.up == "y_down"
    visual = UsdGeom.Xform.Define(stage, VISUAL_PATH)
    visual.ClearXformOpOrder()
    visual.AddRotateZOp().Set(-alignment.heading_deg if y_down else alignment.heading_deg)
    visual.AddRotateXOp().Set(-90.0 if y_down else 90.0)
    visual.AddTranslateOp(opSuffix="center").Set(
        Gf.Vec3d(-alignment.center_x, -alignment.ground_y, -alignment.center_z)
    )


def splat_arrays(stage):
    prim = stage.GetPrimAtPath(SPLAT_PATH)
    positions = np.asarray(prim.GetAttribute("positions").Get(), dtype=np.float64)
    opacities = np.asarray(prim.GetAttribute("opacities").Get(), dtype=np.float64)
    return positions, opacities


# --- 차량 자리 ---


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


def ensure_slot(stage):
    """차량 자리를 만듦. 예전 /World/Target이 있으면 그 위치와 방향을 자리로 옮기고 지움."""
    slot_prim = stage.GetPrimAtPath(SLOT_PATH)
    if not slot_prim:
        position, yaw = SLOT_DEFAULT_POSITION, SLOT_DEFAULT_YAW_DEG
        legacy = stage.GetPrimAtPath(LEGACY_TARGET_PATH)
        if legacy:
            translate, rotate, _, _, _ = UsdGeom.XformCommonAPI(legacy).GetXformVectors(Usd.TimeCode.Default())
            position, yaw = tuple(translate), rotate[2]
            stage.RemovePrim(LEGACY_TARGET_PATH)
        slot = UsdGeom.Xform.Define(stage, SLOT_PATH)
        xf = UsdGeom.XformCommonAPI(slot)
        xf.SetTranslate(Gf.Vec3d(*position))
        xf.SetRotate(Gf.Vec3f(0.0, 0.0, yaw))

    marker = UsdGeom.Cube.Define(stage, MARKER_PATH)
    marker.CreateSizeAttr(1.0)
    marker_xf = UsdGeom.XformCommonAPI(marker)
    marker_xf.SetTranslate(Gf.Vec3d(0.0, 0.0, MARKER_SIZE[2] / 2))
    marker_xf.SetScale(Gf.Vec3f(*MARKER_SIZE))
    UsdShade.MaterialBindingAPI.Apply(marker.GetPrim()).Bind(_ensure_marker_material(stage))


def set_loaded(stage, loaded):
    """3DGS가 있으면 자리 표시 상자를 숨기고, 없으면 3DGS와 충돌체를 빼고 상자를 보임."""
    marker = UsdGeom.Imageable(stage.GetPrimAtPath(MARKER_PATH))
    if loaded:
        marker.MakeInvisible()
    else:
        marker.MakeVisible()
    target = stage.GetPrimAtPath(TARGET_PATH)
    if target:
        target.SetActive(loaded)


def deactivate_collider(stage):
    prim = stage.GetPrimAtPath(COLLIDER_PATH)
    if prim:
        prim.SetActive(False)


def reset(stage):
    deactivate_collider(stage)
    set_loaded(stage, False)


# --- 불러오기 ---


def convert(ply_path, usdc_path):
    from omni.kit.converter.gsplat import read_ply, write_gaussian_splat_usd

    data = read_ply(ply_path)
    write_gaussian_splat_usd(data, usdc_path, source_file=ply_path, prim_name=SPLAT_PRIM_NAME, up_axis=SPLAT_UP_AXIS)


def _run_in_background(work, on_finished):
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


def load_splat(stage, project_root, variant, name, fallback_alignment, on_status, on_done):
    """data/<variant>/<name>.ply를 차량 자리에 불러옴.

    변환된 .usdc가 없으면 백그라운드에서 변환함.
    있으면 다시 변환하지 않음 (참조 중인 파일을 덮어쓰면 Isaac Sim이 튕길 수 있음).
    보정값은 <name>.align.json → fallback_alignment → 자동 추정 순서로 정하고, 자동 추정이면 파일로 남김.
    on_done(alignment or None)은 메인 스레드에서 불림.
    """
    ply_path, usdc_path, align_path = asset_files(project_root, variant, name)

    def place():
        ensure_slot(stage)
        deactivate_collider(stage)
        set_loaded(stage, True)
        splat = stage.DefinePrim(SPLAT_PATH)
        refs = splat.GetReferences()
        refs.ClearReferences()
        root_dir = os.path.dirname(stage.GetRootLayer().realPath)
        refs.AddReference(os.path.relpath(usdc_path, root_dir).replace(os.sep, "/"))

        alignment = load_alignment(align_path) or fallback_alignment
        if alignment is None:
            alignment = estimate_alignment(*splat_arrays(stage))
            save_alignment(align_path, alignment)
        apply_alignment(stage, alignment)
        on_done(alignment)

    if os.path.exists(usdc_path):
        place()
        return
    if not os.path.exists(ply_path):
        on_status(f"missing data/{variant}/{name}.ply")
        on_done(None)
        return

    on_status(f"converting {name}.ply...")

    def finished(error):
        if error:
            on_status(f"convert failed: {error}")
            on_done(None)
        else:
            place()

    _run_in_background(lambda: convert(ply_path, usdc_path), finished)


def flip_loaded(stage, project_root, variant, name, alignment):
    """불러온 3DGS의 위쪽 방향을 뒤집고 보정 파일에 저장함."""
    new = flipped(alignment, *splat_arrays(stage))
    apply_alignment(stage, new)
    save_alignment(asset_files(project_root, variant, name)[2], new)
    return new
