"""분리수거 더미 샘플 3DGS를 만듦 (실제 촬영한 3DGS가 준비되기 전에 시연 흐름을 돌려 보기 위함).

물체마다 ply 하나를 <data>/raw/<더미>/, <data>/edited/<더미>/에 같은 이름으로 쓰고 (물체 묶음, splat_target 참고),
물체 정보(분류, 집을 곳, 깨지는지)는 같은 폴더의 pile.json에 씀.
유리병과 유리 단지는 회전체 모양을 직접 만들고, 캔과 플라스틱 병은 Isaac Sim 샘플 에셋(YCB)의 표면을 씀.
메시 표면에 색을 입힌 납작한 가우시안을 고르게 뿌림.

- edited: 표면 가우시안만 있음. EVOVA로 잡티를 지우고 유리 표면을 되살린 결과에 해당함.
- raw: 물체마다 실제 3DGS에서 흔한 결함을 하나씩 넣음 (FLAWS).
  - top_floaters: 윗면 위에 뜬 덩어리. 손이 물체에 닿기 전에 허공에서 막힘.
  - side_fuzz: 손가락이 닿는 양옆 면에 낀 보풀. 충돌체가 물체보다 두꺼워서 손가락이 덜 닫힘.
    들고 가다 미끄러져 떨어짐.
  - transparent: 유리가 비쳐서 가우시안이 거의 투명함. 충돌체에서 빠져서 손가락이 유리를 지나 닫힘 (실제로는 깨짐).
"""

import io
import json
import math
import os
from dataclasses import dataclass

import numpy as np
import omni.client
from pxr import Usd, UsdGeom, UsdShade

from . import splat_target

NAME = "sample_recycling_pile"
LABEL = "recycling pile"
PILE_FILE = "pile.json"
YCB = "/Isaac/Props/YCB/Axis_Aligned/"
TEXTURE_INPUT = "diffuse_texture"
FALLBACK_COLOR = (0.6, 0.6, 0.6)
SEED = 7

# 회전체 단면 (반지름 m, 높이 m). 바닥 가운데에서 시작해 위로 올라감.
# 손가락 안쪽 면은 끝부터 손바닥까지 모두 물체에 닿을 수 있는데, 윗부분이 끝보다 두꺼움.
# 그래서 손가락 윗부분이 먼저 닿으면 폭을 잘못 잼. 병 입구는 목보다 굵지 않게 두고, 단지는 뚜껑 없이 둠.
# 단지 라벨은 불투명해서 raw에서도 충돌체에 남지만, 손가락이 닿는 높이보다 아래에 있음.
BOTTLE_PROFILE = (
    (0.0, 0.0),
    (0.028, 0.0),
    (0.031, 0.006),
    (0.031, 0.14),
    (0.026, 0.165),
    (0.0135, 0.185),
    (0.012, 0.23),
    (0.009, 0.23),
)
JAR_PROFILE = ((0.0, 0.0), (0.03, 0.0), (0.033, 0.006), (0.033, 0.08), (0.03, 0.088), (0.027, 0.088))
JAR_LABEL_PROFILE = ((0.0335, 0.012), (0.0335, 0.04))
LATHE_SEGMENTS = 48
GREEN_GLASS = (0.12, 0.38, 0.16)
BROWN_GLASS = (0.32, 0.16, 0.05)
CLEAR_GLASS = (0.72, 0.82, 0.8)
LABEL_COLOR = (0.86, 0.82, 0.7)


@dataclass(frozen=True)
class PileObject:
    """더미 속 물체 하나.

    shape: "bottle", "jar" 또는 YCB 에셋 파일 이름
    stand: YCB 에셋은 눕혀 있으므로 True면 세움. 회전체는 서 있으므로 False면 눕힘.
    position, yaw_deg: 더미 가운데 기준 바닥 위치 (m)와 Z축 회전 (도)
    flaw: raw에 넣는 결함 (모듈 설명 참고). None이면 raw도 깨끗함.
    """

    name: str
    label: str
    category: str
    fragile: bool
    shape: str
    stand: bool
    position: tuple
    yaw_deg: float
    flaw: str | None
    color: tuple = FALLBACK_COLOR


_GLASS = {"category": "glass", "fragile": True}
_CAN = {"category": "can", "fragile": False}
_PLASTIC = {"category": "plastic", "fragile": False}
OBJECTS = (
    PileObject("green_bottle", "green glass bottle", **_GLASS, shape="bottle", stand=False,
               position=(-0.14, 0.02), yaw_deg=10.0, flaw="side_fuzz", color=GREEN_GLASS),
    PileObject("brown_bottle", "brown glass bottle", **_GLASS, shape="bottle", stand=True,
               position=(0.0, 0.15), yaw_deg=0.0, flaw="top_floaters", color=BROWN_GLASS),
    PileObject("glass_jar", "glass jar", **_GLASS, shape="jar", stand=True,
               position=(0.13, 0.05), yaw_deg=0.0, flaw="transparent", color=CLEAR_GLASS),
    PileObject("soup_can", "soup can", **_CAN, shape="005_tomato_soup_can.usd", stand=False,
               position=(0.02, -0.05), yaw_deg=15.0, flaw=None),
    PileObject("mustard_bottle", "mustard bottle", **_PLASTIC, shape="006_mustard_bottle.usd", stand=True,
               position=(0.15, -0.13), yaw_deg=30.0, flaw="top_floaters"),
    PileObject("meat_can", "potted meat can", **_CAN, shape="010_potted_meat_can.usd", stand=True,
               position=(-0.1, -0.16), yaw_deg=-20.0, flaw=None),
)  # fmt: skip

# 표면 가우시안 (m)
SPACING_M = 0.002
SURFACE_NOISE_M = 0.0008  # 표면 법선 방향으로 흔들어 실제 3DGS처럼 조금 거칠게 함
DISK_SCALE = 0.9  # 원판 반지름 = 간격 x 이 값
DISK_THICKNESS_M = 0.0003
SURFACE_OPACITY = 0.98
GLASS_OPACITY = 0.9
TRANSPARENT_OPACITY = 0.3  # 충돌체에 쓰는 불투명도 기준(splat_collider.DEFAULT_OPACITY_MIN)보다 낮음

# 집을 곳: 손끝 점(TCP)을 윗면에서 이만큼 아래에 두되 바닥에서 MIN_GRASP_TCP_M보다는 높게 둠
GRASP_DEPTH_M = 0.03
MIN_GRASP_TCP_M = 0.025
# 손가락이 닿는 높이 범위 (TCP 기준, 손가락 끝에서 손바닥까지). 이 범위에서 가장 넓은 폭을 물체 폭으로 봄.
GRIP_BAND_M = (-0.009, 0.038)
MAX_GRIP_WIDTH_M = 0.072  # 그리퍼가 다 벌리면 8cm이므로 여유를 둠
ROUND_RATIO = 0.8  # 단면의 좁은 쪽 분산이 넓은 쪽의 이 비율보다 크면 둥근 단면으로 봄

# raw 결함
TOP_CLUSTER_ABOVE_M = 0.03  # 덩어리 중심을 윗면에서 이만큼 위에 둠
TOP_CLUSTER_RADIUS_M = 0.025
TOP_CLUSTER_COUNT = 500
SIDE_FUZZ_GAP_M = (0.0015, 0.0045)  # 손가락이 닿는 면에서 떨어진 거리. 벌린 손가락 안쪽(가운데에서 4cm)에 닿지 않게 둠.
SIDE_FUZZ_HALF_LENGTH_M = 0.04
SIDE_FUZZ_BAND_M = (-0.009, 0.02)  # 보풀 높이 범위 (TCP 기준). 손가락 끝 패드가 닿는 높이임.
SIDE_FUZZ_COUNT = 300
FLOATER_SCALE_M = (0.0015, 0.005)
FLOATER_OPACITY = (0.55, 0.95)
FLOATER_DARKEN = 0.75

SH_C0 = 0.28209479177387814
PLY_FIELDS = (
    *("x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2", "opacity"),
    *("scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"),
)
# 자리 좌표(Z 위쪽)를 그대로 쓰는 보정값. ply는 Y 위쪽으로 씀.
ALIGNMENT = splat_target.Alignment(up="y_up", center_x=0.0, center_z=0.0, ground_y=0.0, heading_deg=0.0, scale=1.0)


def exists(project_root, site):
    return all(splat_target.is_group(project_root, site, v, NAME) for v in splat_target.VARIANTS)


def load_pile(folder):
    """물체 묶음 폴더의 pile.json (물체 이름 → 정보). 없으면 빈 dict."""
    path = os.path.join(folder, PILE_FILE)
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as f:
        return json.load(f)["objects"]


# --- 모양 만들기 ---


def _texture(mesh_prim):
    """메시에 연결된 재질의 색 텍스처 (H x W x 3, 0~1). 없으면 None."""
    material = UsdShade.MaterialBindingAPI(mesh_prim).ComputeBoundMaterial()[0]
    if not material:
        return None
    for prim in Usd.PrimRange(material.GetPrim()):
        shader = UsdShade.Shader(prim)
        texture = shader.GetInput(TEXTURE_INPUT) if shader else None
        path = texture.Get() if texture else None
        if not path or not path.resolvedPath:
            continue
        result, _version, content = omni.client.read_file(path.resolvedPath)
        if result != omni.client.Result.OK:
            raise RuntimeError(f"could not read texture {path.resolvedPath}: {result}")
        from PIL import Image

        image = Image.open(io.BytesIO(memoryview(content).tobytes())).convert("RGB")
        return np.asarray(image, dtype=np.float32) / 255.0
    return None


def _triangles(mesh, to_world):
    """(세 꼭짓점 위치 T x 3 x 3, 세 꼭짓점 UV T x 3 x 2 또는 None)."""
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
    points = points @ to_world[:3, :3].T + to_world[:3, 3]
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
    st = UsdGeom.PrimvarsAPI(mesh.GetPrim()).GetPrimvar("st")
    uv = np.asarray(st.ComputeFlattened(), dtype=np.float64) if st else None
    face_varying = st is not None and st.GetInterpolation() == UsdGeom.Tokens.faceVarying

    corners = []  # (얼굴-꼭짓점 번호 3개)
    start = 0
    for count in counts:
        corners.extend((start, start + k, start + k + 1) for k in range(1, count - 1))
        start += count
    corners = np.asarray(corners)
    tri_points = points[indices[corners]]
    if uv is None:
        return tri_points, None
    return tri_points, uv[corners] if face_varying else uv[indices[corners]]


def read_asset(file_name):
    """YCB 에셋의 메시 삼각형들 (m, 에셋 좌표 그대로). 부분 목록 [(삼각형, UV, 텍스처, 유리인지)]."""
    from isaacsim.storage.native import get_assets_root_path

    root = get_assets_root_path()
    if not root:
        raise RuntimeError("Isaac Sim assets root not found (check the network or the assets setting)")
    url = root + YCB + file_name
    stage = Usd.Stage.Open(url)
    if stage is None:
        raise RuntimeError(f"could not open {url}")
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    parts = []
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        to_world = np.array(cache.GetLocalToWorldTransform(prim)).T
        to_world[:3, :] *= meters
        tri_points, tri_uv = _triangles(UsdGeom.Mesh(prim), to_world)
        parts.append((tri_points, tri_uv, _texture(prim), False))
    if not parts:
        raise RuntimeError(f"no meshes in {url}")
    return parts


def lathe(profile, color, glass):
    """단면을 Z축 둘레로 돌린 표면. 부분 하나 (삼각형, UV, 1 x 1 색 텍스처, 유리인지)."""
    angles = np.linspace(0.0, 2 * math.pi, LATHE_SEGMENTS + 1)
    rings = np.array([[(r * math.cos(a), r * math.sin(a), z) for a in angles] for r, z in profile])
    triangles = []
    for i in range(len(profile) - 1):
        for k in range(LATHE_SEGMENTS):
            a, b, c, d = rings[i, k], rings[i, k + 1], rings[i + 1, k + 1], rings[i + 1, k]
            triangles.extend(((a, b, c), (a, c, d)))
    tri_points = np.asarray(triangles)
    # 반지름이 0인 꼭짓점이 겹친 납작한 삼각형은 넓이가 0이라 뿌릴 때 저절로 빠짐
    return tri_points, np.zeros((len(tri_points), 3, 2)), np.asarray(color, dtype=np.float32).reshape(1, 1, 3), glass


def _rotation_x(deg):
    a = math.radians(deg)
    return np.array(((1.0, 0.0, 0.0), (0.0, math.cos(a), -math.sin(a)), (0.0, math.sin(a), math.cos(a))))


def _rotation_z(deg):
    a = math.radians(deg)
    return np.array(((math.cos(a), -math.sin(a), 0.0), (math.sin(a), math.cos(a), 0.0), (0.0, 0.0, 1.0)))


def object_parts(obj):
    """물체를 더미 좌표에 놓은 부분 목록. 세우거나 눕힌 뒤 바닥 가운데를 원점에 맞추고, 돌리고 옮김."""
    lathe_shape = obj.shape in ("bottle", "jar")
    if obj.shape == "bottle":
        parts = [lathe(BOTTLE_PROFILE, obj.color, True)]
    elif obj.shape == "jar":
        parts = [lathe(JAR_PROFILE, obj.color, True), lathe(JAR_LABEL_PROFILE, LABEL_COLOR, False)]
    else:
        parts = read_asset(obj.shape)
    # YCB 에셋은 눕혀 있고 회전체는 서 있음. 둘 다 X축으로 90도 돌려 세우거나 눕힘.
    if obj.stand != lathe_shape:
        turn = _rotation_x(90.0)
        parts = [(p @ turn.T, uv, tex, glass) for p, uv, tex, glass in parts]
    everything = np.concatenate([p.reshape(-1, 3) for p, *_rest in parts])
    lo, hi = everything.min(axis=0), everything.max(axis=0)
    offset = np.array(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]))
    yaw = _rotation_z(obj.yaw_deg)
    move = np.array((*obj.position, 0.0))
    return [((p - offset) @ yaw.T + move, uv, tex, glass) for p, uv, tex, glass in parts]


# --- 가우시안 만들기 ---


def _quat_z_to(normals):
    """로컬 Z축을 normals 방향으로 돌리는 쿼터니언 (w, x, y, z)."""
    z = np.array((0.0, 0.0, 1.0))
    axis = np.cross(z, normals)
    w = 1.0 + normals @ z
    q = np.column_stack((w, axis))
    flipped = w < 1e-6  # 정반대 방향이면 X축으로 180도
    q[flipped] = (0.0, 1.0, 0.0, 0.0)
    return q / np.linalg.norm(q, axis=1, keepdims=True)


def sample_part(tri_points, tri_uv, texture, rng):
    """표면에 고르게 뿌린 가우시안. (위치, 법선, 색) 배열."""
    a, b, c = tri_points[:, 0], tri_points[:, 1], tri_points[:, 2]
    cross = np.cross(b - a, c - a)
    areas = 0.5 * np.linalg.norm(cross, axis=1)
    count = int(areas.sum() / SPACING_M**2)
    if count == 0:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3))
    tri = rng.choice(len(areas), size=count, p=areas / areas.sum())
    r1, r2 = np.sqrt(rng.random(count)), rng.random(count)
    w = np.column_stack((1 - r1, r1 * (1 - r2), r1 * r2))
    normal = cross[tri] / np.maximum(np.linalg.norm(cross[tri], axis=1, keepdims=True), 1e-12)
    point = np.einsum("nk,nkd->nd", w, tri_points[tri])
    point += normal * rng.normal(0.0, SURFACE_NOISE_M, (count, 1))
    if texture is not None and tri_uv is not None:
        uv = np.einsum("nk,nkd->nd", w, tri_uv[tri])
        h, wd = texture.shape[:2]
        col = np.clip((uv[:, 0] % 1.0) * wd, 0, wd - 1).astype(int)
        row = np.clip((1.0 - uv[:, 1] % 1.0) * h, 0, h - 1).astype(int)
        color = texture[row, col]
    else:
        color = np.tile(FALLBACK_COLOR, (count, 1))
    return point, normal, color


def sample_object(parts, rng, transparent):
    """물체 표면 가우시안 (ply에 쓸 배열 dict). transparent면 유리 부분을 거의 투명하게 둠."""
    sets = []
    for tri_points, tri_uv, texture, glass in parts:
        positions, normals, colors = sample_part(tri_points, tri_uv, texture, rng)
        opacity = (TRANSPARENT_OPACITY if transparent else GLASS_OPACITY) if glass else SURFACE_OPACITY
        sets.append((positions, normals, colors, np.full(len(positions), opacity)))
    positions, normals, colors, opacities = (np.concatenate(column) for column in zip(*sets, strict=True))
    disk = SPACING_M * DISK_SCALE
    return {
        "positions": positions,
        "normals": normals,
        "colors": colors,
        "scales": np.tile((disk, disk, DISK_THICKNESS_M), (len(positions), 1)),
        # Isaac Sim의 3DGS 렌더러는 납작한 가우시안을 로컬 -Z 쪽에서만 그리므로, 로컬 Z를 표면 안쪽으로 향하게 함.
        # 바깥으로 두면 앞면은 안 보이고 반대쪽 면의 안쪽이 비쳐 보임.
        "rotations": _quat_z_to(-normals),
        "opacities": opacities,
    }


def grasp_of(positions):
    """표면 점으로 집을 곳을 정함. (TCP 위치 x, y, z, 손 Z축 회전 도, 손가락 사이 폭 m, 손가락 방향 단위 벡터).

    손가락은 손이 안 돌았을 때 Y축으로 벌어지므로, 손가락이 닿는 높이에서 단면이 가장 좁은 방향으로 손을 돌림.
    """
    top = positions[:, 2].max()
    z = max(top - GRASP_DEPTH_M, MIN_GRASP_TCP_M)
    band = positions[(positions[:, 2] > z + GRIP_BAND_M[0]) & (positions[:, 2] < z + GRIP_BAND_M[1]), :2]
    center = band.mean(axis=0)
    w, v = np.linalg.eigh(np.cov((band - center).T))
    minor, major = v[:, int(np.argmin(w))], v[:, int(np.argmax(w))]
    if w.min() > ROUND_RATIO * w.max():
        # 둥근 단면은 가장 좁은 방향이 아무렇게나 나오므로 손을 돌리지 않음
        minor, major = np.array((0.0, 1.0)), np.array((1.0, 0.0))
    along_minor, along_major = (band - center) @ minor, (band - center) @ major
    width = float(along_minor.max() - along_minor.min())
    middle = center + minor * (along_minor.max() + along_minor.min()) / 2
    middle += major * (along_major.max() + along_major.min()) / 2
    yaw = math.degrees(math.atan2(-minor[0], minor[1]))
    yaw = (yaw + 90.0) % 180.0 - 90.0  # 손가락은 양쪽이 같으므로 -90~90도로 맞춤
    return (float(middle[0]), float(middle[1]), float(z)), yaw, width, minor, major


def flaw_floaters(obj, positions, colors, grasp, rng):
    """raw에 더할 floater. (위치, 색, 크기 m, 불투명도) 배열. 결함이 없으면 None."""
    (x, y, z), _yaw, width, minor, major = grasp
    if obj.flaw == "top_floaters":
        direction = rng.normal(size=(TOP_CLUSTER_COUNT, 3))
        direction /= np.linalg.norm(direction, axis=1, keepdims=True)
        center = np.array((x, y, positions[:, 2].max() + TOP_CLUSTER_ABOVE_M))
        points = center + direction * TOP_CLUSTER_RADIUS_M * rng.random((TOP_CLUSTER_COUNT, 1)) ** (1 / 3)
    elif obj.flaw == "side_fuzz":
        sides = []
        for sign in (1.0, -1.0):
            gap = width / 2 + rng.uniform(*SIDE_FUZZ_GAP_M, SIDE_FUZZ_COUNT)
            along = rng.uniform(-SIDE_FUZZ_HALF_LENGTH_M, SIDE_FUZZ_HALF_LENGTH_M, SIDE_FUZZ_COUNT)
            xy = np.array((x, y)) + np.outer(sign * gap, minor) + np.outer(along, major)
            height = rng.uniform(z + SIDE_FUZZ_BAND_M[0], z + SIDE_FUZZ_BAND_M[1], SIDE_FUZZ_COUNT)
            sides.append(np.column_stack((xy, height)))
        points = np.concatenate(sides)
    else:
        return None
    count = len(points)
    return (
        points,
        colors[rng.integers(len(colors), size=count)] * FLOATER_DARKEN,
        rng.uniform(*FLOATER_SCALE_M, size=count),
        rng.uniform(*FLOATER_OPACITY, size=count),
    )


def with_floaters(arrays, floaters):
    if floaters is None:
        return arrays
    positions, colors, scales, opacities = floaters
    count = len(positions)
    extra = {
        "positions": positions,
        "normals": np.tile((0.0, 0.0, 1.0), (count, 1)),
        "colors": colors,
        "scales": np.repeat(scales[:, None], 3, axis=1),
        "rotations": np.tile((1.0, 0.0, 0.0, 0.0), (count, 1)),
        "opacities": opacities,
    }
    return {key: np.concatenate((arrays[key], extra[key])) for key in arrays}


def _logit(p):
    p = np.clip(p, 1e-4, 1 - 1e-4)
    return np.log(p / (1 - p))


def _to_ply_axes(v):
    """자리 좌표(Z 위쪽)를 ply 좌표(Y 위쪽)로 바꿈. 보정값 y_up이 X축으로 +90도 돌려 되돌림."""
    return np.column_stack((v[:, 0], v[:, 2], -v[:, 1]))


def write_ply(path, positions, normals, colors, scales, rotations, opacities):
    """표준 3DGS ply (이진). 자리 좌표로 받은 값을 ply 좌표로 바꿔 씀."""
    count = len(positions)
    data = np.zeros(count, dtype=[(name, "<f4") for name in PLY_FIELDS])
    p, n = _to_ply_axes(positions), _to_ply_axes(normals)
    # 쿼터니언도 같은 축 변환을 적용함 (X축 -90도 회전을 앞에 곱함)
    half = np.sqrt(0.5)
    rx = np.array((half, -half, 0.0, 0.0))
    w0, x0, y0, z0 = rx
    w1, x1, y1, z1 = rotations.T
    rot = np.column_stack(
        (
            w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1,
            w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1,
            w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1,
            w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1,
        )
    )
    for i, axis in enumerate("xyz"):
        data[axis] = p[:, i]
        data[f"n{axis}"] = n[:, i]
        data[f"scale_{i}"] = np.log(scales[:, i])
    for i in range(3):
        data[f"f_dc_{i}"] = (colors[:, i] - 0.5) / SH_C0
    for i in range(4):
        data[f"rot_{i}"] = rot[:, i]
    data["opacity"] = _logit(opacities)
    header = "ply\nformat binary_little_endian 1.0\nelement vertex {}\n{}end_header\n".format(
        count, "".join(f"property float {name}\n" for name in PLY_FIELDS)
    )
    temp = path + ".tmp"
    with open(temp, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(data.tobytes())
    os.replace(temp, path)


def generate(project_root, site):
    """raw와 edited 더미를 만들고 만든 폴더 수를 돌려줌.

    이미 있는 폴더는 그대로 둠 (불러와 있는 파일을 덮어쓰지 않기 위함).
    """
    rng = np.random.default_rng(SEED)
    plys = {variant: {} for variant in splat_target.VARIANTS}
    pile = {}
    for obj in OBJECTS:
        parts = object_parts(obj)
        edited = sample_object(parts, rng, transparent=False)
        grasp = grasp_of(edited["positions"])
        position, yaw, width = grasp[:3]
        if width > MAX_GRIP_WIDTH_M:
            raise RuntimeError(f"{obj.name} is {width * 100:.1f} cm wide where the gripper holds it (too wide)")
        raw = sample_object(parts, rng, transparent=obj.flaw == "transparent")
        plys["edited"][obj.name] = edited
        plys["raw"][obj.name] = with_floaters(
            raw, flaw_floaters(obj, edited["positions"], edited["colors"], grasp, rng)
        )
        pile[obj.name] = {
            "label": obj.label,
            "category": obj.category,
            "fragile": obj.fragile,
            "grasp": [round(v, 4) for v in position],
            "yaw_deg": round(yaw, 1),
            "width_m": round(width, 4),
        }
    written = 0
    for variant, objects in plys.items():
        folder = os.path.join(splat_target.variant_dir(project_root, site, variant), NAME)
        if os.path.exists(folder):
            continue
        # 다 쓴 뒤에 폴더 이름을 바꿔서, 쓰다 만 묶음이 목록에 보이지 않게 함
        temp = folder + ".writing"
        os.makedirs(temp, exist_ok=True)
        for name, arrays in objects.items():
            write_ply(os.path.join(temp, name + ".ply"), **arrays)
        with open(os.path.join(temp, PILE_FILE), "w", encoding="utf-8") as f:
            json.dump({"objects": pile}, f, indent=2)
        os.replace(temp, folder)
        splat_target.save_alignment(splat_target.asset_files(project_root, site, variant, NAME)[2], ALIGNMENT)
        written += 1
    return written
