"""Isaac Sim 샘플 에셋의 표면에서 3DGS .ply를 만듦 (실제 촬영한 3DGS가 준비되기 전에 시연 흐름을 돌려 보기 위함).

메시 표면에 텍스처 색을 입힌 납작한 가우시안을 고르게 뿌림.
- edited: 표면 가우시안만 있음. EVOVA로 잡티를 지운 결과에 해당함.
- raw: 같은 표면에 실제 3DGS에서 흔한 floater(윗면 위에 뜬 덩어리, 옆면에 낀 보풀, 둘레에 흩어진 점)를 더함.
  충돌체를 만들면 floater가 물체를 부풀려서, 물체를 집으려고 내려가던 손이 물체에 닿기 전에 허공에서 막힘.

두 파일은 같은 이름으로 <data>/raw/, <data>/edited/에 쓰고, 자리 좌표에 바로 맞도록 보정 파일(.align.json)도 같이 씀.
"""

import io
import os

import numpy as np
import omni.client
from pxr import Usd, UsdGeom, UsdShade

from . import splat_target

NAME = "sample_sugar_box"
LABEL = "Isaac sugar box"
ASSET = "/Isaac/Props/YCB/Axis_Aligned/004_sugar_box.usd"
# 에셋은 눕혀 있어서 X축으로 돌려 세움 (바닥 9.3 x 4.5cm, 높이 17.6cm). 그리퍼는 4.5cm 쪽(Y)을 집음.
ASSET_ROTATE_X_DEG = 90.0
TEXTURE_INPUT = "diffuse_texture"
FALLBACK_COLOR = (0.6, 0.6, 0.6)
SEED = 7

# 표면 가우시안 (m)
SPACING_M = 0.002
SURFACE_NOISE_M = 0.0008  # 표면 법선 방향으로 흔들어 실제 3DGS처럼 조금 거칠게 함
DISK_SCALE = 0.9  # 원판 반지름 = 간격 x 이 값
DISK_THICKNESS_M = 0.0003
SURFACE_OPACITY = 0.98

# raw에만 넣는 floater. 덩어리는 (물체 윗면 중심 기준 위치, 반지름, 개수). 손이 내려오는 윗면 가운데 위에 둠.
FLOATER_CLUSTERS = (((0.0, 0.0, 0.03), 0.025, 500),)
# 옆면(±Y, 손가락이 내려가는 쪽)에 낀 보풀: 면에서 떨어진 거리 범위, 한 면의 개수, 물체 높이에 대한 시작 높이 비율
SIDE_FUZZ_GAP_M = (0.004, 0.03)
SIDE_FUZZ_COUNT = 400
SIDE_FUZZ_FROM = 0.45
# 물체 둘레에 흩어진 floater: 물체 상자를 이만큼 넓힌 범위 안, 표면에서 STRAY_GAP_M보다 먼 곳
STRAY_COUNT = 250
STRAY_MARGIN_M = 0.1
STRAY_GAP_M = 0.02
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


def asset_url():
    from isaacsim.storage.native import get_assets_root_path

    root = get_assets_root_path()
    if not root:
        raise RuntimeError("Isaac Sim assets root not found (check the network or the assets setting)")
    return root + ASSET


def exists(project_root, site):
    return all(os.path.exists(splat_target.asset_files(project_root, site, v, NAME)[0]) for v in splat_target.VARIANTS)


# --- 에셋 읽기 ---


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


def read_surface(url):
    """에셋의 모든 메시 삼각형을 자리 좌표(물체 바닥 가운데가 원점, m)로 읽음. (삼각형 목록, 텍스처) 묶음의 목록."""
    stage = Usd.Stage.Open(url)
    if stage is None:
        raise RuntimeError(f"could not open {url}")
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    angle = np.radians(ASSET_ROTATE_X_DEG)
    rotate = np.eye(4)
    rotate[1:3, 1:3] = ((np.cos(angle), -np.sin(angle)), (np.sin(angle), np.cos(angle)))
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    parts = []
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        to_world = np.array(cache.GetLocalToWorldTransform(prim)).T
        to_world[:3, :] *= meters
        to_world = rotate @ to_world
        tri_points, tri_uv = _triangles(UsdGeom.Mesh(prim), to_world)
        parts.append((tri_points, tri_uv, _texture(prim)))
    if not parts:
        raise RuntimeError(f"no meshes in {url}")
    everything = np.concatenate([p[0].reshape(-1, 3) for p in parts])
    lo, hi = everything.min(axis=0), everything.max(axis=0)
    offset = np.array(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]))
    return [(p[0] - offset, p[1], p[2]) for p in parts], hi - lo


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


def sample_surface(parts, rng):
    """표면에 고르게 뿌린 가우시안. (위치, 법선, 색) 배열."""
    positions, normals, colors = [], [], []
    for tri_points, tri_uv, texture in parts:
        a, b, c = tri_points[:, 0], tri_points[:, 1], tri_points[:, 2]
        cross = np.cross(b - a, c - a)
        areas = 0.5 * np.linalg.norm(cross, axis=1)
        count = int(areas.sum() / SPACING_M**2)
        if count == 0:
            continue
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
        positions.append(point)
        normals.append(normal)
        colors.append(color)
    return np.concatenate(positions), np.concatenate(normals), np.concatenate(colors)


def sample_floaters(size, surface_colors, rng):
    """raw에만 넣는 floater. (위치, 색, 크기 m, 불투명도) 배열."""
    top = np.array((0.0, 0.0, size[2]))
    points = []
    for center, radius, count in FLOATER_CLUSTERS:
        direction = rng.normal(size=(count, 3))
        direction /= np.linalg.norm(direction, axis=1, keepdims=True)
        points.append(top + center + direction * radius * rng.random((count, 1)) ** (1 / 3))
    half = size / 2
    for sign in (1.0, -1.0):
        fuzz = np.column_stack(
            (
                rng.uniform(-half[0], half[0], SIDE_FUZZ_COUNT),
                sign * (half[1] + rng.uniform(*SIDE_FUZZ_GAP_M, SIDE_FUZZ_COUNT)),
                rng.uniform(size[2] * SIDE_FUZZ_FROM, size[2], SIDE_FUZZ_COUNT),
            )
        )
        points.append(fuzz)
    lo = (-half[0] - STRAY_MARGIN_M, -half[1] - STRAY_MARGIN_M, 0.0)
    hi = (half[0] + STRAY_MARGIN_M, half[1] + STRAY_MARGIN_M, size[2] + STRAY_MARGIN_M)
    stray = []
    while len(stray) < STRAY_COUNT:
        p = rng.uniform(lo, hi)
        outside = np.maximum(np.abs(p[:2]) - half[:2], 0.0)
        gap = np.linalg.norm(np.append(outside, max(p[2] - size[2], 0.0)))
        if gap > STRAY_GAP_M:
            stray.append(p)
    points.append(np.asarray(stray))
    positions = np.concatenate(points)
    count = len(positions)
    colors = surface_colors[rng.integers(len(surface_colors), size=count)] * FLOATER_DARKEN
    scales = rng.uniform(*FLOATER_SCALE_M, size=count)
    opacities = rng.uniform(*FLOATER_OPACITY, size=count)
    return positions, colors, scales, opacities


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
    """raw와 edited ply를 만듦. 이미 있으면 그대로 둠 (불러와 있는 파일을 덮어쓰지 않기 위함). 만든 개수를 돌려줌."""
    rng = np.random.default_rng(SEED)
    parts, size = read_surface(asset_url())
    positions, normals, colors = sample_surface(parts, rng)
    count = len(positions)
    disk = SPACING_M * DISK_SCALE
    surface = {
        "positions": positions,
        "normals": normals,
        "colors": colors,
        "scales": np.tile((disk, disk, DISK_THICKNESS_M), (count, 1)),
        # Isaac Sim의 3DGS 렌더러는 납작한 가우시안을 로컬 -Z 쪽에서만 그리므로, 로컬 Z를 표면 안쪽으로 향하게 함.
        # 바깥으로 두면 앞면은 안 보이고 반대쪽 면의 안쪽이 비쳐 보임.
        "rotations": _quat_z_to(-normals),
        "opacities": np.full(count, SURFACE_OPACITY),
    }
    f_pos, f_col, f_scale, f_opacity = sample_floaters(size, colors, rng)
    f_count = len(f_pos)
    floaters = {
        "positions": f_pos,
        "normals": np.tile((0.0, 0.0, 1.0), (f_count, 1)),
        "colors": f_col,
        "scales": np.repeat(f_scale[:, None], 3, axis=1),
        "rotations": np.tile((1.0, 0.0, 0.0, 0.0), (f_count, 1)),
        "opacities": f_opacity,
    }
    sets = {
        "edited": surface,
        "raw": {key: np.concatenate((surface[key], floaters[key])) for key in surface},
    }
    written = 0
    for variant, arrays in sets.items():
        ply_path, _usdc, align_file = splat_target.asset_files(project_root, site, variant, NAME)
        if os.path.exists(ply_path):
            continue
        os.makedirs(os.path.dirname(ply_path), exist_ok=True)
        write_ply(ply_path, **arrays)
        splat_target.save_alignment(align_file, ALIGNMENT)
        written += 1
    return written
