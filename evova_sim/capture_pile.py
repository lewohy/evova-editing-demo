"""따로 찍은 물체 3DGS ply들을 실제 크기로 맞추고 세워서 한 더미(물체 묶음)로 모음.

물체 묶음은 모든 ply가 한 좌표계에 있어야 하지만(splat_target 참고), 물체를 하나씩 찍은 ply는 단위와 방향이 제각각임.
그래서 물체마다 위쪽 방향, 가장 긴 쪽의 실제 길이, 더미 안 자리를 정하고 가우시안을 옮겨 새 ply로 씀.
위치와 함께 가우시안의 회전(쿼터니언), 크기, 보는 방향에 따른 색(SH 계수)도 같이 돌림.
깨끗한 원본 ply(edited)는 <data>/edited/에, EVOVA에서 같은 원본에 잡티를 더한 ply(raw)는 <data>/raw/에 같은 이름으로 둠.
배치는 늘 깨끗한 원본으로 정하고 raw에도 같은 배치를 씀 (잡티가 있는 ply로 따로 정하면 raw와 edited 자리가 어긋남).
raw 원본이 없으면 raw는 edited와 같음. 결과는 raw/와 edited/의 <NAME>/ 폴더에 씀 (sample_splat과 같은 좌표 보정값을 씀).
"""

import json
import os
from dataclasses import dataclass

import numpy as np

from . import grasp, sample_splat, splat_collider, splat_target

NAME = "captured_pile"
LABEL = "captured pile"

# 크기와 방향을 잴 때 쓰는 가우시안의 최소 불투명도와, 끝의 잡티를 빼고 잴 백분위
SHAPE_OPACITY_MIN = 0.3
EXTENT_PERCENTILES = (0.5, 99.5)
# SH 회전 행렬을 구할 때 쓰는 방향 수와 시드
SH_SAMPLE_DIRECTIONS = 64
SH_SEED = 0
SH_C0 = 0.28209479177387814
# 3DGS가 SH 계수에 곱하는 상수 (차수 1~3)
SH_C1 = 0.4886025119029199
SH_C2 = (1.0925484305920792, -1.0925484305920792, 0.31539156525252005, -1.0925484305920792, 0.5462742152960396)
SH_C3 = (
    -0.5900435899266435,
    2.890611442640554,
    -0.4570457994644658,
    0.3731763325901154,
    -0.4570457994644658,
    1.445305721320277,
    -0.5900435899266435,
)


@dataclass(frozen=True)
class CapturedObject:
    """더미 속 물체 하나.

    source: <data>/raw/에 있는 원본 ply 이름 (확장자 없이)
    up: 원본 좌표에서 물체의 위쪽 방향. "thinnest"면 가장 얇은 방향을 위로 둠 (눕혀 놓는 물체).
    length_m: 가장 긴 쪽의 실제 길이
    position, yaw_deg: 더미 가운데 기준 바닥 위치 (m)와 Z축 회전 (도). 회전 0이면 가장 긴 수평 방향이 +X임.
    collider: pile.json에 쓰는 물체별 충돌체 설정 (splat_target.COLLIDER_KEYS). 없으면 장면 기본값을 씀.
    """

    name: str
    label: str
    category: str
    fragile: bool
    source: str
    up: tuple | str
    length_m: float
    position: tuple
    yaw_deg: float
    collider: tuple = ()


# 키가 큰 물체(부츠, 페트병)는 로봇에서 먼 쪽(+X)에 두어, 다른 물체를 집는 손과 팔뚝이 지나는 자리를 비움.
# 부츠는 쥐는 입구 쪽이 얇아서, alpha가 크면 점 사이 오목한 곳을 덮어 충돌체가 실제보다 1cm 넘게 두꺼워짐.
# 페트병은 비쳐서 불투명도 0.5 이상인 가우시안이 거의 없으므로 기준을 낮춤.
# 두 값은 edited(지금 ply)에서 충돌체로 정한 쥐는 폭이 실제 표면 폭과 4mm 안으로 맞는 값임.
OBJECTS = (
    CapturedObject("boot", "boot", "textile", False, "Footwear_02", up=(0.0, -1.0, 0.0), length_m=0.28,
                   position=(0.1, 0.1), yaw_deg=0.0, collider=(("alpha_m", 0.02),)),
    CapturedObject("glove", "winter glove", "textile", False, "Glove_02_winter", up="thinnest", length_m=0.26,
                   position=(-0.1, -0.08), yaw_deg=0.0),
    CapturedObject("tea_bottle", "tea bottle", "plastic", False, "tea", up=(0.0, -1.0, 0.0), length_m=0.21,
                   position=(0.15, -0.12), yaw_deg=0.0, collider=(("opacity_min", 0.1),)),
)  # fmt: skip


def exists(project_root, site):
    return all(splat_target.is_group(project_root, site, v, NAME) for v in splat_target.VARIANTS)


def sources_ready(project_root, site):
    """깨끗한 원본 ply가 모두 edited/에 있는지."""
    folder = splat_target.variant_dir(project_root, site, "edited")
    return all(os.path.exists(os.path.join(folder, obj.source + ".ply")) for obj in OBJECTS)


# --- 회전 ---


def _rotation_between(a, b):
    """단위 벡터 a를 b로 돌리는 회전 행렬 (로드리게스 공식)."""
    a = np.asarray(a, dtype=np.float64) / np.linalg.norm(a)
    b = np.asarray(b, dtype=np.float64) / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        if c > 0:
            return np.eye(3)
        # 정반대면 a에 수직인 아무 축으로 180도 돌림
        axis = np.cross(a, (1.0, 0.0, 0.0) if abs(a[0]) < 0.9 else (0.0, 1.0, 0.0))
        axis /= np.linalg.norm(axis)
        return 2.0 * np.outer(axis, axis) - np.eye(3)
    k = np.array(((0.0, -v[2], v[1]), (v[2], 0.0, -v[0]), (-v[1], v[0], 0.0)))
    return np.eye(3) + k + k @ k / (1.0 + c)


def _rotation_z(degrees):
    t = np.radians(degrees)
    return np.array(((np.cos(t), -np.sin(t), 0.0), (np.sin(t), np.cos(t), 0.0), (0.0, 0.0, 1.0)))


def _quaternion(m):
    """회전 행렬의 쿼터니언 (w, x, y, z)."""
    trace = np.trace(m)
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        return np.array((s / 4, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s))
    i = int(np.argmax(np.diag(m)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k]) * 2
    q = np.zeros(4)
    q[0] = (m[k, j] - m[j, k]) / s
    q[1 + i] = s / 4
    q[1 + j] = (m[j, i] + m[i, j]) / s
    q[1 + k] = (m[k, i] + m[i, k]) / s
    return q


def _multiply_quaternions(a, b):
    """a ⊗ b. a는 (4,), b는 (N, 4)."""
    w0, x0, y0, z0 = a
    w1, x1, y1, z1 = b.T
    return np.column_stack(
        (
            w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1,
            w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1,
            w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1,
            w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1,
        )
    )


def _sh_bands(d):
    """방향들(N x 3)에서 계산한 3DGS의 SH 기저값. 차수 1~3 각각 (N, 2l+1)."""
    x, y, z = d[:, 0], d[:, 1], d[:, 2]
    xx, yy, zz = x * x, y * y, z * z
    band1 = np.column_stack((-SH_C1 * y, SH_C1 * z, -SH_C1 * x))
    band2 = np.column_stack(
        (
            SH_C2[0] * x * y,
            SH_C2[1] * y * z,
            SH_C2[2] * (2 * zz - xx - yy),
            SH_C2[3] * x * z,
            SH_C2[4] * (xx - yy),
        )
    )
    band3 = np.column_stack(
        (
            SH_C3[0] * y * (3 * xx - yy),
            SH_C3[1] * x * y * z,
            SH_C3[2] * y * (4 * zz - xx - yy),
            SH_C3[3] * z * (2 * zz - 3 * xx - 3 * yy),
            SH_C3[4] * x * (4 * zz - xx - yy),
            SH_C3[5] * z * (xx - yy),
            SH_C3[6] * x * (xx - 3 * yy),
        )
    )
    return band1, band2, band3


def _sh_rotations(m):
    """가우시안을 m으로 돌릴 때 차수별 SH 계수에 곱할 행렬들.

    돌린 뒤 방향 d'에서 보이는 색이 돌리기 전 방향 mᵀd'의 색과 같아야 함.
    여러 방향에서 두 기저값을 구해 최소제곱으로 행렬을 구함.
    """
    rng = np.random.default_rng(SH_SEED)
    d = rng.normal(size=(SH_SAMPLE_DIRECTIONS, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    before, after = _sh_bands(d), _sh_bands(d @ m)
    return [np.linalg.lstsq(b, a, rcond=None)[0] for b, a in zip(before, after, strict=True)]


def _rotate_sh(rest, m):
    """f_rest (N x 3K, 채널 순서로 계수 K개씩)를 m으로 돌림."""
    per_channel = rest.shape[1] // 3
    if per_channel == 0:
        return rest
    coeffs = rest.reshape(len(rest), 3, per_channel).astype(np.float64)
    start = 0
    for matrix in _sh_rotations(m):
        size = len(matrix)
        if start + size > per_channel:
            break
        coeffs[:, :, start : start + size] = coeffs[:, :, start : start + size] @ matrix.T
        start += size
    return coeffs.reshape(len(rest), -1)


# --- 배치 ---


def _up_vector(positions, up):
    if up != "thinnest":
        return np.asarray(up, dtype=np.float64)
    centered = positions - positions.mean(axis=0)
    w, v = np.linalg.eigh(np.cov(centered.T))
    return v[:, int(np.argmin(w))]


def placement(positions, opacities, obj):
    """원본 좌표를 자리 좌표(Z 위쪽, 바닥 0)로 옮기는 (회전, 배율, 이동). 자리 = 배율 x 회전 @ 원본 + 이동."""
    shape = positions[opacities >= SHAPE_OPACITY_MIN]
    if len(shape) < 100:
        shape = positions
    rotation = _rotation_between(_up_vector(shape, obj.up), (0.0, 0.0, 1.0))
    xy = (shape @ rotation.T)[:, :2]
    w, v = np.linalg.eigh(np.cov((xy - xy.mean(axis=0)).T))
    major = v[:, int(np.argmax(w))]
    heading = float(np.degrees(np.arctan2(major[1], major[0])))
    rotation = _rotation_z(obj.yaw_deg - heading) @ rotation
    turned = shape @ rotation.T
    lo, hi = (np.percentile(turned, p, axis=0) for p in EXTENT_PERCENTILES)
    scale = obj.length_m / float((hi - lo).max())
    anchor = np.array(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]))
    offset = np.array((obj.position[0], obj.position[1], 0.0)) - scale * anchor
    return rotation, scale, offset


def _to_ply_matrix():
    """자리 좌표(Z 위쪽)를 ply 좌표(Y 위쪽)로 바꾸는 회전 (sample_splat._to_ply_axes와 같음)."""
    return np.array(((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)))


def placement_of(vertices, obj):
    """깨끗한 원본 ply 정점으로 정한 배치 (회전, 배율, 이동)."""
    positions = np.column_stack([vertices[a] for a in "xyz"]).astype(np.float64)
    opacities = 1.0 / (1.0 + np.exp(-splat_target.opacity_logits(vertices)))
    return placement(positions, opacities, obj)


def transform_object(vertices, obj, place=None):
    """원본 ply 정점을 자리에 놓은 표준 3DGS ply 정점과, 자리 좌표의 집을 곳 계산용 점을 돌려줌.

    place는 placement_of로 깨끗한 원본에서 구한 배치. 잡티를 더한 원본도 같은 배치로 놓아야 edited와 겹침.
    없으면 vertices로 구함.
    """
    names = vertices.dtype.names
    positions = np.column_stack([vertices[a] for a in "xyz"]).astype(np.float64)
    logits = splat_target.opacity_logits(vertices)
    opacities = 1.0 / (1.0 + np.exp(-logits))
    rotation, scale, offset = place or placement(positions, opacities, obj)
    placed = scale * positions @ rotation.T + offset
    to_ply = _to_ply_matrix()
    total = to_ply @ rotation

    rest_names = sorted((n for n in names if n.startswith("f_rest_")), key=lambda n: int(n[len("f_rest_") :]))
    fields = [*("x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2"), *rest_names, "opacity"]
    fields += [*("scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3")]
    out = np.zeros(len(vertices), dtype=[(n, "<f4") for n in fields])
    ply_positions = placed @ to_ply.T
    for i, axis in enumerate("xyz"):
        out[axis] = ply_positions[:, i]
    for i in range(3):
        out[f"f_dc_{i}"] = vertices[f"f_dc_{i}"]
        out[f"scale_{i}"] = vertices[f"scale_{i}"] + np.log(scale)
    if rest_names:
        rest = np.column_stack([vertices[n] for n in rest_names])
        for n, column in zip(rest_names, _rotate_sh(rest, total).T, strict=True):
            out[n] = column
    out["opacity"] = logits
    q = np.column_stack([vertices[f"rot_{i}"] for i in range(4)]).astype(np.float64)
    q /= np.maximum(np.linalg.norm(q, axis=1, keepdims=True), 1e-12)
    q = _multiply_quaternions(_quaternion(total), q)
    for i in range(4):
        out[f"rot_{i}"] = q[:, i]
    surface = placed[opacities >= dict(obj.collider).get("opacity_min", splat_collider.DEFAULT_OPACITY_MIN)]
    return out, surface


def write_ply(path, vertices):
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(vertices)}\n"
        + "".join(f"property float {n}\n" for n in vertices.dtype.names)
        + "end_header\n"
    )
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(vertices.tobytes())


def pile_info():
    """pile.json에 쓰는 물체 정보 (물체 이름 → 정보)."""
    pile = {}
    for obj in OBJECTS:
        pile[obj.name] = {"label": obj.label, "category": obj.category, "fragile": obj.fragile}
        if obj.collider:
            pile[obj.name]["collider"] = dict(obj.collider)
    return pile


def _write_pile_info(folder):
    with open(os.path.join(folder, splat_target.PILE_FILE), "w", encoding="utf-8") as f:
        json.dump({"objects": pile_info()}, f, indent=2)


def generate(project_root, site, on_status=None):
    """원본 ply들로 raw와 edited 더미를 만들고 (만든 폴더 수, 집기 너무 넓은 물체들)을 돌려줌.

    edited/의 깨끗한 원본으로 배치를 정하고, raw/에 같은 이름의 원본(잡티를 더한 것)이 있으면 같은 배치로 놓음.
    raw 원본이 없으면 raw는 edited와 같음.
    이미 있는 폴더의 ply는 그대로 두고 pile.json만 다시 씀 (불러와 있는 파일을 덮어쓰지 않기 위함).
    """
    dirs = {v: splat_target.variant_dir(project_root, site, v) for v in splat_target.VARIANTS}
    targets = []
    for variant, folder in ((v, os.path.join(d, NAME)) for v, d in dirs.items()):
        if os.path.exists(folder):
            _write_pile_info(folder)
        else:
            targets.append((variant, folder, folder + ".writing"))
    if not targets:
        return 0, []
    for _variant, _folder, temp in targets:
        os.makedirs(temp, exist_ok=True)
    too_wide = []
    for obj in OBJECTS:
        if on_status:
            on_status(f"placing {obj.name}")
        clean = splat_target.read_ply_vertices(os.path.join(dirs["edited"], obj.source + ".ply"))
        place = placement_of(clean, obj)
        clean_out, surface = transform_object(clean, obj, place)
        del clean
        plan = grasp.plan(surface)
        if plan is None or plan.width_m > grasp.MAX_GRIP_WIDTH_M:
            too_wide.append(obj.name if plan is None else f"{obj.name} ({plan.width_m * 100:.1f} cm)")
        for variant, _folder, temp in targets:
            source = os.path.join(dirs[variant], obj.source + ".ply")
            if variant != "edited" and os.path.exists(source):
                vertices, _surface = transform_object(splat_target.read_ply_vertices(source), obj, place)
            else:
                vertices = clean_out
            write_ply(os.path.join(temp, obj.name + ".ply"), vertices)
    for variant, folder, temp in targets:
        _write_pile_info(temp)
        # 다 쓴 뒤에 폴더 이름을 바꿔서, 쓰다 만 묶음이 목록에 보이지 않게 함
        os.replace(temp, folder)
        splat_target.save_alignment(
            splat_target.asset_files(project_root, site, variant, NAME)[2], sample_splat.ALIGNMENT
        )
    return len(targets), too_wide
