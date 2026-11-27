"""3DGS splat prim에서 충돌 메시를 만들어 붙이는 모듈.

불투명한 가우시안 중심점으로 표면을 만들고, 정적 삼각형 메시 충돌체로 씀.
방식은 세 가지임.
- voxel: 점을 복셀로 채우고 바깥 면을 씀. 계단 모양이고 잡티와 구멍이 그대로 드러남.
- alpha: 점을 감싸는 오목 껍질(alpha shape). 표면이 매끈하고 떨어진 잡티는 따로 덩어리가 됨.
- convex: 전체를 감싸는 볼록 껍질. 물리 엔진의 흔한 기본 방식이고, 잡티가 있으면 전체가 부풂.

메시는 별도 .usdc 파일에 쓰고 장면에서는 참조만 함 (장면 .usda에 무거운 데이터를 넣지 않기 위함).
파일 이름에 메시 해시를 넣어서, 다시 실행해도 참조 중인 파일을 덮어쓰지 않고 참조만 바꿈.
"""

import hashlib
import os
from dataclasses import dataclass

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from . import display_settings

METHODS = ("voxel", "alpha", "convex")
DEFAULT_METHOD = "alpha"
DEFAULT_VOXEL_SIZE_M = 0.1
DEFAULT_ALPHA_M = 0.15
DEFAULT_OPACITY_MIN = 0.5
# 점을 이 크기(m) 칸마다 하나로 솎음.
# alpha 감싸는 크기(0.15m)의 1/5이라 충돌체 모양은 거의 그대로임.
# 86만 개짜리 3DGS에서 alpha 계산이 37초(그중 15초는 화면 멈춤) 걸리던 것을 줄이려는 것임.
DEFAULT_DOWNSAMPLE_M = 0.03
DEFAULT_COLLIDER_NAME = "Collider"
COLLIDER_FILE_SUFFIX = "_collider"
COLLIDER_DIGEST_LENGTH = 8

COLLIDER_ROOT_PRIM = "Collider"
COLLIDER_MESH_NAME = "Mesh"
# 충돌체 파일 구조가 바뀌면 올림 (메시가 같아도 새 파일을 만들도록 해시에 넣음)
COLLIDER_FORMAT = 2

# 6방향 이웃 (축, 부호)
_FACE_DIRECTIONS = [(axis, sign) for axis in range(3) for sign in (1, -1)]


@dataclass
class SplatPoints:
    """충돌체 계산에 쓰는 splat 점들 (splat prim 로컬 좌표)."""

    prim_path: str
    points: np.ndarray
    total: int
    world_scale: float


@dataclass
class ColliderMesh:
    vertices: np.ndarray
    face_counts: np.ndarray
    face_indices: np.ndarray

    @property
    def faces(self):
        return len(self.face_counts)


@dataclass
class ColliderResult:
    method: str
    collider_path: str
    collider_file: str
    used_splats: int
    total_splats: int
    faces: int


def downsample(points, cell):
    """cell 크기 칸마다 점 하나만 남김 (칸 안에서 처음 나온 점)."""
    if len(points) == 0 or cell <= 0:
        return points
    # 칸 번호 (x, y, z)를 정수 하나로 묶어 1차원으로 unique함.
    # axis=0 unique는 행을 묶은 자료형으로 정렬해서 느리고 GIL을 잡아, 백그라운드 스레드에서 돌려도 화면이 멈춤.
    cells = np.floor(points / cell).astype(np.int64)
    cells -= cells.min(axis=0)
    size = cells.max(axis=0) + 1
    keys = (cells[:, 0] * size[1] + cells[:, 1]) * size[2] + cells[:, 2]
    _, first = np.unique(keys, return_index=True)
    return points[np.sort(first)]


@dataclass
class SplatArrays:
    """장면에서 읽은 splat 원본 배열. USD 읽기는 메인 스레드에서 하고, 나머지 계산은 다른 스레드에서 할 수 있게 나눔."""

    prim_path: str
    positions: np.ndarray
    opacities: np.ndarray
    world_scale: float


def read_splat_arrays(stage, splat_path):
    prim = stage.GetPrimAtPath(splat_path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Splat prim not found: {splat_path}")
    return SplatArrays(
        prim_path=str(prim.GetPath()),
        positions=np.asarray(prim.GetAttribute("positions").Get(), dtype=np.float64),
        opacities=np.asarray(prim.GetAttribute("opacities").Get(), dtype=np.float64),
        world_scale=_world_scale(prim),
    )


def make_splat_points(arrays, opacity_min=DEFAULT_OPACITY_MIN, downsample_m=DEFAULT_DOWNSAMPLE_M):
    """불투명한 가우시안 중심점만 남기고 downsample_m(실제 크기) 칸마다 하나로 솎음.

    USD를 건드리지 않아서 다른 스레드에서 써도 됨.
    """
    points = arrays.positions[arrays.opacities >= opacity_min]
    return SplatPoints(
        prim_path=arrays.prim_path,
        points=downsample(points, downsample_m / arrays.world_scale),
        total=len(arrays.positions),
        world_scale=arrays.world_scale,
    )


def collect_splat_points(stage, splat_path, opacity_min=DEFAULT_OPACITY_MIN, downsample_m=DEFAULT_DOWNSAMPLE_M):
    return make_splat_points(read_splat_arrays(stage, splat_path), opacity_min, downsample_m)


def _triangles(vertices, triangles):
    return ColliderMesh(
        vertices=vertices,
        face_counts=np.full(len(triangles), 3, dtype=np.int32),
        face_indices=np.asarray(triangles, dtype=np.int32).reshape(-1),
    )


def _compact(points, triangles):
    """삼각형이 쓰는 점만 남기고 인덱스를 다시 매김."""
    used, inverse = np.unique(np.asarray(triangles).reshape(-1), return_inverse=True)
    return points[used], inverse.reshape(-1, 3)


def voxel_mesh(points, voxel_size):
    """점을 복셀로 채우고 바깥 면만 사각형 메시로 만듦. 면은 바깥을 향하도록 반시계 방향으로 둠."""
    points = np.asarray(points, dtype=np.float64)
    if len(points) == 0:
        return ColliderMesh(np.zeros((0, 3)), np.zeros(0, dtype=np.int32), np.zeros(0, dtype=np.int32))

    cells = np.unique(np.floor(points / voxel_size).astype(np.int64), axis=0)
    origin = cells.min(axis=0) - 1
    cells = cells - origin
    dims = cells.max(axis=0) + 2

    def key(c):
        return (c[:, 0] * dims[1] + c[:, 1]) * dims[2] + c[:, 2]

    occupied = np.sort(key(cells))

    quads = []
    for axis, sign in _FACE_DIRECTIONS:
        step = np.zeros(3, dtype=np.int64)
        step[axis] = sign
        neighbor = key(cells + step)
        idx = np.clip(np.searchsorted(occupied, neighbor), 0, len(occupied) - 1)
        exposed = cells[occupied[idx] != neighbor]
        if len(exposed) == 0:
            continue

        # 면의 네 꼭짓점: 축 방향 좌표는 고정하고 나머지 두 축으로 사각형을 만듦
        b, c = (axis + 1) % 3, (axis + 2) % 3
        corners = np.zeros((4, 3), dtype=np.int64)
        corners[:, axis] = 1 if sign > 0 else 0
        corners[:, b] = [0, 1, 1, 0]
        corners[:, c] = [0, 0, 1, 1]
        if sign < 0:
            corners = corners[::-1]
        quads.append(exposed[:, None, :] + corners[None, :, :])

    quads = np.concatenate(quads, axis=0)
    grid_vertices, inverse = np.unique(quads.reshape(-1, 3), axis=0, return_inverse=True)
    return ColliderMesh(
        vertices=(grid_vertices + origin).astype(np.float64) * voxel_size,
        face_counts=np.full(len(quads), 4, dtype=np.int32),
        face_indices=inverse.reshape(-1).astype(np.int32),
    )


def convex_mesh(points):
    """볼록 껍질. 면은 바깥을 향하도록 맞춤."""
    from scipy.spatial import ConvexHull

    hull = ConvexHull(points)
    return _triangles(*_compact(points, _orient_hull(hull.points, hull.simplices, hull.equations)))


def _orient_hull(points, simplices, equations):
    tri = points[simplices]
    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    flip = np.einsum("ij,ij->i", normals, equations[:, :3]) < 0
    simplices = simplices.copy()
    simplices[flip] = simplices[flip][:, ::-1]
    return simplices


def alpha_mesh(points, alpha):
    """alpha shape (오목 껍질).

    Delaunay 사면체 중 외접구 반지름이 alpha 이하인 것만 남기고, 남은 사면체의 바깥 면을 씀.
    """
    from scipy.spatial import Delaunay

    tets = Delaunay(points).simplices
    p = points[tets]
    radius = _circumradius(p)
    tets = tets[radius <= alpha]
    if len(tets) == 0:
        return ColliderMesh(np.zeros((0, 3)), np.zeros(0, dtype=np.int32), np.zeros(0, dtype=np.int32))

    # 각 사면체의 네 면과 마주보는 꼭짓점
    faces = np.concatenate([tets[:, [1, 2, 3]], tets[:, [0, 3, 2]], tets[:, [0, 1, 3]], tets[:, [0, 2, 1]]])
    opposite = np.concatenate([tets[:, 0], tets[:, 1], tets[:, 2], tets[:, 3]])

    # 한 사면체에만 속한 면이 바깥 면임
    _, first, counts = np.unique(np.sort(faces, axis=1), axis=0, return_index=True, return_counts=True)
    boundary = first[counts == 1]
    faces, opposite = faces[boundary], opposite[boundary]

    # 마주보는 꼭짓점 반대쪽을 향하게 뒤집음
    tri = points[faces]
    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    flip = np.einsum("ij,ij->i", normals, points[opposite] - tri[:, 0]) > 0
    faces[flip] = faces[flip][:, ::-1]
    return _triangles(*_compact(points, faces))


def _circumradius(p):
    a = p[:, 1] - p[:, 0]
    b = p[:, 2] - p[:, 0]
    c = p[:, 3] - p[:, 0]
    a2, b2, c2 = (a * a).sum(1), (b * b).sum(1), (c * c).sum(1)
    num = a2[:, None] * np.cross(b, c) + b2[:, None] * np.cross(c, a) + c2[:, None] * np.cross(a, b)
    den = 2.0 * np.einsum("ij,ij->i", a, np.cross(b, c))
    with np.errstate(divide="ignore", invalid="ignore"):
        r = np.linalg.norm(num, axis=1) / np.abs(den)
    return np.nan_to_num(r, nan=np.inf, posinf=np.inf)


def compute_collider_mesh(
    splat_points, method=DEFAULT_METHOD, voxel_size_m=DEFAULT_VOXEL_SIZE_M, alpha_m=DEFAULT_ALPHA_M
):
    """splat 로컬 좌표의 충돌 메시를 계산함. 크기 인자는 실제 크기(m)이고 splat 배율을 되돌려 적용함."""
    if method not in METHODS:
        raise ValueError(f"Unknown method {method!r}; use one of {METHODS}")
    points = splat_points.points
    if method == "voxel":
        return voxel_mesh(points, voxel_size_m / splat_points.world_scale)
    if method == "alpha":
        return alpha_mesh(points, alpha_m / splat_points.world_scale)
    return convex_mesh(points)


def _splat_source_file(prim):
    """splat 데이터가 들어 있는 파일 경로를 찾음 (positions 속성을 가진 가장 약한 레이어)."""
    stack = prim.GetAttribute("positions").GetPropertyStack(Usd.TimeCode.Default())
    if not stack:
        raise RuntimeError(f"No positions data on {prim.GetPath()}")
    return stack[-1].layer.realPath


def _world_scale(prim):
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return float(np.mean([m.GetRow3(i).GetLength() for i in range(3)]))


def set_mesh(mesh_prim, mesh):
    """UsdGeom.Mesh에 메시 데이터를 씀 (미리보기와 충돌체 파일에서 같이 씀)."""
    m = UsdGeom.Mesh(mesh_prim)
    m.CreatePointsAttr().Set(Vt.Vec3fArray.FromNumpy(mesh.vertices.astype(np.float32)))
    m.CreateFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(mesh.face_counts.astype(np.int32)))
    m.CreateFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(mesh.face_indices.astype(np.int32)))
    m.CreateSubdivisionSchemeAttr().Set(UsdGeom.Tokens.none)
    if len(mesh.vertices):
        lo, hi = mesh.vertices.min(axis=0), mesh.vertices.max(axis=0)
        m.CreateExtentAttr().Set([Gf.Vec3f(*lo), Gf.Vec3f(*hi)])


def _mesh_digest(mesh):
    h = hashlib.sha1(f"format{COLLIDER_FORMAT}".encode())
    for array in (mesh.vertices.astype(np.float32), mesh.face_counts, mesh.face_indices):
        h.update(np.ascontiguousarray(array).tobytes())
    return h.hexdigest()[:COLLIDER_DIGEST_LENGTH]


def _write_collider_file(path, mesh):
    """충돌체 파일: /Collider 아래에 충돌 메시(Mesh)와 표시용 모서리 선(Wire)을 둠."""
    # 장면이 참조 중인 레이어를 그 자리에서 비우고 다시 쓰면 Isaac Sim이 튕기므로, 새 레이어를 만들어 내보내기만 함
    layer = Sdf.Layer.CreateAnonymous(".usdc")
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    root = UsdGeom.Xform.Define(stage, f"/{COLLIDER_ROOT_PRIM}").GetPrim()
    mesh_prim = UsdGeom.Mesh.Define(stage, f"/{COLLIDER_ROOT_PRIM}/{COLLIDER_MESH_NAME}").GetPrim()
    set_mesh(mesh_prim, mesh)
    UsdPhysics.CollisionAPI.Apply(mesh_prim)
    UsdPhysics.MeshCollisionAPI.Apply(mesh_prim).CreateApproximationAttr(UsdPhysics.Tokens.none)
    wire = UsdGeom.BasisCurves.Define(stage, f"/{COLLIDER_ROOT_PRIM}/{display_settings.WIRE_NAME}").GetPrim()
    display_settings.set_wire(wire, mesh.vertices, mesh.face_counts, mesh.face_indices)

    stage.SetDefaultPrim(root)
    layer.Export(path)


def style_fill(stage, prim):
    """충돌체 면: 반투명 재질, 양면 표시, 그림자 없음."""
    material = display_settings.material(
        stage, display_settings.FILL_MATERIAL_PATH, display_settings.ensure_fill_material
    )
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    # 껍질 안쪽 면도 보이게 함
    UsdGeom.Mesh(prim).CreateDoubleSidedAttr().Set(True)
    disable_shadows(prim)


def disable_shadows(prim):
    """RTX에서 그림자를 드리우지 않게 함 (표시용 메시가 도로에 그림자를 만들지 않도록)."""
    UsdGeom.PrimvarsAPI(prim).CreatePrimvar(display_settings.NO_SHADOW_PRIMVAR, Sdf.ValueTypeNames.Bool).Set(True)


def attach_collider(stage, splat_path, mesh, collider_name=DEFAULT_COLLIDER_NAME, visible=False):
    """계산한 메시를 파일로 쓰고, splat과 같은 부모 아래에 참조로 붙임. 붙인 prim 경로와 파일 경로를 돌려줌."""
    prim = stage.GetPrimAtPath(splat_path)
    source = _splat_source_file(prim)
    # 내용이 같으면 같은 파일, 다르면 새 파일이 되도록 메시 해시를 이름에 넣음
    collider_file = f"{os.path.splitext(source)[0]}{COLLIDER_FILE_SUFFIX}_{_mesh_digest(mesh)}.usdc"
    if not os.path.exists(collider_file):
        _write_collider_file(collider_file, mesh)

    collider_path = prim.GetPath().GetParentPath().AppendChild(collider_name)
    collider = stage.DefinePrim(collider_path)
    collider.SetActive(True)
    root_dir = os.path.dirname(stage.GetRootLayer().realPath)
    refs = collider.GetReferences()
    refs.ClearReferences()
    refs.AddReference(os.path.relpath(collider_file, root_dir).replace(os.sep, "/"))

    # splat prim 자체의 로컬 변환을 따라가게 함
    xformable = UsdGeom.Xformable(collider)
    xformable.ClearXformOpOrder()
    xformable.AddTransformOp().Set(UsdGeom.Xformable(prim).GetLocalTransformation())
    style_fill(stage, stage.GetPrimAtPath(collider_path.AppendChild(COLLIDER_MESH_NAME)))
    display_settings.style_wire(
        stage, stage.GetPrimAtPath(collider_path.AppendChild(display_settings.WIRE_NAME)), display_settings.current()
    )

    imageable = UsdGeom.Imageable(collider)
    if visible:
        imageable.MakeVisible()
    else:
        imageable.MakeInvisible()
    return str(collider_path), collider_file


def build_splat_collider(
    stage,
    splat_path,
    method=DEFAULT_METHOD,
    voxel_size_m=DEFAULT_VOXEL_SIZE_M,
    alpha_m=DEFAULT_ALPHA_M,
    opacity_min=DEFAULT_OPACITY_MIN,
    collider_name=DEFAULT_COLLIDER_NAME,
    visible=False,
):
    """splat prim 옆에 충돌체를 바로 만들어 붙임 (과정 애니메이션 없음)."""
    splat_points = collect_splat_points(stage, splat_path, opacity_min)
    mesh = compute_collider_mesh(splat_points, method, voxel_size_m, alpha_m)
    collider_path, collider_file = attach_collider(stage, splat_path, mesh, collider_name, visible)
    return ColliderResult(
        method=method,
        collider_path=collider_path,
        collider_file=collider_file,
        used_splats=len(splat_points.points),
        total_splats=splat_points.total,
        faces=mesh.faces,
    )
