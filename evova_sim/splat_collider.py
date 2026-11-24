"""3DGS splat prim에서 충돌 메시를 만들어 붙이는 모듈.

가우시안 중심점 중 불투명한 것을 복셀로 채우고, 채워진 복셀의 바깥 면을 정적 삼각형 메시 충돌체로 씀.
잡티는 그대로 벽이 되고 구멍은 그대로 구멍이 되므로, 3DGS 상태가 충돌에 그대로 드러남.

메시는 별도 .usdc 파일에 쓰고 장면에서는 참조만 함 (장면 .usda에 무거운 데이터를 넣지 않기 위함).
같은 splat에 다시 실행하면 파일과 참조를 덮어써서 결과가 같음.
"""

import os
from dataclasses import dataclass

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt

DEFAULT_VOXEL_SIZE_M = 0.1
DEFAULT_OPACITY_MIN = 0.5
DEFAULT_COLLIDER_NAME = "Collider"
COLLIDER_FILE_SUFFIX = "_collider.usdc"
COLLIDER_ROOT_PRIM = "Collider"

# 6방향 이웃 (축, 부호)
_FACE_DIRECTIONS = [(axis, sign) for axis in range(3) for sign in (1, -1)]


@dataclass
class ColliderResult:
    collider_path: str
    collider_file: str
    used_splats: int
    total_splats: int
    voxels: int
    faces: int


def voxel_surface_mesh(points, voxel_size):
    """점을 복셀로 채우고 바깥 면만 사각형 메시로 돌려줌.

    반환값은 (vertices (V,3) float, face_vertex_counts (F,), face_vertex_indices (F*4,)).
    면은 바깥을 향하도록 반시계 방향으로 둠.
    """
    points = np.asarray(points, dtype=np.float64)
    if len(points) == 0:
        return np.zeros((0, 3)), np.zeros(0, dtype=np.int32), np.zeros(0, dtype=np.int32)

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
        idx = np.searchsorted(occupied, neighbor)
        idx = np.clip(idx, 0, len(occupied) - 1)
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
    vertices = (grid_vertices + origin).astype(np.float64) * voxel_size
    face_counts = np.full(len(quads), 4, dtype=np.int32)
    return vertices, face_counts, inverse.reshape(-1).astype(np.int32)


def _splat_source_file(prim):
    """splat 데이터가 들어 있는 파일 경로를 찾음 (positions 속성을 가진 가장 약한 레이어)."""
    stack = prim.GetAttribute("positions").GetPropertyStack(Usd.TimeCode.Default())
    if not stack:
        raise RuntimeError(f"No positions data on {prim.GetPath()}")
    return stack[-1].layer.realPath


def _world_scale(prim):
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return float(np.mean([m.GetRow3(i).GetLength() for i in range(3)]))


def _write_collider_file(path, vertices, face_counts, face_indices):
    layer = Sdf.Layer.FindOrOpen(path) if os.path.exists(path) else None
    if layer is None:
        layer = Sdf.Layer.CreateNew(path)
    else:
        layer.Clear()
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    mesh = UsdGeom.Mesh.Define(stage, f"/{COLLIDER_ROOT_PRIM}")
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(vertices.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(face_counts.tolist())
    mesh.CreateFaceVertexIndicesAttr(face_indices.tolist())
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    if len(vertices):
        mesh.CreateExtentAttr([Gf.Vec3f(*vertices.min(axis=0)), Gf.Vec3f(*vertices.max(axis=0))])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)

    stage.SetDefaultPrim(mesh.GetPrim())
    layer.Save()


def build_splat_collider(
    stage,
    splat_path,
    voxel_size_m=DEFAULT_VOXEL_SIZE_M,
    opacity_min=DEFAULT_OPACITY_MIN,
    collider_name=DEFAULT_COLLIDER_NAME,
    visible=False,
):
    """splat prim 옆에 충돌체를 만들어 붙임.

    충돌체 파일은 splat 데이터 파일 옆에 `<이름>_collider.usdc`로 저장함.
    장면에는 splat과 같은 부모 아래 `collider_name` prim을 만들고, splat의 로컬 변환을 그대로 따라감.
    """
    prim = stage.GetPrimAtPath(splat_path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Splat prim not found: {splat_path}")

    positions = np.asarray(prim.GetAttribute("positions").Get(), dtype=np.float64)
    opacities = np.asarray(prim.GetAttribute("opacities").Get(), dtype=np.float64)
    used = positions[opacities >= opacity_min]

    # splat 로컬 단위의 복셀 크기 (부모의 배율을 되돌려서 실제 크기가 voxel_size_m가 되게 함)
    voxel_size_local = voxel_size_m / _world_scale(prim)
    vertices, face_counts, face_indices = voxel_surface_mesh(used, voxel_size_local)

    source = _splat_source_file(prim)
    collider_file = os.path.splitext(source)[0] + COLLIDER_FILE_SUFFIX
    _write_collider_file(collider_file, vertices, face_counts, face_indices)

    collider_path = prim.GetPath().GetParentPath().AppendChild(collider_name)
    collider = stage.DefinePrim(collider_path)
    root_dir = os.path.dirname(stage.GetRootLayer().realPath)
    asset_path = os.path.relpath(collider_file, root_dir).replace(os.sep, "/")
    refs = collider.GetReferences()
    refs.ClearReferences()
    refs.AddReference(asset_path)

    # splat prim 자체의 로컬 변환을 따라가게 함
    xformable = UsdGeom.Xformable(collider)
    xformable.ClearXformOpOrder()
    xformable.AddTransformOp().Set(UsdGeom.Xformable(prim).GetLocalTransformation())

    imageable = UsdGeom.Imageable(collider)
    if visible:
        imageable.MakeVisible()
    else:
        imageable.MakeInvisible()

    return ColliderResult(
        collider_path=str(collider_path),
        collider_file=collider_file,
        used_splats=len(used),
        total_splats=len(positions),
        voxels=len(np.unique(np.floor(used / voxel_size_local).astype(np.int64), axis=0)) if len(used) else 0,
        faces=len(face_counts),
    )
