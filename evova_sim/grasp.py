"""물체 표면 점으로 집을 곳을 정하고, 정한 곳에서 손가락을 닫으면 어디서 멈추는지 잼.

로봇 장면은 각 variant의 충돌체 표면으로 집을 곳을 정함 (로봇이 그 충돌체를 물체로 알고 집으러 감).
그래서 raw 충돌체가 틀리면 집을 곳도 틀림. 결과 판정은 같은 물체의 edited 3DGS 표면(실제 물체)으로 함.
샘플 생성기(sample_splat)도 edited 표면으로 raw 결함 자리를 정할 때 씀.
무작위 요소가 없어서 같은 점을 넣으면 항상 같은 결과가 나옴.

좌표는 Z 위쪽, m. 손가락은 손이 안 돌았을 때 Y축으로 벌어짐 (robot_scene.hand_rotation).
"""

import math
from dataclasses import dataclass

import numpy as np

# 손끝 점(TCP)을 윗면에서 이만큼 아래에 두되 바닥에서 MIN_GRASP_TCP_M보다는 높게 둠
GRASP_DEPTH_M = 0.03
MIN_GRASP_TCP_M = 0.025
# 손가락이 닿는 높이 범위 (TCP 기준, 손가락 끝에서 손바닥까지). 이 범위에서 가장 넓은 폭을 물체 폭으로 봄.
GRIP_BAND_M = (-0.009, 0.038)
FINGER_OPEN_HALF_M = 0.04  # 다 벌린 손가락 안쪽 면이 가운데에서 떨어진 거리
# 이보다 넓어 보이면 집지 않음. 벌린 손가락 안쪽과 물체 사이에 양쪽 2mm씩 남김.
MAX_GRIP_WIDTH_M = 0.076
FINGER_HALF_WIDTH_M = 0.01  # 손가락 면의 반폭 (손가락이 닫히는 방향과 수직). 이 안의 점에 손가락이 닿음.
ROUND_RATIO = 0.8  # 단면의 좁은 쪽 분산이 넓은 쪽의 이 비율보다 크면 둥근 단면으로 봄
MIN_BAND_POINTS = 3
# 단면 일부분 쥐기 (_part_plan). 손가락 두께만큼 벌린 손가락 바깥도 비어 있어야 손가락이 내려앉음.
PART_CLEAR_HALF_M = FINGER_OPEN_HALF_M + 0.02
# 손가락 몸체의 반폭. 패드(FINGER_HALF_WIDTH_M)보다 넓어서, 내려앉을 자리는 이 폭으로 비어 있는지 봄.
FINGER_BODY_HALF_WIDTH_M = 0.02
PART_STEP_M = 0.01  # 쥘 곳을 찾는 높이 간격
PART_GRID_M = 0.01  # 쥘 곳 후보 간격
PART_ANGLE_STEP_DEG = 15.0  # 손 방향 후보 간격
# 손바닥과 손 몸체가 차지하는 반폭 (손가락이 닫히는 방향, 그와 수직인 방향). 손바닥 높이 위로 이 안에 점이 없어야 함.
HAND_HALF_SPAN_M = 0.1
HAND_HALF_DEPTH_M = 0.035
SLICE_STEP_M = 0.002  # 메시를 이 간격의 수평면으로 잘라 표면 점을 얻음
# 실제 표면(3DGS 점)에서 손가락이 멈출 자리는 가장 바깥 점 대신 이 백분위로 잼.
# 표면 점은 노이즈가 있어서 몇 개가 표면 밖에 있음.
SURFACE_PERCENTILE = 99


@dataclass(frozen=True)
class Grasp:
    """집을 곳. position은 TCP (x, y, z), yaw_deg는 손 Z축 회전, width_m은 손가락이 멈출 것으로 보는 폭.

    minor는 손가락이 닫히는 방향, major는 그와 수직인 수평 방향 (단위 벡터 x, y).
    """

    position: tuple
    yaw_deg: float
    width_m: float
    minor: np.ndarray
    major: np.ndarray


def _band(points, z):
    return points[(points[:, 2] > z + GRIP_BAND_M[0]) & (points[:, 2] < z + GRIP_BAND_M[1])]


def plan(points, floor_z=0.0):
    """표면 점으로 집을 곳을 정함. 점이 모자라면 None.

    먼저 윗면 근처 단면 전체를 가장 좁은 방향으로 쥐어 봄 (_whole_plan).
    그 폭이 손가락보다 넓으면 단면의 일부분(신발 입구의 벽 한쪽, 장갑 손가락 하나처럼)을 쥘 곳을 찾음 (_part_plan).
    쥘 부분이 없으면 단면 전체 plan을 돌려주고, 부르는 쪽이 너무 넓다고 보고 건너뜀.
    """
    if len(points) == 0:
        return None
    top = float(points[:, 2].max())
    whole = _whole_plan(points, max(top - GRASP_DEPTH_M, floor_z + MIN_GRASP_TCP_M))
    if whole is None or whole.width_m <= MAX_GRIP_WIDTH_M:
        return whole
    return _part_plan(points, top, floor_z) or whole


def _whole_plan(points, z):
    """z 높이 단면 전체를 단면이 가장 좁은 방향으로 쥐는 plan."""
    band = _band(points, z)[:, :2]
    if len(band) < MIN_BAND_POINTS:
        return None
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
    return _grasp(middle, z, width, minor, major)


def _grasp(middle, z, width, minor, major):
    yaw = math.degrees(math.atan2(-minor[0], minor[1]))
    yaw = (yaw + 90.0) % 180.0 - 90.0  # 손가락은 양쪽이 같으므로 -90~90도로 맞춤
    return Grasp((float(middle[0]), float(middle[1]), float(z)), yaw, float(width), minor, major)


def _part_plan(points, top, floor_z):
    """단면의 일부분만 쥐는 plan. 윗면에서부터 PART_STEP_M씩 내려가며 처음 쥘 곳이 있는 높이에서 고름. 없으면 None.

    후보마다 손가락 사이(닫히는 방향으로 MAX_GRIP_WIDTH_M 안)에 든 점을 쥘 부분으로 봄.
    벌린 손가락이 내려앉을 자리(그 바깥에서 PART_CLEAR_HALF_M까지)에 점이 없고,
    손바닥 높이 위로 손이 지나갈 자리(HAND_HALF_SPAN_M x HAND_HALF_DEPTH_M)에도 점이 없어야 함.
    같은 높이에서는 물체 가운데에 가장 가까운 곳을 고름 (들었을 때 덜 기울도록).
    """
    middle_xy = points[:, :2].mean(axis=0)
    angles = np.radians(np.arange(0.0, 180.0, PART_ANGLE_STEP_DEG))
    z = top - GRASP_DEPTH_M
    while z >= floor_z + MIN_GRASP_TCP_M:
        band = _band(points, z)[:, :2]
        above = points[points[:, 2] >= z + GRIP_BAND_M[1]][:, :2]
        if len(band) >= MIN_BAND_POINTS:
            cells = np.unique(np.floor(band / PART_GRID_M).astype(np.int64), axis=0)
            centers = (cells + 0.5) * PART_GRID_M
            found = []
            for angle in angles:
                minor = np.array((math.cos(angle), math.sin(angle)))
                major = np.array((-minor[1], minor[0]))
                for center in centers[_part_ok(band, above, centers, minor, major)]:
                    # 쥘 부분의 가운데로 옮긴 자리에서 다시 확인함 (옮기면 손가락 자리가 바뀜)
                    part = _part_points(band, center, minor, major)
                    offset = (part.max() + part.min()) / 2
                    moved = center + minor * offset
                    if _part_ok(band, above, moved[None, :], minor, major)[0]:
                        found.append((float(np.linalg.norm(moved - middle_xy)), moved, part.max() - part.min(), minor))
            if found:
                _distance, moved, width, minor = min(found, key=lambda item: item[0])
                return _grasp(moved, z, width, minor, np.array((-minor[1], minor[0])))
        z -= PART_STEP_M
    return None


def _part_points(band, center, minor, major):
    """center에서 손가락 사이에 드는 점들의 닫히는 방향 좌표."""
    rel = band - center
    across, along = rel @ minor, rel @ major
    return across[(np.abs(along) <= FINGER_HALF_WIDTH_M) & (np.abs(across) <= MAX_GRIP_WIDTH_M / 2)]


def _part_ok(band, above, centers, minor, major):
    """centers(K x 2)마다 그 자리에서 minor 방향으로 쥘 수 있는지 (K,)."""
    across = band @ minor - (centers @ minor)[:, None]  # K x N
    along = band @ major - (centers @ major)[:, None]
    in_slab = np.abs(along) <= FINGER_HALF_WIDTH_M
    held = in_slab & (np.abs(across) <= MAX_GRIP_WIDTH_M / 2)
    in_body = np.abs(along) <= FINGER_BODY_HALF_WIDTH_M
    landing = in_body & (np.abs(across) > MAX_GRIP_WIDTH_M / 2) & (np.abs(across) <= PART_CLEAR_HALF_M)
    ok = (held.sum(axis=1) >= MIN_BAND_POINTS) & ~landing.any(axis=1)
    if len(above):
        a_across = above @ minor - (centers @ minor)[:, None]
        a_along = above @ major - (centers @ major)[:, None]
        hand = (np.abs(a_across) <= HAND_HALF_SPAN_M) & (np.abs(a_along) <= HAND_HALF_DEPTH_M)
        ok &= ~hand.any(axis=1)
    return ok


def gap_at(points, grasp):
    """grasp대로 손가락을 닫으면 points에 닿아 멈추는 손가락 사이 폭. 손가락 사이에 아무것도 없으면 None.

    두 손가락은 가운데에서 같은 거리로 움직이므로, 손가락 면 안에서 가운데에서 가장 먼 표면에서 멈춤.
    가장 먼 표면은 SURFACE_PERCENTILE로 잼.
    """
    x, y, z = grasp.position
    rel = _band(points, z)[:, :2] - (x, y)
    across, along = rel @ grasp.minor, rel @ grasp.major
    inside = (np.abs(along) <= FINGER_HALF_WIDTH_M) & (np.abs(across) <= FINGER_OPEN_HALF_M)
    if not inside.any():
        return None
    return 2 * float(np.percentile(np.abs(across[inside]), SURFACE_PERCENTILE))


def mesh_points(vertices, triangles, step=SLICE_STEP_M):
    """메시 꼭짓점과, 메시를 step 간격의 수평면으로 자른 선 위의 점들 (N x 3).

    충돌체 꼭짓점은 솎은 간격(수 mm)으로 듬성듬성하므로, 잘라서 손가락 높이의 단면을 촘촘히 얻음.
    """
    vertices = np.asarray(vertices, dtype=np.float64)
    if len(vertices) == 0 or len(triangles) == 0:
        return vertices.reshape(-1, 3)
    tri = vertices[np.asarray(triangles)]
    levels = np.arange(vertices[:, 2].min() + step / 2, vertices[:, 2].max(), step)
    found = [vertices]
    for a, b in ((0, 1), (1, 2), (2, 0)):
        pa, pb = tri[:, a], tri[:, b]
        za, zb = pa[:, 2:3], pb[:, 2:3]  # T x 1
        crossing = (za - levels) * (zb - levels) < 0  # T x K
        edge, level = np.nonzero(crossing)
        t = (levels[level] - za[edge, 0]) / (zb[edge, 0] - za[edge, 0])
        found.append(pa[edge] + (pb[edge] - pa[edge]) * t[:, None])
    return np.concatenate(found)
