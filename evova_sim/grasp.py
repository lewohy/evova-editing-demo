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
    """표면 점으로 집을 곳을 정함. 손가락이 닿는 높이에서 단면이 가장 좁은 방향으로 손을 돌림. 점이 모자라면 None."""
    if len(points) == 0:
        return None
    top = float(points[:, 2].max())
    z = max(top - GRASP_DEPTH_M, floor_z + MIN_GRASP_TCP_M)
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
    yaw = math.degrees(math.atan2(-minor[0], minor[1]))
    yaw = (yaw + 90.0) % 180.0 - 90.0  # 손가락은 양쪽이 같으므로 -90~90도로 맞춤
    return Grasp((float(middle[0]), float(middle[1]), float(z)), yaw, width, minor, major)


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
