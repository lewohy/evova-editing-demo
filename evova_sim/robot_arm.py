"""Franka Panda 팔의 기구학(FK, IK)과 관절 목표 제어.

팔은 관절 드라이브의 목표 각도로 움직임. 목표가 물체 안쪽이면 드라이브 힘 한도 안에서 밀다가 표면에서 멈춤.
그래서 손끝을 물체 위에서 곧게 내리면서 실제 손끝 높이가 목표보다 뒤처지기 시작하는 곳을 닿은 곳으로 봄.

기구학은 Franka가 공개한 DH 값(Craig 방식)을 그대로 씀. 에셋의 링크 위치(모든 관절 0일 때)와 맞는 것을 확인함.
"""

import math

import numpy as np
import omni.physx
from pxr import Gf, PhysxSchema, Usd, UsdGeom

# (a_{i-1}, d_i, alpha_{i-1}) — 관절 1~7
DH_PARAMS = (
    (0.0, 0.333, 0.0),
    (0.0, 0.0, -math.pi / 2),
    (0.0, 0.316, math.pi / 2),
    (0.0825, 0.0, math.pi / 2),
    (-0.0825, 0.384, -math.pi / 2),
    (0.0, 0.0, math.pi / 2),
    (0.088, 0.0, math.pi / 2),
)
FLANGE_D = 0.107
HAND_YAW = -math.pi / 4  # panda_hand는 플랜지에서 -45도 돌아 있음
TCP_OFFSET = 0.1034  # panda_hand 원점에서 손가락 끝 사이 점까지 (손 Z 방향)

JOINT_COUNT = 7
LOWER_DEG = (-166.0, -101.0, -166.0, -176.0, -166.0, -1.0, -166.0)
UPPER_DEG = (166.0, 101.0, 166.0, -4.0, 166.0, 215.0, 166.0)
# 팔을 들어 손이 아래를 보는 준비 자세
HOME_DEG = (0.0, -45.0, 0.0, -135.0, 0.0, 90.0, 45.0)

IK_ITERATIONS = 60
IK_DAMPING = 0.05
IK_TOLERANCE_M = 1e-4
IK_ROTATION_WEIGHT = 0.3  # 위치를 자세보다 우선함 (손 방향은 조금 틀어져도 됨)
IK_NULLSPACE_GAIN = 0.1  # 남는 자유도로 준비 자세에 가깝게 유지함
IK_MAX_STEP_RAD = 0.2

HAND_LINK = "panda_hand"
DRIVE_TARGET_ATTR = "drive:angular:physics:targetPosition"


def _dh(a, d, alpha, theta):
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array(
        (
            (ct, -st, 0.0, a),
            (st * ca, ct * ca, -sa, -d * sa),
            (st * sa, ct * sa, ca, d * ca),
            (0.0, 0.0, 0.0, 1.0),
        )
    )


def _tcp_from_flange():
    c, s = math.cos(HAND_YAW), math.sin(HAND_YAW)
    m = np.eye(4)
    m[:2, :2] = ((c, -s), (s, c))
    m[2, 3] = FLANGE_D + TCP_OFFSET
    return m


TCP_FROM_FLANGE = _tcp_from_flange()
HOME = np.radians(HOME_DEG)
LOWER = np.radians(LOWER_DEG)
UPPER = np.radians(UPPER_DEG)


def joint_frames(q):
    """관절 i의 좌표계(회전축은 Z)와 손끝 좌표계. 모두 로봇 바닥 기준임."""
    frames = []
    m = np.eye(4)
    for (a, d, alpha), theta in zip(DH_PARAMS, q, strict=True):
        m = m @ _dh(a, d, alpha, theta)
        frames.append(m)
    return frames, frames[-1] @ TCP_FROM_FLANGE


def fk(q):
    """손끝(손가락 끝 사이 점) 좌표계 4x4."""
    return joint_frames(q)[1]


def ik(position, rotation, q0, iterations=IK_ITERATIONS):
    """손끝이 position(3)에 rotation(3x3) 방향으로 가는 관절 각도. q0에서 출발하는 감쇠 최소제곱법임.

    (관절 각도, 남은 위치 오차 m)를 돌려줌.
    """
    q = np.array(q0, dtype=np.float64)
    position = np.asarray(position, dtype=np.float64)
    rotation = np.asarray(rotation, dtype=np.float64)
    error_m = math.inf
    for _ in range(iterations):
        frames, tcp = joint_frames(q)
        p, r = tcp[:3, 3], tcp[:3, :3]
        e_pos = position - p
        e_rot = 0.5 * sum(np.cross(r[:, k], rotation[:, k]) for k in range(3))
        error_m = float(np.linalg.norm(e_pos))
        if error_m < IK_TOLERANCE_M and np.linalg.norm(e_rot) < 1e-3:
            break
        jac = np.zeros((6, JOINT_COUNT))
        for i, frame in enumerate(frames):
            z, o = frame[:3, 2], frame[:3, 3]
            jac[:3, i] = np.cross(z, p - o)
            jac[3:, i] = z * IK_ROTATION_WEIGHT
        e = np.concatenate((e_pos, e_rot * IK_ROTATION_WEIGHT))
        jjt = jac @ jac.T + (IK_DAMPING**2) * np.eye(6)
        pinv = jac.T @ np.linalg.inv(jjt)
        dq = pinv @ e + (np.eye(JOINT_COUNT) - pinv @ jac) @ (IK_NULLSPACE_GAIN * (HOME - q))
        dq = np.clip(dq, -IK_MAX_STEP_RAD, IK_MAX_STEP_RAD)
        q = np.clip(q + dq, LOWER, UPPER)
    return q, error_m


def _matrix(m):
    """Gf.Matrix4d(행 벡터 방식)를 열 벡터 방식 numpy 4x4로 바꿈."""
    return np.array(m).T


class Arm:
    """장면의 Franka 하나. 관절 목표와 초기 각도를 쓰고, 재생 중 실제 손끝 위치를 읽음."""

    def __init__(self, stage, robot_path):
        self.robot_path = robot_path
        self.hand_path = f"{robot_path}/{HAND_LINK}"
        self.joints = [stage.GetPrimAtPath(f"{robot_path}/panda_link{i}/panda_joint{i + 1}") for i in range(7)]
        missing = [i + 1 for i, j in enumerate(self.joints) if not j]
        if missing:
            raise RuntimeError(f"Franka joints not found under {robot_path}: {missing}")
        base = stage.GetPrimAtPath(robot_path)
        self.base = _matrix(UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        self.base_inv = np.linalg.inv(self.base)
        self.command = HOME.copy()

    def valid(self):
        """관절 prim이 아직 장면에 있는지 (장면을 다시 열면 예전 prim은 무효가 됨)."""
        return all(joint.IsValid() for joint in self.joints)

    def to_base(self, world_point):
        return (self.base_inv @ np.append(np.asarray(world_point, dtype=np.float64), 1.0))[:3]

    def to_world(self, base_point):
        return (self.base @ np.append(np.asarray(base_point, dtype=np.float64), 1.0))[:3]

    def set_targets(self, q):
        """관절 드라이브 목표(라디안). 재생 중이면 다음 물리 스텝부터 그 각도로 감."""
        self.command = np.array(q, dtype=np.float64)
        for joint, value in zip(self.joints, np.degrees(self.command), strict=True):
            joint.GetAttribute(DRIVE_TARGET_ATTR).Set(float(value))

    def set_pose(self, q):
        """멈춘 상태에서 팔을 q 자세로 둠 (재생을 시작하면 이 자세에서 출발함)."""
        self.set_targets(q)
        for joint, value in zip(self.joints, np.degrees(self.command), strict=True):
            PhysxSchema.JointStateAPI.Apply(joint, "angular").CreatePositionAttr().Set(float(value))

    def hand_pose(self):
        """재생 중 손(panda_hand)의 월드 위치(Gf.Vec3d)와 회전(Gf.Matrix3d, 행이 손의 X, Y, Z축). 읽지 못하면 None."""
        result = omni.physx.get_physx_interface().get_rigidbody_transformation(self.hand_path)
        if not result or not result.get("ret_val"):
            return None
        p, r = result["position"], result["rotation"]  # 회전은 (x, y, z, w)
        return Gf.Vec3d(p[0], p[1], p[2]), Gf.Matrix3d(Gf.Quatd(r[3], r[0], r[1], r[2]))

    def measured_tcp(self):
        """재생 중 실제 손끝 위치 (로봇 바닥 기준). 읽지 못하면 None."""
        pose = self.hand_pose()
        if pose is None:
            return None
        position, rotation = pose
        tip = position + rotation.GetRow(2) * TCP_OFFSET  # Gf는 행 벡터 방식이라 2번째 행이 손의 Z축임
        return self.to_base(tuple(tip))
