"""제어판 버튼별 카메라 시나리오.

Shift + 우클릭으로 버튼을 누르면 버튼 기능을 실행하고 여기 있는 시나리오를 재생함.
Ctrl + 우클릭은 지금 뷰포트 시점을 그 버튼 이름으로 scenes/camera_shots.json에 저장함 (차량 자리 기준).

시나리오는 director(cam)를 받아 단계를 yield하는 제너레이터 함수임.
- cam.move_to(이름 또는 Pose, seconds): 저장된 시점(없으면 DEFAULT_SHOTS)으로 부드럽게 이동
- cam.follow(frame, eye, target, smooth, until): frame("vehicle", "slot", "world")을 따라감
- cam.wait(seconds 또는 until): 기다림
- cam.orbit(frame, center, degrees, seconds): 중심 둘레로 돌기
- 조건: cam.near_slot(m), cam.vehicle_stopped(s)
"""

from .camera_director import Pose

# 저장된 시점이 없을 때 쓰는 기본값 (차량 자리 기준, m). 자리 +X가 3DGS 차의 길이 방향임.
DEFAULT_SHOTS = {
    "reset": Pose("slot", eye=(30.0, -22.0, 12.0), target=(0.0, 0.0, 0.5)),
    "load_raw": Pose("slot", eye=(9.0, -7.0, 3.5), target=(0.0, 0.0, 0.7)),
    "load_edited": Pose("slot", eye=(9.0, -7.0, 3.5), target=(0.0, 0.0, 0.7)),
    "build": Pose("slot", eye=(7.0, -5.0, 2.5), target=(1.0, 0.0, 0.7)),
    "toggle": Pose("slot", eye=(7.0, -5.0, 2.5), target=(1.0, 0.0, 0.7)),
    "start": Pose("vehicle", eye=(-9.0, 0.0, 3.5), target=(8.0, 0.0, 0.5)),
    "impact": Pose("slot", eye=(5.0, -9.0, 2.0), target=(4.0, 0.0, 0.7)),
}


def _shot(cam, key):
    return cam.shot(key, DEFAULT_SHOTS.get(key))


def move_only(key, seconds=1.2):
    def scenario(cam):
        yield cam.move_to(_shot(cam, key), seconds)

    return scenario


def start(cam):
    # 출발 시점 → 레이싱 게임처럼 뒤에서 추격 → 가까워지면 측면으로 → 멈춘 뒤 천천히 돌며 보여줌
    yield cam.move_to(_shot(cam, "start"), 1.0)
    yield cam.follow("vehicle", eye=(-9.0, 0.0, 3.5), target=(8.0, 0.0, 0.5), smooth=0.35, until=cam.near_slot(25.0))
    yield cam.move_to(_shot(cam, "impact"), 1.0)
    yield cam.wait(until=cam.vehicle_stopped(1.0))
    yield cam.orbit("slot", center=(4.0, 0.0, 0.7), degrees=35.0, seconds=5.0)


# Ctrl + 우클릭으로 시점을 저장할 때 쓰는 기준 좌표계. start는 우리 차를 따라가므로 차 기준임.
SHOT_FRAMES = {"start": "vehicle"}

SCENARIOS = {
    "reset": move_only("reset", 1.5),
    "load_raw": move_only("load_raw"),
    "load_edited": move_only("load_edited"),
    "build": move_only("build"),
    "toggle": move_only("toggle", 0.8),
    "start": start,
}
