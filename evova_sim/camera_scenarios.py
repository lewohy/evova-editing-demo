"""제어판 버튼별 카메라 시나리오. scenes/camera_scenarios.json에 저장하고 편집 창(camera_editor)에서 고침.

테두리 있는 버튼을 Shift + 클릭하면 버튼 기능을 실행하고 그 버튼의 시나리오를 재생함.
Ctrl + 우클릭하면 그 버튼의 시나리오를 편집 창에서 엶.

시나리오는 {"steps": [단계, ...]}이고, 단계는 차례로 실행됨. 단계 종류:
- move:      {"pose": 시점, "seconds": 이동 시간}  지금 위치에서 시점으로 부드럽게 이동
- keyframes: {"keys": [{"time": 초, "pose": 시점, "call": 함수 이름}, ...]}  키프레임을 곡선으로 이어서 이동
- follow:    {"pose": 시점, "smooth": 초, "until": 조건}  기준(우리 차 등)을 따라가다가 조건이 되면 넘어감
- wait:      {"seconds": 초} 또는 {"until": 조건}
- orbit:     {"frame", "center": [x, y, z], "degrees", "seconds"}  중심 둘레로 돌기
모든 단계에 "call": 함수 이름을 적으면 단계를 시작할 때 그 함수를 부름.

시점(pose)은 {"frame": "slot" | "vehicle" | "world", "eye": [x, y, z], "target": [x, y, z]}이고 frame 기준 값(m)임.
조건(until)은 {"near_slot": m}(우리 차가 차량 자리에서 m 안) 또는 {"vehicle_stopped": 초}(출발 후 초만큼 멈춤).
함수 이름은 제어판이 등록한 것만 쓸 수 있음 (demo_panel의 camera_scripts 참고).
"""

import copy
import json
import os
import re

SCENARIOS_FILE = os.path.join("scenes", "camera_scenarios.json")
# 숫자만 든 배열 (좌표). 저장할 때 한 줄로 모아서 파일과 git diff를 읽기 쉽게 함.
NUMBER_LIST = re.compile(r"\[\s*(-?[\d.eE+-]+(?:,\s*-?[\d.eE+-]+)*)\s*\]")
STEP_TYPES = ("move", "keyframes", "follow", "wait", "orbit")
CONDITIONS = ("near_slot", "vehicle_stopped")
# 제어판에서 테두리가 있는 버튼들 (버튼 키 → 표시 이름)
BUTTONS = {
    "reset": "Reset",
    "load_raw": "Load Raw",
    "load_edited": "Load Edited",
    "build": "Build",
    "toggle": "Show / Hide",
    "start": "Start",
}


def _pose(frame, eye, target):
    return {"frame": frame, "eye": list(eye), "target": list(target)}


def _move(frame, eye, target, seconds=1.2):
    return {"type": "move", "pose": _pose(frame, eye, target), "seconds": seconds}


# 파일이 없거나 버튼 시나리오가 빠져 있을 때 쓰는 기본값 (차량 자리 기준, m). 자리 +X가 3DGS 차의 길이 방향임.
DEFAULT_SCENARIOS = {
    "reset": {"steps": [_move("slot", (30.0, -22.0, 12.0), (0.0, 0.0, 0.5), 1.5)]},
    "load_raw": {"steps": [_move("slot", (9.0, -7.0, 3.5), (0.0, 0.0, 0.7))]},
    "load_edited": {"steps": [_move("slot", (9.0, -7.0, 3.5), (0.0, 0.0, 0.7))]},
    "build": {"steps": [_move("slot", (7.0, -5.0, 2.5), (1.0, 0.0, 0.7))]},
    "toggle": {"steps": [_move("slot", (7.0, -5.0, 2.5), (1.0, 0.0, 0.7), 0.8)]},
    # 출발 시점 → 레이싱 게임처럼 뒤에서 추격 → 가까워지면 측면으로 → 멈춘 뒤 천천히 돌며 보여줌
    "start": {
        "steps": [
            _move("vehicle", (-9.0, 0.0, 3.5), (8.0, 0.0, 0.5), 1.0),
            {
                "type": "follow",
                "pose": _pose("vehicle", (-9.0, 0.0, 3.5), (8.0, 0.0, 0.5)),
                "smooth": 0.35,
                "until": {"near_slot": 25.0},
            },
            _move("slot", (5.0, -9.0, 2.0), (4.0, 0.0, 0.7), 1.0),
            {"type": "wait", "until": {"vehicle_stopped": 1.0}},
            {"type": "orbit", "frame": "slot", "center": [4.0, 0.0, 0.7], "degrees": 35.0, "seconds": 5.0},
        ]
    },
}


def new_step(kind, pose):
    """편집 창에서 새로 넣는 단계. pose는 지금 뷰포트 시점(dict)임."""
    if kind == "move":
        return {"type": "move", "pose": pose, "seconds": 1.2}
    if kind == "keyframes":
        return {"type": "keyframes", "keys": [{"time": 0.0, "pose": pose}]}
    if kind == "follow":
        return {"type": "follow", "pose": pose, "smooth": 0.3, "until": {"near_slot": 25.0}}
    if kind == "wait":
        return {"type": "wait", "seconds": 1.0}
    if kind == "orbit":
        return {
            "type": "orbit",
            "frame": pose["frame"],
            "center": list(pose["target"]),
            "degrees": 30.0,
            "seconds": 4.0,
        }
    raise ValueError(f"Unknown step type {kind!r}")


def scenarios_path(project_root):
    return os.path.join(project_root, SCENARIOS_FILE)


def load(project_root):
    """버튼 키 → 시나리오. 파일에 없는 버튼은 기본값으로 채움."""
    scenarios = {}
    path = scenarios_path(project_root)
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            scenarios = json.load(f)
    for key, default in DEFAULT_SCENARIOS.items():
        scenarios.setdefault(key, copy.deepcopy(default))
    return scenarios


def save(project_root, scenarios):
    text = json.dumps(scenarios, indent=2)
    text = NUMBER_LIST.sub(lambda m: "[" + ", ".join(v.strip() for v in m.group(1).split(",")) + "]", text)
    with open(scenarios_path(project_root), "w", encoding="utf-8") as f:
        f.write(text + "\n")
