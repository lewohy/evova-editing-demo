"""evova_sim 모듈을 디스크에서 새로 불러옴 (Isaac Sim을 다시 켜지 않고 코드 수정을 반영하기 위함).

확장 기능의 EVOVA > Reload 메뉴와 isaac/demo_panel.py가 씀.
"""

import importlib
import os
import shutil
import sys

# 다른 모듈이 쓰는 모듈이 먼저 오도록 둔 순서
MODULES = (
    "demo_clock",
    "display_settings",
    "gizmo_wires",
    "display_window",
    "splat_collider",
    "collider_animation",
    "splat_target",
    "vehicle_drive",
    "camera_director",
    "camera_scenarios",
    "camera_editor",
    "vehicle_look",
    "scene_base",
    "background",
    "road",
    "drive_scene",
    "robot_arm",
    "grasp",
    "sample_splat",
    "capture_pile",
    "robot_scene",
    "gss_client",
    "gss_window",
    "recorder",
    "scene_panel",
)
PACKAGE = "evova_sim"


def reload_all(project_root):
    """모든 모듈을 순서대로 새로 불러오고 scene_panel 모듈을 돌려줌."""
    if project_root not in sys.path:
        sys.path.insert(0, project_root)
    # 공유 폴더에서는 고친 파일의 수정 시각이 바뀌지 않아 예전 .pyc를 쓰는 경우가 있어서, 캐시를 지우고 만들지 않음
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(project_root, PACKAGE, "__pycache__"), ignore_errors=True)
    # 새로 추가된 모듈 파일도 찾도록 폴더 목록 캐시를 비움
    importlib.invalidate_caches()
    loaded = {}
    for name in MODULES:
        module = importlib.import_module(f"{PACKAGE}.{name}")
        loaded[name] = importlib.reload(module)
    return loaded["scene_panel"]
