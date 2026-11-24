"""우리 차의 겉모습을 실사 세단 모델로 바꿈 (물리는 그대로, 바퀴 위치와 충돌 상자는 모델 치수에 맞춤).

여러 번 실행해도 결과가 같음.
"""

import importlib
import os
import shutil
import sys

import omni.usd

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"


def main():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    # 공유 폴더에서는 고친 파일의 수정 시각이 바뀌지 않아 예전 .pyc를 쓰는 경우가 있어서, 캐시를 지우고 만들지 않음
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(PROJECT_ROOT, "evova_sim", "__pycache__"), ignore_errors=True)
    importlib.invalidate_caches()
    import evova_sim.vehicle_look as vehicle_look

    importlib.reload(vehicle_look)
    body = vehicle_look.apply_look(omni.usd.get_context().get_stage(), PROJECT_ROOT)
    print(f"Vehicle look applied: {body.GetPath()}")


main()
