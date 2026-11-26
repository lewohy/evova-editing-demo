"""데모의 3DGS 차량에 충돌체를 만들어 붙임.

ANIMATE가 켜져 있으면 만들어지는 과정을 DURATION_S 동안 보여준 뒤 붙임 (호출은 바로 돌아옴).
evova_sim 모듈을 매번 새로 불러와서, 모듈을 고친 내용이 바로 반영됨.
"""

import importlib
import os
import shutil
import sys

import omni.usd

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"
SPLAT_PATH = "/World/SplatSlot/Target/raw/Align/Splat"
METHOD = "convex"  # "voxel" | "alpha" | "convex"
ANIMATE = True
DURATION_S = 6.0
VOXEL_SIZE_M = 0.1
ALPHA_M = 0.15
OPACITY_MIN = 0.5
SHOW_COLLIDER = True


def main():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    # 공유 폴더에서는 고친 파일의 수정 시각이 바뀌지 않아 예전 .pyc를 쓰는 경우가 있어서, 캐시를 지우고 만들지 않음
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(PROJECT_ROOT, "evova_sim", "__pycache__"), ignore_errors=True)
    # 새로 추가된 모듈 파일도 찾도록 폴더 목록 캐시를 비움
    importlib.invalidate_caches()
    import evova_sim.collider_animation as collider_animation
    import evova_sim.splat_collider as splat_collider

    importlib.reload(splat_collider)
    importlib.reload(collider_animation)

    stage = omni.usd.get_context().get_stage()
    options = {
        "method": METHOD,
        "voxel_size_m": VOXEL_SIZE_M,
        "alpha_m": ALPHA_M,
        "opacity_min": OPACITY_MIN,
        "visible": SHOW_COLLIDER,
    }
    if ANIMATE:
        collider_animation.animate_splat_collider(
            stage,
            SPLAT_PATH,
            duration_s=DURATION_S,
            on_ready=lambda a: print(f"Animating {METHOD} collider ({a.final_mesh.faces} faces) for {DURATION_S}s"),
            **options,
        )
        print(f"Computing {METHOD} collider in the background...")
    else:
        result = splat_collider.build_splat_collider(stage, SPLAT_PATH, **options)
        print(
            f"Collider ready ({result.method}): {result.collider_path} "
            f"(splats {result.used_splats}/{result.total_splats}, faces {result.faces})"
        )


main()
