"""데모의 3DGS 차량에 충돌체를 만들어 붙임.

evova_sim.splat_collider 모듈을 매번 새로 불러와서, 모듈을 고친 내용이 바로 반영됨.
"""

import importlib
import sys

import omni.usd

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"
SPLAT_PATH = "/World/Target/Visual/Splat"
VOXEL_SIZE_M = 0.1
OPACITY_MIN = 0.5
SHOW_COLLIDER = False


def main():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    import evova_sim.splat_collider as splat_collider

    importlib.reload(splat_collider)

    stage = omni.usd.get_context().get_stage()
    result = splat_collider.build_splat_collider(
        stage,
        SPLAT_PATH,
        voxel_size_m=VOXEL_SIZE_M,
        opacity_min=OPACITY_MIN,
        visible=SHOW_COLLIDER,
    )
    print(
        f"Collider ready: {result.collider_path} "
        f"(splats {result.used_splats}/{result.total_splats}, voxels {result.voxels}, faces {result.faces})"
    )
    print(f"Collider file: {result.collider_file}")


main()
