"""3DGS ply를 Isaac Sim에서 렌더링할 수 있는 splat USD로 변환함.

Isaac Sim 6.2에 들어 있는 omni.kit.converter.gsplat을 씀.
결과는 ParticleField3DGaussianSplat prim 하나(/Splat)를 가진 .usdc임.
up_axis="Z"는 파일 메타데이터만 Z-up으로 맞추고 점 좌표는 원본(Y-up) 그대로 둠.
메타데이터를 장면과 맞춰야 Kit의 단위/축 자동 보정이 끼어들지 않고, 실제 회전은 target_object.py가 함.
31만 개 기준 수십 초 걸려서 코드 서버 응답이 비어 올 수 있으니 파일이 생겼는지로 확인함.
"""

import os

from omni.kit.converter.gsplat import read_ply, write_gaussian_splat_usd

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"
INPUTS = [
    "data/raw/Audi_S8_2014-brush.ply",
]
OUTPUT_SUFFIX = "_splat.usdc"
PRIM_NAME = "Splat"
UP_AXIS = "Z"


def main():
    for rel in INPUTS:
        src = os.path.join(PROJECT_ROOT, rel)
        dst = os.path.splitext(src)[0] + OUTPUT_SUFFIX
        data = read_ply(src)
        write_gaussian_splat_usd(data, dst, source_file=src, prim_name=PRIM_NAME, up_axis=UP_AXIS)
        print(f"Converted: {rel} -> {os.path.relpath(dst, PROJECT_ROOT)}")


main()
