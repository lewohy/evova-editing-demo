"""3DGS로 만든 차를 도로 위에 세움 (보이는 부분만).

변환된 splat USD를 참조하고, 원본 ply의 좌표(Y-down, 임의 단위, 비스듬한 방향)를 장면 좌표에 맞춤.
충돌체는 따로 만듦.
여러 번 실행해도 결과가 같음.
"""

import omni.usd
from pxr import Gf, UsdGeom

TARGET_PATH = "/World/Target"
VISUAL_PATH = f"{TARGET_PATH}/Visual"
SPLAT_PATH = f"{VISUAL_PATH}/Splat"

# 장면 파일(scenes/demo.usda) 기준 상대 경로
SPLAT_ASSET = "../data/raw/Audi_S8_2014-brush_splat.usdc"

# 도로 위 위치 (m). 차량이 y=-1.5 차선을 달리므로 같은 차선에 둠.
TARGET_POSITION = (60.0, -1.5, 0.0)
# 잡티가 많이 붙은 앞쪽을 다가오는 차량(-X 쪽)으로 향하게 해서, 원본 충돌체가 범퍼보다 앞에서 막히게 함.
TARGET_YAW_DEG = 180.0

# 원본 ply 좌표 보정값 (opacity > 0.7 가우시안 분석으로 구함).
# 원본은 Y축이 아래쪽(COLMAP 카메라 좌표계)이고, 바닥은 점이 끊기는 y=0.58 부근임.
# 바닥 평면(XZ)의 중심, 차 길이 방향 각도, 실제 크기(Audi S8 길이 약 5.15m) 대비 배율임.
PLY_CENTER_XZ = (-1.453, -1.042)
PLY_GROUND_Y = 0.58
PLY_HEADING_DEG = 60.8
PLY_TO_METERS = 2.3


def main():
    stage = omni.usd.get_context().get_stage()

    target = UsdGeom.Xform.Define(stage, TARGET_PATH)
    target_xf = UsdGeom.XformCommonAPI(target)
    target_xf.SetTranslate(Gf.Vec3d(*TARGET_POSITION))
    target_xf.SetRotate(Gf.Vec3f(0.0, 0.0, TARGET_YAW_DEG))
    target_xf.SetScale(Gf.Vec3f(PLY_TO_METERS))

    # 점에 적용되는 순서: 중심과 바닥을 원점으로 이동 → Y-down을 Z-up으로 회전 → 길이 방향을 +X로 회전
    visual = UsdGeom.Xform.Define(stage, VISUAL_PATH)
    visual.ClearXformOpOrder()
    visual.AddRotateZOp().Set(-PLY_HEADING_DEG)
    visual.AddRotateXOp().Set(-90.0)
    visual.AddTranslateOp(opSuffix="center").Set(Gf.Vec3d(-PLY_CENTER_XZ[0], -PLY_GROUND_Y, -PLY_CENTER_XZ[1]))

    # 타입 없는 prim에 참조해야 원본의 ParticleField3DGaussianSplat 타입이 유지됨
    splat = stage.DefinePrim(SPLAT_PATH)
    splat.GetReferences().ClearReferences()
    splat.GetReferences().AddReference(SPLAT_ASSET)

    print(f"Target ready: {TARGET_PATH} -> {SPLAT_ASSET}")


main()
