"""3DGS 차가 부딪히면 물리로 밀리게 함.

차량 자리의 variant 루트(Target/<variant>)를 강체로 만들어서, 그 아래 3DGS와 충돌체가 한 덩어리로 같이 움직임.
타임라인을 멈추면 PhysX가 처음 위치로 되돌리므로, Start로 다시 출발하면 제자리에서 시작함.
땅 아래에 대기 중인 variant는 떨어지지 않도록 보이는 variant에만 적용함.

움직이는 물체에는 삼각형 메시 충돌을 쓸 수 없어서(PhysX 제한), 그동안만 충돌 근사 방식을 바꿈.
- convex로 만든 충돌체는 이미 볼록이라 convexHull로 그대로 씀
- alpha, voxel은 여러 볼록 조각(convexDecomposition)으로 근사함
"""

from pxr import UsdPhysics, UsdShade

from . import splat_collider, splat_target

# 주차된 승용차 한 대 무게 (주행 차량과 같음)
MASS_KG = 1800.0
# 브레이크를 건 채 바닥에 끌리며 밀리도록 마찰을 높게 둠
FRICTION = 0.9
PHYSICS_MATERIAL_PATH = "/World/Looks/EvovaTargetPhysics"
FIXED_APPROXIMATION = "none"
MOVABLE_APPROXIMATION = {"convex": "convexHull"}
DEFAULT_MOVABLE_APPROXIMATION = "convexDecomposition"


def _physics_material(stage):
    prim = stage.GetPrimAtPath(PHYSICS_MATERIAL_PATH)
    if prim:
        return UsdShade.Material(prim)
    material = UsdShade.Material.Define(stage, PHYSICS_MATERIAL_PATH)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(FRICTION)
    api.CreateDynamicFrictionAttr(FRICTION)
    api.CreateRestitutionAttr(0.0)
    return material


def set_movable(stage, variant, movable):
    """variant의 3DGS와 충돌체를 움직이는 강체로 만들거나 다시 고정함."""
    root = stage.GetPrimAtPath(splat_target.variant_root(variant))
    if not root:
        return
    if movable:
        UsdPhysics.RigidBodyAPI.Apply(root)
        UsdPhysics.MassAPI.Apply(root).CreateMassAttr(MASS_KG)
    else:
        root.RemoveAPI(UsdPhysics.MassAPI)
        root.RemoveAPI(UsdPhysics.RigidBodyAPI)
        for name in ("physics:mass", "physics:rigidBodyEnabled"):
            if root.GetAttribute(name).IsAuthored():
                root.RemoveProperty(name)

    collider = stage.GetPrimAtPath(splat_target.collider_path(variant))
    mesh = stage.GetPrimAtPath(f"{splat_target.collider_path(variant)}/{splat_collider.COLLIDER_MESH_NAME}")
    if not collider or not mesh:
        return
    if movable:
        method = collider.GetCustomDataByKey(splat_collider.METHOD_KEY)
        approximation = MOVABLE_APPROXIMATION.get(method, DEFAULT_MOVABLE_APPROXIMATION)
        UsdShade.MaterialBindingAPI.Apply(mesh).Bind(
            _physics_material(stage), UsdShade.Tokens.weakerThanDescendants, "physics"
        )
    else:
        approximation = FIXED_APPROXIMATION
    UsdPhysics.MeshCollisionAPI(mesh).CreateApproximationAttr().Set(approximation)


def apply(stage, movable):
    """보이는 variant에만 movable을 적용하고, 나머지는 고정함."""
    shown = splat_target.shown_variant(stage)
    for variant in splat_target.VARIANTS:
        set_movable(stage, variant, movable and variant == shown)
