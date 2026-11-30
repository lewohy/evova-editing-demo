"""주행 장면의 도로 겉모습과 조명: 아스팔트, 차선, 연석, 보도, 잔디, 가로등, 하늘, 해.

모두 보이기만 하고 충돌은 없음. 주행은 숨긴 Ground Plane(높이 0) 위에서 함.
도로는 X축을 따라 놓이고 가운데 선이 y = 0임. 아스팔트 윗면이 높이 0임.
바닥은 상자 메시에 월드 좌표로 UV를 넣어서, 재질의 텍스처가 TILE 길이마다 반복되게 함.
재질과 하늘 사진은 Isaac Sim 에셋 서버에서 받으므로 인터넷이 필요함.
"""

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt

from . import scene_base

ROAD_PATH = "/World/Road"
LOOKS_PATH = f"{ROAD_PATH}/Looks"
SKY_PATH = "/World/Sky"

# 도로 단면 (가운데에서 바깥쪽으로)
ROAD_LENGTH = 400.0
ROAD_WIDTH = 8.0
ROAD_THICKNESS = 0.1
EDGE_LINE_INSET = 0.3  # 아스팔트 끝에서 바깥 차선까지
LINE_WIDTH = 0.15
LINE_HEIGHT = 0.003  # 차선을 아스팔트 위로 띄우는 높이 (겹쳐서 깜빡이지 않게)
DASH_LENGTH = 3.0
DASH_GAP = 3.0
CURB_WIDTH = 0.2
CURB_HEIGHT = 0.15
SIDEWALK_WIDTH = 3.0
GRASS_WIDTH = 80.0
GRASS_HEIGHT = 0.1

# 가로등. 3DGS 차 둘레의 카메라 시점을 가리지 않도록 차(x = 60) 근처를 비움.
LAMP_SPACING = 30.0
LAMP_FIRST_X = -195.0
LAMP_CLEAR_X = (40.0, 72.0)
LAMP_CURB_OFFSET = 0.5  # 연석 바깥에서 기둥까지
LAMP_HEIGHT = 8.0
LAMP_POLE_RADIUS = 0.08
LAMP_ARM_LENGTH = 1.8
LAMP_HEAD_SIZE = (0.6, 0.25, 0.12)

# 재질. 이름은 Isaac Sim 에셋 서버의 경로이고, 텍스처는 TILE 미터마다 한 번 반복됨.
OMNI_PBR = ("OmniPBR.mdl", "OmniPBR")
ASPHALT_MDL = ("/Isaac/Materials/Base/Natural/Asphalt.mdl", "Asphalt")
ASPHALT_TILE = 4.0
ASPHALT_ROUGHNESS = 0.8
CURB_MDL = ("/Isaac/Materials/Base/Masonry/Concrete_Polished.mdl", "Concrete_Polished")
CURB_TILE = 1.0
CURB_ROUGHNESS = 0.8  # 원래 재질은 광택 바닥이라 무광으로 바꿈
SIDEWALK_MDL = ("/Isaac/Materials/Base/Masonry/Brick_Pavers.mdl", "Brick_Pavers")
SIDEWALK_TILE = 1.5
GRASS_TEXTURE = "/Isaac/Materials/Textures/Patterns/nv_grass.jpg"
GRASS_TILE = 6.0
GRASS_ROUGHNESS = 0.9
EDGE_LINE_COLOR = (0.75, 0.75, 0.72)
CENTER_LINE_COLOR = (0.8, 0.62, 0.12)
LINE_ROUGHNESS = 0.6
LAMP_COLOR = (0.35, 0.36, 0.38)
LAMP_ROUGHNESS = 0.4
LAMP_METALLIC = 0.6

# 하늘: 도로 풍경 HDRI. 배경과 함께 주변광을 줌.
# 장면의 기본 방향광은 빼고 약한 해(scene_base.add_sun)만 더함. 방향광이 세면 바닥 질감이 하얗게 날아감.
SKY_TEXTURE = "/Isaac/Environments/Skies/DomeLights/Clear/mealie_road.hdr"
SKY_INTENSITY = 1200.0
SUN_INTENSITY = 600.0


# --- 재질 ---


def _material(stage, name, mdl, inputs):
    """MDL 재질을 만듦. mdl은 (파일, 재질 이름)이고 파일이 /로 시작하면 에셋 서버 경로임."""
    path = f"{LOOKS_PATH}/{name}"
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    source, sub = mdl
    shader.SetSourceAsset(Sdf.AssetPath(scene_base.asset_url(source) if source.startswith("/") else source), "mdl")
    shader.SetSourceAssetSubIdentifier(sub, "mdl")
    for key, value in inputs.items():
        if isinstance(value, Sdf.AssetPath):
            # 색 텍스처만 넘기므로 sRGB로 읽게 함 (지정하지 않으면 jpg가 선형으로 읽혀 색이 바램)
            texture = shader.CreateInput(key, Sdf.ValueTypeNames.Asset)
            texture.Set(value)
            texture.GetAttr().SetColorSpace("sRGB")
        elif isinstance(value, tuple):
            shader.CreateInput(key, Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*value))
        else:
            shader.CreateInput(key, Sdf.ValueTypeNames.Float).Set(float(value))
    out = shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    for output in ("surface", "displacement", "volume"):
        getattr(material, f"Create{output.capitalize()}Output")("mdl").ConnectToSource(out)
    return material


def _color(stage, name, color, roughness, metallic=0.0):
    return _material(
        stage,
        name,
        OMNI_PBR,
        {"diffuse_color_constant": color, "reflection_roughness_constant": roughness, "metallic_constant": metallic},
    )


# --- 메시 ---


def _slabs(stage, path, boxes, tile, material, top_only=False):
    """상자들((x0, x1, y0, y1, z0, z1), ...)을 메시 하나로 만듦. 밑면은 안 보이므로 뺌.

    UV는 월드 좌표를 tile로 나눈 값이라 상자 크기와 상관없이 텍스처가 같은 크기로 반복됨.
    """
    points, counts, indices, uvs = [], [], [], []

    def face(corners, uv):
        indices.extend(range(len(points), len(points) + 4))
        points.extend(corners)
        uvs.extend((u / tile, v / tile) for u, v in uv)
        counts.append(4)

    for x0, x1, y0, y1, z0, z1 in boxes:
        face([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
        if top_only:
            continue
        face([(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)], [(x0, z0), (x1, z0), (x1, z1), (x0, z1)])
        face([(x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)], [(x1, z0), (x0, z0), (x0, z1), (x1, z1)])
        face([(x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)], [(y1, z0), (y0, z0), (y0, z1), (y1, z1)])
        face([(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)], [(y0, z0), (y1, z0), (y1, z1), (y0, z1)])
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.array(points, dtype=np.float32)))
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
    st.Set(Vt.Vec2fArray.FromNumpy(np.array(uvs, dtype=np.float32)))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh


def _both_sides(y0, y1):
    """가운데 선에서 y0..y1만큼 떨어진 띠를 왼쪽(+y)과 오른쪽(-y)에 하나씩 둠."""
    return [(y0, y1), (-y1, -y0)]


# --- 만들기 ---


def _lamps(stage, material):
    root = UsdGeom.Xform.Define(stage, f"{ROAD_PATH}/Lamps")
    UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(material)
    y = ROAD_WIDTH / 2 + CURB_WIDTH + LAMP_CURB_OFFSET
    x = LAMP_FIRST_X
    i = 0
    while x < ROAD_LENGTH / 2:
        if not LAMP_CLEAR_X[0] <= x <= LAMP_CLEAR_X[1]:
            for side, sign in (("L", 1), ("R", -1)):
                lamp = UsdGeom.Xform.Define(stage, f"{root.GetPath()}/Lamp{side}_{i}")
                UsdGeom.XformCommonAPI(lamp).SetTranslate(Gf.Vec3d(x, sign * y, 0.0))
                pole = UsdGeom.Cylinder.Define(stage, f"{lamp.GetPath()}/Pole")
                pole.CreateRadiusAttr(LAMP_POLE_RADIUS)
                pole.CreateHeightAttr(LAMP_HEIGHT)
                UsdGeom.XformCommonAPI(pole).SetTranslate(Gf.Vec3d(0, 0, LAMP_HEIGHT / 2))
                # 팔과 등은 도로 쪽으로 뻗음
                arm = UsdGeom.Cube.Define(stage, f"{lamp.GetPath()}/Arm")
                arm.CreateSizeAttr(1.0)
                UsdGeom.XformCommonAPI(arm).SetTranslate(Gf.Vec3d(0, -sign * LAMP_ARM_LENGTH / 2, LAMP_HEIGHT))
                UsdGeom.XformCommonAPI(arm).SetScale(Gf.Vec3f(0.08, LAMP_ARM_LENGTH, 0.08))
                head = UsdGeom.Cube.Define(stage, f"{lamp.GetPath()}/Head")
                head.CreateSizeAttr(1.0)
                hx, hy, hz = LAMP_HEAD_SIZE
                UsdGeom.XformCommonAPI(head).SetTranslate(Gf.Vec3d(0, -sign * LAMP_ARM_LENGTH, LAMP_HEIGHT - hz / 2))
                UsdGeom.XformCommonAPI(head).SetScale(Gf.Vec3f(hy, hx, hz))
        x += LAMP_SPACING
        i += 1


def build_lights(stage):
    scene_base.add_sun(stage, intensity=SUN_INTENSITY)
    sky = UsdLux.DomeLight.Define(stage, SKY_PATH)
    sky.CreateIntensityAttr(SKY_INTENSITY)
    sky.CreateTextureFileAttr(Sdf.AssetPath(scene_base.asset_url(SKY_TEXTURE)))
    sky.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
    return sky


def build(stage):
    UsdGeom.Xform.Define(stage, ROAD_PATH)
    UsdGeom.Scope.Define(stage, LOOKS_PATH)
    half_l = ROAD_LENGTH / 2
    half_w = ROAD_WIDTH / 2
    asphalt = _material(stage, "Asphalt", ASPHALT_MDL, {"reflection_roughness_constant": ASPHALT_ROUGHNESS})
    curb = _material(
        stage,
        "Curb",
        CURB_MDL,
        {"reflection_roughness_constant": CURB_ROUGHNESS, "reflection_roughness_texture_influence": 0.0},
    )
    sidewalk = _material(stage, "Sidewalk", SIDEWALK_MDL, {})
    grass = _material(
        stage,
        "Grass",
        OMNI_PBR,
        {
            "diffuse_texture": Sdf.AssetPath(scene_base.asset_url(GRASS_TEXTURE)),
            "reflection_roughness_constant": GRASS_ROUGHNESS,
        },
    )
    _slabs(
        stage, f"{ROAD_PATH}/Asphalt", [(-half_l, half_l, -half_w, half_w, -ROAD_THICKNESS, 0.0)], ASPHALT_TILE, asphalt
    )

    curb_in, curb_out = half_w, half_w + CURB_WIDTH
    walk_out = curb_out + SIDEWALK_WIDTH
    curb_boxes = [(-half_l, half_l, y0, y1, -ROAD_THICKNESS, CURB_HEIGHT) for y0, y1 in _both_sides(curb_in, curb_out)]
    _slabs(stage, f"{ROAD_PATH}/Curb", curb_boxes, CURB_TILE, curb)
    walk_boxes = [(-half_l, half_l, y0, y1, -ROAD_THICKNESS, CURB_HEIGHT) for y0, y1 in _both_sides(curb_out, walk_out)]
    _slabs(stage, f"{ROAD_PATH}/Sidewalk", walk_boxes, SIDEWALK_TILE, sidewalk)
    grass_boxes = [
        (-half_l, half_l, y0, y1, -ROAD_THICKNESS, GRASS_HEIGHT)
        for y0, y1 in _both_sides(walk_out, walk_out + GRASS_WIDTH)
    ]
    _slabs(stage, f"{ROAD_PATH}/Grass", grass_boxes, GRASS_TILE, grass)

    edge_y = half_w - EDGE_LINE_INSET
    edges = [(-half_l, half_l, y - LINE_WIDTH / 2, y + LINE_WIDTH / 2, 0.0, LINE_HEIGHT) for y in (edge_y, -edge_y)]
    edge_material = _color(stage, "EdgeLine", EDGE_LINE_COLOR, LINE_ROUGHNESS)
    _slabs(stage, f"{ROAD_PATH}/EdgeLines", edges, 1.0, edge_material, top_only=True)
    dashes = []
    x = -half_l
    while x + DASH_LENGTH <= half_l:
        dashes.append((x, x + DASH_LENGTH, -LINE_WIDTH / 2, LINE_WIDTH / 2, 0.0, LINE_HEIGHT))
        x += DASH_LENGTH + DASH_GAP
    center_material = _color(stage, "CenterLine", CENTER_LINE_COLOR, LINE_ROUGHNESS)
    _slabs(stage, f"{ROAD_PATH}/CenterLine", dashes, 1.0, center_material, top_only=True)

    _lamps(stage, _color(stage, "Lamp", LAMP_COLOR, LAMP_ROUGHNESS, LAMP_METALLIC))
    build_lights(stage)
