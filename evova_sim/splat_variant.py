"""3DGS 원본(raw)과 편집본(edited)을 전환함.

data/<variant>/<이름>.ply를 같은 이름의 _splat.usdc로 변환해서 splat prim이 참조하게 함.
편집본은 EVOVA에서 원본과 같은 좌표로 내보낸다고 보고, 배치 보정은 그대로 씀.
변환은 수십 초 걸릴 수 있어서 백그라운드 스레드에서 하고, 참조 교체는 메인 스레드에서 함.
"""

import os
import threading

import omni.kit.app

VARIANTS = ("raw", "edited")
SPLAT_SUFFIX = "_splat.usdc"
SPLAT_PRIM_NAME = "Splat"
SPLAT_UP_AXIS = "Z"  # 메타데이터만 장면과 맞춤 (점 좌표는 원본 축 그대로)


def variant_files(project_root, name, variant):
    folder = os.path.join(project_root, "data", variant)
    return os.path.join(folder, f"{name}.ply"), os.path.join(folder, f"{name}{SPLAT_SUFFIX}")


def convert(ply_path, usdc_path):
    from omni.kit.converter.gsplat import read_ply, write_gaussian_splat_usd

    data = read_ply(ply_path)
    write_gaussian_splat_usd(data, usdc_path, source_file=ply_path, prim_name=SPLAT_PRIM_NAME, up_axis=SPLAT_UP_AXIS)


def set_splat_reference(stage, splat_path, usdc_path):
    prim = stage.GetPrimAtPath(splat_path)
    if not prim:
        prim = stage.DefinePrim(splat_path)
    root_dir = os.path.dirname(stage.GetRootLayer().realPath)
    refs = prim.GetReferences()
    refs.ClearReferences()
    refs.AddReference(os.path.relpath(usdc_path, root_dir).replace(os.sep, "/"))


def switch_variant(stage, splat_path, project_root, name, variant, on_status, on_done):
    """variant로 splat 참조를 바꿈. 변환이 필요하면 백그라운드에서 변환한 뒤 바꿈.

    on_status(text)는 진행 상황, on_done(usdc_path or None)은 끝났을 때 메인 스레드에서 불림.
    이미 변환된 .usdc가 있으면 다시 변환하지 않음 (참조 중인 파일을 덮어쓰면 Isaac Sim이 튕길 수 있음).
    ply를 고쳤다면 .usdc를 지운 뒤 다시 전환함.
    """
    ply_path, usdc_path = variant_files(project_root, name, variant)

    def apply():
        set_splat_reference(stage, splat_path, usdc_path)
        on_done(usdc_path)

    if os.path.exists(usdc_path):
        apply()
        return
    if not os.path.exists(ply_path):
        on_status(f"Missing {variant} ply: data/{variant}/{name}.ply")
        on_done(None)
        return

    on_status(f"Converting {variant} ply...")
    result = {}

    def work():
        try:
            convert(ply_path, usdc_path)
        except Exception as exc:  # noqa: BLE001 — 실패 원인을 UI에 보여주기 위함
            result["error"] = exc
        result["done"] = True

    threading.Thread(target=work, daemon=True).start()
    holder = {}

    def poll(_event):
        if not result.get("done"):
            return
        holder["sub"].unsubscribe()
        if "error" in result:
            on_status(f"Convert failed: {result['error']}")
            on_done(None)
        else:
            apply()

    holder["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(poll)
