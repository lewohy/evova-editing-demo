"""EVOVA 시연용 제어판.

차량 자리에 3DGS 원본(Raw)이나 편집본(Edited)을 골라 불러옴.
충돌체 생성 애니메이션과 같은 조건의 자동 주행도 버튼으로 진행함.
차량 자리(/World/CarSlot)를 뷰포트에서 옮기거나 돌리면 불러온 3DGS도 그 위치와 방향을 따름.
evova_sim 모듈을 매번 새로 불러와서, 모듈을 고친 내용이 바로 반영됨.
"""

import builtins
import importlib
import os
import shutil
import sys

import omni.timeline
import omni.ui as ui
import omni.usd
from pxr import UsdGeom

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"
BUILD_DURATION_S = 6.0
DRIVE_SPEED_KMH = 40.0
METHODS = ("convex", "alpha", "voxel")
# 충돌체 메시는 반투명 재질이라 안쪽의 3DGS가 비쳐 보임
SHOW_COLLIDER_MESH = True
NO_FILES = "(no .ply)"

WINDOW_KEY = "_evova_demo_window"
STATE_KEY = "_evova_demo_state"


def load_modules():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    # 공유 폴더에서는 고친 파일의 수정 시각이 바뀌지 않아 예전 .pyc를 쓰는 경우가 있어서, 캐시를 지우고 만들지 않음
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(PROJECT_ROOT, "evova_sim", "__pycache__"), ignore_errors=True)
    importlib.invalidate_caches()
    import evova_sim.collider_animation as collider_animation
    import evova_sim.splat_collider as splat_collider
    import evova_sim.splat_target as splat_target
    import evova_sim.vehicle_drive as vehicle_drive

    # 다른 모듈이 쓰는 모듈을 먼저 다시 불러옴
    for module in (splat_collider, collider_animation, splat_target, vehicle_drive):
        importlib.reload(module)
    return collider_animation, splat_target, vehicle_drive


def main():
    collider_animation, splat_target, vehicle_drive = load_modules()
    stage = omni.usd.get_context().get_stage()
    splat_target.ensure_slot(stage)

    old = getattr(builtins, WINDOW_KEY, None)
    if old:
        old.destroy()
    controller = vehicle_drive.replace_controller(stage)
    vehicle_drive.attach_speed_overlay(controller)

    # 불러온 3DGS 정보 (Flip과 Edited의 보정값 대체용). 패널을 다시 띄워도 유지함.
    state = getattr(builtins, STATE_KEY, None) or {"loaded": None, "raw_alignment": None}
    setattr(builtins, STATE_KEY, state)

    labels = {}
    combos = {}

    def status(key, text):
        labels[key].text = text

    def current_stage():
        return omni.usd.get_context().get_stage()

    def collider_prim():
        prim = current_stage().GetPrimAtPath(splat_target.COLLIDER_PATH)
        return prim if prim and prim.IsValid() else None

    def combo_items(variant):
        return splat_target.list_plys(PROJECT_ROOT, variant) or [NO_FILES]

    def selected(variant):
        combo, items = combos[variant]
        index = combo.model.get_item_value_model().as_int
        name = items[index] if 0 <= index < len(items) else NO_FILES
        return None if name == NO_FILES else name

    def on_reset_all():
        vehicle_drive.stop_drive(controller)
        splat_target.reset(current_stage())
        state["loaded"] = None
        status("splat", "3DGS: none")
        status("collider", "Collider: none")

    def on_load(variant):
        name = selected(variant)
        if not name:
            status("splat", f"3DGS: no {variant} .ply in data/{variant}")
            return
        omni.timeline.get_timeline_interface().stop()
        # 붙어 있던 충돌체는 이전 3DGS 기준이라 비활성화함 (숨기기만 하면 물리 디버그 와이어프레임과 충돌이 남음)
        status("collider", "Collider: none (press Build)")
        fallback = state["raw_alignment"] if variant == "edited" else None

        def done(alignment):
            if alignment is None:
                return
            state["loaded"] = {"variant": variant, "name": name, "alignment": alignment}
            if variant == "raw":
                state["raw_alignment"] = alignment
            status("splat", f"3DGS: {variant} / {name} (up {alignment.up}, x{alignment.scale:.2f})")

        splat_target.load_splat(
            current_stage(),
            PROJECT_ROOT,
            variant,
            name,
            fallback,
            lambda text: status("splat", f"3DGS: {text}"),
            done,
        )

    def on_flip():
        loaded = state["loaded"]
        if not loaded:
            status("splat", "3DGS: load a 3DGS first")
            return
        splat_target.deactivate_collider(current_stage())
        status("collider", "Collider: none (press Build)")
        alignment = splat_target.flip_loaded(
            current_stage(), PROJECT_ROOT, loaded["variant"], loaded["name"], loaded["alignment"]
        )
        loaded["alignment"] = alignment
        if loaded["variant"] == "raw":
            state["raw_alignment"] = alignment
        status("splat", f"3DGS: {loaded['variant']} / {loaded['name']} (up {alignment.up}, x{alignment.scale:.2f})")

    def on_refresh():
        for variant in splat_target.VARIANTS:
            combo, _ = combos[variant]
            model = combo.model
            for item in model.get_item_children():
                model.remove_item(item)
            items = combo_items(variant)
            for name in items:
                model.append_child_item(None, ui.SimpleStringModel(name))
            combos[variant] = (combo, items)

    method_collection = ui.RadioCollection()

    def on_build():
        if not state["loaded"]:
            status("collider", "Collider: load a 3DGS first")
            return
        omni.timeline.get_timeline_interface().stop()
        method = METHODS[method_collection.model.as_int]

        def done(_path, collider_file):
            status("collider", f"Collider: {method} ({os.path.basename(collider_file)})")

        animation = collider_animation.animate_splat_collider(
            current_stage(),
            splat_target.SPLAT_PATH,
            method=method,
            duration_s=BUILD_DURATION_S,
            collider_name=os.path.basename(splat_target.COLLIDER_PATH),
            visible=SHOW_COLLIDER_MESH,
            on_done=done,
        )
        status("collider", f"Collider: building {method} ({animation.final_mesh.faces} faces)...")

    def on_toggle_collider():
        prim = collider_prim()
        if not prim or not prim.IsActive():
            status("collider", "Collider: none (press Build)")
            return
        img = UsdGeom.Imageable(prim)
        if img.ComputeVisibility() == UsdGeom.Tokens.invisible:
            img.MakeVisible()
        else:
            img.MakeInvisible()

    def on_start():
        vehicle_drive.restart_drive(controller, speed_model.as_float)

    def on_stop():
        vehicle_drive.stop_drive(controller)

    def on_step(c):
        x = c.position[0] if c.position is not None else 0.0
        status("drive", f"Drive: {c.speed_kmh:5.1f} / {c.target_kmh:.0f} km/h, x = {x:6.2f} m")

    controller.add_listener(on_step)

    window = ui.Window("EVOVA Demo", width=480, height=330)
    with window.frame:
        with ui.VStack(spacing=8, height=0):
            ui.Button("Reset", height=28, clicked_fn=on_reset_all)
            ui.Separator()
            for variant in splat_target.VARIANTS:
                with ui.HStack(height=26, spacing=6):
                    ui.Label("3DGS" if variant == "raw" else "", width=70)
                    ui.Label(variant.capitalize(), width=50)
                    items = combo_items(variant)
                    combos[variant] = (ui.ComboBox(0, *items), items)
                    ui.Button("Load", width=60, clicked_fn=lambda v=variant: on_load(v))
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                ui.Button("Refresh list", clicked_fn=on_refresh)
                ui.Button("Flip up/down", clicked_fn=on_flip)
            ui.Separator()
            with ui.HStack(height=26, spacing=6):
                ui.Label("Collider", width=70)
                for method in METHODS:
                    ui.RadioButton(text=method.capitalize(), radio_collection=method_collection)
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                ui.Button("Build", clicked_fn=on_build)
                ui.Button("Show / Hide", clicked_fn=on_toggle_collider)
            ui.Separator()
            with ui.HStack(height=26, spacing=6):
                ui.Label("Drive", width=70)
                speed_model = ui.FloatField(width=60).model
                speed_model.set_value(DRIVE_SPEED_KMH)
                ui.Label("km/h", width=40)
                ui.Button("Start", clicked_fn=on_start)
                ui.Button("Stop", clicked_fn=on_stop)
            ui.Separator()
            labels["splat"] = ui.Label("3DGS: (current scene)")
            labels["collider"] = ui.Label("Collider: (current scene)")
            labels["drive"] = ui.Label("Drive: stopped")

    setattr(builtins, WINDOW_KEY, window)
    print("EVOVA Demo panel ready")


main()
