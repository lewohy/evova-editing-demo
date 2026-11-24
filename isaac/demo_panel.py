"""EVOVA 시연용 제어판.

3DGS 원본/편집본 전환, 충돌체 생성 애니메이션, 같은 조건의 자동 주행을 버튼으로 진행함.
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
from pxr import Sdf, UsdGeom

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"
SPLAT_PATH = "/World/Target/Visual/Splat"
SPLAT_NAME = "Audi_S8_2014-brush"
COLLIDER_NAME = "Collider"
BUILD_DURATION_S = 6.0
DRIVE_SPEED_KMH = 40.0
METHODS = ("convex", "alpha", "voxel")
# 충돌체 메시는 반투명 재질이라 안쪽의 3DGS가 비쳐 보임
SHOW_COLLIDER_MESH = True

WINDOW_KEY = "_evova_demo_window"


def load_modules():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    # 공유 폴더에서는 고친 파일의 수정 시각이 바뀌지 않아 예전 .pyc를 쓰는 경우가 있어서, 캐시를 지우고 만들지 않음
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(PROJECT_ROOT, "evova_sim", "__pycache__"), ignore_errors=True)
    importlib.invalidate_caches()
    import evova_sim.collider_animation as collider_animation
    import evova_sim.splat_collider as splat_collider
    import evova_sim.splat_variant as splat_variant
    import evova_sim.vehicle_drive as vehicle_drive

    # 다른 모듈이 쓰는 모듈을 먼저 다시 불러옴
    for module in (splat_collider, collider_animation, splat_variant, vehicle_drive):
        importlib.reload(module)
    return collider_animation, splat_variant, vehicle_drive


def main():
    collider_animation, splat_variant, vehicle_drive = load_modules()
    stage = omni.usd.get_context().get_stage()
    collider_path = Sdf.Path(SPLAT_PATH).GetParentPath().AppendChild(COLLIDER_NAME)

    old = getattr(builtins, WINDOW_KEY, None)
    if old:
        old.destroy()
    controller = vehicle_drive.replace_controller(stage)
    vehicle_drive.attach_speed_overlay(controller)

    labels = {}

    def status(key, text):
        labels[key].text = text

    def current_stage():
        return omni.usd.get_context().get_stage()

    def collider_prim():
        prim = current_stage().GetPrimAtPath(collider_path)
        return prim if prim and prim.IsValid() else None

    def set_collider_visible(visible):
        prim = collider_prim()
        if prim:
            img = UsdGeom.Imageable(prim)
            if visible:
                img.MakeVisible()
            else:
                img.MakeInvisible()

    def on_variant(variant):
        omni.timeline.get_timeline_interface().stop()
        # 붙어 있던 충돌체는 이전 3DGS 기준이라 비활성화함.
        # 숨기기만 하면 물리 디버그 와이어프레임과 충돌은 남으므로, Build로 새로 붙일 때까지 완전히 뺌.
        prim = collider_prim()
        if prim:
            prim.SetActive(False)
        status("collider", "Collider: none (press Build)")

        def done(usdc):
            if usdc:
                status("splat", f"3DGS: {variant} ({os.path.basename(usdc)})")

        splat_variant.switch_variant(
            current_stage(),
            SPLAT_PATH,
            PROJECT_ROOT,
            SPLAT_NAME,
            variant,
            lambda text: status("splat", f"3DGS: {text}"),
            done,
        )

    method_collection = ui.RadioCollection()

    def on_build():
        omni.timeline.get_timeline_interface().stop()
        method = METHODS[method_collection.model.as_int]
        status("collider", f"Collider: building {method}...")

        def done(_path, collider_file):
            status("collider", f"Collider: {method} ({os.path.basename(collider_file)})")

        animation = collider_animation.animate_splat_collider(
            current_stage(),
            SPLAT_PATH,
            method=method,
            duration_s=BUILD_DURATION_S,
            collider_name=COLLIDER_NAME,
            visible=SHOW_COLLIDER_MESH,
            on_done=done,
        )
        status("collider", f"Collider: building {method} ({animation.final_mesh.faces} faces)...")

    def on_toggle_collider():
        prim = collider_prim()
        if not prim or not prim.IsActive():
            status("collider", "Collider: none (press Build)")
            return
        visible = UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible
        set_collider_visible(not visible)

    def on_start():
        vehicle_drive.restart_drive(controller, speed_model.as_float)

    def on_reset():
        vehicle_drive.stop_drive(controller)

    def on_step(c):
        x = c.position[0] if c.position is not None else 0.0
        status("drive", f"Drive: {c.speed_kmh:5.1f} / {c.target_kmh:.0f} km/h, x = {x:6.2f} m")

    controller.add_listener(on_step)

    window = ui.Window("EVOVA Demo", width=460, height=250)
    with window.frame:
        with ui.VStack(spacing=8, height=0):
            with ui.HStack(height=26, spacing=6):
                ui.Label("3DGS", width=70)
                ui.Button("Raw", clicked_fn=lambda: on_variant("raw"))
                ui.Button("Edited", clicked_fn=lambda: on_variant("edited"))
            with ui.HStack(height=26, spacing=6):
                ui.Label("Collider", width=70)
                for method in METHODS:
                    ui.RadioButton(text=method.capitalize(), radio_collection=method_collection)
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                ui.Button("Build", clicked_fn=on_build)
                ui.Button("Show / Hide", clicked_fn=on_toggle_collider)
            with ui.HStack(height=26, spacing=6):
                ui.Label("Drive", width=70)
                speed_model = ui.FloatField(width=60).model
                speed_model.set_value(DRIVE_SPEED_KMH)
                ui.Label("km/h", width=40)
                ui.Button("Start", clicked_fn=on_start)
                ui.Button("Reset", clicked_fn=on_reset)
            ui.Separator()
            labels["splat"] = ui.Label("3DGS: (current scene)")
            labels["collider"] = ui.Label("Collider: (current scene)")
            labels["drive"] = ui.Label("Drive: stopped")

    setattr(builtins, WINDOW_KEY, window)
    print("EVOVA Demo panel ready")


main()
