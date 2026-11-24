"""EVOVA 시연용 제어판.

차량 자리에 3DGS 원본(Raw)이나 편집본(Edited)을 골라 보여줌.
충돌체 생성 애니메이션과 같은 조건의 자동 주행도 버튼으로 진행함.
차량 자리(/World/CarSlot)를 뷰포트에서 옮기거나 돌리면 3DGS도 그 위치와 방향을 따름.
고른 3DGS는 미리 땅 아래에 불러 두므로 Load는 바로 바뀜. 새 파일을 처음 그릴 때만 진행 막대를 띄움.
evova_sim 모듈을 매번 새로 불러와서, 모듈을 고친 내용이 바로 반영됨.
"""

import builtins
import importlib
import math
import os
import shutil
import sys
import time
from types import SimpleNamespace

import carb.input
import omni.kit.app
import omni.timeline
import omni.ui as ui
import omni.usd
from pxr import UsdGeom

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"
BUILD_DURATION_S = 6.0
DRIVE_SPEED_KMH = 60.0
METHODS = ("convex", "alpha", "voxel")
# 충돌체 메시는 반투명 재질이라 안쪽의 3DGS가 비쳐 보임
SHOW_COLLIDER_MESH = True
NO_FILES = "(no .ply)"
# 무한 로딩 막대 (색은 ABGR)
LOADING_PERIOD_S = 1.6
LOADING_BLOCK_PERCENT = 25
LOADING_TRACK_COLOR = 0xFF303030
LOADING_BLOCK_COLOR = 0xFF20A0E0

RIGHT_MOUSE_BUTTON = 1

WINDOW_KEY = "_evova_demo_window"
STATE_KEY = "_evova_demo_state"
PROGRESS_KEY = "_evova_demo_progress"


def load_modules():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    # 공유 폴더에서는 고친 파일의 수정 시각이 바뀌지 않아 예전 .pyc를 쓰는 경우가 있어서, 캐시를 지우고 만들지 않음
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(PROJECT_ROOT, "evova_sim", "__pycache__"), ignore_errors=True)
    importlib.invalidate_caches()
    import evova_sim.camera_director as camera_director
    import evova_sim.camera_scenarios as camera_scenarios
    import evova_sim.collider_animation as collider_animation
    import evova_sim.display_settings as display_settings
    import evova_sim.display_window as display_window
    import evova_sim.gizmo_wires as gizmo_wires
    import evova_sim.splat_collider as splat_collider
    import evova_sim.splat_target as splat_target
    import evova_sim.vehicle_drive as vehicle_drive

    # 다른 모듈이 쓰는 모듈을 먼저 다시 불러옴
    for module in (
        display_settings,
        gizmo_wires,
        display_window,
        splat_collider,
        collider_animation,
        splat_target,
        vehicle_drive,
        camera_director,
        camera_scenarios,
    ):
        importlib.reload(module)
    return SimpleNamespace(
        collider_animation=collider_animation,
        splat_target=splat_target,
        vehicle_drive=vehicle_drive,
        camera_director=camera_director,
        camera_scenarios=camera_scenarios,
        display_settings=display_settings,
        display_window=display_window,
        gizmo_wires=gizmo_wires,
    )


def main():
    m = load_modules()
    collider_animation, splat_target, vehicle_drive = m.collider_animation, m.splat_target, m.vehicle_drive
    camera_director, camera_scenarios = m.camera_director, m.camera_scenarios
    stage = omni.usd.get_context().get_stage()
    splat_target.ensure_slot(stage)
    director = camera_director.get_director(PROJECT_ROOT)
    # 표시 설정(충돌체 색, 와이어 굵기)을 불러와 장면에 맞춤
    display = m.display_settings.load(PROJECT_ROOT)
    m.display_settings.set_current(display)
    m.display_settings.apply(stage, display)
    # 와이어프레임을 기즈모처럼 그리는 관리자 (표시 방식이 gizmo일 때만 그림)
    m.gizmo_wires.start()
    # 표시 설정 창이 열려 있으면 새로 불러온 코드로 다시 엶 (예전 창이 남아 있으면 새 설정 항목이 안 보임)
    if getattr(builtins, m.display_window.WINDOW_KEY, None):
        m.display_window.show_window(PROJECT_ROOT)

    old = getattr(builtins, WINDOW_KEY, None)
    if old:
        old.destroy()
    old_progress = getattr(builtins, PROGRESS_KEY, None)
    if old_progress:
        old_progress.unsubscribe()
    controller = vehicle_drive.replace_controller(stage)
    vehicle_drive.attach_speed_overlay(controller)

    # variant별 불러온 ply 이름과 보정값. 패널을 다시 띄워도 유지함.
    state = getattr(builtins, STATE_KEY, None) or {}
    # 예전 버전 패널이 남긴 상태에는 없는 항목이 있을 수 있어서 채워 둠
    state.setdefault("alignment", {})
    state.setdefault("warm_until", {})
    state.setdefault("selected", {})
    setattr(builtins, STATE_KEY, state)

    labels = {}
    combos = {}
    progress = {"spacer": None, "label": None, "frame": None}

    def status(key, text):
        labels[key].text = text

    def current_stage():
        return omni.usd.get_context().get_stage()

    # --- 진행 막대 ---

    def update_progress(_event=None):
        now = time.time()
        waiting = {v: t for v, t in state["warm_until"].items() if t > now}
        frame = progress["frame"]
        if not waiting:
            frame.visible = False
            return
        # 렌더러가 다 그렸는지 알 수 없어서 진행률 대신 좌우로 오가는 막대만 보여줌 (끝나는 시점은 실측 시간 기준)
        variant = max(waiting.items(), key=lambda item: item[1])[0]
        phase = 0.5 - 0.5 * math.cos(2 * math.pi * now / LOADING_PERIOD_S)
        frame.visible = True
        progress["spacer"].width = ui.Percent((100 - LOADING_BLOCK_PERCENT) * phase)
        progress["label"].text = f"Loading {variant} 3DGS into renderer..."

    def start_warmup(variant):
        state["warm_until"][variant] = time.time() + splat_target.RENDER_WARMUP_S

    # --- 3DGS ---

    def combo_items(variant):
        return splat_target.list_plys(PROJECT_ROOT, variant) or [NO_FILES]

    def selected(variant):
        """고른 ply 이름. 드롭다운은 화면에 그려질 때 만들어지므로 선택은 state에 따로 기억함."""
        files = splat_target.list_plys(PROJECT_ROOT, variant)
        name = state["selected"].get(variant) or splat_target.loaded_name(current_stage(), variant)
        if name not in files:
            name = files[0] if files else None
        state["selected"][variant] = name
        return name

    def splat_label():
        shown = splat_target.shown_variant(current_stage())
        if not shown:
            return "3DGS: none"
        alignment = state["alignment"].get(shown)
        extra = f" (up {alignment.up}, x{alignment.scale:.2f})" if alignment else ""
        return f"3DGS: {shown} / {splat_target.loaded_name(current_stage(), shown)}{extra}"

    def prepare(variant, then=None):
        """고른 ply를 땅 아래에 미리 불러 둠. 새로 불렀으면 렌더러가 그릴 시간을 진행 막대로 보여줌."""
        name = selected(variant)
        if not name:
            if then:
                status("splat", f"3DGS: no .ply in data/{variant}")
            return
        fallback = state["alignment"].get("raw") if variant == "edited" else None

        def done(alignment, fresh):
            if alignment is None:
                return
            state["alignment"][variant] = alignment
            if fresh:
                start_warmup(variant)
            if then:
                then()

        splat_target.prepare(
            current_stage(),
            PROJECT_ROOT,
            variant,
            name,
            fallback,
            lambda text: status("splat", f"3DGS: {text}"),
            done,
        )

    def on_load(variant):
        omni.timeline.get_timeline_interface().stop()

        def show():
            splat_target.show(current_stage(), variant)
            status("splat", splat_label())
            status("collider", "Collider: none (press Build)")

        prepare(variant, then=show)

    def on_reset_all():
        director.stop()
        vehicle_drive.stop_drive(controller)
        splat_target.show(current_stage(), None)
        status("splat", "3DGS: none")
        status("collider", "Collider: none")

    def on_flip():
        shown = splat_target.shown_variant(current_stage())
        if not shown:
            status("splat", "3DGS: load a 3DGS first")
            return
        splat_target.deactivate_colliders(current_stage())
        name = splat_target.loaded_name(current_stage(), shown)
        state["alignment"][shown] = splat_target.flip(
            current_stage(), PROJECT_ROOT, shown, name, state["alignment"][shown]
        )
        status("splat", splat_label())
        status("collider", "Collider: none (press Build)")

    combo_frames = {}

    def build_combo(variant):
        """ply 목록 드롭다운. 지금 불러와 있는 파일을 선택한 상태로 만듦."""
        items = combo_items(variant)
        current = selected(variant)
        combo = ui.ComboBox(items.index(current) if current in items else 0, *items)
        combos[variant] = (combo, items)

        # 다른 파일을 고르면 기억해 두고 바로 땅 아래에 미리 불러 둠
        def changed(model, _item):
            index = model.get_item_value_model().as_int
            if 0 <= index < len(items) and items[index] != NO_FILES:
                state["selected"][variant] = items[index]
                prepare(variant)

        combo.model.add_item_changed_fn(changed)

    def on_refresh():
        # 드롭다운 항목을 지우고 다시 넣으면 레이아웃이 어긋나서, 드롭다운을 통째로 다시 만듦
        for variant in splat_target.VARIANTS:
            combo_frames[variant].rebuild()
        for variant in splat_target.VARIANTS:
            prepare(variant)

    # --- 충돌체 ---

    method_collection = ui.RadioCollection()

    def on_build():
        shown = splat_target.shown_variant(current_stage())
        if not shown:
            status("collider", "Collider: load a 3DGS first")
            return
        omni.timeline.get_timeline_interface().stop()
        method = METHODS[method_collection.model.as_int]

        def done(_path, collider_file):
            status("collider", f"Collider: {method} ({os.path.basename(collider_file)})")

        animation = collider_animation.animate_splat_collider(
            current_stage(),
            splat_target.splat_path(shown),
            method=method,
            duration_s=BUILD_DURATION_S,
            collider_name=os.path.basename(splat_target.collider_path(shown)),
            visible=SHOW_COLLIDER_MESH,
            on_done=done,
        )
        status("collider", f"Collider: building {method} ({animation.final_mesh.faces} faces)...")

    def on_toggle_collider():
        shown = splat_target.shown_variant(current_stage())
        prim = current_stage().GetPrimAtPath(splat_target.collider_path(shown)) if shown else None
        if not prim or not prim.IsActive():
            status("collider", "Collider: none (press Build)")
            return
        img = UsdGeom.Imageable(prim)
        if img.ComputeVisibility() == UsdGeom.Tokens.invisible:
            img.MakeVisible()
        else:
            img.MakeInvisible()

    # --- 주행 ---

    def on_start():
        vehicle_drive.restart_drive(controller, speed_model.as_float)

    def on_stop():
        director.stop()
        vehicle_drive.stop_drive(controller)

    # --- 카메라 연출 버튼 ---

    director.on_status = lambda text: status("camera", text)

    def camera_button(text, key, action, **kwargs):
        """왼쪽 클릭은 기능만, Shift + 우클릭은 기능과 카메라 시나리오, Ctrl + 우클릭은 지금 시점을 저장함."""

        def on_mouse(_x, _y, button, modifier):
            if button != RIGHT_MOUSE_BUTTON:
                return
            if modifier & carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL:
                frame = camera_scenarios.SHOT_FRAMES.get(key, "slot")
                director.save_shot(key, frame)
                status("camera", f"Camera: saved '{key}' ({frame})")
            elif modifier & carb.input.KEYBOARD_MODIFIER_FLAG_SHIFT:
                action()
                director.play(camera_scenarios.SCENARIOS[key])
                status("camera", f"Camera: playing '{key}'")

        button = ui.Button(text, clicked_fn=action, **kwargs)
        button.set_mouse_pressed_fn(on_mouse)
        return button

    def on_step(c):
        x = c.position[0] if c.position is not None else 0.0
        status("drive", f"Drive: {c.speed_kmh:5.1f} / {c.target_kmh:.0f} km/h, x = {x:6.2f} m")

    controller.add_listener(on_step)

    window = ui.Window("EVOVA Demo", width=480, height=390)
    with window.frame:
        with ui.VStack(spacing=8, height=0):
            camera_button("Reset", "reset", on_reset_all, height=28)
            ui.Separator()
            for variant in splat_target.VARIANTS:
                with ui.HStack(height=26, spacing=6):
                    ui.Label("3DGS" if variant == "raw" else "", width=70)
                    ui.Label(variant.capitalize(), width=50)
                    frame = ui.Frame(height=26)
                    frame.set_build_fn(lambda v=variant: build_combo(v))
                    combo_frames[variant] = frame
                    camera_button("Load", f"load_{variant}", lambda v=variant: on_load(v), width=60)
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                ui.Button("Refresh list", clicked_fn=on_refresh)
                ui.Button("Flip up/down", clicked_fn=on_flip)
                ui.Button("Display...", clicked_fn=lambda: m.display_window.show_window(PROJECT_ROOT))
            progress["frame"] = ui.VStack(height=0, spacing=2, visible=False)
            with progress["frame"]:
                progress["label"] = ui.Label("")
                with ui.ZStack(height=10):
                    ui.Rectangle(style={"background_color": LOADING_TRACK_COLOR})
                    with ui.HStack():
                        progress["spacer"] = ui.Spacer(width=ui.Percent(0))
                        ui.Rectangle(
                            width=ui.Percent(LOADING_BLOCK_PERCENT), style={"background_color": LOADING_BLOCK_COLOR}
                        )
                        ui.Spacer()
            ui.Separator()
            with ui.HStack(height=26, spacing=6):
                ui.Label("Collider", width=70)
                for method in METHODS:
                    ui.RadioButton(text=method.capitalize(), radio_collection=method_collection)
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                camera_button("Build", "build", on_build)
                camera_button("Show / Hide", "toggle", on_toggle_collider)
            ui.Separator()
            with ui.HStack(height=26, spacing=6):
                ui.Label("Drive", width=70)
                speed_model = ui.FloatField(width=60).model
                speed_model.set_value(DRIVE_SPEED_KMH)
                ui.Label("km/h", width=40)
                camera_button("Start", "start", on_start)
                ui.Button("Stop", clicked_fn=on_stop)
            ui.Separator()
            labels["splat"] = ui.Label("")
            labels["collider"] = ui.Label("Collider: (current scene)")
            labels["drive"] = ui.Label("Drive: stopped")
            labels["camera"] = ui.Label("Camera: Shift+Right-click = play, Ctrl+Right-click = save view")

    stream = omni.kit.app.get_app().get_update_event_stream()
    setattr(builtins, PROGRESS_KEY, stream.create_subscription_to_pop(update_progress, name="evova demo progress"))
    setattr(builtins, WINDOW_KEY, window)

    # 두 3DGS를 미리 불러 둠 (Edited가 Raw 보정값을 쓸 수 있도록 Raw 먼저)
    if not splat_target.shown_variant(stage):
        splat_target.show(stage, None)
    prepare("raw", then=lambda: prepare("edited"))
    status("splat", splat_label())
    print("EVOVA Demo panel ready")


main()
