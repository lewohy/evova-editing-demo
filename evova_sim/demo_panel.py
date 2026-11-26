"""EVOVA 시연용 제어판.

차량 자리에 3DGS 원본(Raw)이나 편집본(Edited)을 골라 보여줌.
충돌체 생성 애니메이션과 같은 조건의 자동 주행도 버튼으로 진행함.
차량 자리(/World/CarSlot)를 뷰포트에서 옮기거나 돌리면 3DGS도 그 위치와 방향을 따름.
고른 3DGS는 미리 땅 아래에 불러 두므로 Load는 바로 바뀜. 새 파일을 처음 그릴 때만 로딩 막대를 띄움.
확장 기능(exts/evova.demo)과 isaac/demo_panel.py가 loader.reload_all()로 모듈을 새로 불러온 뒤 show()를 부름.
"""

import builtins
import json
import math
import os
import time

import carb.input
import omni.kit.app
import omni.timeline
import omni.ui as ui
import omni.usd
from pxr import UsdGeom

from . import (
    camera_director,
    camera_scenarios,
    collider_animation,
    display_settings,
    display_window,
    gizmo_wires,
    splat_target,
    target_physics,
    vehicle_drive,
)

BUILD_DURATION_S = 6.0
# 주행 속도 기본값. 제어판에서 바꾼 값은 DRIVE_SETTINGS_FILE에 저장되어 다음에 열 때도 쓰임.
DRIVE_SPEED_KMH = 60.0
DRIVE_SETTINGS_FILE = os.path.join("scenes", "drive_settings.json")
# 3DGS 차가 부딪히면 밀리게 할지의 기본값. 제어판에서 바꾼 값도 DRIVE_SETTINGS_FILE에 저장됨.
MOVABLE_CAR = False
METHODS = ("convex", "alpha", "voxel")
# 충돌체 메시는 반투명 재질이라 안쪽의 3DGS가 비쳐 보임
SHOW_COLLIDER_MESH = True
NO_FILES = "(no .ply)"
# 무한 로딩 막대 (색은 ABGR)
LOADING_PERIOD_S = 1.6
LOADING_BLOCK_PERCENT = 25
LOADING_TRACK_COLOR = 0xFF303030
LOADING_BLOCK_COLOR = 0xFF20A0E0

LEFT_MOUSE_BUTTON = 0
RIGHT_MOUSE_BUTTON = 1
# 작업 중에도 누를 수 있는 버튼 (진행 중인 작업을 멈춤). 나머지는 작업이 끝날 때까지 막음.
FREE_KEYS = ("reset",)
# 주행은 이 속도를 넘었다가 거의 멈추면(충돌 등) 끝난 것으로 봄
DRIVE_MOVING_KMH = 5.0
DRIVE_STOPPED_KMH = 0.5
DRIVE_START_TIMEOUT_S = 10.0
# 카메라 시나리오가 있는 버튼은 은은한 테두리로 구분함 (색은 ABGR, 앞 두 자리가 불투명도)
CAMERA_BUTTON_STYLE = {"border_width": 1, "border_color": 0x8020A0E0, "border_radius": 3}
CAMERA_BUTTON_TOOLTIP = "Shift+Click: run with camera scenario\nCtrl+Right-click: save current view as its shot"

WINDOW_KEY = "_evova_demo_window"
STATE_KEY = "_evova_demo_state"
PROGRESS_KEY = "_evova_demo_progress"


def load_drive_settings(project_root):
    """저장해 둔 주행 설정. 파일이 없거나 값이 잘못된 항목은 기본값을 씀."""
    settings = {"speed_kmh": DRIVE_SPEED_KMH, "movable_car": MOVABLE_CAR}
    try:
        with open(os.path.join(project_root, DRIVE_SETTINGS_FILE), encoding="utf-8") as f:
            saved = json.load(f)
    except (OSError, ValueError):
        return settings
    try:
        speed = float(saved.get("speed_kmh", DRIVE_SPEED_KMH))
        settings["speed_kmh"] = speed if speed > 0 else DRIVE_SPEED_KMH
    except (TypeError, ValueError):
        pass
    settings["movable_car"] = bool(saved.get("movable_car", MOVABLE_CAR))
    return settings


def load_drive_speed(project_root):
    return load_drive_settings(project_root)["speed_kmh"]


def save_drive_setting(project_root, key, value):
    settings = load_drive_settings(project_root)
    settings[key] = value
    with open(os.path.join(project_root, DRIVE_SETTINGS_FILE), "w", encoding="utf-8") as f:
        json.dump(settings, f, indent=2)


def close():
    """제어판과 제어판이 띄운 것들(주행 제어, 속도 표시, 기즈모 선, 카메라 연출, 표시 설정 창)을 정리함."""
    for key in (WINDOW_KEY, display_window.WINDOW_KEY):
        window = getattr(builtins, key, None)
        if window:
            window.destroy()
            delattr(builtins, key)
    progress = getattr(builtins, PROGRESS_KEY, None)
    if progress:
        progress.unsubscribe()
        delattr(builtins, PROGRESS_KEY)
    director = getattr(builtins, camera_director.DIRECTOR_KEY, None)
    if director:
        director.stop()
    controller = getattr(builtins, vehicle_drive.CONTROLLER_KEY, None)
    if controller:
        controller.shutdown()
        delattr(builtins, vehicle_drive.CONTROLLER_KEY)
    vehicle_drive.remove_speed_overlay()
    wires = getattr(builtins, gizmo_wires.MANAGER_KEY, None)
    if wires:
        wires.shutdown()
        delattr(builtins, gizmo_wires.MANAGER_KEY)


def show(project_root):
    """제어판을 띄움. 이미 떠 있으면 정리하고 새로 띄움."""
    stage = omni.usd.get_context().get_stage()
    splat_target.ensure_slot(stage)
    director = camera_director.get_director(project_root)
    # 표시 설정(충돌체 색, 와이어 굵기)을 불러와 장면에 맞춤
    display = display_settings.load(project_root)
    display_settings.set_current(display)
    display_settings.apply(stage, display)
    # 와이어프레임을 기즈모처럼 그리는 관리자 (표시 방식이 gizmo일 때만 그림)
    gizmo_wires.start()
    # 표시 설정 창이 열려 있으면 새로 불러온 코드로 다시 엶 (예전 창이 남아 있으면 새 설정 항목이 안 보임)
    if getattr(builtins, display_window.WINDOW_KEY, None):
        display_window.show_window(project_root)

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
        labels[key].tooltip = text

    def current_stage():
        return omni.usd.get_context().get_stage()

    # --- 진행 중인 작업 ---
    # 같은 버튼을 다시 누르면 취소하고 새로 시작하고, 다른 버튼은 끝날 때까지 막음 (Reset, Stop은 언제나 됨)

    task = {"key": None, "running": None, "locked": None}
    lockable = []  # (버튼 키 또는 None, 위젯). 작업 중에는 그 작업의 버튼만 켜 둠.
    build = {"running": False}
    loads = {}  # variant → 지금 유효한 Load 표식. 다시 누르거나 취소하면 이전 Load는 끝나도 무시함.
    drive = {"active": False, "moved": False, "started": 0.0}

    def cancel_task():
        director.stop()
        if build["running"]:
            collider_animation.cancel()
            build["running"] = False
            state["busy"] = None
        loads.clear()
        task["key"] = task["running"] = None

    def begin_task(key, running):
        # 카메라 시나리오가 재생 중이면 그것도 작업이 진행 중인 것으로 봄
        task["key"] = key
        task["running"] = lambda: (running is not None and running()) or director.playing

    def update_task():
        if task["key"] and not task["running"]():
            task["key"] = task["running"] = None
        locked = task["key"]
        if locked == task["locked"]:
            return
        task["locked"] = locked
        for key, widget in lockable:
            widget.enabled = not locked or key == locked
        for combo, _items in combos.values():
            combo.enabled = not locked

    def drive_running():
        if not drive["active"]:
            return False
        elapsed = time.time() - drive["started"]
        # 출발 직후 한 프레임은 타임라인이 아직 멈춰 있음
        if elapsed > 1.0 and not omni.timeline.get_timeline_interface().is_playing():
            drive["active"] = False
        elif not drive["moved"] and elapsed > DRIVE_START_TIMEOUT_S:
            drive["active"] = False
        return drive["active"]

    # --- 진행 막대 ---

    def update_progress(_event=None):
        """로딩 막대: 충돌체 계산 중이거나 새 3DGS를 렌더러가 그리는 중일 때 보임."""
        update_task()
        now = time.time()
        waiting = {v: t for v, t in state["warm_until"].items() if t > now}
        frame = progress["frame"]
        if state.get("busy"):
            text = state["busy"]
        elif waiting:
            # 렌더러가 다 그렸는지 알 수 없어서 끝나는 시점은 실측 시간 기준임
            text = f"Loading {max(waiting.items(), key=lambda item: item[1])[0]} 3DGS into renderer..."
        else:
            frame.visible = False
            return
        phase = 0.5 - 0.5 * math.cos(2 * math.pi * now / LOADING_PERIOD_S)
        frame.visible = True
        progress["spacer"].width = ui.Percent((100 - LOADING_BLOCK_PERCENT) * phase)
        progress["label"].text = text

    def start_warmup(variant):
        state["warm_until"][variant] = time.time() + splat_target.RENDER_WARMUP_S

    # --- 3DGS ---

    def combo_items(variant):
        return splat_target.list_plys(project_root, variant) or [NO_FILES]

    def selected(variant):
        """고른 ply 이름. 드롭다운은 화면에 그려질 때 만들어지므로 선택은 state에 따로 기억함."""
        files = splat_target.list_plys(project_root, variant)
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

    def prepare(variant, then=None, failed=None):
        """고른 ply를 땅 아래에 미리 불러 둠. 새로 불렀으면 렌더러가 그릴 시간을 진행 막대로 보여줌."""
        name = selected(variant)
        if not name:
            if then:
                status("splat", f"3DGS: no .ply in data/{variant}")
            if failed:
                failed()
            return
        fallback = state["alignment"].get("raw") if variant == "edited" else None

        def done(alignment, fresh):
            if alignment is None:
                if failed:
                    failed()
                return
            state["alignment"][variant] = alignment
            if fresh:
                start_warmup(variant)
            if then:
                then()

        splat_target.prepare(
            current_stage(),
            project_root,
            variant,
            name,
            fallback,
            lambda text: status("splat", f"3DGS: {text}"),
            done,
        )

    def on_load(variant):
        """작업이 진행 중인지 알려 주는 함수를 돌려줌 (변환과 렌더러가 그리는 시간까지)."""
        omni.timeline.get_timeline_interface().stop()
        token = object()
        loads[variant] = token

        def show():
            if loads.get(variant) is not token:
                return  # 취소됨
            del loads[variant]
            splat_target.show(current_stage(), variant)
            apply_movable()
            status("splat", splat_label())
            status("collider", "Collider: none (press Build)")

        def failed():
            if loads.get(variant) is token:
                del loads[variant]

        prepare(variant, then=show, failed=failed)
        return lambda: variant in loads or state["warm_until"].get(variant, 0.0) > time.time()

    def on_reset_all():
        drive["active"] = False
        vehicle_drive.stop_drive(controller)
        splat_target.show(current_stage(), None)
        apply_movable()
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
            current_stage(), project_root, shown, name, state["alignment"][shown]
        )
        status("splat", splat_label())
        status("collider", "Collider: none (press Build)")

    combo_frames = {}

    def build_combo(variant):
        """ply 목록 드롭다운. 지금 불러와 있는 파일을 선택한 상태로 만듦."""
        items = combo_items(variant)
        current = selected(variant)
        combo = ui.ComboBox(items.index(current) if current in items else 0, *items)
        combo.enabled = not task["key"]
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

        def ready(animation):
            state["busy"] = None
            status("collider", f"Collider: building {method} ({animation.final_mesh.faces} faces)...")

        def failed(error):
            state["busy"] = None
            build["running"] = False
            status("collider", f"Collider: {method} failed ({error})")

        def done(_path, collider_file):
            build["running"] = False
            apply_movable()
            status("collider", f"Collider: {method} ({os.path.basename(collider_file)})")

        # 계산은 백그라운드에서 하고, 끝나면 ready에서 생성 애니메이션이 시작됨
        build["running"] = True
        state["busy"] = f"Computing {method} collider..."
        status("collider", f"Collider: computing {method}...")
        collider_animation.animate_splat_collider(
            current_stage(),
            splat_target.splat_path(shown),
            method=method,
            duration_s=BUILD_DURATION_S,
            collider_name=os.path.basename(splat_target.collider_path(shown)),
            visible=SHOW_COLLIDER_MESH,
            on_done=done,
            on_ready=ready,
            on_error=failed,
        )
        return lambda: build["running"]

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

    def on_speed_changed(model):
        # 입력 중에 잠깐 0이 될 수 있으므로 0 이하는 저장만 건너뜀
        if model.as_float > 0:
            save_drive_setting(project_root, "speed_kmh", model.as_float)

    def apply_movable():
        target_physics.apply(current_stage(), movable_model.as_bool)

    def on_movable_changed(model):
        omni.timeline.get_timeline_interface().stop()
        save_drive_setting(project_root, "movable_car", model.as_bool)
        apply_movable()

    def on_start():
        speed = speed_model.as_float if speed_model.as_float > 0 else load_drive_speed(project_root)
        speed_model.set_value(speed)
        vehicle_drive.restart_drive(controller, speed)
        drive.update(active=True, moved=False, started=time.time())
        return drive_running

    def on_stop():
        cancel_task()
        drive["active"] = False
        vehicle_drive.stop_drive(controller)

    # --- 카메라 연출 버튼 ---

    director.on_status = lambda text: status("camera", text)

    def camera_button(text, key, action, **kwargs):
        """클릭은 기능만, Shift + 클릭은 기능과 카메라 시나리오, Ctrl + 우클릭은 지금 시점을 저장함."""
        # clicked_fn은 보조 키를 모르므로, 누를 때 Shift 여부를 기억해 두고 클릭 때 씀
        pressed = {"shift": False}

        def on_mouse(_x, _y, button, modifier):
            if button == LEFT_MOUSE_BUTTON:
                pressed["shift"] = bool(modifier & carb.input.KEYBOARD_MODIFIER_FLAG_SHIFT)
            elif button == RIGHT_MOUSE_BUTTON and modifier & carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL:
                frame = camera_scenarios.SHOT_FRAMES.get(key, "slot")
                director.save_shot(key, frame)
                status("camera", f"Camera: saved '{key}' ({frame})")

        def on_click():
            # 다른 작업이 진행 중이면 무시함 (버튼도 꺼져 있음). 같은 버튼이면 이전 작업을 취소하고 다시 함.
            if task["key"] and task["key"] != key and key not in FREE_KEYS:
                return
            shift = pressed["shift"]
            cancel_task()
            running = action()
            if shift:
                director.play(camera_scenarios.SCENARIOS[key])
                status("camera", f"Camera: playing '{key}'")
            if running or shift:
                begin_task(key, running)

        button = ui.Button(
            text, clicked_fn=on_click, style=CAMERA_BUTTON_STYLE, tooltip=CAMERA_BUTTON_TOOLTIP, **kwargs
        )
        button.set_mouse_pressed_fn(on_mouse)
        if key not in FREE_KEYS:
            lockable.append((key, button))
        return button

    def lock(widget):
        """작업 중에는 꺼 둘 위젯으로 등록함."""
        lockable.append((None, widget))
        return widget

    def on_step(c):
        if drive["active"]:
            if c.speed_kmh > DRIVE_MOVING_KMH:
                drive["moved"] = True
            elif drive["moved"] and c.speed_kmh < DRIVE_STOPPED_KMH:
                drive["active"] = False
        x = c.position[0] if c.position is not None else 0.0
        impact = " (impact, braking)" if c.impact else ""
        status("drive", f"Drive: {c.speed_kmh:5.1f} / {c.target_kmh:.0f} km/h, x = {x:6.2f} m{impact}")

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
                lock(ui.Button("Refresh list", clicked_fn=on_refresh))
                lock(ui.Button("Flip up/down", clicked_fn=on_flip))
                ui.Button("Display...", clicked_fn=lambda: display_window.show_window(project_root))
            progress["frame"] = ui.VStack(height=0, spacing=2, visible=False)
            with progress["frame"]:
                progress["label"] = ui.Label("", elided_text=True)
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
                    lock(ui.RadioButton(text=method.capitalize(), radio_collection=method_collection))
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                camera_button("Build", "build", on_build)
                camera_button("Show / Hide", "toggle", on_toggle_collider)
            ui.Separator()
            with ui.HStack(height=26, spacing=6):
                ui.Label("Drive", width=70)
                speed_model = lock(ui.FloatField(width=60)).model
                speed_model.set_value(load_drive_speed(project_root))
                speed_model.add_value_changed_fn(on_speed_changed)
                ui.Label("km/h", width=40)
                camera_button("Start", "start", on_start)
                ui.Button("Stop", clicked_fn=on_stop)
            with ui.HStack(height=22, spacing=6):
                ui.Spacer(width=70)
                movable_model = lock(ui.CheckBox(width=20)).model
                movable_model.set_value(load_drive_settings(project_root)["movable_car"])
                movable_model.add_value_changed_fn(on_movable_changed)
                ui.Label(
                    "Movable 3DGS car (pushed on impact)",
                    tooltip="On: the 3DGS car and its collider move together as one rigid body when hit.\n"
                    "Off: the 3DGS car stays fixed, which shows the exact contact point.",
                )
            ui.Separator()
            # 긴 파일 이름이 들어가면 라벨이 창보다 넓어져 전체 내용이 오른쪽으로 밀리므로, 창 폭에서 잘라 냄
            for key, text in (
                ("splat", ""),
                ("collider", "Collider: (current scene)"),
                ("drive", "Drive: stopped"),
                ("camera", "Camera: framed buttons - Shift+Click = play, Ctrl+Right-click = save view"),
            ):
                labels[key] = ui.Label(text, elided_text=True, tooltip=text)

    stream = omni.kit.app.get_app().get_update_event_stream()
    setattr(builtins, PROGRESS_KEY, stream.create_subscription_to_pop(update_progress, name="evova demo progress"))
    setattr(builtins, WINDOW_KEY, window)

    # 두 3DGS를 미리 불러 둠 (Edited가 Raw 보정값을 쓸 수 있도록 Raw 먼저)
    if not splat_target.shown_variant(stage):
        splat_target.show(stage, None)
    prepare("raw", then=lambda: prepare("edited"))
    apply_movable()
    status("splat", splat_label())
    print("EVOVA Demo panel ready")
