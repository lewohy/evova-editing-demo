"""시연 제어판. 장면(주행, 로봇)마다 창 하나를 띄우고, 두 장면이 같은 3DGS와 충돌체 줄을 씀.

장면 모듈(drive_scene, robot_scene)이 장면 파일, 3DGS 자리(Site), 카메라 시나리오, Reset으로 만드는 장면(build),
장면 고유의 줄(Controls: 주행 또는 로봇 팔)을 정함.

3DGS 원본(Raw)이나 편집본(Edited)을 골라 자리(/World/SplatSlot)에 보여주고, 충돌체 생성 애니메이션을 버튼으로 진행함.
자리를 뷰포트에서 옮기거나 돌리면 3DGS도 그 위치와 방향을 따름.
Reset은 장면의 모든 요소를 지우고 3DGS를 불러오기 직전 상태로 다시 만듦.
확장 기능(exts/evova.demo)과 isaac/demo_panel.py가 loader.reload_all()로 모듈을 새로 불러온 뒤 이 모듈의 함수를 부름.
"""

import builtins
import math
import os

import carb
import carb.input
import omni.kit.app
import omni.kit.window.file
import omni.timeline
import omni.ui as ui
import omni.usd
from pxr import Usd, UsdGeom

from . import (
    camera_director,
    camera_editor,
    camera_scenarios,
    collider_animation,
    demo_clock,
    display_settings,
    display_window,
    drive_scene,
    gizmo_wires,
    gss_window,
    recorder,
    robot_scene,
    splat_target,
    vehicle_drive,
)

SCENES = {scene.NAME: scene for scene in (drive_scene, robot_scene)}
DEFAULT_SCENE = drive_scene.NAME

BUILD_DURATION_S = 6.0
BUILD_EACH_S = 3.0  # 물체 묶음에서 물체 하나의 충돌체가 자라는 시간
# 물체 묶음은 물체마다 간격을 두고 차례로 시작함 (한꺼번에 다 하면 실제 촬영 더미에서 무거울 수 있음).
# 간격은 제어판 슬라이더로 이 범위에서 고름.
BUILD_STAGGER_S = 0.8  # 슬라이더 처음 값
BUILD_STAGGER_MIN_S = 0.5
BUILD_STAGGER_MAX_S = 1.0
BUILD_STAGGER_STEP_S = 0.05
STAGGER_SLACK_S = 0.05  # 계산이 늦어 다시 간격을 둘 때 프레임 단위 오차를 봐줌
STAGGER_KEY = "_evova_build_stagger"
OBJECT_VIEW_GROUP = 3  # Shift + Build로 물체 묶음을 만들 때 카메라는 물체를 이만큼씩 묶어 보여줌
# Shift + Build로 물체 묶음을 만들 때 카메라 연출:
# 다음 물체들로 OBJECT_VIEW_MOVE_S 동안 대상 둘레를 돌아 들어감.
# 묶음 간격이 짧으면 이동 시간을 그 간격의 OBJECT_VIEW_MOVE_FRACTION 비율로 줄임.
# 묶음을 보는 동안에는 다음 묶음 쪽으로 OBJECT_VIEW_DRIFT_DEG만큼 돌며 거리를 OBJECT_VIEW_PUSH 비율만큼 좁힘.
# 그래서 카메라가 멈추지 않고 이어서 움직임.
OBJECT_VIEW_MOVE_S = 2.0
OBJECT_VIEW_MOVE_FRACTION = 0.8
OBJECT_VIEW_DRIFT_DEG = 20.0
OBJECT_VIEW_PUSH = 0.12
OBJECT_VIEW_MIN_DRIFT_S = 0.2  # 묶음을 보는 시간이 이보다 짧으면 흐르는 시점을 넣지 않음
# 첫 번째가 기본 선택임. 장면 모듈에 COLLIDER_METHOD가 있으면 그것을 기본으로 고름.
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
# 카메라 시나리오가 있는 버튼은 은은한 테두리로 구분함 (색은 ABGR, 앞 두 자리가 불투명도)
CAMERA_BUTTON_STYLE = {"border_width": 1, "border_color": 0x8020A0E0, "border_radius": 3}
CAMERA_BUTTON_TOOLTIP = "Shift+Click: run with its camera scenario\nCtrl+Right-click: edit its camera scenario"
RECORD_KEY = "record"
RECORD_TOOLTIP = (
    "Render the demo sequence frame by frame into an MP4 (not real time).\n"
    "Click again to stop and keep what was recorded."
)

PANEL_KEY = "_evova_scene_panel"
# 장면 이름 → 패널 상태 (고른 ply, 보정값). 패널을 다시 띄워도 유지함.
STATE_KEY = "_evova_scene_panel_state"
OPEN_SUB_KEY = "_evova_scene_open_sub"
# 예전 제어판(demo_panel)이 남긴 창과 구독
LEGACY_KEYS = ("_evova_demo_window", "_evova_demo_progress")


def close():
    """제어판과 제어판이 띄운 것들(장면 줄, 기즈모 선, 카메라 연출, 표시 설정과 카메라 편집 창)을 정리함."""
    panel = getattr(builtins, PANEL_KEY, None)
    if panel:
        panel.shutdown()
        delattr(builtins, PANEL_KEY)
    for key in (*LEGACY_KEYS, display_window.WINDOW_KEY, camera_editor.WINDOW_KEY, gss_window.WINDOW_KEY):
        old = getattr(builtins, key, None)
        if old:
            if hasattr(old, "unsubscribe"):
                old.unsubscribe()
            else:
                old.destroy()
            delattr(builtins, key)
    # 예전 제어판이 띄운 주행 컨트롤러와 속도 표시도 정리함 (지금은 주행 장면의 Controls가 맡음)
    vehicle_drive.remove_controller()
    vehicle_drive.remove_speed_overlay()
    director = getattr(builtins, camera_director.DIRECTOR_KEY, None)
    if director:
        director.stop()
    wires = getattr(builtins, gizmo_wires.MANAGER_KEY, None)
    if wires:
        wires.shutdown()
        delattr(builtins, gizmo_wires.MANAGER_KEY)


def scene_path(project_root, name):
    return os.path.normcase(os.path.abspath(os.path.join(project_root, SCENES[name].SCENE_FILE)))


def open_scene_name(project_root):
    """지금 열린 장면 파일에 맞는 장면 이름. 데모 장면 파일이 아니면 None."""
    stage = omni.usd.get_context().get_stage()
    if not stage or stage.GetRootLayer().anonymous:
        return None
    current = os.path.normcase(os.path.abspath(stage.GetRootLayer().realPath))
    for name in SCENES:
        if scene_path(project_root, name) == current:
            return name
    return None


def show(project_root, name=None):
    """제어판을 띄움. name이 없으면 지금 열린 장면에 맞는 제어판을 띄움 (모르는 장면이면 주행 제어판)."""
    close()
    name = name or open_scene_name(project_root) or DEFAULT_SCENE
    panel = Panel(project_root, SCENES[name])
    setattr(builtins, PANEL_KEY, panel)
    return panel


def open_demo(project_root, name):
    """그 장면 파일을 열고 제어판을 띄움. 파일이 없으면 Reset과 같은 상태로 만들어 저장한 뒤 엶.

    지금 장면에 저장하지 않은 변경이 있으면 Isaac Sim이 저장할지 물어봄.
    """
    if open_scene_name(project_root) == name:
        show(project_root, name)
        return
    scene = SCENES[name]
    path = os.path.join(project_root, scene.SCENE_FILE)
    if not os.path.exists(path):
        _create_scene_file(project_root, scene, path)
    context = omni.usd.get_context()

    def on_stage_event(event):
        if event.type == int(omni.usd.StageEventType.OPENED):
            setattr(builtins, OPEN_SUB_KEY, None)
            show(project_root, name)

    # 저장 여부를 묻는 창에서 취소하면 이 구독은 남지만, 다음 요청이 새 구독으로 바꿈
    setattr(
        builtins,
        OPEN_SUB_KEY,
        context.get_stage_event_stream().create_subscription_to_pop(on_stage_event, name="evova open scene"),
    )
    omni.kit.window.file.open_stage(path)


def _create_scene_file(project_root, scene, path):
    stage = Usd.Stage.CreateNew(path)
    scene.build(stage, project_root)
    stage.GetRootLayer().Save()
    carb.log_info(f"[evova] Created {scene.SCENE_FILE}")


def _azimuth(view):
    eye, target = view
    return math.atan2(eye[1] - target[1], eye[0] - target[0])


def _turn_sign(view, next_view, fallback):
    """view에서 next_view 쪽으로 도는 방향 (+1 반시계, -1 시계). 거의 같은 방향이면 fallback을 그대로 씀."""
    diff = (_azimuth(next_view) - _azimuth(view) + math.pi) % (2 * math.pi) - math.pi
    if abs(diff) < math.radians(1.0):
        return fallback
    return 1.0 if diff > 0 else -1.0


def _drift(view, degrees, push):
    """view의 카메라를 바라보는 점 둘레로 degrees만큼 돌리고 거리를 push 비율만큼 좁힌 시점."""
    eye, target = view
    a = math.radians(degrees)
    x, y, z = (e - t for e, t in zip(eye, target, strict=True))
    scale = 1.0 - push
    rel = ((x * math.cos(a) - y * math.sin(a)) * scale, (x * math.sin(a) + y * math.cos(a)) * scale, z * scale)
    return tuple(t + r for t, r in zip(target, rel, strict=True)), tuple(target)


class Panel:
    """장면 하나의 제어판 창."""

    def __init__(self, project_root, scene):
        self.project_root = project_root
        self.scene = scene
        self.site = scene.SITE
        stage = self.stage()
        splat_target.ensure_slot(stage, self.site)
        self.director = camera_director.get_director(project_root)
        self.director.on_status = lambda text: self.status("camera", text)
        # 표시 설정(충돌체 색, 와이어 굵기)을 불러와 장면에 맞춤
        display = display_settings.load(project_root, scene.NAME)
        display_settings.set_current(display)
        display_settings.apply(stage, display)
        # 와이어프레임을 기즈모처럼 그리는 관리자 (표시 방식이 gizmo일 때만 그림)
        gizmo_wires.start()

        states = builtins.__dict__.setdefault(STATE_KEY, {})
        self.state = states.setdefault(scene.NAME, {"alignment": {}, "warm_until": {}, "selected": {}})
        self.labels = {}
        self.pending_status = {}
        self.combos = {}
        self.combo_frames = {}
        self.progress = {}
        # 진행 중인 작업. 같은 버튼을 다시 누르면 취소하고 새로 시작하고, 다른 버튼은 끝날 때까지 막음.
        self.task = {"key": None, "running": None, "locked": None}
        self.lockable = []  # (버튼 키 또는 None, 위젯). 작업 중에는 그 작업의 버튼만 켜 둠.
        self.build_state = {"running": False}
        self.loads = {}  # variant → 지금 유효한 Load 표식. 다시 누르거나 취소하면 이전 Load는 끝나도 무시함.
        self.controls = None
        self.with_camera = False  # 지금 누른 버튼을 Shift + 클릭했는지 (카메라 시나리오와 함께 실행)
        self.actions = {}  # 테두리 있는 버튼 키 → 기능
        self.recorder = None  # 녹화 중이면 recorder.Recorder

        self.window = ui.Window(scene.TITLE, width=480, height=390)
        with self.window.frame:
            self._build_ui()
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._sub = stream.create_subscription_to_pop(self._on_update, name="evova scene panel")

        self.director.scripts = {
            "show_collider": lambda: self.set_collider_visible(True),
            "hide_collider": lambda: self.set_collider_visible(False),
            "toggle_collider": self.on_toggle_collider,
            "pause_timeline": lambda: omni.timeline.get_timeline_interface().pause(),
            "resume_timeline": lambda: omni.timeline.get_timeline_interface().play(),
            **self.controls.scripts,
        }

        # 두 3DGS를 미리 불러 둠 (Edited가 Raw 보정값을 쓸 수 있도록 Raw 먼저)
        if not splat_target.shown_variant(stage):
            splat_target.show(stage, None)
        self.prepare("raw", then=lambda: self.prepare("edited"))
        self.status("splat", self.splat_label())
        print(f"{scene.TITLE} panel ready")

    def shutdown(self):
        if self.recorder:
            self.recorder.stop()
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
        self.cancel_task()
        if self.controls:
            self.controls.shutdown()
        self.window.destroy()

    # --- 공용 ---

    def stage(self):
        return omni.usd.get_context().get_stage()

    def status(self, key, text):
        label = self.labels.get(key)
        if label is None:
            # 창을 그리는 중에는 아직 라벨이 없으므로 만들 때 씀
            self.pending_status[key] = text
            return
        label.text = text
        label.tooltip = text

    def lock(self, widget):
        """작업 중에는 꺼 둘 위젯으로 등록함."""
        self.lockable.append((None, widget))
        return widget

    # --- 진행 중인 작업 ---

    def cancel_task(self):
        self.director.stop()
        if self.build_state["running"]:
            collider_animation.cancel()
            self.build_state["running"] = False
            self.state["busy"] = None
        self.loads.clear()
        self.task["key"] = self.task["running"] = None

    def begin_task(self, key, running):
        # 카메라 시나리오가 재생 중이면 그것도 작업이 진행 중인 것으로 봄
        self.task["key"] = key
        self.task["running"] = lambda: (running is not None and running()) or self.director.playing

    def _update_task(self):
        task = self.task
        if task["key"] and not task["running"]():
            task["key"] = task["running"] = None
        # 녹화 중에는 녹화기가 버튼을 누르므로, Record(멈춤)만 남기고 모두 막음
        locked = RECORD_KEY if self.recorder else task["key"]
        if locked == task["locked"]:
            return
        task["locked"] = locked
        for key, widget in self.lockable:
            widget.enabled = not locked or key == locked
        for combo, _items in self.combos.values():
            combo.enabled = not locked

    def camera_button(self, text, key, action, **kwargs):
        """클릭은 기능만, Shift + 클릭은 기능과 카메라 시나리오, Ctrl + 우클릭은 그 시나리오를 편집 창에서 엶.

        action은 작업이 진행 중인지 알려 주는 함수를 돌려줄 수 있음 (끝날 때까지 다른 버튼을 막음).
        """
        # clicked_fn은 보조 키를 모르므로, 누를 때 Shift 여부를 기억해 두고 클릭 때 씀
        pressed = {"shift": False}

        def on_mouse(_x, _y, button, modifier):
            if button == LEFT_MOUSE_BUTTON:
                pressed["shift"] = bool(modifier & carb.input.KEYBOARD_MODIFIER_FLAG_SHIFT)
            elif button == RIGHT_MOUSE_BUTTON and modifier & carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL:
                camera_editor.show_window(self.project_root, self.scene.CAMERA, key)
                self.status("camera", f"Camera: editing '{key}'")

        def on_click():
            # 다른 작업이나 녹화가 진행 중이면 무시함 (버튼도 꺼져 있음). 같은 버튼이면 이전 작업을 취소하고 다시 함.
            if self.recorder or (self.task["key"] and self.task["key"] != key and key not in FREE_KEYS):
                return
            self.press(key, pressed["shift"])

        self.actions[key] = action
        button = ui.Button(
            text, clicked_fn=on_click, style=CAMERA_BUTTON_STYLE, tooltip=CAMERA_BUTTON_TOOLTIP, **kwargs
        )
        button.set_mouse_pressed_fn(on_mouse)
        if key not in FREE_KEYS:
            self.lockable.append((key, button))
        return button

    def press(self, key, with_camera=False):
        """테두리 있는 버튼 key를 누름 (녹화기도 씀).

        with_camera면 Shift + 클릭처럼 그 버튼의 카메라 시나리오도 재생함.
        """
        self.cancel_task()
        # 시나리오를 먼저 틀어 둠. 기능이 카메라를 직접 움직이면(물체 묶음의 Build) 그것이 시나리오를 대신함.
        if with_camera:
            self.director.play_spec(camera_scenarios.load(self.project_root, self.scene.CAMERA)[key])
            self.status("camera", f"Camera: playing '{key}'")
        self.with_camera = with_camera
        running = self.actions[key]()
        if running or with_camera:
            self.begin_task(key, running)

    # --- 녹화 ---

    def on_record(self):
        """장면의 시연 순서(RECORD_STEPS)를 처음부터 녹화함. 녹화 중에 누르면 멈추고 찍은 데까지 저장함."""
        if self.recorder:
            self.recorder.stop()
            self.status("record", "Record: stopping...")
            return
        self.cancel_task()

        def done(text):
            self.recorder = None
            self.status("record", text)

        self.recorder = recorder.Recorder(self, self.scene.RECORD_STEPS, lambda text: self.status("record", text), done)
        try:
            self.recorder.start()
        except Exception as exc:  # noqa: BLE001 — 시작에 실패하면 알리고 버튼을 다시 풂
            self.recorder = None
            self.status("record", f"Record: failed to start ({exc})")
            return
        self.status("record", "Record: starting...")

    # --- 진행 막대 ---

    def _on_update(self, _event):
        """로딩 막대: 충돌체 계산 중이거나 새 3DGS를 렌더러가 그리는 중일 때 보임."""
        self._update_task()
        now = demo_clock.now()
        waiting = {v: t for v, t in self.state["warm_until"].items() if t > now}
        frame = self.progress["frame"]
        if self.state.get("busy"):
            text = self.state["busy"]
        elif waiting:
            # 렌더러가 다 그렸는지 알 수 없어서 끝나는 시점은 실측 시간 기준임
            text = f"Loading {max(waiting.items(), key=lambda item: item[1])[0]} 3DGS into renderer..."
        else:
            frame.visible = False
            return
        phase = 0.5 - 0.5 * math.cos(2 * math.pi * now / LOADING_PERIOD_S)
        frame.visible = True
        self.progress["spacer"].width = ui.Percent((100 - LOADING_BLOCK_PERCENT) * phase)
        self.progress["label"].text = text

    # --- 3DGS ---

    def combo_items(self, variant):
        return splat_target.list_plys(self.project_root, self.site, variant) or [NO_FILES]

    def selected(self, variant):
        """고른 ply 이름. 드롭다운은 화면에 그려질 때 만들어지므로 선택은 state에 따로 기억함."""
        files = splat_target.list_plys(self.project_root, self.site, variant)
        name = self.state["selected"].get(variant) or splat_target.loaded_name(self.stage(), variant)
        if name not in files:
            name = files[0] if files else None
        self.state["selected"][variant] = name
        return name

    def splat_label(self):
        stage = self.stage()
        shown = splat_target.shown_variant(stage)
        if not shown:
            return "3DGS: none"
        alignment = self.state["alignment"].get(shown)
        extra = f" (up {alignment.up}, x{alignment.scale:.2f})" if alignment else ""
        return f"3DGS: {shown} / {splat_target.loaded_name(stage, shown)}{extra}"

    def prepare(self, variant, then=None, failed=None):
        """고른 ply를 땅 아래에 미리 불러 둠. 새로 불렀으면 렌더러가 그릴 시간을 진행 막대로 보여줌."""
        name = self.selected(variant)
        if not name:
            if then:
                self.status("splat", f"3DGS: no .ply in {self.site.data_dir}/{variant}")
            if failed:
                failed()
            return
        fallback = self.state["alignment"].get("raw") if variant == "edited" else None

        def done(alignment, fresh):
            if alignment is None:
                if failed:
                    failed()
                return
            self.state["alignment"][variant] = alignment
            if fresh:
                self.state["warm_until"][variant] = demo_clock.now() + splat_target.RENDER_WARMUP_S
            if then:
                then()

        splat_target.prepare(
            self.stage(),
            self.project_root,
            self.site,
            variant,
            name,
            fallback,
            lambda text: self.status("splat", f"3DGS: {text}"),
            done,
        )

    def on_load(self, variant):
        """작업이 진행 중인지 알려 주는 함수를 돌려줌 (변환과 렌더러가 그리는 시간까지)."""
        omni.timeline.get_timeline_interface().stop()
        token = object()
        self.loads[variant] = token

        def show_loaded():
            if self.loads.get(variant) is not token:
                return  # 취소됨
            del self.loads[variant]
            splat_target.show(self.stage(), variant)
            self.status("splat", self.splat_label())
            self.status("collider", "Collider: none (press Build)")

        def failed():
            if self.loads.get(variant) is token:
                del self.loads[variant]

        self.prepare(variant, then=show_loaded, failed=failed)
        return lambda: variant in self.loads or self.state["warm_until"].get(variant, 0.0) > demo_clock.now()

    def on_reset(self):
        """장면의 모든 요소를 지우고 3DGS를 불러오기 직전 상태로 다시 만듦."""
        self.controls.before_reset()
        # stop()은 다음 프레임에 적용되므로 바로 적용함 (재생 중에 물리 prim을 지우면 PhysX 오류가 남)
        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        timeline.commit()
        stage = self.stage()
        self.scene.build(stage, self.project_root)
        # 표시 설정 창에서 바꾼 값이 current()에 있으므로 그것을 씀
        display_settings.apply(stage, display_settings.current())
        self.state["warm_until"].clear()
        self.controls.after_reset()
        self.status("splat", "3DGS: none (press Load)")
        self.status("collider", "Collider: none")

    def on_flip(self):
        stage = self.stage()
        shown = splat_target.shown_variant(stage)
        if not shown:
            self.status("splat", "3DGS: load a 3DGS first")
            return
        splat_target.deactivate_colliders(stage)
        name = splat_target.loaded_name(stage, shown)
        self.state["alignment"][shown] = splat_target.flip(
            stage, self.project_root, self.site, shown, name, self.state["alignment"][shown]
        )
        self.status("splat", self.splat_label())
        self.status("collider", "Collider: none (press Build)")

    def _build_combo(self, variant):
        """ply 목록 드롭다운. 지금 불러와 있는 파일을 선택한 상태로 만듦."""
        items = self.combo_items(variant)
        current = self.selected(variant)
        combo = ui.ComboBox(items.index(current) if current in items else 0, *items)
        combo.enabled = not self.task["key"]
        self.combos[variant] = (combo, items)

        # 다른 파일을 고르면 기억해 두고 바로 땅 아래에 미리 불러 둠
        def changed(model, _item):
            index = model.get_item_value_model().as_int
            if 0 <= index < len(items) and items[index] != NO_FILES:
                self.state["selected"][variant] = items[index]
                self.prepare(variant)

        combo.model.add_item_changed_fn(changed)

    def on_display(self):
        display_window.show_window(self.project_root, self.scene.NAME, self.scene.TITLE)

    def on_refresh(self):
        # 드롭다운 항목을 지우고 다시 넣으면 레이아웃이 어긋나서, 드롭다운을 통째로 다시 만듦
        for variant in splat_target.VARIANTS:
            self.combo_frames[variant].rebuild()
        for variant in splat_target.VARIANTS:
            self.prepare(variant)

    # --- 충돌체 ---

    def on_build(self):
        stage = self.stage()
        shown = splat_target.shown_variant(stage)
        if not shown:
            self.status("collider", "Collider: load a 3DGS first")
            return None
        omni.timeline.get_timeline_interface().stop()
        method = METHODS[self.method_collection.model.as_int]
        build = self.build_state

        def failed(error):
            # 하나라도 실패하면 뒤 물체들이 차례를 얻지 못하므로 나머지도 모두 취소함
            collider_animation.cancel()
            self.state["busy"] = None
            build["running"] = False
            self.status("collider", f"Collider: {method} failed ({error})")

        # 물체 묶음이면 물체마다 슬라이더의 간격으로 차례로 시작함 (계산은 모두 미리 백그라운드에서 함).
        # 첫 물체가 시작한 때를 기준으로 시작 시각을 정해서 프레임마다 생기는 오차가 쌓이지 않음.
        # 계산이 늦은 물체가 있으면 그 물체가 시작한 뒤로 간격을 다시 둠.
        splats = splat_target.splat_paths(stage, shown)
        count = len(splats)
        duration = BUILD_DURATION_S if count == 1 else BUILD_EACH_S
        stagger = min(max(self.stagger_model.as_float, BUILD_STAGGER_MIN_S), BUILD_STAGGER_MAX_S)
        # Shift + Build로 물체 묶음을 만들면 카메라가 OBJECT_VIEW_GROUP개씩 묶어 보여주며 멈추지 않고 이어서 돎.
        # 다 만들면 Build 시나리오로 돌아감.
        # 도중에 사용자가 뷰포트를 움직이면 그 뒤로는 따라가지 않음.
        object_view = getattr(self.scene, "object_view", None)
        follow = {"on": self.with_camera and count > 1 and object_view is not None}

        def play_camera(spec):
            if follow["on"] and self.director.manual:
                follow["on"] = False
            if follow["on"]:
                self.director.play_spec(spec)

        def tour():
            groups = [list(range(i, min(i + OBJECT_VIEW_GROUP, count))) for i in range(0, count, OBJECT_VIEW_GROUP)]
            views = [object_view(stage, splats, group) for group in groups]
            starts = [group[0] * stagger for group in groups]
            end = (count - 1) * stagger + duration + collider_animation.DEFAULT_HOLD_S
            move_s = min(OBJECT_VIEW_MOVE_S, OBJECT_VIEW_GROUP * stagger * OBJECT_VIEW_MOVE_FRACTION)
            keys, sign = [], 1.0
            for g, view in enumerate(views):
                if view is None:
                    continue
                later = [v for v in views[g + 1 :] if v is not None]
                if later:
                    sign = _turn_sign(view, later[0], sign)
                arrive = starts[g] + move_s
                leave = starts[g + 1] if g + 1 < len(groups) else end
                keys.append({"time": arrive, "pose": camera_scenarios.pose("world", *view)})
                if leave - arrive > OBJECT_VIEW_MIN_DRIFT_S:
                    drifted = _drift(view, sign * OBJECT_VIEW_DRIFT_DEG, OBJECT_VIEW_PUSH)
                    keys.append({"time": leave, "pose": camera_scenarios.pose("world", *drifted)})
            if keys:
                play_camera({"steps": [{"type": "tour", "keys": keys}]})

        progress = {"faces": 0, "started": 0, "done": 0, "first_start": None, "last_start": None}

        def label(n):
            return "" if count == 1 else f" {n}/{count}"

        def can_start(index):
            if not build["running"] or index != progress["started"]:
                return False
            if progress["first_start"] is None:
                return True
            due = max(progress["first_start"] + index * stagger, progress["last_start"] + stagger - STAGGER_SLACK_S)
            return demo_clock.now() >= due

        def ready(animation):
            now = demo_clock.now()
            if progress["first_start"] is None:
                progress["first_start"] = now
                tour()
            progress["started"] += 1
            progress["last_start"] = now
            progress["faces"] += animation.final_mesh.faces
            self.state["busy"] = None
            faces = f"{progress['faces']} faces"
            self.status("collider", f"Collider{label(progress['started'])}: building {method} ({faces})...")

        def done(_path, collider_file):
            progress["done"] += 1
            self.status("collider", f"Collider{label(progress['done'])}: {method} ({os.path.basename(collider_file)})")
            if progress["done"] == count and build["running"]:
                build["running"] = False
                play_camera(camera_scenarios.load(self.project_root, self.scene.CAMERA)["build"])

        collider_animation.cancel()
        build["running"] = True
        # 계산은 백그라운드에서 하고, 끝나면 ready에서 생성 애니메이션이 시작됨
        self.state["busy"] = f"Computing {method} collider{'s' if count > 1 else ''}..."
        self.status("collider", f"Collider: computing {method}...")
        for i in range(count):
            collider_animation.animate_splat_collider(
                stage,
                splats[i],
                method=method,
                duration_s=duration,
                voxel_size_m=self.site.collider_voxel_m,
                alpha_m=self.site.collider_alpha_m,
                downsample_m=self.site.collider_downsample_m,
                collider_name=splat_target.COLLIDER_NAME,
                visible=SHOW_COLLIDER_MESH,
                on_done=done,
                on_ready=ready,
                on_error=failed,
                exclusive=False,
                start_when=lambda i=i: can_start(i),
            )
        return lambda: build["running"]

    def _collider_prims(self):
        stage = self.stage()
        shown = splat_target.shown_variant(stage)
        prims = [stage.GetPrimAtPath(p) for p in splat_target.collider_paths(stage, shown)] if shown else []
        return [p for p in prims if p and p.IsActive()]

    def on_toggle_collider(self):
        prims = self._collider_prims()
        if not prims:
            self.status("collider", "Collider: none (press Build)")
            return
        self.set_collider_visible(UsdGeom.Imageable(prims[0]).ComputeVisibility() == UsdGeom.Tokens.invisible)

    def set_collider_visible(self, visible):
        for prim in self._collider_prims():
            img = UsdGeom.Imageable(prim)
            img.MakeVisible() if visible else img.MakeInvisible()

    # --- 창 ---

    def _build_ui(self):
        with ui.VStack(spacing=8, height=0):
            with ui.HStack(height=28, spacing=6):
                self.camera_button("Reset", "reset", self.on_reset)
                record = ui.Button("Record", width=80, clicked_fn=self.on_record, tooltip=RECORD_TOOLTIP)
                self.lockable.append((RECORD_KEY, record))
            ui.Separator()
            for variant in splat_target.VARIANTS:
                with ui.HStack(height=26, spacing=6):
                    ui.Label("3DGS" if variant == "raw" else "", width=70)
                    ui.Label(variant.capitalize(), width=50)
                    frame = ui.Frame(height=26)
                    frame.set_build_fn(lambda v=variant: self._build_combo(v))
                    self.combo_frames[variant] = frame
                    self.camera_button("Load", f"load_{variant}", lambda v=variant: self.on_load(v), width=60)
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                self.lock(ui.Button("Refresh list", clicked_fn=self.on_refresh))
                self.lock(ui.Button("Flip up/down", clicked_fn=self.on_flip))
                ui.Button("Display...", clicked_fn=self.on_display)
                ui.Button("GSS...", clicked_fn=lambda: gss_window.show_window(self))
            progress = self.progress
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
            self.method_collection = ui.RadioCollection()
            with ui.HStack(height=26, spacing=6):
                ui.Label("Collider", width=70)
                for method in METHODS:
                    self.lock(ui.RadioButton(text=method.capitalize(), radio_collection=self.method_collection))
            self.method_collection.model.set_value(METHODS.index(getattr(self.scene, "COLLIDER_METHOD", METHODS[0])))
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                self.camera_button("Build", "build", self.on_build)
                self.camera_button("Show / Hide", "toggle", self.on_toggle_collider)
            # 물체 묶음에서 다음 물체가 시작하기까지의 간격. Reload해도 유지되도록 builtins에 둠.
            self.stagger_model = ui.SimpleFloatModel(getattr(builtins, STAGGER_KEY, BUILD_STAGGER_S))
            self.stagger_model.add_value_changed_fn(lambda m: setattr(builtins, STAGGER_KEY, m.as_float))
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=70)
                ui.Label("Interval", width=50, tooltip="Seconds between the starts of each object's collider in a pile")
                self.lock(
                    ui.FloatSlider(
                        self.stagger_model,
                        min=BUILD_STAGGER_MIN_S,
                        max=BUILD_STAGGER_MAX_S,
                        step=BUILD_STAGGER_STEP_S,
                        format="%.2f s",
                    )
                )
            ui.Separator()
            self.controls = self.scene.Controls(self)
            ui.Separator()
            # 긴 파일 이름이 들어가면 라벨이 창보다 넓어져 전체 내용이 오른쪽으로 밀리므로, 창 폭에서 잘라 냄
            for key, text in (
                ("splat", ""),
                ("collider", "Collider: (current scene)"),
                *self.controls.STATUS,
                ("camera", "Camera: framed buttons - Shift+Click = play, Ctrl+Right-click = edit"),
                ("record", f"Record: saves to {recorder.RECORDINGS_DIR}"),
            ):
                text = self.pending_status.pop(key, text)
                self.labels[key] = ui.Label(text, elided_text=True, tooltip=text)
