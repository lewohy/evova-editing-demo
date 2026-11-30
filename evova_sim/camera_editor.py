"""버튼별 카메라 시나리오 편집 창 ("EVOVA Camera").

시나리오를 고르고, 단계와 키프레임을 추가·삭제·순서 변경함. 고칠 때마다 장면의 시나리오 JSON에 바로 저장함.
Set from view는 지금 뷰포트 시점을 고른 기준 좌표계(frame) 값으로 저장하고, Go to는 저장된 시점으로 카메라를 옮김.
Play는 카메라 연출만 재생함 (버튼 기능은 실행하지 않음). 버튼 기능과 같이 보려면 제어판에서 Shift + 클릭함.
"""

import builtins

import omni.ui as ui

from . import camera_director, camera_scenarios
from .camera_director import Pose

WINDOW_KEY = "_evova_camera_editor"
STATE_KEY = "_evova_camera_editor_state"
NO_CALL = "(none)"
NO_CONDITION = "(none)"
NEW_KEY_GAP_S = 2.0
ROW_HEIGHT = 24
LABEL_WIDTH = 60


def close():
    window = getattr(builtins, WINDOW_KEY, None)
    if window:
        window.destroy()
        delattr(builtins, WINDOW_KEY)


def _summary(step):
    kind = step["type"]
    call = f", call {step['call']}" if step.get("call") else ""
    if kind == "move":
        return f"move to {step['pose']['frame']} view in {step.get('seconds', 1.0):g}s{call}"
    if kind == "keyframes":
        keys = step.get("keys", [])
        last = max((k["time"] for k in keys), default=0.0)
        return f"keyframes ({len(keys)} keys, {last:g}s){call}"
    if kind == "follow":
        return f"follow {step['pose']['frame']} until {_condition_text(step.get('until'))}{call}"
    if kind == "wait":
        until = step.get("until")
        return f"wait {_condition_text(until) if until else str(step.get('seconds', 0.0)) + 's'}{call}"
    if kind == "orbit":
        degrees, axis, seconds = step.get("degrees", 30.0), step.get("axis", "z"), step.get("seconds", 4.0)
        return f"orbit {degrees:g} deg about {step['frame']} {axis} in {seconds:g}s{call}"
    return kind


def _condition_text(until):
    if not until:
        return "never"
    (name, value), *_ = until.items()
    return f"{name} {value:g}"


def show_window(project_root, scenario_set, key=None):
    """편집 창을 엶. scenario_set은 지금 장면의 시나리오 묶음이고, key를 주면 그 버튼의 시나리오를 펼침."""
    close()
    director = getattr(builtins, camera_director.DIRECTOR_KEY, None) or camera_director.get_director(project_root)
    scenarios = camera_scenarios.load(project_root, scenario_set)
    buttons = scenario_set.buttons
    keys = list(buttons)
    state = getattr(builtins, STATE_KEY, None)
    # 다른 장면의 시나리오를 보고 있었으면 처음부터 고름
    if not state or state.get("file") != scenario_set.file or state["key"] not in keys:
        state = {"file": scenario_set.file, "key": keys[0], "open": set()}
    if key in keys and key != state["key"]:
        state["key"], state["open"] = key, set()
    setattr(builtins, STATE_KEY, state)

    def steps():
        return scenarios[state["key"]]["steps"]

    def save():
        camera_scenarios.save(project_root, scenario_set, scenarios)

    body = {}

    def rebuild():
        save()
        body["frame"].rebuild()

    # --- 입력 위젯 ---

    def float_field(value, on_set, width=60):
        field = ui.FloatField(width=width)
        field.model.set_value(float(value))

        def changed(model):
            on_set(model.as_float)
            save()

        field.model.add_value_changed_fn(changed)
        return field

    def combo(items, current, on_set, width=0):
        index = items.index(current) if current in items else 0
        box = ui.ComboBox(index, *items, width=width) if width else ui.ComboBox(index, *items)

        def changed(model, _item):
            on_set(items[model.get_item_value_model().as_int])

        box.model.add_item_changed_fn(changed)
        return box

    def pose_row(holder, label="View"):
        """holder["pose"]의 기준 좌표계, Set from view, Go to."""

        def set_frame(frame):
            holder["pose"] = director.convert(Pose.from_dict(holder["pose"]), frame).to_dict()
            save()

        def set_from_view():
            holder["pose"] = director.current_pose(holder["pose"]["frame"]).to_dict()
            rebuild()

        with ui.HStack(height=ROW_HEIGHT, spacing=4):
            ui.Label(label, width=LABEL_WIDTH)
            combo(list(camera_director.FRAMES), holder["pose"]["frame"], set_frame, width=80)
            ui.Button("Set from view", clicked_fn=set_from_view)
            ui.Button("Go to", width=60, clicked_fn=lambda: director.go_to(Pose.from_dict(holder["pose"])))

    def call_row(holder, label="Call"):
        names = [NO_CALL, *sorted(director.scripts)]
        current = holder.get("call") or NO_CALL
        if current not in names:
            names.append(current)

        def set_call(name):
            if name == NO_CALL:
                holder.pop("call", None)
            else:
                holder["call"] = name
            save()

        with ui.HStack(height=ROW_HEIGHT, spacing=4):
            ui.Label(label, width=LABEL_WIDTH)
            combo(names, current, set_call)

    def until_row(step, allow_none):
        options = ([NO_CONDITION] if allow_none else []) + list(camera_scenarios.CONDITIONS)
        until = step.get("until") or {}
        name, value = next(iter(until.items()), (options[0], 1.0))

        def set_name(new_name):
            if new_name == NO_CONDITION:
                step.pop("until", None)
            else:
                step["until"] = {new_name: (step.get("until") or {}).get(name, value)}
            rebuild()

        def set_value(new_value):
            if step.get("until"):
                (key_name,) = step["until"]
                step["until"] = {key_name: new_value}

        with ui.HStack(height=ROW_HEIGHT, spacing=4):
            ui.Label("Until", width=LABEL_WIDTH)
            combo(options, name if until else options[0], set_name, width=130)
            if until:
                float_field(value, set_value)
                ui.Label("m" if name == "near_slot" else "s", width=20)
            ui.Spacer()

    def number_row(label, holder, name, default, unit=""):
        with ui.HStack(height=ROW_HEIGHT, spacing=4):
            ui.Label(label, width=LABEL_WIDTH)
            float_field(holder.get(name, default), lambda v: holder.__setitem__(name, v))
            ui.Label(unit, width=30)
            ui.Spacer()

    # --- 단계별 입력 ---

    def keyframe_fields(step):
        step_keys = step.setdefault("keys", [])
        for index, key in enumerate(step_keys):
            with ui.VStack(height=0, spacing=2):
                with ui.HStack(height=ROW_HEIGHT, spacing=4):
                    ui.Label(f"Key {index + 1}", width=LABEL_WIDTH)
                    ui.Label("time", width=30)
                    float_field(key["time"], lambda v, k=key: k.__setitem__("time", v), width=50)
                    ui.Label("s", width=12)
                    combo(
                        list(camera_director.FRAMES),
                        key["pose"]["frame"],
                        lambda f, k=key: (
                            k.__setitem__("pose", director.convert(Pose.from_dict(k["pose"]), f).to_dict()),
                            save(),
                        ),
                        width=80,
                    )
                    ui.Button(
                        "Set from view",
                        clicked_fn=lambda k=key: (
                            k.__setitem__("pose", director.current_pose(k["pose"]["frame"]).to_dict()),
                            rebuild(),
                        ),
                    )
                    ui.Button("Go to", width=50, clicked_fn=lambda k=key: director.go_to(Pose.from_dict(k["pose"])))
                    ui.Button("X", width=24, clicked_fn=lambda i=index: (step_keys.pop(i), rebuild()))
                call_row(key, label="  call")

        def add_key():
            last = step_keys[-1] if step_keys else None
            frame = last["pose"]["frame"] if last else "slot"
            time = (max(k["time"] for k in step_keys) + NEW_KEY_GAP_S) if step_keys else 0.0
            step_keys.append({"time": time, "pose": director.current_pose(frame).to_dict()})
            rebuild()

        def sort_keys():
            step_keys.sort(key=lambda k: k["time"])
            rebuild()

        with ui.HStack(height=ROW_HEIGHT, spacing=4):
            ui.Spacer(width=LABEL_WIDTH)
            ui.Button("Add key from view", clicked_fn=add_key)
            ui.Button("Sort by time", clicked_fn=sort_keys)

    def orbit_fields(step):
        def set_frame(frame):
            center = Pose(step["frame"], tuple(step["center"]), tuple(step["center"]))
            step["frame"] = frame
            step["center"] = list(director.convert(center, frame).target)
            rebuild()

        def center_from_view():
            step["center"] = [round(v, 4) for v in director.current_pose(step["frame"]).target]
            rebuild()

        with ui.HStack(height=ROW_HEIGHT, spacing=4):
            ui.Label("Center", width=LABEL_WIDTH)
            combo(list(camera_director.FRAMES), step["frame"], set_frame, width=80)
            for axis in range(3):
                float_field(step["center"][axis], lambda v, a=axis: step["center"].__setitem__(a, v), width=55)
            ui.Button("From view target", clicked_fn=center_from_view)
        with ui.HStack(height=ROW_HEIGHT, spacing=4):
            ui.Label("Axis", width=LABEL_WIDTH)
            combo(list(camera_director.ORBIT_AXES), step.get("axis", "z"), lambda a: step.__setitem__("axis", a), 80)
            ui.Spacer()
        number_row("Degrees", step, "degrees", 30.0, "deg")
        number_row("Seconds", step, "seconds", 4.0, "s")

    def step_fields(step):
        kind = step["type"]
        if kind == "move":
            pose_row(step)
            number_row("Seconds", step, "seconds", 1.0, "s")
        elif kind == "keyframes":
            keyframe_fields(step)
        elif kind == "follow":
            pose_row(step, label="Offset")
            number_row("Smooth", step, "smooth", 0.3, "s")
            until_row(step, allow_none=False)
        elif kind == "wait":
            number_row("Seconds", step, "seconds", 1.0, "s")
            until_row(step, allow_none=True)
        elif kind == "orbit":
            orbit_fields(step)
        call_row(step, label="Call")

    # --- 단계 목록 ---

    def move_step(index, delta):
        items = steps()
        other = index + delta
        if 0 <= other < len(items):
            items[index], items[other] = items[other], items[index]
            state["open"] = {other}
            rebuild()

    def delete_step(index):
        steps().pop(index)
        state["open"] = set()
        rebuild()

    def play_from(index):
        director.play_spec({"steps": steps()[index:]})

    def toggle_open(index, collapsed):
        if collapsed:
            state["open"].discard(index)
        else:
            state["open"].add(index)

    def build_body():
        with ui.VStack(spacing=4, height=0):
            if not steps():
                ui.Label("No steps. Add one below.")
            for index, step in enumerate(steps()):
                frame = ui.CollapsableFrame(f"{index + 1}. {_summary(step)}", collapsed=index not in state["open"])
                frame.set_collapsed_changed_fn(lambda collapsed, i=index: toggle_open(i, collapsed))
                with frame, ui.VStack(spacing=3, height=0):
                    step_fields(step)
                    with ui.HStack(height=ROW_HEIGHT, spacing=4):
                        ui.Spacer(width=LABEL_WIDTH)
                        ui.Button("Up", clicked_fn=lambda i=index: move_step(i, -1))
                        ui.Button("Down", clicked_fn=lambda i=index: move_step(i, 1))
                        ui.Button("Play from here", clicked_fn=lambda i=index: play_from(i))
                        ui.Button("Delete", clicked_fn=lambda i=index: delete_step(i))

    def select_scenario(label):
        state["key"] = keys[[buttons[k] for k in keys].index(label)]
        state["open"] = set()
        body["frame"].rebuild()

    def add_step(kind_holder):
        kind = kind_holder["kind"]
        steps().append(camera_scenarios.new_step(kind, director.current_pose("slot").to_dict()))
        state["open"] = {len(steps()) - 1}
        rebuild()

    window = ui.Window("EVOVA Camera", width=620, height=640)
    with window.frame, ui.VStack(spacing=6):
        with ui.HStack(height=ROW_HEIGHT, spacing=6):
            ui.Label("Scenario", width=LABEL_WIDTH)
            labels = [buttons[k] for k in keys]
            combo(labels, buttons[state["key"]], select_scenario, width=160)
            ui.Button("Play camera", clicked_fn=lambda: director.play_spec(scenarios[state["key"]]))
            ui.Button("Stop", width=60, clicked_fn=lambda: director.stop("Camera: stopped"))
        ui.Label(
            "Times use simulation time while playing, wall time while stopped. "
            "Play camera runs only the camera; Shift+Click the panel button to run it with the button action.",
            word_wrap=True,
            height=0,
        )
        ui.Separator(height=4)
        with ui.ScrollingFrame():
            body["frame"] = ui.Frame()
            body["frame"].set_build_fn(build_body)
        ui.Separator(height=4)
        kind_holder = {"kind": camera_scenarios.STEP_TYPES[0]}
        with ui.HStack(height=ROW_HEIGHT, spacing=6):
            ui.Label("Add step", width=LABEL_WIDTH)
            combo(
                list(camera_scenarios.STEP_TYPES),
                kind_holder["kind"],
                lambda k: kind_holder.__setitem__("kind", k),
                width=120,
            )
            ui.Button("Add (from current view)", clicked_fn=lambda: add_step(kind_holder))
            ui.Spacer()
    setattr(builtins, WINDOW_KEY, window)
    return window
