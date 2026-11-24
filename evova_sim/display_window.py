"""충돌체 표시 설정 창 (면 색과 불투명도, 와이어프레임 보임 여부와 색과 굵기).

값을 바꾸면 장면에 바로 반영하고 scenes/display_settings.json에 저장함.
"""

import builtins
from dataclasses import replace

import omni.ui as ui
import omni.usd

from . import display_settings

WINDOW_KEY = "_evova_display_window"
WIRE_WIDTH_RANGE_MM = (0.5, 30.0)


def _color_row(label, color, on_change):
    with ui.HStack(height=24, spacing=6):
        ui.Label(label, width=110)
        widget = ui.ColorWidget(*color, width=60)
        model = widget.model
        items = model.get_item_children()[:3]

        def changed(_value_model):
            on_change(tuple(model.get_item_value_model(i).as_float for i in items))

        # 색 위젯은 전체 모델의 item_changed가 아니라 R, G, B 각 값 모델의 변경으로 알려줌
        for item in items:
            model.get_item_value_model(item).add_value_changed_fn(changed)


def _slider_row(label, value, lo, hi, on_change):
    with ui.HStack(height=24, spacing=6):
        ui.Label(label, width=110)
        slider = ui.FloatSlider(min=lo, max=hi)
        slider.model.set_value(value)
        slider.model.add_value_changed_fn(lambda m: on_change(m.as_float))


def show_window(project_root):
    old = getattr(builtins, WINDOW_KEY, None)
    if old:
        old.destroy()

    settings = display_settings.load(project_root)
    display_settings.set_current(settings)

    def update(**changes):
        new = replace(display_settings.current(), **changes)
        display_settings.set_current(new)
        display_settings.apply(omni.usd.get_context().get_stage(), new)
        display_settings.save(project_root, new)

    window = ui.Window("EVOVA Display", width=340, height=210)
    with window.frame:
        with ui.VStack(spacing=6, height=0):
            ui.Label("Collider surface")
            _color_row("  Color", settings.fill_color, lambda c: update(fill_color=c))
            _slider_row("  Opacity", settings.fill_opacity, 0.0, 1.0, lambda v: update(fill_opacity=v))
            ui.Separator()
            ui.Label("Collider wireframe")
            with ui.HStack(height=24, spacing=6):
                ui.Label("  Visible", width=110)
                visible = ui.CheckBox()
                visible.model.set_value(settings.wire_visible)
                visible.model.add_value_changed_fn(lambda m: update(wire_visible=m.as_bool))
            _color_row("  Color", settings.wire_color, lambda c: update(wire_color=c))
            _slider_row("  Width (mm)", settings.wire_width_mm, *WIRE_WIDTH_RANGE_MM, lambda v: update(wire_width_mm=v))

    setattr(builtins, WINDOW_KEY, window)
    return window
