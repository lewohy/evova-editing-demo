"""PhysX Vehicle을 손으로 모는 속도(km/h)와 조향 슬라이더 창, 차 위 속도 표시를 띄움.

주행 로직은 evova_sim.vehicle_drive를 씀. 다시 실행하거나 demo_panel.py를 실행하면 이전 컨트롤러는 정리됨.
"""

import builtins
import importlib
import os
import shutil
import sys

import omni.ui as ui
import omni.usd

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"
MAX_SPEED_KMH = 150.0
WINDOW_KEY = "_evova_vehicle_control_window"


def load_vehicle_drive():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    # 공유 폴더에서는 고친 파일의 수정 시각이 바뀌지 않아 예전 .pyc를 쓰는 경우가 있어서, 캐시를 지우고 만들지 않음
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(PROJECT_ROOT, "evova_sim", "__pycache__"), ignore_errors=True)
    importlib.invalidate_caches()
    import evova_sim.vehicle_drive as vehicle_drive

    return importlib.reload(vehicle_drive)


def main():
    vehicle_drive = load_vehicle_drive()
    stage = omni.usd.get_context().get_stage()

    old = getattr(builtins, WINDOW_KEY, None)
    if old:
        old.destroy()
    controller = vehicle_drive.replace_controller(stage)
    vehicle_drive.attach_speed_overlay(controller)

    window = ui.Window("Vehicle Control", width=380, height=200)
    with window.frame:
        with ui.VStack(spacing=6):
            ui.Label("Target speed (km/h)")
            speed_slider = ui.FloatSlider(min=0.0, max=MAX_SPEED_KMH)
            ui.Label("Steer (slider right = turn right)")
            steer_slider = ui.FloatSlider(min=-1.0, max=1.0)
            status_label = ui.Label("Press Play")
            with ui.HStack(spacing=6):
                ui.Button(
                    "Stop", clicked_fn=lambda: (speed_slider.model.set_value(0.0), steer_slider.model.set_value(0.0))
                )
                ui.Button("Straight", clicked_fn=lambda: steer_slider.model.set_value(0.0))

    speed_slider.model.add_value_changed_fn(lambda m: setattr(controller, "target_kmh", m.as_float))
    steer_slider.model.add_value_changed_fn(lambda m: setattr(controller, "steer", m.as_float))

    def on_step(c):
        status_label.text = f"Target {c.target_kmh:5.1f} km/h | Actual {c.speed_kmh:5.1f} km/h"

    controller.add_listener(on_step)
    setattr(builtins, WINDOW_KEY, window)
    print(f"Vehicle control ready: {controller.vehicle_path}")


main()
