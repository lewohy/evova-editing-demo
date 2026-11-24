"""PhysX Vehicle용 속도(km/h)와 조향 슬라이더 창, 차 위 속도 표시를 띄움.

다시 실행하면 이전 창, 물리 콜백, 속도 표시를 정리하고 새로 만듦.
"""

import builtins
import math

import omni.ui as ui
import omni.usd
from omni.kit.viewport.utility import get_active_viewport_window
from omni.physx import get_physx_interface
from omni.ui import color as cl
from omni.ui import scene as sc
from pxr import PhysxSchema

MAX_SPEED_KMH = 150.0
ACCEL_GAIN = 0.1  # 목표 속도와 1km/h 차이당 페달 값
BRAKE_MARGIN_KMH = 2.0
STEER_SIGN = -1.0  # 조향이 반대로 돌면 1.0으로 바꿈
LABEL_HEIGHT = 2.5  # 차량 원점 위 높이 (m)
LABEL_SIZE = 28  # 픽셀
LABEL_COLOR = "#FFE000"

WINDOW_KEY = "_vehicle_control_window"
SUB_KEY = "_vehicle_control_sub"
OVERLAY_KEY = "_vehicle_speed_overlay"


def find_vehicle(stage):
    for prim in stage.Traverse():
        if prim.HasAPI(PhysxSchema.PhysxVehicleControllerAPI):
            return prim
    raise RuntimeError("No PhysX vehicle found. Create one with Create > Physics > Vehicle")


def controller_attrs(vehicle):
    controller = PhysxSchema.PhysxVehicleControllerAPI(vehicle)

    # PhysX 버전에 따라 속성 이름이 달라서 있는 쪽을 씀
    def get_attr(*names):
        for name in names:
            getter = getattr(controller, f"Get{name}Attr", None)
            if getter:
                attr = getter()
                if attr and attr.IsValid():
                    return attr
        return None

    accel = get_attr("Accelerator")
    brake = get_attr("Brake0", "Brake")
    steer = get_attr("Steer")
    steer_left = get_attr("SteerLeft") if steer is None else None
    steer_right = get_attr("SteerRight") if steer is None else None
    if accel is None or brake is None:
        raise RuntimeError("Vehicle controller attributes not found")
    return accel, brake, steer, steer_left, steer_right


def cleanup_previous():
    window = getattr(builtins, WINDOW_KEY, None)
    if window:
        window.destroy()
    sub = getattr(builtins, SUB_KEY, None)
    if sub:
        sub.unsubscribe()
    overlay = getattr(builtins, OVERLAY_KEY, None)
    if overlay:
        viewport_window, scene_view = overlay
        viewport_window.viewport_api.remove_scene_view(scene_view)
        scene_view.scene.clear()


def create_speed_overlay():
    # 카메라를 항상 바라보고 화면상 크기가 일정한 라벨
    viewport_window = get_active_viewport_window()
    with viewport_window.get_frame("vehicle_speed_overlay"):
        scene_view = sc.SceneView()
        with scene_view.scene:
            label_xform = sc.Transform()
            with label_xform:
                with sc.Transform(look_at=sc.Transform.LookAt.CAMERA, scale_to=sc.Space.SCREEN):
                    speed_text = sc.Label(
                        "0 km/h", alignment=ui.Alignment.CENTER, color=cl(LABEL_COLOR), size=LABEL_SIZE
                    )
    viewport_window.viewport_api.add_scene_view(scene_view)
    return viewport_window, scene_view, label_xform, speed_text


def current_controller_attrs(vehicle_path):
    # 장면을 다시 열면 이전 prim과 속성 핸들이 만료되므로, 매번 현재 장면에서 다시 찾음
    stage = omni.usd.get_context().get_stage()
    vehicle = stage.GetPrimAtPath(vehicle_path) if stage else None
    if not vehicle or not vehicle.IsValid():
        return None
    try:
        return controller_attrs(vehicle)
    except RuntimeError:
        return None


def main():
    stage = omni.usd.get_context().get_stage()
    vehicle = find_vehicle(stage)
    vehicle_path = str(vehicle.GetPath())
    controller_attrs(vehicle)

    cleanup_previous()
    viewport_window, scene_view, label_xform, speed_text = create_speed_overlay()

    def stop():
        speed_slider.model.set_value(0.0)
        steer_slider.model.set_value(0.0)

    def straight():
        steer_slider.model.set_value(0.0)

    window = ui.Window("Vehicle Control", width=380, height=200)
    with window.frame:
        with ui.VStack(spacing=6):
            ui.Label("Target speed (km/h)")
            speed_slider = ui.FloatSlider(min=0.0, max=MAX_SPEED_KMH)
            ui.Label("Steer (slider right = turn right)")
            steer_slider = ui.FloatSlider(min=-1.0, max=1.0)
            status_label = ui.Label("Press Play")
            with ui.HStack(spacing=6):
                ui.Button("Stop", clicked_fn=stop)
                ui.Button("Straight", clicked_fn=straight)

    def set_steer(attrs, value):
        _, _, steer_attr, steer_left_attr, steer_right_attr = attrs
        value *= STEER_SIGN
        if steer_attr:
            steer_attr.Set(value)
        else:
            steer_left_attr.Set(max(value, 0.0))
            steer_right_attr.Set(max(-value, 0.0))

    prev_pos = [None]

    def on_physics_step(dt):
        if dt <= 0:
            return
        attrs = current_controller_attrs(vehicle_path)
        if attrs is None:
            prev_pos[0] = None
            return
        accel_attr, brake_attr = attrs[0], attrs[1]
        result = get_physx_interface().get_rigidbody_transformation(vehicle_path)
        if not result or not result.get("ret_val"):
            return
        pos = result["position"]
        prev = prev_pos[0]
        prev_pos[0] = pos
        if prev is None:
            return
        speed_kmh = math.dist(pos, prev) / dt * 3.6

        target = speed_slider.model.as_float
        error = target - speed_kmh
        if target <= 0.0:
            accel_attr.Set(0.0)
            brake_attr.Set(1.0)
        elif error >= 0.0:
            accel_attr.Set(min(1.0, error * ACCEL_GAIN))
            brake_attr.Set(0.0)
        else:
            accel_attr.Set(0.0)
            brake_attr.Set(min(1.0, -error * ACCEL_GAIN) if -error > BRAKE_MARGIN_KMH else 0.0)

        set_steer(attrs, steer_slider.model.as_float)
        status_label.text = f"Target {target:5.1f} km/h | Actual {speed_kmh:5.1f} km/h"
        speed_text.text = f"{speed_kmh:.0f} km/h"
        label_xform.transform = sc.Matrix44.get_translation_matrix(pos[0], pos[1], pos[2] + LABEL_HEIGHT)

    setattr(builtins, WINDOW_KEY, window)
    setattr(builtins, SUB_KEY, get_physx_interface().subscribe_physics_step_events(on_physics_step))
    setattr(builtins, OVERLAY_KEY, (viewport_window, scene_view))
    print(f"Vehicle control ready: {vehicle_path}")


main()
