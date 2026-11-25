"""EVOVA Demo 확장 기능: 켜질 때 데모 장면을 열고 제어판을 띄움.

실제 기능은 프로젝트의 evova_sim 패키지에 있고, 이 확장 기능은 그걸 불러오는 얇은 실행기임.
코드를 고친 뒤에는 EVOVA > Reload 메뉴로 evova_sim을 새로 불러와 제어판을 다시 띄움.
"""

import importlib
import os
import shutil
import sys

import carb
import omni.ext
import omni.kit.app
import omni.usd
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items

MENU_NAME = "EVOVA"
SCENE_FILE = os.path.join("scenes", "demo.usda")
# 시작 직후 이만큼 프레임을 기다린 뒤 장면을 열거나 제어판을 띄움
STARTUP_WAIT_FRAMES = 30


def _project_root(ext_id):
    # 확장 기능 위치: <프로젝트>/exts/evova.demo
    ext_path = omni.kit.app.get_app().get_extension_manager().get_extension_path(ext_id)
    return os.path.dirname(os.path.dirname(os.path.abspath(ext_path)))


class EvovaDemoExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._root = _project_root(ext_id)
        self._stage_sub = None
        self._menu = [
            MenuItemDescription(name="Show Demo Panel", onclick_fn=self._show_panel),
            MenuItemDescription(name="Reload", onclick_fn=self._show_panel),
            MenuItemDescription(name="Open Demo Scene", onclick_fn=self._open_scene),
        ]
        add_menu_items(self._menu, MENU_NAME)

        # Isaac Sim이 시작하면서 빈 장면을 새로 만드는 단계가 끝난 뒤에 장면을 열어야 덮어써지지 않음
        self._frames = 0
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._startup_sub = stream.create_subscription_to_pop(self._on_startup_update, name="evova demo startup")

    def _on_startup_update(self, _event):
        self._frames += 1
        if self._frames < STARTUP_WAIT_FRAMES:
            return
        self._startup_sub = None
        if self._has_scene_open():
            self._show_panel()
        else:
            # 열린 장면이 없으면 데모 장면을 열고, 다 열린 뒤에 제어판을 띄움
            self._open_scene()

    def on_shutdown(self):
        remove_menu_items(self._menu, MENU_NAME)
        self._startup_sub = None
        self._stage_sub = None
        demo_panel = sys.modules.get("evova_sim.demo_panel")
        if demo_panel:
            demo_panel.close()

    def _has_scene_open(self):
        stage = omni.usd.get_context().get_stage()
        return bool(stage and not stage.GetRootLayer().anonymous)

    def _open_scene(self):
        scene = os.path.join(self._root, SCENE_FILE)
        if not os.path.exists(scene):
            carb.log_warn(f"[evova.demo] Demo scene not found: {scene}")
            return
        context = omni.usd.get_context()

        def on_stage_event(event):
            if event.type == int(omni.usd.StageEventType.OPENED):
                self._stage_sub = None
                self._show_panel()

        self._stage_sub = context.get_stage_event_stream().create_subscription_to_pop(
            on_stage_event, name="evova demo open scene"
        )
        context.open_stage(scene)

    def _show_panel(self, *_args):
        """evova_sim을 디스크에서 새로 불러와 제어판을 띄움 (Reload와 같음)."""
        if not self._has_scene_open():
            carb.log_warn("[evova.demo] Open the demo scene first (EVOVA > Open Demo Scene)")
            return
        if self._root not in sys.path:
            sys.path.insert(0, self._root)
        # loader 자신도 예전 .pyc로 불러오지 않도록 먼저 캐시를 지움
        sys.dont_write_bytecode = True
        shutil.rmtree(os.path.join(self._root, "evova_sim", "__pycache__"), ignore_errors=True)
        importlib.invalidate_caches()
        import evova_sim.loader as loader

        demo_panel = importlib.reload(loader).reload_all(self._root)
        demo_panel.show(self._root)
