"""EVOVA Demo 확장 기능: 켜질 때 주행 장면을 열고 제어판을 띄움.

실제 기능은 프로젝트의 evova_sim 패키지에 있고, 이 확장 기능은 그걸 불러오는 얇은 실행기임.
EVOVA 메뉴에서 장면(Drive Scene Demo, Robot Scene Demo)을 골라 열고, 코드를 고친 뒤에는 Reload로
evova_sim을 새로 불러와 지금 장면의 제어판을 다시 띄움.
"""

import importlib
import os
import shutil
import sys

import omni.ext
import omni.kit.app
import omni.usd
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items

MENU_NAME = "EVOVA"
STARTUP_SCENE = "drive"
# 시작 직후 이만큼 프레임을 기다린 뒤 장면을 열거나 제어판을 띄움
STARTUP_WAIT_FRAMES = 30
PANEL_MODULES = ("evova_sim.scene_panel", "evova_sim.demo_panel")


def _project_root(ext_id):
    # 확장 기능 위치: <프로젝트>/exts/evova.demo
    ext_path = omni.kit.app.get_app().get_extension_manager().get_extension_path(ext_id)
    return os.path.dirname(os.path.dirname(os.path.abspath(ext_path)))


class EvovaDemoExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._root = _project_root(ext_id)
        self._menu = [
            MenuItemDescription(name="Drive Scene Demo", onclick_fn=lambda *_: self._open("drive")),
            MenuItemDescription(name="Robot Scene Demo", onclick_fn=lambda *_: self._open("robot")),
            MenuItemDescription(name="Reload", onclick_fn=self._reload),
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
        stage = omni.usd.get_context().get_stage()
        if stage and not stage.GetRootLayer().anonymous:
            self._reload()
        else:
            # 열린 장면이 없으면 주행 장면을 열고, 다 열린 뒤에 제어판을 띄움
            self._open(STARTUP_SCENE)

    def on_shutdown(self):
        remove_menu_items(self._menu, MENU_NAME)
        self._startup_sub = None
        for name in PANEL_MODULES:
            module = sys.modules.get(name)
            if module:
                module.close()

    def _load_panel_module(self):
        """evova_sim을 디스크에서 새로 불러오고 scene_panel 모듈을 돌려줌."""
        if self._root not in sys.path:
            sys.path.insert(0, self._root)
        # loader 자신도 예전 .pyc로 불러오지 않도록 먼저 캐시를 지움
        sys.dont_write_bytecode = True
        shutil.rmtree(os.path.join(self._root, "evova_sim", "__pycache__"), ignore_errors=True)
        importlib.invalidate_caches()
        import evova_sim.loader as loader

        return importlib.reload(loader).reload_all(self._root)

    def _open(self, name):
        self._load_panel_module().open_demo(self._root, name)

    def _reload(self, *_args):
        self._load_panel_module().show(self._root)
