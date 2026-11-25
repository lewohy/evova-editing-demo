"""EVOVA 시연용 제어판을 띄움 (확장 기능 없이 직접 실행할 때 씀).

제어판 코드는 evova_sim/demo_panel.py에 있고, 확장 기능(exts/evova.demo)도 같은 코드를 씀.
evova_sim 모듈을 매번 새로 불러와서, 모듈을 고친 내용이 바로 반영됨.
"""

import importlib
import os
import shutil
import sys

PROJECT_ROOT = r"C:\Users\wh\Obsidian\lewohy\Home\IsaacSim\.workspace\evova-editing-demo"


def main():
    if PROJECT_ROOT not in sys.path:
        sys.path.insert(0, PROJECT_ROOT)
    # loader 자신도 예전 .pyc로 불러오지 않도록 먼저 캐시를 지움
    sys.dont_write_bytecode = True
    shutil.rmtree(os.path.join(PROJECT_ROOT, "evova_sim", "__pycache__"), ignore_errors=True)
    importlib.invalidate_caches()
    import evova_sim.loader as loader

    demo_panel = importlib.reload(loader).reload_all(PROJECT_ROOT)
    demo_panel.show(PROJECT_ROOT)


main()
