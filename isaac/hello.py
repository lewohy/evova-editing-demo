"""Connection test: run inside Isaac Sim via the VS Code extension."""

import sys

import omni.kit.app
import omni.usd


def main():
    app = omni.kit.app.get_app()
    stage = omni.usd.get_context().get_stage()

    print("Hello from VS Code")
    print("Kit version:", app.get_app_version())
    print("Python version:", sys.version.split()[0])
    print("Root prims:", [str(p.GetPath()) for p in stage.GetPseudoRoot().GetChildren()])
    print("한글 출력 테스트")


main()
