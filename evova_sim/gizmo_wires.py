"""충돌체 와이어프레임을 기즈모처럼 그림 (isaacsim.util.debug_draw).

물리 디버그 표시와 같은 방식이라 화면에서 일정한 픽셀 굵기의 단색 선으로 보임.
뷰포트에 덧그리는 선이라 Movie Capture에는 안 찍힐 수 있음 (화면 녹화에는 찍힘).

장면의 와이어 선(BasisCurves, 이름이 Wire로 끝남)을 읽어서 월드 좌표 선분으로 그림.
매 프레임 가벼운 상태(경로, 활성, 보임, 위치)를 비교해서 바뀌었을 때나 mark_dirty() 뒤에만 다시 그림.
"""

import builtins

import numpy as np
import omni.kit.app
import omni.usd
from pxr import Usd, UsdGeom

from . import display_settings

MANAGER_KEY = "_evova_gizmo_wires"
EXTENSION = "isaacsim.util.debug_draw"
CHECK_EVERY_FRAMES = 5


def debug_draw():
    mgr = omni.kit.app.get_app().get_extension_manager()
    if not mgr.is_extension_enabled(EXTENSION):
        mgr.set_extension_enabled_immediate(EXTENSION, True)
    from isaacsim.util.debug_draw import _debug_draw as dd

    return dd.acquire_debug_draw_interface()


def mark_dirty():
    manager = getattr(builtins, MANAGER_KEY, None)
    if manager:
        manager.dirty = True


def set_overlay(owner, lines):
    """owner(예: 충돌체를 만드는 물체 경로)가 와이어와 함께 그릴 선 (월드 시작점, 끝점, RGBA 색, 픽셀 굵기 목록).

    None이면 그 owner의 선을 지움. debug_draw의 선 지우기는 모든 선을 지우므로,
    다른 모듈의 선(빛나는 선)도 이 관리자가 owner별로 모아 같이 그림.
    여러 물체의 애니메이션이 동시에 돌아도 서로 지우지 않음.
    """
    manager = getattr(builtins, MANAGER_KEY, None)
    if manager:
        _set(manager.overlays, owner, lines)
        manager.dirty = True


def set_points(owner, points):
    """owner가 그릴 점 (월드 위치, RGBA 색, 픽셀 크기 목록). None이면 지움. 선과 같은 이유로 관리자가 모아 그림."""
    manager = getattr(builtins, MANAGER_KEY, None)
    if manager:
        _set(manager.points, owner, points)
        manager.dirty = True


def _set(table, owner, value):
    if value is None:
        table.pop(owner, None)
    else:
        table[owner] = value


def _merge(groups, count):
    merged = tuple([] for _ in range(count))
    for group in groups:
        for target, extra in zip(merged, group, strict=True):
            target.extend(extra)
    return merged


class GizmoWires:
    def __init__(self):
        self.draw = debug_draw()
        self.dirty = True
        self.signature = None
        self.overlays = {}  # owner → 선 (set_overlay)
        self.points = {}  # owner → 점 (set_points)
        self.frame = 0
        stream = omni.kit.app.get_app().get_update_event_stream()
        self.sub = stream.create_subscription_to_pop(self._on_update, name="evova gizmo wires")

    def shutdown(self):
        if self.sub:
            self.sub.unsubscribe()
            self.sub = None
        self.draw.clear_lines()
        self.draw.clear_points()

    def _wires(self, stage):
        """그려야 할 와이어 prim 목록. 비활성 prim은 PrimRange가 건너뜀."""
        root = stage.GetPrimAtPath(display_settings.SEARCH_ROOT) if stage else None
        if not root:
            return []
        wires = []
        for prim in Usd.PrimRange(root):
            if not (prim.IsA(UsdGeom.BasisCurves) and prim.GetName().endswith(display_settings.WIRE_NAME)):
                continue
            # 기즈모 모드에서는 3D 선 자체를 숨겨 두므로, 보임 여부는 부모(충돌체)를 봄
            if UsdGeom.Imageable(prim.GetParent()).ComputeVisibility() == UsdGeom.Tokens.invisible:
                continue
            wires.append(prim)
        return wires

    def _on_update(self, _event):
        self.frame += 1
        if not self.dirty and self.frame % CHECK_EVERY_FRAMES:
            return
        settings = display_settings.current()
        stage = omni.usd.get_context().get_stage()
        show = settings.wire_visible and settings.wire_style == "gizmo"
        wires = self._wires(stage) if show else []
        signature = tuple(
            (str(p.GetPath()), tuple(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())))
            for p in wires
        ) + (show, settings.wire_color, settings.wire_width_px)
        if not self.dirty and signature == self.signature:
            return
        self.dirty = False
        self.signature = signature
        self._redraw(wires, settings)

    def _redraw(self, wires, settings):
        self.draw.clear_lines()
        starts, ends = [], []
        for prim in wires:
            points = UsdGeom.BasisCurves(prim).GetPointsAttr().Get()
            if not points:
                continue
            pts = np.asarray(points, dtype=np.float64)
            m = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
            world = (np.c_[pts, np.ones(len(pts))] @ m)[:, :3]
            starts.append(world[0::2])
            ends.append(world[1::2])
        lines = ([], [], [], [])
        if starts:
            a, b = np.concatenate(starts), np.concatenate(ends)
            n = len(a)
            lines = (
                [tuple(p) for p in a.tolist()],
                [tuple(p) for p in b.tolist()],
                [(*settings.wire_color, 1.0)] * n,
                [float(settings.wire_width_px)] * n,
            )
        lines = _merge((lines, *self.overlays.values()), 4)
        if lines[0]:
            self.draw.draw_lines(*lines)
        self.draw.clear_points()
        points = _merge(self.points.values(), 3)
        if points[0]:
            self.draw.draw_points(*points)


def start():
    """앱 전체에서 하나만 둠. 모듈을 다시 불러오면 새로 만듦."""
    old = getattr(builtins, MANAGER_KEY, None)
    if old:
        old.shutdown()
    manager = GizmoWires()
    setattr(builtins, MANAGER_KEY, manager)
    return manager
