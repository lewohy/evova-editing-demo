"""충돌체가 만들어지는 과정을 뷰포트에 애니메이션으로 보여주고, 끝나면 최종 충돌체를 붙이는 모듈.

시연용이라 계산이 순식간에 끝나도 정해진 시간 동안 과정을 보여줌.
- convex: 중심에서 가까운 점부터 넣으면서 볼록 껍질을 다시 계산함.
  껍질이 바깥으로 커지고, 멀리 떨어진 잡티가 마지막에 껍질을 부풀림.
- alpha, voxel: 완성된 표면을 중심에서 가까운 면부터 차례로 드러냄.
충돌체를 만드는 데 쓰는 splat 점은 와이어 꼭짓점처럼 와이어 색의 작은 점으로 보이고,
중심에서부터 차례로 처리되는 점(활성 점)만 잠깐 다른 색으로 빛났다가 와이어 색으로 돌아감.
점 표시는 와이어 표시 방식을 따름 (3D는 장면의 점 prim, 기즈모는 화면 픽셀 점).

미리보기는 세션 레이어에 그려서 장면 파일에 저장되지 않고, 끝나면 지움.
앱 업데이트 이벤트로 프레임마다 진행하므로 호출은 바로 돌아오고 애니메이션은 뒤에서 진행됨.
"""

import builtins
import threading
import time

import numpy as np
import omni.kit.app
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

from . import display_settings, splat_collider

DEFAULT_DURATION_S = 6.0
DEFAULT_HOLD_S = 1.0
PREVIEW_MESH_NAME = "ColliderPreview"
PREVIEW_POINTS_NAME = "ColliderPreviewPoints"
PREVIEW_ACTIVE_NAME = "ColliderPreviewActive"
PREVIEW_GLOW_NAME = "ColliderPreviewGlow"
PREVIEW_WIRE_NAME = "ColliderPreviewWire"
PREVIEW_MESH_COLOR = (1.0, 0.2, 0.8)
PREVIEW_MAX_POINTS = 20000
# 점이 활성으로 보이는 시간. 기즈모는 이 시간 동안 활성 색에서 와이어 색으로 서서히 바뀌고 빛 번짐도 옅어짐.
ACTIVE_S = 0.6
GIZMO_GLOW_ALPHA = 0.45
CONVEX_INITIAL_POINTS = 64
RUNNING_KEY = "_evova_collider_animation"
PENDING_KEY = "_evova_collider_pending"
# convex 미리보기는 매 프레임 껍질을 다시 계산하므로 점 수를 이만큼으로 줄여서 씀 (최종 충돌체는 전체 점으로 계산)
PREVIEW_HULL_MAX_POINTS = 20000


def stop_running():
    """진행 중인 애니메이션이 있으면 멈추고 미리보기를 지움."""
    running = getattr(builtins, RUNNING_KEY, None)
    if running:
        running.finish(attach=False)


def cancel():
    """계산 중이거나 애니메이션 중인 Build를 취소함. 이전 충돌체는 그대로 남음."""
    # 계산 결과는 PENDING_KEY 표식이 바뀌었는지 보고 버려짐 (계산 중에는 이전 충돌체를 건드리지 않음)
    if hasattr(builtins, PENDING_KEY):
        delattr(builtins, PENDING_KEY)
    stop_running()


class _Animation:
    def __init__(self, stage, splat_path, splat_points, method, final_mesh, options):
        self.stage = stage
        self.splat_path = splat_path
        self.splat_points = splat_points
        self.method = method
        self.final_mesh = final_mesh
        self.options = options
        self.start = None
        self.sub = None
        self.done = False

        prim = stage.GetPrimAtPath(splat_path)
        parent = prim.GetPath().GetParentPath()
        self.mesh_path = parent.AppendChild(PREVIEW_MESH_NAME)
        self.points_path = parent.AppendChild(PREVIEW_POINTS_NAME)
        self.active_path = parent.AppendChild(PREVIEW_ACTIVE_NAME)
        self.glow_path = parent.AppendChild(PREVIEW_GLOW_NAME)
        self.settings = display_settings.current()
        self.gizmo = None  # 기즈모 방식일 때 debug_draw 인터페이스와 미리 만든 바탕 점 목록
        self.wire_path = parent.AppendChild(PREVIEW_WIRE_NAME)
        self.local_xform = UsdGeom.Xformable(prim).GetLocalTransformation()

        # 중심에서 가까운 순서. convex는 점 순서, 나머지는 면 순서로 씀.
        center = np.median(splat_points.points, axis=0)
        if method == "convex":
            order = np.argsort(np.linalg.norm(splat_points.points - center, axis=1))
            # 미리보기용으로 고르게 솎음. 멀리 떨어진 잡티(순서 끝)도 빠지지 않게 마지막 점은 항상 넣음.
            step = max(1, -(-len(order) // PREVIEW_HULL_MAX_POINTS))
            self.order = np.concatenate([order[::step], order[-1:]])
        else:
            self.face_order = self._face_order(final_mesh, center)

        # 보이는 점과 각 점이 활성이 되는 시각 (중심에서 가까운 점부터, 충돌체가 자라는 순서와 같음)
        shown = splat_points.points
        if len(shown) > PREVIEW_MAX_POINTS:
            shown = shown[np.linspace(0, len(shown) - 1, PREVIEW_MAX_POINTS).astype(np.int64)]
        self.shown = shown
        rank = np.argsort(np.argsort(np.linalg.norm(shown - center, axis=1)))
        self.activate_at = rank / max(len(shown), 1) * options["duration_s"]
        self.world_points = None

    @staticmethod
    def _face_order(mesh, center):
        starts = np.concatenate([[0], np.cumsum(mesh.face_counts)[:-1]])
        firsts = mesh.face_indices[starts]
        return np.argsort(np.linalg.norm(mesh.vertices[firsts] - center, axis=1))

    def _session(self):
        return Usd.EditContext(self.stage, self.stage.GetSessionLayer())

    def _create_preview(self):
        # 재질은 최종 충돌체와 같이 쓰므로 장면 레이어에 만들고, 미리보기 prim과 바인딩만 세션 레이어에 둠
        settings = self.settings
        display_settings.ensure_fill_material(self.stage, settings)
        display_settings.ensure_wire_material(self.stage, settings)
        display_settings.ensure_point_active_material(self.stage, settings)
        display_settings.ensure_point_glow_material(self.stage, settings)
        with self._session():
            mesh = UsdGeom.Mesh.Define(self.stage, self.mesh_path)
            mesh.CreateDisplayColorAttr([Gf.Vec3f(*PREVIEW_MESH_COLOR)])
            splat_collider.style_fill(self.stage, mesh.GetPrim())
            UsdGeom.Xformable(mesh).ClearXformOpOrder()
            UsdGeom.Xformable(mesh).AddTransformOp().Set(self.local_xform)

            wire = UsdGeom.BasisCurves.Define(self.stage, self.wire_path)
            UsdGeom.Xformable(wire).ClearXformOpOrder()
            UsdGeom.Xformable(wire).AddTransformOp().Set(self.local_xform)
            display_settings.style_wire(self.stage, wire.GetPrim(), settings)

            # 바탕 점은 와이어 재질, 활성 점은 활성 재질, 빛 번짐은 활성 점을 감싸는 크고 반투명한 점
            width = settings.wire_width_mm / 1000.0 * display_settings.POINT_WIDTH_SCALE / self.splat_points.world_scale
            layers = (
                (self.points_path, display_settings.WIRE_MATERIAL_PATH, display_settings.ensure_wire_material, 1.0),
                (
                    self.active_path,
                    display_settings.POINT_ACTIVE_MATERIAL_PATH,
                    display_settings.ensure_point_active_material,
                    display_settings.POINT_ACTIVE_SCALE,
                ),
                (
                    self.glow_path,
                    display_settings.POINT_GLOW_MATERIAL_PATH,
                    display_settings.ensure_point_glow_material,
                    display_settings.POINT_GLOW_SCALE,
                ),
            )
            for path, material_path, ensure_fn, scale in layers:
                points = UsdGeom.Points.Define(self.stage, path)
                points.CreatePointsAttr(Vt.Vec3fArray())
                points.CreateWidthsAttr([float(width * scale)])
                points.SetWidthsInterpolation(UsdGeom.Tokens.constant)
                material = display_settings.material(self.stage, material_path, ensure_fn)
                UsdShade.MaterialBindingAPI.Apply(points.GetPrim()).Bind(material)
                splat_collider.disable_shadows(points.GetPrim())
                UsdGeom.Xformable(points).ClearXformOpOrder()
                UsdGeom.Xformable(points).AddTransformOp().Set(self.local_xform)
                if settings.wire_style == "gizmo":
                    UsdGeom.Imageable(points).MakeInvisible()
            if settings.wire_style != "gizmo":
                self.stage.GetPrimAtPath(self.points_path).GetAttribute("points").Set(
                    Vt.Vec3fArray.FromNumpy(self.shown.astype(np.float32))
                )
        if settings.wire_style == "gizmo":
            self._begin_gizmo()

    def _begin_gizmo(self):
        """기즈모 방식: 점을 월드 좌표로 바꿔 두고 바탕 점 목록을 한 번만 만듦 (매 프레임 활성 점만 덧붙임)."""
        from . import gizmo_wires

        splat = self.stage.GetPrimAtPath(self.splat_path)
        m = np.array(UsdGeom.Xformable(splat).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        self.world_points = (np.c_[self.shown, np.ones(len(self.shown))] @ m)[:, :3]
        settings = self.settings
        size = float(settings.wire_width_px * display_settings.POINT_WIDTH_SCALE)
        base = (
            [tuple(p) for p in self.world_points.tolist()],
            [(*settings.wire_color, 1.0)] * len(self.world_points),
            [size] * len(self.world_points),
        )
        self.gizmo = (gizmo_wires.debug_draw(), base, size)

    def _update_points(self, elapsed):
        age = elapsed - self.activate_at
        active = (age >= 0.0) & (age < ACTIVE_S)
        if self.gizmo is None:
            shown = Vt.Vec3fArray.FromNumpy(self.shown[active].astype(np.float32))
            with self._session():
                for path in (self.active_path, self.glow_path):
                    self.stage.GetPrimAtPath(path).GetAttribute("points").Set(shown)
            return
        draw, (points, colors, sizes), size = self.gizmo
        fade = (age[active] / ACTIVE_S)[:, None]
        wire = np.array(self.settings.wire_color)
        lit = np.array(self.settings.point_active_color)
        rgb = lit + (wire - lit) * fade
        active_points = [tuple(p) for p in self.world_points[active].tolist()]
        glow_colors = [
            (*c, GIZMO_GLOW_ALPHA * (1.0 - f)) for c, f in zip(rgb.tolist(), fade[:, 0].tolist(), strict=True)
        ]
        draw.clear_points()
        # 빛 번짐을 먼저 그리고 그 위에 바탕 점과 활성 점을 그림
        draw.draw_points(
            active_points + points + active_points,
            glow_colors + colors + [(*c, 1.0) for c in rgb.tolist()],
            [size * display_settings.POINT_GLOW_SCALE] * len(active_points)
            + sizes
            + [size * display_settings.POINT_ACTIVE_SCALE] * len(active_points),
        )

    def _remove_preview(self):
        with self._session():
            for path in (self.mesh_path, self.wire_path, self.points_path, self.active_path, self.glow_path):
                if self.stage.GetPrimAtPath(path):
                    self.stage.RemovePrim(path)
        if self.gizmo:
            self.gizmo[0].clear_points()
            self.gizmo = None

    def _progress_mesh(self, t):
        points = self.splat_points.points
        if self.method == "convex":
            from scipy.spatial import ConvexHull

            count = max(CONVEX_INITIAL_POINTS, int(len(self.order) * t))
            subset = points[self.order[:count]]
            try:
                hull = ConvexHull(subset)
            except Exception:  # noqa: BLE001 — 초반에 점이 평면 위에 몰리면 껍질이 안 만들어질 수 있음
                return None
            tris = splat_collider._orient_hull(hull.points, hull.simplices, hull.equations)
            return splat_collider._triangles(*splat_collider._compact(subset, tris))

        mesh = self.final_mesh
        shown = self.face_order[: max(1, int(len(self.face_order) * t))]
        starts = np.concatenate([[0], np.cumsum(mesh.face_counts)[:-1]])
        counts = mesh.face_counts[shown]
        idx = np.concatenate([np.arange(s, s + c) for s, c in zip(starts[shown], counts, strict=True)])
        return splat_collider.ColliderMesh(mesh.vertices, counts, mesh.face_indices[idx])

    def begin(self):
        stop_running()
        self._create_preview()
        self.start = time.time()
        stream = omni.kit.app.get_app().get_update_event_stream()
        self.sub = stream.create_subscription_to_pop(self._on_update, name="evova collider animation")
        setattr(builtins, RUNNING_KEY, self)

    def _on_update(self, _event):
        if self.done:
            return
        elapsed = time.time() - self.start
        duration = self.options["duration_s"]
        t = min(1.0, elapsed / duration)
        mesh = self._progress_mesh(t)
        if mesh is not None:
            with self._session():
                splat_collider.set_mesh(self.stage.GetPrimAtPath(self.mesh_path), mesh)
                display_settings.set_wire(
                    self.stage.GetPrimAtPath(self.wire_path), mesh.vertices, mesh.face_counts, mesh.face_indices
                )
            display_settings.mark_gizmo_dirty()
        self._update_points(elapsed)
        if elapsed >= duration + self.options["hold_s"]:
            self.finish(attach=True)

    def finish(self, attach):
        if self.done:
            return
        self.done = True
        if self.sub:
            self.sub.unsubscribe()
            self.sub = None
        self._remove_preview()
        if getattr(builtins, RUNNING_KEY, None) is self:
            delattr(builtins, RUNNING_KEY)
        if not attach:
            # 취소되면 비활성화해 둔 이전 충돌체를 되살림
            old = self.stage.GetPrimAtPath(
                Sdf.Path(self.splat_path).GetParentPath().AppendChild(self.options["collider_name"])
            )
            if old:
                old.SetActive(True)
        if attach:
            collider_path, collider_file = splat_collider.attach_collider(
                self.stage,
                self.splat_path,
                self.final_mesh,
                self.options["collider_name"],
                self.options["visible"],
            )
            print(f"Collider attached ({self.method}, faces {self.final_mesh.faces}): {collider_path}")
            on_done = self.options.get("on_done")
            if on_done:
                on_done(collider_path, collider_file)


def animate_splat_collider(
    stage,
    splat_path,
    method=splat_collider.DEFAULT_METHOD,
    duration_s=DEFAULT_DURATION_S,
    hold_s=DEFAULT_HOLD_S,
    voxel_size_m=splat_collider.DEFAULT_VOXEL_SIZE_M,
    alpha_m=splat_collider.DEFAULT_ALPHA_M,
    opacity_min=splat_collider.DEFAULT_OPACITY_MIN,
    downsample_m=splat_collider.DEFAULT_DOWNSAMPLE_M,
    collider_name=splat_collider.DEFAULT_COLLIDER_NAME,
    visible=False,
    on_done=None,
    on_ready=None,
    on_error=None,
):
    """충돌체를 계산한 뒤 생성 과정을 duration_s 동안 보여주고, hold_s 뒤에 최종 충돌체를 붙임. 바로 돌아옴.

    계산(alpha는 수 초)은 백그라운드 스레드에서 해서 그동안 화면이 멈추지 않게 함.
    계산이 끝나면 메인 스레드에서 on_ready(animation)를 부르고 애니메이션을 시작함.
    계산 중에 다시 부르면 이전 계산 결과는 버림.
    """
    stop_running()
    # USD 읽기만 메인 스레드에서 하고, 점 거르기와 솎기, 충돌체 계산은 백그라운드에서 함
    arrays = splat_collider.read_splat_arrays(stage, splat_path)
    token = object()
    setattr(builtins, PENDING_KEY, token)
    result = {}

    def work():
        try:
            points = splat_collider.make_splat_points(arrays, opacity_min, downsample_m)
            result["points"] = points
            result["mesh"] = splat_collider.compute_collider_mesh(points, method, voxel_size_m, alpha_m)
        except Exception as exc:  # noqa: BLE001 — 실패 원인을 UI에 보여주기 위함
            result["error"] = exc

    def start(splat_points, mesh):
        # 이전 충돌체는 숨기기만 하면 물리 디버그 표시와 와이어에 계속 그려지므로, 과정 동안 비활성화함.
        # 끝나면 새로 붙이면서 다시 활성화함.
        old = stage.GetPrimAtPath(Sdf.Path(splat_path).GetParentPath().AppendChild(collider_name))
        if old:
            old.SetActive(False)
        animation = _Animation(
            stage,
            splat_path,
            splat_points,
            method,
            mesh,
            {
                "duration_s": duration_s,
                "hold_s": hold_s,
                "collider_name": collider_name,
                "visible": visible,
                "on_done": on_done,
            },
        )
        animation.begin()
        if on_ready:
            on_ready(animation)

    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    holder = {}

    def poll(_event):
        if thread.is_alive():
            return
        holder["sub"].unsubscribe()
        if getattr(builtins, PENDING_KEY, None) is not token:
            return  # 그 사이 다른 Build가 시작됨
        delattr(builtins, PENDING_KEY)
        if "error" in result:
            if on_error:
                on_error(result["error"])
            return
        start(result["points"], result["mesh"])

    holder["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(poll)
