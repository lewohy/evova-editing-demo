"""충돌체가 만들어지는 과정을 뷰포트에 애니메이션으로 보여주고, 끝나면 최종 충돌체를 붙이는 모듈.

시연용이라 계산이 순식간에 끝나도 정해진 시간 동안 과정을 보여줌.
- convex: 중심에서 가까운 점부터 넣으면서 볼록 껍질을 다시 계산함.
  껍질이 바깥으로 커지고, 멀리 떨어진 잡티가 마지막에 껍질을 부풀림.
- alpha, voxel: 완성된 표면을 중심에서 가까운 면부터 차례로 드러냄.
충돌체를 만드는 데 쓰는 splat 점은 와이어 꼭짓점처럼 와이어 색의 작은 점으로 보임.
정점에 새 선이 이어지면 그 선이 정점 쪽에서 가장 밝고 바깥으로 옅어지는 네온 빛을 내다가 정점 쪽으로 줄며 사라짐.
점과 빛나는 선은 와이어 표시 방식을 따름 (3D는 장면의 점과 선 prim, 기즈모는 화면 픽셀 점과 선).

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
PREVIEW_GLOW_NAME = "ColliderPreviewGlow"  # 뒤에 단계 번호, 번짐은 Halo를 붙임
PREVIEW_WIRE_NAME = "ColliderPreviewWire"
PREVIEW_MESH_COLOR = (1.0, 0.2, 0.8)
PREVIEW_MAX_POINTS = 20000
# 정점에 새 선이 이어지면, 그 선이 정점에서부터 선 길이의 GLOW_FRACTION만큼 빛나고 GLOW_S 동안 정점 쪽으로 줄며 사라짐
GLOW_S = 0.8
GLOW_FRACTION = 0.6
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
        self.settings = display_settings.current()
        self.gizmo = self.settings.wire_style == "gizmo"
        self.start = None
        self.sub = None
        self.done = False

        prim = stage.GetPrimAtPath(splat_path)
        parent = prim.GetPath().GetParentPath()
        self.mesh_path = parent.AppendChild(PREVIEW_MESH_NAME)
        self.points_path = parent.AppendChild(PREVIEW_POINTS_NAME)
        self.wire_path = parent.AppendChild(PREVIEW_WIRE_NAME)
        # (단계, 번짐 여부) → 빛나는 선 prim 경로
        self.glow_paths = {
            (level, halo): parent.AppendChild(f"{PREVIEW_GLOW_NAME}{'Halo' if halo else ''}{level}")
            for level in range(len(display_settings.GLOW_LEVEL_OPACITY))
            for halo in (False, True)
        }
        self.local_xform = UsdGeom.Xformable(prim).GetLocalTransformation()
        self.to_world = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))

        # 중심에서 가까운 순서. convex는 점 순서, 나머지는 면 순서로 씀.
        center = np.median(splat_points.points, axis=0)
        if method == "convex":
            order = np.argsort(np.linalg.norm(splat_points.points - center, axis=1))
            # 미리보기용으로 고르게 솎음. 멀리 떨어진 잡티(순서 끝)도 빠지지 않게 마지막 점은 항상 넣음.
            step = max(1, -(-len(order) // PREVIEW_HULL_MAX_POINTS))
            self.order = np.concatenate([order[::step], order[-1:]])
            vertex_count = len(splat_points.points)
        else:
            self.face_order = self._face_order(final_mesh, center)
            vertex_count = len(final_mesh.vertices)

        # 정점과 선이 처음 나타난 시각 (정점은 전체 번호, 선은 두 정점 번호로 만든 키로 찾음)
        self.vertex_count = vertex_count
        self.vertex_seen = np.full(vertex_count, np.inf)
        self.edge_keys = np.zeros(0, dtype=np.int64)
        self.edge_seen = np.zeros(0)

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
        display_settings.ensure_glow_materials(self.stage, settings)
        scale = self.splat_points.world_scale
        wire_width = settings.wire_width_mm / 1000.0 / scale
        shown = self.splat_points.points
        if len(shown) > PREVIEW_MAX_POINTS:
            shown = shown[np.linspace(0, len(shown) - 1, PREVIEW_MAX_POINTS).astype(np.int64)]
        with self._session():
            mesh = UsdGeom.Mesh.Define(self.stage, self.mesh_path)
            mesh.CreateDisplayColorAttr([Gf.Vec3f(*PREVIEW_MESH_COLOR)])
            splat_collider.style_fill(self.stage, mesh.GetPrim())
            self._follow_splat(mesh)

            wire = UsdGeom.BasisCurves.Define(self.stage, self.wire_path)
            self._follow_splat(wire)
            display_settings.style_wire(self.stage, wire.GetPrim(), settings)

            # splat 점: 와이어 꼭짓점처럼 와이어 재질의 작은 점 (기즈모 방식이면 화면 점으로 따로 그림)
            points = UsdGeom.Points.Define(self.stage, self.points_path)
            points.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(shown.astype(np.float32)))
            points.CreateWidthsAttr([float(wire_width * display_settings.POINT_WIDTH_SCALE)])
            points.SetWidthsInterpolation(UsdGeom.Tokens.constant)
            self._style_emissive(points, display_settings.WIRE_MATERIAL_PATH, display_settings.ensure_wire_material)

            # 빛나는 선: 단계마다 심과 번짐 prim을 두고 매 프레임 선분만 바꿈
            for (level, halo), path in self.glow_paths.items():
                curves = UsdGeom.BasisCurves.Define(self.stage, path)
                display_settings.set_segments(curves.GetPrim(), np.zeros((0, 3)), np.zeros((0, 3)))
                factor = display_settings.GLOW_HALO_SCALE if halo else display_settings.GLOW_CORE_SCALE
                curves.CreateWidthsAttr([float(wire_width * factor)])
                curves.SetWidthsInterpolation(UsdGeom.Tokens.constant)
                self._style_emissive(
                    curves,
                    display_settings.glow_material_path(level, halo),
                    lambda stage, s: display_settings.ensure_glow_materials(stage, s),
                )
        if self.gizmo:
            from . import gizmo_wires

            world = (np.c_[shown, np.ones(len(shown))] @ self.to_world)[:, :3]
            size = float(settings.wire_width_px * display_settings.POINT_WIDTH_SCALE)
            gizmo_wires.debug_draw().draw_points(
                [tuple(p) for p in world.tolist()], [(*settings.wire_color, 1.0)] * len(world), [size] * len(world)
            )

    def _follow_splat(self, geom):
        UsdGeom.Xformable(geom).ClearXformOpOrder()
        UsdGeom.Xformable(geom).AddTransformOp().Set(self.local_xform)

    def _style_emissive(self, geom, material_path, ensure_fn):
        """발광 재질을 입히고 그림자를 끔. 기즈모 방식이면 숨김 (같은 것을 화면 점과 선으로 그림)."""
        self._follow_splat(geom)
        material = display_settings.material(self.stage, material_path, ensure_fn)
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(material)
        splat_collider.disable_shadows(geom.GetPrim())
        if self.gizmo:
            UsdGeom.Imageable(geom).MakeInvisible()

    def _remove_preview(self):
        with self._session():
            for path in (self.mesh_path, self.wire_path, self.points_path, *self.glow_paths.values()):
                if self.stage.GetPrimAtPath(path):
                    self.stage.RemovePrim(path)
        if self.gizmo:
            from . import gizmo_wires

            gizmo_wires.debug_draw().clear_points()
            gizmo_wires.set_overlay(None)

    def _progress_mesh(self, t):
        """지금 보일 메시와 그 정점들의 전체 번호 (convex는 splat 점 번호, 나머지는 최종 메시 정점 번호)."""
        points = self.splat_points.points
        if self.method == "convex":
            from scipy.spatial import ConvexHull

            count = max(CONVEX_INITIAL_POINTS, int(len(self.order) * t))
            ids = self.order[:count]
            subset = points[ids]
            try:
                hull = ConvexHull(subset)
            except Exception:  # noqa: BLE001 — 초반에 점이 평면 위에 몰리면 껍질이 안 만들어질 수 있음
                return None, None
            tris = splat_collider._orient_hull(hull.points, hull.simplices, hull.equations)
            used, inverse = np.unique(tris.reshape(-1), return_inverse=True)
            return splat_collider._triangles(subset[used], inverse.reshape(-1, 3)), ids[used]

        mesh = self.final_mesh
        shown = self.face_order[: max(1, int(len(self.face_order) * t))]
        starts = np.concatenate([[0], np.cumsum(mesh.face_counts)[:-1]])
        counts = mesh.face_counts[shown]
        idx = np.concatenate([np.arange(s, s + c) for s, c in zip(starts[shown], counts, strict=True)])
        progress = splat_collider.ColliderMesh(mesh.vertices, counts, mesh.face_indices[idx])
        return progress, np.arange(len(mesh.vertices))

    def _glow_segments(self, mesh, ids, now):
        """새로 이어진 선마다 빛나는 부분 (시작점 배열, 끝점 배열). 시작점은 새 정점 쪽임."""
        used = np.unique(mesh.face_indices)
        fresh = used[np.isinf(self.vertex_seen[ids[used]])]
        self.vertex_seen[ids[fresh]] = now

        edges = display_settings.mesh_edges(mesh.face_counts, mesh.face_indices)
        if len(edges) == 0:
            return np.zeros((0, 3)), np.zeros((0, 3))
        global_edges = np.sort(ids[edges], axis=1)
        keys = global_edges[:, 0] * self.vertex_count + global_edges[:, 1]
        new_keys = np.setdiff1d(keys, self.edge_keys)
        if len(new_keys):
            self.edge_keys = np.concatenate([self.edge_keys, new_keys])
            self.edge_seen = np.concatenate([self.edge_seen, np.full(len(new_keys), now)])
            order = np.argsort(self.edge_keys)
            self.edge_keys, self.edge_seen = self.edge_keys[order], self.edge_seen[order]
        age = now - self.edge_seen[np.searchsorted(self.edge_keys, keys)]
        glowing = age < GLOW_S
        edges, age = edges[glowing], age[glowing]

        # 빛은 새 정점에서 시작함. 두 끝이 모두 새 정점이거나 모두 예전 정점이면 양쪽에서 시작함.
        vertex_age = now - self.vertex_seen[ids[edges]]
        new_end = vertex_age < GLOW_S
        from_a = new_end[:, 0] | ~new_end[:, 1]
        from_b = new_end[:, 1] | ~new_end[:, 0]
        source = np.concatenate([edges[from_a, 0], edges[from_b, 1]])
        target = np.concatenate([edges[from_a, 1], edges[from_b, 0]])
        length = GLOW_FRACTION * (1.0 - np.concatenate([age[from_a], age[from_b]]) / GLOW_S)
        start = mesh.vertices[source]
        return start, start + (mesh.vertices[target] - start) * length[:, None]

    def _draw_glow(self, start, end):
        """빛나는 부분을 단계로 나눠 정점 쪽부터 옅어지게 그림."""
        levels = len(display_settings.GLOW_LEVEL_OPACITY)
        pieces = [
            (start + (end - start) * (k / levels), start + (end - start) * ((k + 1) / levels)) for k in range(levels)
        ]
        if not self.gizmo:
            with self._session():
                for (level, _halo), path in self.glow_paths.items():
                    display_settings.set_segments(self.stage.GetPrimAtPath(path), *pieces[level])
            return
        from . import gizmo_wires

        settings = self.settings
        lines = ([], [], [], [])
        # 번짐을 먼저 그리고 그 위에 심을 그림
        for halo in (True, False):
            factor = display_settings.GLOW_HALO_SCALE if halo else display_settings.GLOW_CORE_SCALE
            width = float(settings.wire_width_px * factor)
            for level, (a, b) in enumerate(pieces):
                if not len(a):
                    continue
                color = (*settings.glow_color, display_settings.glow_opacity(level, halo))
                lines[0].extend(tuple(p) for p in (np.c_[a, np.ones(len(a))] @ self.to_world)[:, :3].tolist())
                lines[1].extend(tuple(p) for p in (np.c_[b, np.ones(len(b))] @ self.to_world)[:, :3].tolist())
                lines[2].extend([color] * len(a))
                lines[3].extend([width] * len(a))
        gizmo_wires.set_overlay(lines)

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
        mesh, ids = self._progress_mesh(t)
        if mesh is not None:
            with self._session():
                splat_collider.set_mesh(self.stage.GetPrimAtPath(self.mesh_path), mesh)
                display_settings.set_wire(
                    self.stage.GetPrimAtPath(self.wire_path), mesh.vertices, mesh.face_counts, mesh.face_indices
                )
            display_settings.mark_gizmo_dirty()
            self._draw_glow(*self._glow_segments(mesh, ids, elapsed))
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
