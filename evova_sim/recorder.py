"""Record 버튼: 장면의 시연 순서를 프레임마다 렌더링해서 MP4로 저장함.

실시간 화면 녹화가 아님.
프레임마다 시간을 1/FPS만큼 넘기고, 렌더링이 끝나면 Isaac Sim 창 전체 화면을 받아 인코더에 넘김.
제어판 등 UI도 같이 찍힘.
영상 크기는 창 크기를 따르므로 1080p로 찍으려면 창을 전체 화면(F11)으로 둠.
마우스 커서는 찍히지 않음.
GPU가 느리면 녹화가 오래 걸릴 뿐이고, 영상은 끊기지 않고 원래 속도로 나옴.
- 타임라인은 자동 진행을 끄고 프레임마다 시간을 넘김. 물리는 타임라인 시간을 따라 그만큼 스텝이 돎.
  (1/120초 스텝이면 프레임마다 4번)
- 타임라인을 멈춘 채 하는 연출(Load, Build, 카메라 이동)은 demo_clock을 따르므로, demo_clock도 같이 넘김.
시연 순서는 장면 모듈의 RECORD_STEPS ((제어판 버튼 키, 끝난 뒤 기다릴 초), ...)이고,
버튼은 Shift + 클릭처럼 카메라 시나리오와 함께 누름. 시작 전에 장면의 Controls.before_record()로 처음 상태를 만듦.
Load 버튼이 3DGS를 불러오는 동안은 찍지 않고, 다 불러온 화면부터 찍음.
Session이 시연 순서를 Load 버튼마다 나눠 variant마다 따로 찍음 (Session 참고).
영상은 data/recordings/<장면>_<variant>_<날짜시각>.mp4에 저장됨. 프레임 이미지는 파일로 남기지 않고 바로 인코딩함.
"""

import asyncio
import builtins
import ctypes
import os
import struct
import time

import carb
import carb.settings
import numpy as np
import omni.kit.actions.core
import omni.kit.app
import omni.kit.renderer.capture
import omni.timeline
from omni.kit.viewport.utility import get_active_viewport

from . import demo_clock

FPS = 30
# 시간을 넘긴 뒤 화면을 받기 전에 기다리는 업데이트 수. 실시간 RTX의 시간 누적(노이즈 제거 등)이 자리 잡게 함.
SETTLE_UPDATES = 4
LEAD_IN_S = 1.0  # 첫 버튼을 누르기 전에 찍는 시간
# 누르는 동안 찍지 않는 버튼 (3DGS 불러오기). 다 불러온 뒤 기다리는 시간부터 찍음.
# 녹화를 variant마다 나누는 버튼과 그 variant
LOAD_VARIANTS = {"load_raw": "raw", "load_edited": "edited"}
UNRECORDED_KEYS = tuple(LOAD_VARIANTS)
STEP_TIMEOUT_S = 600.0  # 버튼 하나가 녹화 시간으로 이만큼 지나도 끝나지 않으면 녹화를 멈춤
RECORDINGS_DIR = os.path.join("data", "recordings")
ENCODER_EXTENSION = "omni.videoencoding"
# 녹화 중에는 비동기 렌더링을 꺼야 받은 화면이 넘긴 시간의 화면과 맞음 (Movie Capture와 같은 설정)
ASYNC_RENDERING_SETTINGS = ("/app/asyncRendering", "/app/asyncRenderingLowLatency")
# 녹화 중에 숨길 뷰포트 표시 (격자, 축, 조명과 카메라 아이콘, 선택 윤곽, FPS와 메모리 같은 HUD)
HIDDEN_GUIDES = (
    "guide/selection",
    "guide/grid",
    "guide/axis",
    "scene/lights",
    "scene/audio",
    "scene/cameras",
    "hud/renderFPS",
    "hud/renderResolution",
    "hud/renderProgress",
    "hud/cameraSpeed",
    "hud/deviceMemory",
    "hud/processMemory",
)
CAPTURE_MAX_UPDATES = 10  # 창 화면을 요청한 뒤 이만큼 업데이트가 지나도 오지 않으면 실패로 봄
MP4_UNKNOWN_DURATION = 0xFFFFFFFF  # 인코더가 프레임 수를 모를 때 남기는 길이 값
MP4_HEADER_READ_BYTES = 64 * 1024  # moov는 파일 앞쪽 1KB 안에 있음
SESSION_KEY = "_evova_record_session"
REOPEN_SETTLE_UPDATES = 10  # 장면을 다시 연 뒤 Reset 전에 기다리는 업데이트 수


def _encoder():
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled(ENCODER_EXTENSION):
        manager.set_extension_enabled_immediate(ENCODER_EXTENSION, True)
    from video_encoding import get_video_encoding_interface

    return get_video_encoding_interface()


def _visibility_action():
    return omni.kit.actions.core.get_action_registry().get_action(
        "omni.kit.viewport.actions", "toggle_viewport_visibility"
    )


def _bytes_of(capsule, size):
    """화면 캡처 콜백이 주는 PyCapsule 버퍼를 numpy 배열로 복사함."""
    get_pointer = ctypes.pythonapi.PyCapsule_GetPointer
    get_pointer.restype = ctypes.POINTER(ctypes.c_byte * size)
    get_pointer.argtypes = [ctypes.py_object, ctypes.c_char_p]
    return np.frombuffer(get_pointer(capsule, None).contents, dtype=np.uint8).copy()


def _boxes(data, start, end):
    """MP4 상자들 (종류, 내용 시작, 끝)."""
    i = start
    while i + 8 <= end:
        size, kind = struct.unpack(">I4s", data[i : i + 8])
        header = 8
        if size == 1:
            size, header = struct.unpack(">Q", data[i + 8 : i + 16])[0], 16
        elif size == 0:
            size = end - i
        if size < header:
            return
        yield kind, i + header, i + size
        i += size


def _fix_duration(path, frames):
    """인코더가 프레임 수를 모른 채 시작하면 MP4 길이를 자리표시 값으로 남기므로, 찍은 프레임 수로 고쳐 씀.

    영상은 조각(fragmented) MP4이고 길이는 moov 안의 mvhd, tkhd, mdhd에만 있음. 자리표시 값인 곳만 고침.
    """
    with open(path, "r+b") as f:
        data = f.read(MP4_HEADER_READ_BYTES)
        moov = next(((c, e) for kind, c, e in _boxes(data, 0, len(data)) if kind == b"moov"), None)
        if moov is None or moov[1] > len(data):
            return False
        patches = []
        movie_scale = FPS

        def walk(start, end):
            nonlocal movie_scale
            for kind, c, e in _boxes(data, start, end):
                v1 = data[c] == 1
                if kind in (b"mvhd", b"mdhd"):
                    scale_at, at = (c + 20, c + 24) if v1 else (c + 12, c + 16)
                    scale = struct.unpack(">I", data[scale_at : scale_at + 4])[0]
                    if kind == b"mvhd":
                        movie_scale = scale
                    patches.append((at, 8 if v1 else 4, scale))
                elif kind == b"tkhd":
                    patches.append((c + 28 if v1 else c + 20, 8 if v1 else 4, None))
                elif kind in (b"trak", b"mdia"):
                    walk(c, e)

        walk(*moov)
        for at, size, scale in patches:
            fmt = ">Q" if size == 8 else ">I"
            if struct.unpack(fmt, data[at : at + size])[0] != MP4_UNKNOWN_DURATION:
                continue
            f.seek(at)
            f.write(struct.pack(fmt, round(frames * (scale or movie_scale) / FPS)))
    return True


def format_duration(seconds):
    return f"{int(seconds // 60)}:{int(seconds % 60):02d}"


class Recorder:
    """녹화 한 번. panel은 scene_panel.Panel이고, press(key)로 버튼을 누르고 task로 진행 중인지 봄."""

    def __init__(self, panel, steps, on_status, on_done, variant=None, stamp=None):
        self.panel = panel
        self.steps = list(steps)
        self.on_status = on_status
        self.on_done = on_done
        self.cancelled = False
        self.error = None
        self.frames = 0
        parts = [panel.scene.NAME, variant, stamp or time.strftime("%Y%m%d_%H%M%S")]
        name = "_".join(p for p in parts if p) + ".mp4"
        self.path = os.path.join(panel.project_root, RECORDINGS_DIR, name)
        self._restore = []

    def start(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        self.encoder = _encoder()
        if not self.encoder.start_encoding(self.path, float(FPS), 0, True):
            raise RuntimeError(f"Video encoder failed to start ({self.path})")
        self._prepare_viewport()
        self.panel.controls.before_record()
        demo_clock.hold()
        asyncio.ensure_future(self._run())

    def stop(self):
        """다음 프레임에서 멈추고 그때까지 찍은 영상을 저장함."""
        self.cancelled = True

    # --- 뷰포트 설정 ---

    def _prepare_viewport(self):
        self.viewport = get_active_viewport()
        settings = carb.settings.get_settings()
        for key in ASYNC_RENDERING_SETTINGS:
            value = settings.get(key)
            if value:
                settings.set_bool(key, False)
                self._restore.append(lambda k=key: settings.set_bool(k, True))
        action = _visibility_action()
        if action:
            hidden = action.execute(keys=HIDDEN_GUIDES, viewport_api=self.viewport, visible=False)
            if hidden:
                self._restore.append(lambda: action.execute(keys=hidden, viewport_api=self.viewport, visible=True))

    def _restore_viewport(self):
        for restore in reversed(self._restore):
            try:
                restore()
            except Exception as exc:  # noqa: BLE001 — 하나가 실패해도 나머지는 되돌림
                carb.log_warn(f"[evova] Recorder restore failed: {exc}")
        self._restore = []

    # --- 녹화 ---

    def _advance(self, seconds):
        demo_clock.advance(seconds)
        timeline = omni.timeline.get_timeline_interface()
        if timeline.is_playing():
            # 버튼이 재생을 새로 시작하면 자동 진행이 다시 켜질 수 있으므로 프레임마다 끔
            timeline.set_auto_update(False)
            timeline.set_current_time(timeline.get_current_time() + seconds)

    async def _capture(self):
        frame = {}

        def on_capture(capsule, size, width, height, _format):
            frame["data"], frame["size"] = _bytes_of(capsule, size), (width, height)

        omni.kit.renderer.capture.acquire_renderer_capture_interface().capture_next_frame_swapchain_callback(on_capture)
        app = omni.kit.app.get_app()
        for _ in range(CAPTURE_MAX_UPDATES):
            await app.next_update_async()
            if "data" in frame:
                break
        else:
            raise RuntimeError("Window capture returned no image")
        data, (width, height) = frame["data"], frame["size"]
        # H.264는 가로세로가 짝수여야 하므로 홀수면 오른쪽 끝 열이나 아래 끝 행을 버림
        even_width, even_height = width - width % 2, height - height % 2
        if (even_width, even_height) != (width, height):
            rows = data.reshape(height, -1, 4)
            data = np.ascontiguousarray(rows[:even_height, :even_width]).reshape(-1)
            width, height = even_width, even_height
        if not self.encoder.encode_next_frame_from_buffer(data, width, height):
            raise RuntimeError("Video encoder rejected a frame")
        self.frames += 1

    def _next_step(self, state):
        """시연 순서를 진행함. 다 끝났으면 False."""
        now = demo_clock.now()
        if state["running"]:
            if self.panel.task["key"]:
                if now - state["started"] > STEP_TIMEOUT_S:
                    raise RuntimeError(f"step '{state['key']}' did not finish in {STEP_TIMEOUT_S:.0f} s")
                return True
            state["running"] = False
            state["until"] = now + state["hold"]
        if now < state["until"]:
            return True
        if state["index"] + 1 == len(self.steps):
            return False
        state["index"] += 1
        state["key"], state["hold"] = self.steps[state["index"]]
        state["running"], state["started"] = True, now
        self.panel.press(state["key"], with_camera=True)
        return True

    def _status(self, state):
        step = f"step {state['index'] + 1}/{len(self.steps)} {state['key']}" if state["key"] else "lead-in"
        self.on_status(f"Record: {format_duration(self.frames / FPS)} recorded ({step}) - press Record to stop")

    async def _run(self):
        app = omni.kit.app.get_app()
        state = {"index": -1, "key": None, "hold": 0.0, "running": False, "started": 0.0}
        # 첫 버튼이 찍지 않는 버튼이면 그 버튼이 끝난 뒤가 영상의 시작이므로 앞에 둘 시간이 없음
        lead_in = 0.0 if self.steps and self.steps[0][0] in UNRECORDED_KEYS else LEAD_IN_S
        state["until"] = demo_clock.now() + lead_in
        error = None
        try:
            while not self.cancelled and self._next_step(state):
                self._advance(1.0 / FPS)
                for _ in range(SETTLE_UPDATES):
                    await app.next_update_async()
                if state["running"] and state["key"] in UNRECORDED_KEYS:
                    # 렌더러가 3DGS를 읽는 데는 실제 시간이 걸리므로, 찍지 않는 동안에는 실제 시간보다 빨리 넘기지 않음
                    await asyncio.sleep(1.0 / FPS)
                    self._status(state)
                    continue
                await self._capture()
                self._status(state)
        except Exception as exc:  # noqa: BLE001 — 실패해도 찍은 데까지 저장하고 설정을 되돌림
            error = self.error = str(exc)
            carb.log_error(f"[evova] Recording failed: {exc}")
        finally:
            self.encoder.finalize_encoding()
            # 멈추거나 실패하면 진행 중인 시연도 멈춤 (그대로 두면 실시간으로 이어서 돎)
            if self.cancelled or error:
                self.panel.controls.on_stop()
            timeline = omni.timeline.get_timeline_interface()
            timeline.set_auto_update(True)
            demo_clock.release()
            self._restore_viewport()
        try:
            _fix_duration(self.path, self.frames)
        except OSError as exc:
            carb.log_warn(f"[evova] Could not fix the video length in {self.path}: {exc}")
        length = format_duration(self.frames / FPS)
        saved = os.path.relpath(self.path, self.panel.project_root)
        if error:
            self.on_done(f"Record: failed ({error}) - {length} saved to {saved}")
        elif self.cancelled:
            self.on_done(f"Record: stopped - {length} saved to {saved}")
        else:
            self.on_done(f"Record: done - {length} saved to {saved}")


def current_session():
    return getattr(builtins, SESSION_KEY, None)


def split_passes(steps):
    """시연 순서를 Load 버튼마다 나눔. [(variant 또는 None, 그 variant의 순서), ...]"""
    passes = []
    for key, hold in steps:
        variant = LOAD_VARIANTS.get(key)
        if variant or not passes:
            passes.append((variant, []))
        passes[-1][1].append((key, hold))
    return passes


class Session:
    """Record 한 번. 시연 순서를 Load 버튼마다 나눠 variant마다 따로 찍고, 영상도 variant마다 하나씩 남김.

    두 variant의 3DGS가 함께 GPU에 있으면 8 GB GPU에서 녹화 중에 3DGS가 검게 그려지다 사라짐.
    땅 아래로 치운 3DGS도 GPU 메모리를 쓰고, 끈 3DGS를 같은 장면에서 다시 켜면 검게 그려짐.
    그래서 variant마다 장면 파일을 다시 열고 다른 variant의 3DGS는 그리기 전에 끈 채, Reset부터 찍음.
    다 찍거나 멈추면 장면 파일을 한 번 더 열어 두 3DGS를 모두 쓸 수 있게 되돌림.
    reopen(variant)은 장면 파일을 다시 열고 새 제어판을 돌려줌 (scene_panel.reopen).
    """

    def __init__(self, panel, steps, reopen):
        self.panel = panel
        self.passes = split_passes(steps)
        self.reopen = reopen
        self.stamp = time.strftime("%Y%m%d_%H%M%S")
        self.recorder = None
        self.cancelled = False

    def start(self):
        setattr(builtins, SESSION_KEY, self)
        asyncio.ensure_future(self._run())

    def stop(self):
        """지금 찍는 variant는 찍은 데까지 저장하고, 남은 variant는 찍지 않음."""
        self.cancelled = True
        if self.recorder:
            self.recorder.stop()

    async def _record(self, panel, variant, steps):
        """한 variant를 Reset부터 찍음. 끝난 Recorder를 돌려줌."""
        app = omni.kit.app.get_app()
        finished = asyncio.get_event_loop().create_future()
        rec = Recorder(
            panel, steps, lambda text: panel.status("record", text), finished.set_result, variant, self.stamp
        )
        panel.cancel_task()
        # 앞서 돌린 상태가 영상에 남지 않도록 Reset을 누른 상태에서 시작함
        panel.on_reset()
        self.recorder = panel.recorder = rec
        try:
            rec.start()
        except Exception as exc:  # noqa: BLE001 — 시작에 실패하면 알리고 남은 variant를 찍지 않음
            rec.error = str(exc)
            finished.set_result(f"Record: failed to start ({exc})")
        rec.result = await finished
        self.recorder = panel.recorder = None
        await app.next_update_async()
        return rec

    async def _run(self):
        app = omni.kit.app.get_app()
        results = []
        reopened = False
        try:
            for variant, steps in self.passes:
                if self.cancelled:
                    break
                if variant:
                    self.panel = self.reopen(variant)
                    reopened = True
                    for _ in range(REOPEN_SETTLE_UPDATES):
                        await app.next_update_async()
                rec = await self._record(self.panel, variant, steps)
                results.append(rec.result)
                if rec.cancelled or rec.error:
                    break
        except Exception as exc:  # noqa: BLE001 — 실패해도 장면을 되돌리고 알림
            results.append(f"Record: failed ({exc})")
            carb.log_error(f"[evova] Recording failed: {exc}")
        finally:
            if getattr(builtins, SESSION_KEY, None) is self:
                delattr(builtins, SESSION_KEY)
            if reopened:
                self.panel = self.reopen(None)
            self.panel.status("record", " | ".join(results) or "Record: stopped")
