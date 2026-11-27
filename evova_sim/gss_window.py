"""gss 창 (EVOVA GSS): 사진이나 비디오를 gss 서버에 보내 3DGS를 만들고, 결과 .ply를 지금 장면의 raw/ 폴더에 받음.

서버 주소와 토큰은 장면마다 같지만 PC마다 다르고 토큰은 비밀이라, git에 올리지 않는 gss.local.json에 둠.
업로드부터 결과 받기까지는 백그라운드 스레드(Run)에서 돌고, 창은 매 프레임 그 상태를 읽어 보여줌.
Run은 builtins에 두므로 창을 닫거나 Reload해도 계속 돌고, 다시 띄운 창이 이어서 보여줌.
Isaac Sim을 다시 켰으면 Resume이 gss.local.json에 남은 작업 id로 진행 상황을 이어 받고 결과를 받음.
"""

import builtins
import collections
import json
import os
import re
import threading

import omni.kit.app
import omni.ui as ui

from . import gss_client

WINDOW_KEY = "_evova_gss_window"
# scene_panel이 이 모듈을 불러오므로 순환을 피하려고 제어판은 builtins 이름으로 찾음 (scene_panel.PANEL_KEY와 같음)
PANEL_KEY = "_evova_scene_panel"
RUN_KEY = "_evova_gss_run"
SETTINGS_FILE = "gss.local.json"
SCHEMA_FILE = os.path.join("services", "gss", "schema", "job-config.schema.json")
DEFAULT_URL = "https://"
DEFAULT_NAME = "capture"
NAME_PATTERN = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
FALLBACK_FEATURES = ("sift", "loma_b", "loma_b128")
DEFAULT_FEATURES = "loma_b"
DEFAULT_ITERATIONS = 30000
DEFAULT_VIDEO_FPS = 2.0
LOG_LINES = 14
WINDOW_SIZE = (520, 560)


# --- 설정 파일 ---


def settings_path(project_root):
    return os.path.join(project_root, SETTINGS_FILE)


def load_settings(project_root):
    path = settings_path(project_root)
    if not os.path.exists(path):
        return {"url": DEFAULT_URL, "token": "", "jobs": {}}
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    data.setdefault("jobs", {})
    return data


def save_settings(project_root, settings):
    with open(settings_path(project_root), "w", encoding="utf-8") as f:
        json.dump(settings, f, indent=2)


def feature_choices(project_root):
    """서버 스키마의 특징점 선택지 (서브모듈이 없으면 알려진 값)."""
    path = os.path.join(project_root, SCHEMA_FILE)
    try:
        with open(path, encoding="utf-8") as f:
            return tuple(json.load(f)["properties"]["alignment"]["properties"]["features"]["enum"])
    except (OSError, KeyError, ValueError):
        return FALLBACK_FEATURES


def free_target(folder, name):
    """folder/name.ply가 이미 있으면 name_2, name_3...으로 비어 있는 이름을 고름 (불러와 있는 ply를 덮어쓰지 않도록)."""
    candidate, n = name, 1
    while os.path.exists(os.path.join(folder, candidate + ".ply")):
        n += 1
        candidate = f"{name}_{n}"
    return os.path.join(folder, candidate + ".ply")


# --- 백그라운드 작업 ---


class Run:
    """업로드 → 작업 → 진행 상황 → 결과 받기를 스레드에서 돌림. 상태는 창이 읽어 가는 값으로만 남김."""

    def __init__(self, project_root, scene, target_dir, url, token):
        self.project_root = project_root
        self.scene = scene
        self.target_dir = target_dir
        self.client = gss_client.Client(url, token)
        self.phase = "starting"
        self.progress = 0.0
        self.log = collections.deque(maxlen=LOG_LINES)
        self.job_id = None
        self.result = None  # 받은 .ply 경로
        self.error = None
        self.finished = False
        self.stop_requested = False
        self.handled = False  # 끝난 뒤 창이 Raw 목록 새로 고침을 했는지

    def stopping(self):
        return self.stop_requested

    def start(self, work):
        def body():
            try:
                work()
            except gss_client.Stopped:
                self.phase = "stopped"
            except Exception as exc:  # noqa: BLE001 — 실패 원인을 창에 보여주기 위함
                self.error = str(exc)
                self.phase = "failed"
            finally:
                self.finished = True

        threading.Thread(target=body, daemon=True, name="evova gss").start()

    def _remember_job(self, name):
        settings = load_settings(self.project_root)
        settings["jobs"][self.scene] = {"id": self.job_id, "name": name}
        save_settings(self.project_root, settings)

    def _forget_job(self):
        settings = load_settings(self.project_root)
        settings["jobs"].pop(self.scene, None)
        save_settings(self.project_root, settings)

    def add_log(self, text):
        for line in text.splitlines():
            if line.strip():
                self.log.append(line)

    def submit(self, files, config):
        total = sum(os.path.getsize(f) for f in files) or 1
        sent = [0]

        def on_bytes(n):
            sent[0] += n
            self.progress = sent[0] / total

        ids = []
        for index, path in enumerate(files):
            self.phase = f"uploading {index + 1}/{len(files)}: {os.path.basename(path)}"
            ids.append(self.client.upload(path, on_bytes, self.stopping))
        self.phase = "creating the job"
        view = self.client.create_job(config, ids)
        self.job_id = view["id"]
        self._remember_job(config["name"])
        self.add_log(f"[client] job {self.job_id} created")
        self.follow(config["name"])

    def follow(self, name):
        def on_state(view):
            stage = view.get("stage") or view["state"]
            queue = view.get("queue_position")
            waiting = f" (queue {queue})" if view["state"] == "queued" and queue else ""
            self.phase = f"{view['state']}: {stage}{waiting} {view.get('message', '')}".strip()
            self.progress = float(view.get("progress", 0.0))

        view = self.client.follow(self.job_id, on_state, self.add_log, self.stopping)
        if view["state"] != "done":
            self._forget_job()
            raise gss_client.GssError(f"job {view['state']}: {view.get('message', '')}")
        ply = f"{name}.ply"
        if ply not in view["outputs"]:
            raise gss_client.GssError(f"the job has no {ply} (outputs: {view['outputs']})")
        os.makedirs(self.target_dir, exist_ok=True)
        target = free_target(self.target_dir, name)
        self.phase = f"downloading {os.path.basename(target)}"
        self.progress = 0.0

        def on_progress(fraction):
            self.progress = fraction

        self.result = self.client.download(self.job_id, ply, target, on_progress, self.stopping)
        self._forget_job()
        self.phase = f"done: {os.path.basename(self.result)}"
        self.progress = 1.0

    def cancel(self):
        """스레드를 멈추고 서버의 작업도 취소함. 서버 요청은 창이 멈추지 않도록 다른 스레드에서 보냄."""
        self.stop_requested = True
        if not self.job_id:
            return

        def send():
            try:
                self.client.cancel(self.job_id)
                self.add_log(f"[client] job {self.job_id} canceled")
            except gss_client.GssError as exc:
                self.add_log(f"[client] cancel failed: {exc}")
            self._forget_job()

        threading.Thread(target=send, daemon=True, name="evova gss cancel").start()


# --- 창 ---


class GssWindow:
    def __init__(self, panel):
        self.panel = panel
        self.project_root = panel.project_root
        self.scene = panel.scene.NAME
        self.target_dir = os.path.join(self.project_root, panel.site.data_dir, "raw")
        self.settings = load_settings(self.project_root)
        self.features = feature_choices(self.project_root)
        self.widgets = {}
        self.shown = None  # 마지막으로 그린 (단계, 진행률, 로그) — 바뀔 때만 다시 씀

        self.window = ui.Window(f"EVOVA GSS ({panel.scene.TITLE})", width=WINDOW_SIZE[0], height=WINDOW_SIZE[1])
        with self.window.frame:
            self._build()
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._sub = stream.create_subscription_to_pop(self._on_update, name="evova gss window")

    def destroy(self):
        if self._sub:
            self._sub.unsubscribe()
            self._sub = None
        self.window.destroy()

    def _field(self, key, label, value, password=False):
        with ui.HStack(height=24, spacing=6):
            ui.Label(label, width=110)
            field = ui.StringField(password_mode=password)
            field.model.set_value(value)
            self.widgets[key] = field

    def _build(self):
        w = self.widgets
        with ui.VStack(spacing=6, height=0):
            ui.Label("Server")
            self._field("url", "  URL", self.settings.get("url", DEFAULT_URL))
            self._field("token", "  Token", self.settings.get("token", ""), password=True)
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=110)
                ui.Button("Save", clicked_fn=self.on_save)
                ui.Button("Check", clicked_fn=self.on_check)
            ui.Separator()
            ui.Label("Input (a folder of photos, or video files; several paths are separated by ';')")
            self._field("input", "  Path", "")
            with ui.HStack(height=26, spacing=6):
                ui.Spacer(width=110)
                ui.Button("Images folder...", clicked_fn=self.on_pick_images)
                ui.Button("Video...", clicked_fn=self.on_pick_video)
            self._field("name", "  Name", DEFAULT_NAME)
            with ui.HStack(height=24, spacing=6):
                ui.Label("  Features", width=110)
                default = self.features.index(DEFAULT_FEATURES) if DEFAULT_FEATURES in self.features else 0
                w["features"] = ui.ComboBox(default, *self.features)
            with ui.HStack(height=24, spacing=6):
                ui.Label("  Iterations", width=110)
                w["iterations"] = ui.IntField()
                w["iterations"].model.set_value(DEFAULT_ITERATIONS)
                ui.Label("  Video fps", width=80)
                w["fps"] = ui.FloatField()
                w["fps"].model.set_value(DEFAULT_VIDEO_FPS)
            ui.Label(f"  Result: {os.path.relpath(self.target_dir, self.project_root)}/<name>.ply", word_wrap=True)
            with ui.HStack(height=28, spacing=6):
                w["start"] = ui.Button("Start", clicked_fn=self.on_start)
                w["resume"] = ui.Button("Resume", clicked_fn=self.on_resume)
                w["cancel"] = ui.Button("Cancel", clicked_fn=self.on_cancel)
            ui.Separator()
            w["phase"] = ui.Label("Idle", elided_text=True)
            w["progress"] = ui.ProgressBar(height=14)
            with ui.ScrollingFrame(height=220):
                w["log"] = ui.Label("", word_wrap=True, alignment=ui.Alignment.LEFT_TOP)

    def _value(self, key):
        return self.widgets[key].model.get_value_as_string().strip()

    def _say(self, text):
        self.widgets["phase"].text = text

    def _client_settings(self):
        url, token = self._value("url"), self._value("token")
        if not url.startswith(("http://", "https://")) or url in ("http://", "https://"):
            raise ValueError("set the server URL (https://...)")
        if not token:
            raise ValueError("set the token")
        return url, token

    # --- 입력 고르기 ---

    def _start_url(self):
        """선택 창이 처음 보여줄 위치: 지금 Path의 (첫 경로가 있는) 폴더.

        끝에 /가 없으면 선택 창이 그 폴더의 상위 폴더를 열고 폴더 이름을 파일 이름 칸에 넣으므로 /를 붙임.
        """
        first = self._value("input").split(gss_client.PATH_SEPARATOR)[0].strip()
        if os.path.isfile(first):
            first = os.path.dirname(first)
        return first.replace("\\", "/").rstrip("/") + "/" if os.path.isdir(first) else None

    def _set_input(self, paths):
        paths = [os.path.normpath(p) for p in paths if p]
        if paths:
            self.widgets["input"].model.set_value(f"{gss_client.PATH_SEPARATOR} ".join(paths))

    def on_pick_images(self):
        from omni.kit.window.file_importer import get_file_importer

        def chosen(filename, dirname, selections):
            # 폴더를 고르면 파일 이름 칸에 그 이름이 들어옴.
            # 폴더 안으로 들어가 아무것도 안 골랐으면 그 폴더(dirname)를 씀.
            # selections(선택 창이 이 이름의 키워드로 넘김)에는 지금 보고 있는 폴더가 들어 있어서 쓰지 않음.
            self._set_input([os.path.join(dirname, filename) if filename else dirname])

        get_file_importer().show_window(
            title="Select the folder of photos",
            show_only_folders=True,
            # 확장자 칸에 기본값(USD)이 보이지 않도록 폴더용 항목 하나만 둠
            file_extension_types=[("*.*", "Folders")],
            import_button_label="Select",
            import_handler=chosen,
            filename_url=self._start_url(),
        )

    def on_pick_video(self):
        from omni.kit.window.file_importer import get_file_importer

        def chosen(filename, dirname, selections):
            # 여러 개를 고르면 selections에 있음 (지금 보고 있는 폴더도 들어 있어서 비디오만 남김)
            videos = [p for p in selections if p.lower().endswith(gss_client.VIDEO_SUFFIXES)]
            self._set_input(videos or [os.path.join(dirname, filename) if filename else dirname])

        def video_only(filename, _postfix, _ext):
            # 기본 거르기는 대소문자를 가려서 휴대폰 영상의 .MP4를 빼므로 직접 거름
            return filename.lower().endswith(gss_client.VIDEO_SUFFIXES)

        get_file_importer().show_window(
            title="Select video files",
            file_extension_types=[(", ".join(f"*{s}" for s in gss_client.VIDEO_SUFFIXES), "Video")],
            file_filter_handler=video_only,
            import_button_label="Select",
            import_handler=chosen,
            filename_url=self._start_url(),
            allow_multi_files_selection=True,
        )

    # --- 서버 ---

    def on_save(self):
        self.settings = load_settings(self.project_root)
        self.settings["url"], self.settings["token"] = self._value("url"), self._value("token")
        save_settings(self.project_root, self.settings)
        self._say(f"Saved to {SETTINGS_FILE} (git-ignored)")

    def on_check(self):
        try:
            url, token = self._client_settings()
            health = gss_client.Client(url, token).health()
        except (ValueError, gss_client.GssError) as exc:
            self._say(f"Check failed: {exc}")
            return
        self._say(f"Server ok: gss {health.get('gss')}, GPU {health.get('gpu')}")

    def _busy(self):
        run = getattr(builtins, RUN_KEY, None)
        return run is not None and not run.finished

    def _begin(self, run, work):
        setattr(builtins, RUN_KEY, run)
        self.shown = None
        run.start(work)

    def on_start(self):
        if self._busy():
            self._say("A job is already running (Cancel it first)")
            return
        try:
            url, token = self._client_settings()
        except ValueError as exc:
            self._say(str(exc))
            return
        files = gss_client.input_files(self._value("input"))
        if not files:
            self._say("No photos, videos or zips at that path")
            return
        name = self._value("name")
        if not NAME_PATTERN.match(name):
            self._say("Name: use ASCII letters, digits, '-' and '_' only")
            return
        config = {
            "version": 1,
            "name": name,
            "input": {"video_fps": float(self.widgets["fps"].model.get_value_as_float())},
            "alignment": {
                "features": self.features[self.widgets["features"].model.get_item_value_model().as_int],
                # 비디오 프레임은 순서가 있어서 앞뒤 프레임끼리만 맞추고, 사진은 모든 쌍을 맞춤
                "pairing": "sequential" if gss_client.has_video(files) else "exhaustive",
            },
            "training": {"iterations": int(self.widgets["iterations"].model.get_value_as_int())},
            "output": {"ply": True, "usdz": False, "colmap": False},
        }
        run = Run(self.project_root, self.scene, self.target_dir, url, token)
        run.add_log(f"[client] {len(files)} file(s), pairing {config['alignment']['pairing']}")
        self._begin(run, lambda: run.submit(files, config))

    def on_resume(self):
        if self._busy():
            self._say("A job is already running")
            return
        job = load_settings(self.project_root)["jobs"].get(self.scene)
        if not job:
            self._say("No unfinished job to resume for this scene")
            return
        try:
            url, token = self._client_settings()
        except ValueError as exc:
            self._say(str(exc))
            return
        run = Run(self.project_root, self.scene, self.target_dir, url, token)
        run.job_id = job["id"]
        run.add_log(f"[client] resuming job {job['id']}")
        self._begin(run, lambda: run.follow(job["name"]))

    def on_cancel(self):
        run = getattr(builtins, RUN_KEY, None)
        if run is None or run.finished:
            self._say("Nothing is running")
            return
        run.cancel()
        self._say("Canceling...")

    def _on_update(self, _event):
        run = getattr(builtins, RUN_KEY, None)
        if run is None:
            return
        phase = f"Error: {run.error}" if run.error else run.phase
        shown = (phase, round(run.progress, 3), len(run.log), run.log[-1] if run.log else "")
        if shown != self.shown:
            self.shown = shown
            self._say(phase)
            self.widgets["progress"].model.set_value(run.progress)
            self.widgets["log"].text = "\n".join(run.log)
        if run.finished and run.result and not run.handled:
            run.handled = True
            self._on_result(run)

    def _on_result(self, run):
        """받은 ply가 지금 제어판의 raw 폴더에 있으면 목록을 새로 고침."""
        panel = getattr(builtins, PANEL_KEY, None)
        if panel is None:
            return
        raw = os.path.join(panel.project_root, panel.site.data_dir, "raw")
        if os.path.normcase(os.path.dirname(run.result)) == os.path.normcase(raw):
            panel.on_refresh()
            name = os.path.splitext(os.path.basename(run.result))[0]
            panel.status("splat", f"3DGS: received {name}.ply from gss (select it in Raw and Load)")


def show_window(panel):
    old = getattr(builtins, WINDOW_KEY, None)
    if old:
        old.destroy()
    window = GssWindow(panel)
    setattr(builtins, WINDOW_KEY, window)
    return window
