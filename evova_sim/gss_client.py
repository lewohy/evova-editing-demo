"""gss 서버 클라이언트 (사진이나 비디오를 올려 3DGS를 만들고 결과 .ply를 받음).

Isaac Sim에 들어 있는 requests와 websockets만 쓰고 omni는 쓰지 않으므로, 다른 스레드에서 돌려도 됨.
흐름: 파일마다 조각 업로드 → 업로드 id로 작업 만들기 → 진행 상황 받기 (WebSocket, 안 되면 폴링) → 결과 받기.
서버 API는 services/gss/README.md에 있음.
"""

import hashlib
import json
import os
import time

import requests

API = "/v1"
REQUEST_TIMEOUT_S = 60
# 조각 하나를 보내다 실패하면 이만큼 다시 시도함 (끊겨도 서버가 받은 조각은 남으므로 빠진 조각만 다시 보냄)
CHUNK_RETRIES = 5
RETRY_WAIT_S = 3.0
POLL_S = 2.0
WS_OPEN_TIMEOUT_S = 15.0
WS_RECV_TIMEOUT_S = 1.0  # 이 간격으로 멈춤 요청을 확인함
HASH_BLOCK = 8 << 20
DOWNLOAD_BLOCK = 1 << 20
PART_SUFFIX = ".part"
FINISHED = ("done", "failed", "canceled")
# 서버가 받는 파일 (services/gss/gss/pipeline.py와 같게 둠)
IMAGE_SUFFIXES = (".jpg", ".jpeg", ".png")
VIDEO_SUFFIXES = (".mp4", ".mov", ".m4v", ".avi", ".mkv", ".webm")
ZIP_SUFFIXES = (".zip",)
INPUT_SUFFIXES = IMAGE_SUFFIXES + VIDEO_SUFFIXES + ZIP_SUFFIXES


class GssError(Exception):
    """서버가 요청을 거절했거나 연결할 수 없음."""


class Stopped(Exception):
    """사용자가 멈춤."""


PATH_SEPARATOR = ";"


def input_files(paths):
    """경로들(;로 구분)마다 파일 하나 또는 폴더 안(하위 폴더 제외)의 사진, 비디오, zip 경로 목록."""
    files = []
    for path in paths.split(PATH_SEPARATOR):
        path = path.strip()
        if path:
            files.extend(_input_files(path))
    return files


def _input_files(path):
    if os.path.isfile(path):
        return [path] if path.lower().endswith(INPUT_SUFFIXES) else []
    if not os.path.isdir(path):
        return []
    names = sorted(n for n in os.listdir(path) if n.lower().endswith(INPUT_SUFFIXES))
    return [os.path.join(path, n) for n in names]


def has_video(files):
    return any(f.lower().endswith(VIDEO_SUFFIXES) for f in files)


def _check_stop(should_stop):
    if should_stop and should_stop():
        raise Stopped()


def sha256_of(path, should_stop=None):
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        while block := f.read(HASH_BLOCK):
            _check_stop(should_stop)
            digest.update(block)
    return digest.hexdigest()


class Client:
    def __init__(self, url, token):
        self.base = url.rstrip("/")
        self.token = token
        self.session = requests.Session()
        self.session.headers["Authorization"] = f"Bearer {token}"

    def _request(self, method, path, **kwargs):
        kwargs.setdefault("timeout", REQUEST_TIMEOUT_S)
        try:
            response = self.session.request(method, self.base + API + path, **kwargs)
        except requests.RequestException as exc:
            raise GssError(f"cannot reach the server: {exc}") from exc
        if response.status_code >= 400:
            try:
                detail = response.json().get("detail", response.text)
            except ValueError:
                detail = response.text
            raise GssError(f"{method} {path}: HTTP {response.status_code} {detail}".strip())
        return response

    def health(self):
        return self._request("GET", "/health").json()

    # --- 업로드 ---

    def upload(self, path, on_bytes=None, should_stop=None):
        """파일 하나를 조각으로 올리고 업로드 id를 돌려줌. on_bytes(n)은 조각을 보낼 때마다 보낸 바이트 수로 불림."""
        size = os.path.getsize(path)
        digest = sha256_of(path, should_stop)
        body = {"name": os.path.basename(path), "size": size, "sha256": digest}
        upload = self._request("POST", "/uploads", json=body).json()
        upload_id, chunk_size = upload["id"], upload["chunk_size"]
        with open(path, "rb") as f:
            for index in range(upload["chunks"]):
                _check_stop(should_stop)
                f.seek(index * chunk_size)
                data = f.read(chunk_size)
                self._put_chunk(upload_id, index, data, should_stop)
                if on_bytes:
                    on_bytes(len(data))
        self._request("POST", f"/uploads/{upload_id}/complete")
        return upload_id

    def _put_chunk(self, upload_id, index, data, should_stop):
        path = f"/uploads/{upload_id}/chunks/{index}"
        for attempt in range(CHUNK_RETRIES):
            _check_stop(should_stop)
            try:
                self._request("PUT", path, data=data, headers={"Content-Type": "application/octet-stream"})
                return
            except GssError:
                # 서버가 이미 받았으면 성공으로 봄 (응답만 끊긴 경우)
                try:
                    if index in self._request("GET", f"/uploads/{upload_id}").json()["received"]:
                        return
                except GssError:
                    pass
                if attempt == CHUNK_RETRIES - 1:
                    raise
                time.sleep(RETRY_WAIT_S)

    # --- 작업 ---

    def create_job(self, config, upload_ids):
        # requests는 files가 있어야 multipart로 보내므로, 일반 필드도 (이름, (None, 값)) 꼴로 넣음
        fields = [("config", (None, json.dumps(config)))] + [("uploads", (None, i)) for i in upload_ids]
        return self._request("POST", "/jobs", files=fields).json()

    def job(self, job_id):
        return self._request("GET", f"/jobs/{job_id}").json()

    def cancel(self, job_id):
        return self._request("POST", f"/jobs/{job_id}/cancel").json()

    def log(self, job_id, offset):
        response = self._request("GET", f"/jobs/{job_id}/log", params={"offset": offset})
        return response.content.decode("utf-8", errors="replace"), int(response.headers.get("X-Log-Offset", offset))

    def follow(self, job_id, on_state, on_log, should_stop=None):
        """작업이 끝날 때까지 상태와 로그를 받아 콜백으로 넘기고 마지막 상태를 돌려줌.

        WebSocket이 안 되거나 중간에 끊기면 폴링으로 이어 받음 (로그는 받은 위치부터).
        """
        offset = 0
        try:
            offset, view = self._follow_ws(job_id, on_state, on_log, should_stop)
            if view and view["state"] in FINISHED:
                return view
        except Stopped:
            raise
        except Exception as exc:  # noqa: BLE001 — WebSocket이 안 되면 어떤 이유든 폴링으로 넘어감
            on_log(f"[client] events WebSocket unavailable ({exc}); polling instead\n")
        return self._follow_poll(job_id, offset, on_state, on_log, should_stop)

    def _follow_ws(self, job_id, on_state, on_log, should_stop):
        from websockets.exceptions import ConnectionClosed
        from websockets.sync.client import connect

        url = self.base.replace("https://", "wss://", 1).replace("http://", "ws://", 1)
        offset, view = 0, None
        with connect(
            f"{url}{API}/jobs/{job_id}/events",
            additional_headers={"Authorization": f"Bearer {self.token}"},
            open_timeout=WS_OPEN_TIMEOUT_S,
        ) as ws:
            while True:
                _check_stop(should_stop)
                try:
                    message = json.loads(ws.recv(timeout=WS_RECV_TIMEOUT_S))
                except TimeoutError:
                    continue
                except ConnectionClosed:
                    return offset, view
                if message.get("type") == "log":
                    offset = message["offset"]
                    on_log(message["text"])
                elif message.get("type") == "state":
                    view = {k: v for k, v in message.items() if k != "type"}
                    on_state(view)

    def _follow_poll(self, job_id, offset, on_state, on_log, should_stop):
        while True:
            _check_stop(should_stop)
            view = self.job(job_id)
            on_state(view)
            text, offset = self.log(job_id, offset)
            if text:
                on_log(text)
            if view["state"] in FINISHED and not text:
                return view
            time.sleep(POLL_S)

    # --- 결과 받기 ---

    def download(self, job_id, name, target, on_progress=None, should_stop=None):
        """결과 파일을 target으로 받음. 받다 끊긴 .part가 있으면 Range로 이어 받음."""
        part = target + PART_SUFFIX
        start = os.path.getsize(part) if os.path.exists(part) else 0
        headers = {"Range": f"bytes={start}-"} if start else {}
        response = self._request("GET", f"/jobs/{job_id}/outputs/{name}", headers=headers, stream=True)
        with response:
            resumed = response.status_code == 206
            total = int(response.headers.get("Content-Length", 0)) + (start if resumed else 0)
            done = start if resumed else 0
            with open(part, "ab" if resumed else "wb") as f:
                for block in response.iter_content(DOWNLOAD_BLOCK):
                    _check_stop(should_stop)
                    f.write(block)
                    done += len(block)
                    if on_progress and total:
                        on_progress(done / total)
        os.replace(part, target)
        return target
