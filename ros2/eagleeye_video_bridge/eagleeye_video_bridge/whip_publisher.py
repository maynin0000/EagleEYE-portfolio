"""GStreamer WHIP helper에 최신 JPEG만 전달한다."""

from __future__ import annotations

from dataclasses import dataclass
import subprocess
import threading
import time
from typing import Callable, Protocol

MJPEG_BOUNDARY = b'eagleeye-frame'


def encode_multipart_frame(frame: bytes) -> bytes:
    """파이프에서도 JPEG 프레임 경계가 보존되도록 multipart로 감싼다."""
    return b''.join((
        b'--', MJPEG_BOUNDARY, b'\r\n',
        b'Content-Type: image/jpeg\r\n',
        f'Content-Length: {len(frame)}\r\n\r\n'.encode('ascii'),
        frame,
        b'\r\n',
    ))


class ProcessLike(Protocol):
    stdin: object

    def poll(self) -> int | None: ...

    def terminate(self) -> None: ...

    def wait(self, timeout: float | None = None) -> int: ...

    def kill(self) -> None: ...


@dataclass(frozen=True)
class GStreamerConfig:
    """별도 Python 프로세스로 실행할 GStreamer WHIP 설정."""

    whip_url: str
    python_binary: str = '/usr/bin/python3'
    fps: int = 10
    video_bitrate_kbps: int = 1000
    gop_size: int = 10
    connect_timeout_sec: int = 15

    def command(self) -> list[str]:
        command = [
            self.python_binary,
            '-m',
            'eagleeye_video_bridge.gstreamer_whip_client',
            '--whip-url', self.whip_url,
            '--fps', str(self.fps),
            '--video-bitrate-kbps', str(self.video_bitrate_kbps),
            '--gop-size', str(self.gop_size),
            '--connect-timeout-sec', str(self.connect_timeout_sec),
        ]
        return command


class LatestFrameBuffer:
    """인코더가 느릴 때 과거 영상 대신 가장 최신 프레임 하나만 보존한다."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._frame: bytes | None = None
        self._closed = False
        self.dropped_frames = 0

    def put(self, frame: bytes) -> bool:
        with self._condition:
            if self._closed:
                return False
            if self._frame is not None:
                self.dropped_frames += 1
            self._frame = frame
            self._condition.notify()
            return True

    def get(self, timeout: float) -> bytes | None:
        with self._condition:
            self._condition.wait_for(
                lambda: self._frame is not None or self._closed,
                timeout=timeout,
            )
            frame = self._frame
            self._frame = None
            return frame

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()


class GStreamerWhipPublisher:
    """ROS callback을 막지 않는 GStreamer WHIP publisher worker."""

    def __init__(
        self,
        config: GStreamerConfig,
        stale_after_sec: float = 2.0,
        process_factory: Callable[..., ProcessLike] = subprocess.Popen,
        on_info: Callable[[str], None] | None = None,
        on_warning: Callable[[str], None] | None = None,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self.config = config
        self.stale_after_sec = stale_after_sec
        self._process_factory = process_factory
        self._on_info = on_info or (lambda _message: None)
        self._on_warning = on_warning or (lambda _message: None)
        self._monotonic = monotonic
        self._buffer = LatestFrameBuffer()
        self._process: ProcessLike | None = None
        self._last_frame_at: float | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._run,
            name='gstreamer-whip-publisher',
            daemon=True,
        )
        self.published_frames = 0
        self.restart_count = 0
        # **바로 다시 붙지 않는다**(2026-09-23). 서버가 401(인증) · 연결 거부로 계속 막으면 프레임마다
        # 새 프로세스를 띄워 재시작이 2,189 회까지 갔고, 로그가 그 줄로 뒤덮여 다른 문제가 안 보였다.
        # 짧게 살다 죽은 세션이 이어지면 간격을 1 → 2 → 4 … 30 s 로 늘린다. 한 번이라도 오래 살면 푼다.
        self._retry_at = 0.0
        self._backoff = 0.0
        self._started_at = None

    @property
    def dropped_frames(self) -> int:
        return self._buffer.dropped_frames

    @property
    def streaming(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def start(self) -> None:
        self._thread.start()

    def submit(self, frame: bytes) -> bool:
        return self._buffer.put(frame)

    def close(self) -> None:
        self._stop.set()
        self._buffer.close()
        if self._thread.is_alive():
            self._thread.join(timeout=max(3.0, self.stale_after_sec + 1.0))
        self._stop_process()

    # 이만큼 살았으면 붙은 것으로 보고 backoff 를 푼다 (s).
    HEALTHY_SEC = 10.0
    # 재시도 간격 상한 (s).
    MAX_BACKOFF_SEC = 30.0

    def _start_process(self) -> None:
        self._process = self._process_factory(
            self.config.command(),
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            bufsize=0,
        )
        self.restart_count += 1
        self._started_at = self._monotonic()
        # 되풀이될 때는 조용히 — 처음 세 번과 그 뒤 열 번마다만 남긴다.
        if self.restart_count <= 3 or self.restart_count % 10 == 0:
            self._on_info(
                f'GStreamer WHIP 송출 시작 #{self.restart_count}: '
                f'{self.config.whip_url}')

    def _note_session(self, now):
        """직전 세션이 얼마나 살았는지 보고 다음 재시도 간격을 정한다.

        오래 살았으면(HEALTHY_SEC) 붙은 것이므로 간격을 푼다. 금방 죽었으면 서버가 막고 있는 것이라
        (401 · 연결 거부) 간격을 두 배로 늘린다 — 상한은 MAX_BACKOFF_SEC.
        """
        if self._started_at is None:
            return
        lived = now - self._started_at
        if lived >= self.HEALTHY_SEC:
            self._backoff = 0.0
            return
        self._backoff = min(max(1.0, self._backoff * 2.0), self.MAX_BACKOFF_SEC)
        self._retry_at = now + self._backoff
        if self._backoff >= self.MAX_BACKOFF_SEC:
            self._on_warning(
                f'WHIP 세션이 {lived:.1f}s 만에 끊긴다 — {self._backoff:.0f}s 마다만 다시 붙는다. '
                '서버가 막고 있는지 본다(401 이면 MediaMTX 허용 목록에 이 PC 의 공인 IP 가 있어야 한다)')

    def _stop_process(self) -> None:
        process, self._process = self._process, None
        if process is None or process.poll() is not None:
            return
        try:
            process.terminate()
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2.0)

    def _run(self) -> None:
        while not self._stop.is_set():
            frame = self._buffer.get(timeout=0.2)
            now = self._monotonic()
            if frame is None:
                if (self._last_frame_at is not None and self.streaming
                        and now - self._last_frame_at > self.stale_after_sec):
                    self._on_warning(
                        f'카메라 입력 {now - self._last_frame_at:.1f}s 중단; '
                        'WHIP 세션을 종료합니다')
                    self._stop_process()
                continue

            self._last_frame_at = now
            try:
                if not self.streaming:
                    if now < self._retry_at:
                        continue                    # 아직 기다릴 때다 — 프레임은 버린다
                    self._note_session(now)
                    self._stop_process()
                    self._start_process()
                if self._process is None or self._process.stdin is None:
                    raise BrokenPipeError('GStreamer stdin unavailable')
                self._process.stdin.write(encode_multipart_frame(frame))
                self._process.stdin.flush()
                self.published_frames += 1
            except (BrokenPipeError, OSError) as exc:
                self._on_warning(
                    f'GStreamer 입력 실패; 다음 프레임에서 재시작: {exc}')
                self._stop_process()

        self._stop_process()
