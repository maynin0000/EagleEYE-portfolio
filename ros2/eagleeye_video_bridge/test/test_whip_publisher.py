from eagleeye_video_bridge.gstreamer_whip_client import (
    build_pipeline_description,
    resolve_resource_url,
    split_credentials,
)
from eagleeye_video_bridge.whip_publisher import (
    GStreamerConfig,
    LatestFrameBuffer,
    encode_multipart_frame,
)


def test_builds_gstreamer_whip_helper_command():
    command = GStreamerConfig(
        whip_url='https://media.example/pv_001/whip',
        python_binary='/usr/bin/python3',
        fps=10,
        video_bitrate_kbps=1200,
        gop_size=10,
    ).command()

    assert command[:3] == [
        '/usr/bin/python3',
        '-m',
        'eagleeye_video_bridge.gstreamer_whip_client',
    ]
    assert command[command.index('--whip-url') + 1] == (
        'https://media.example/pv_001/whip')
    assert command[command.index('--video-bitrate-kbps') + 1] == '1200'


def test_builds_low_latency_h264_rtp_pipeline():
    pipeline = build_pipeline_description(10, 1200, 10)

    assert 'queue max-size-buffers=1' in pipeline
    assert 'multipartdemux single-stream=true' in pipeline
    assert 'leaky=downstream' in pipeline
    assert 'x264enc speed-preset=ultrafast tune=zerolatency' in pipeline
    assert 'bitrate=1200' in pipeline
    assert 'key-int-max=10' in pipeline
    assert 'bframes=0' in pipeline
    assert 'video/x-h264,profile=baseline' in pipeline
    assert 'rtph264pay pt=96' in pipeline
    assert 'webrtcbin name=webrtc' in pipeline


def test_resolves_relative_whip_resource_location():
    assert resolve_resource_url(
        'https://media.example/pv_001/whip',
        './session-id',
    ) == 'https://media.example/pv_001/session-id'


def test_encodes_jpeg_with_multipart_boundary_and_length():
    encoded = encode_multipart_frame(b'jpeg-data')

    assert encoded.startswith(b'--eagleeye-frame\r\n')
    assert b'Content-Type: image/jpeg\r\n' in encoded
    assert b'Content-Length: 9\r\n\r\n' in encoded
    assert encoded.endswith(b'jpeg-data\r\n')


def test_latest_frame_buffer_replaces_queued_frame():
    buffer = LatestFrameBuffer()
    assert buffer.put(b'old')
    assert buffer.put(b'new')

    assert buffer.get(timeout=0.0) == b'new'
    assert buffer.dropped_frames == 1


def test_closed_buffer_rejects_new_frames():
    buffer = LatestFrameBuffer()
    buffer.close()

    assert not buffer.put(b'frame')
    assert buffer.get(timeout=0.0) is None


def test_keeps_url_untouched_without_credentials():
    """로컬 MediaMTX 는 인증이 없다 — 예전 동작 그대로여야 한다."""
    url, auth = split_credentials('http://127.0.0.1:8889/pv_001/whip')
    assert url == 'http://127.0.0.1:8889/pv_001/whip'
    assert auth is None


def test_strips_userinfo_and_builds_basic_header():
    """urlopen 은 userinfo 가 박힌 주소를 거절하므로 떼어내야 한다."""
    url, auth = split_credentials('https://bob:secret@media.example/pv_001/whip')
    assert url == 'https://media.example/pv_001/whip'
    assert auth == 'Basic Ym9iOnNlY3JldA=='


def test_keeps_explicit_port_when_stripping():
    url, _ = split_credentials('http://bob:secret@media.example:8889/pv_001/whip')
    assert url == 'http://media.example:8889/pv_001/whip'


def test_environment_wins_over_url(monkeypatch):
    """비밀번호를 인자로 흘리면 ps 에 보인다 — 환경변수가 이긴다."""
    monkeypatch.setenv('EAGLEEYE_WHIP_USER', 'bob')
    monkeypatch.setenv('EAGLEEYE_WHIP_PASS', 'secret')
    url, auth = split_credentials('https://other:wrong@media.example/pv_001/whip')
    assert url == 'https://media.example/pv_001/whip'
    assert auth == 'Basic Ym9iOnNlY3JldA=='


# ── 서버가 막으면 바로 다시 붙지 않는다 (2026-09-23) ──────────────
#
# 2026-09-23 실측 — MediaMTX 가 401 로 막는데 프레임마다 새 프로세스를 띄워 재시작이 2,189 회까지 갔고
# 로그가 그 줄로 뒤덮여 다른 문제가 안 보였다. 짧게 살다 죽으면 간격을 늘리고, 오래 살면 푼다.

class _Dead:
    """띄우자마자 죽는 프로세스 — 서버가 막는 상황."""

    def __init__(self, *args, **kwargs):
        self.stdin = None

    def poll(self):
        return 1

    def terminate(self):
        pass

    def wait(self, timeout=None):
        return 1

    def kill(self):
        pass


def _publisher(clock, factory=_Dead):
    from eagleeye_video_bridge.whip_publisher import GStreamerWhipPublisher
    config = GStreamerConfig(whip_url='https://example/pv_001/whip')
    return GStreamerWhipPublisher(config, process_factory=factory, monotonic=lambda: clock[0])


def test_backoff_grows_when_sessions_die_immediately():
    clock = [0.0]
    pub = _publisher(clock)
    for expected in (1.0, 2.0, 4.0, 8.0, 16.0, 30.0, 30.0):
        pub._started_at = clock[0]
        clock[0] += 0.1                                 # 0.1 s 만에 죽었다
        pub._note_session(clock[0])
        assert pub._backoff == expected
        assert pub._retry_at == clock[0] + expected


def test_backoff_resets_after_a_healthy_session():
    clock = [0.0]
    pub = _publisher(clock)
    pub._started_at = 0.0
    clock[0] = 0.2
    pub._note_session(clock[0])
    assert pub._backoff == 1.0
    pub._started_at = clock[0]
    clock[0] += 12.0                                    # HEALTHY_SEC(10) 넘게 살았다
    pub._note_session(clock[0])
    assert pub._backoff == 0.0


def test_restart_log_is_quiet_after_the_first_few():
    clock = [0.0]
    seen = []
    from eagleeye_video_bridge.whip_publisher import GStreamerWhipPublisher
    config = GStreamerConfig(whip_url='https://example/pv_001/whip')
    pub = GStreamerWhipPublisher(config, process_factory=_Dead, monotonic=lambda: clock[0],
                                 on_info=seen.append)
    for _ in range(25):
        pub._start_process()
    # 처음 셋(1·2·3)과 10 · 20 번째만
    assert len(seen) == 5
