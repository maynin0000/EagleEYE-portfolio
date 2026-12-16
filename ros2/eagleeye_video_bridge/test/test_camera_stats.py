from eagleeye_video_bridge.camera_stats import CameraStats, jpeg_dimensions


def jpeg(width=640, height=480):
    # SOI + SOF0(1 component) + EOI. 픽셀 디코딩용 파일이 아니라 헤더 parser fixture다.
    sof = (
        b'\xff\xc0\x00\x0b\x08'
        + height.to_bytes(2, 'big')
        + width.to_bytes(2, 'big')
        + b'\x01\x01\x11\x00'
    )
    return b'\xff\xd8' + sof + b'\xff\xd9'


def test_reads_dimensions_from_jpeg_sof():
    assert jpeg_dimensions(jpeg()) == (640, 480)


def test_counts_valid_frames_and_measures_receive_rate():
    stats = CameraStats()
    assert stats.observe(jpeg(), 'jpeg', 10.0)
    assert stats.observe(jpeg(), 'jpeg', 10.1)
    assert stats.observe(jpeg(), 'jpeg', 10.2)

    snap = stats.snapshot(10.25)
    assert snap.valid_frames == 3
    assert snap.invalid_frames == 0
    assert snap.width == 640 and snap.height == 480
    assert abs(snap.average_fps - 10.0) < 1e-9
    assert snap.seconds_since_last_frame is not None
    assert abs(snap.seconds_since_last_frame - 0.05) < 1e-9


def test_rejects_non_jpeg_and_broken_jpeg():
    stats = CameraStats()
    assert not stats.observe(jpeg(), 'png', 1.0)
    assert not stats.observe(b'not a jpeg', 'jpeg', 2.0)

    snap = stats.snapshot(2.0)
    assert snap.total_frames == 2
    assert snap.valid_frames == 0
    assert snap.invalid_frames == 2
    assert snap.last_error == 'invalid JPEG SOI/EOI'
