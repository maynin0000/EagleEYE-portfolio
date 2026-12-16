"""ROS 의존 없이 카메라 압축 프레임을 검증하고 수신 통계를 계산한다."""

from __future__ import annotations

from dataclasses import dataclass


JPEG_START_OF_FRAME_MARKERS = {
    0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
    0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF,
}


def jpeg_dimensions(data: bytes) -> tuple[int, int] | None:
    """JPEG SOF 구간에서 (width, height)를 읽는다. 전체 디코딩은 하지 않는다."""
    if len(data) < 4 or data[:2] != b'\xff\xd8':
        return None

    offset = 2
    while offset < len(data):
        if data[offset] != 0xFF:
            offset += 1
            continue
        while offset < len(data) and data[offset] == 0xFF:
            offset += 1
        if offset >= len(data):
            return None

        marker = data[offset]
        offset += 1
        if marker in (0xD8, 0xD9):
            continue
        if marker == 0xDA:  # SOS 이후는 압축 픽셀 데이터다.
            return None
        if offset + 2 > len(data):
            return None

        segment_length = int.from_bytes(data[offset:offset + 2], 'big')
        if segment_length < 2 or offset + segment_length > len(data):
            return None
        if marker in JPEG_START_OF_FRAME_MARKERS:
            if segment_length < 7:
                return None
            height = int.from_bytes(data[offset + 3:offset + 5], 'big')
            width = int.from_bytes(data[offset + 5:offset + 7], 'big')
            if width <= 0 or height <= 0:
                return None
            return width, height
        offset += segment_length
    return None


@dataclass(frozen=True)
class CameraSnapshot:
    total_frames: int
    valid_frames: int
    invalid_frames: int
    total_bytes: int
    average_fps: float
    width: int | None
    height: int | None
    last_format: str | None
    last_error: str | None
    seconds_since_last_frame: float | None


class CameraStats:
    """CompressedImage 수신 상태. 시간은 호출자가 monotonic 초로 준다."""

    def __init__(self) -> None:
        self.total_frames = 0
        self.valid_frames = 0
        self.invalid_frames = 0
        self.total_bytes = 0
        self.first_frame_at: float | None = None
        self.last_frame_at: float | None = None
        self.width: int | None = None
        self.height: int | None = None
        self.last_format: str | None = None
        self.last_error: str | None = None

    def observe(
        self,
        data: bytes,
        image_format: str,
        received_at: float,
    ) -> bool:
        self.total_frames += 1
        self.total_bytes += len(data)
        self.last_format = image_format
        self.last_frame_at = received_at
        if self.first_frame_at is None:
            self.first_frame_at = received_at

        normalized = image_format.strip().lower()
        if 'jpeg' not in normalized and 'jpg' not in normalized:
            display_format = image_format or '(empty)'
            return self._invalid(f'unsupported format: {display_format}')
        has_jpeg_markers = (
            len(data) >= 4
            and data[:2] == b'\xff\xd8'
            and data[-2:] == b'\xff\xd9'
        )
        if not has_jpeg_markers:
            return self._invalid('invalid JPEG SOI/EOI')
        dimensions = jpeg_dimensions(data)
        if dimensions is None:
            return self._invalid('JPEG dimensions not found')

        self.width, self.height = dimensions
        self.valid_frames += 1
        self.last_error = None
        return True

    def _invalid(self, reason: str) -> bool:
        self.invalid_frames += 1
        self.last_error = reason
        return False

    def snapshot(self, now: float) -> CameraSnapshot:
        elapsed = None
        if self.first_frame_at is not None and self.last_frame_at is not None:
            elapsed = self.last_frame_at - self.first_frame_at
        has_rate_sample = (
            elapsed is not None and elapsed > 0 and self.total_frames > 1)
        fps = ((self.total_frames - 1) / elapsed
               if has_rate_sample else 0.0)
        since_last = (
            None if self.last_frame_at is None
            else max(0.0, now - self.last_frame_at)
        )
        return CameraSnapshot(
            total_frames=self.total_frames,
            valid_frames=self.valid_frames,
            invalid_frames=self.invalid_frames,
            total_bytes=self.total_bytes,
            average_fps=fps,
            width=self.width,
            height=self.height,
            last_format=self.last_format,
            last_error=self.last_error,
            seconds_since_last_frame=since_last,
        )
