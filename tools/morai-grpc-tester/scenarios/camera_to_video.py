#!/usr/bin/env python3
"""캡처한 카메라 UDP 덤프를 영상 파일로 바꾼다 — Jira S15P21A205-47.

    python scenarios/camera_to_video.py runs/20260908-163205-collect

`collect_suspect.py --capture udp` 가 남긴 `sensor_capture/camera-*.bin` 에서
JPEG 프레임을 꺼내 **MJPEG/AVI** 로 다시 담는다. 프레임이 이미 JPEG 이므로
재인코딩 없이 컨테이너만 씌우는 무손실 변환이고, **외부 의존성이 없다**
(이 PC 에는 ffmpeg · OpenCV · Pillow · imageio 가 모두 없다).

MP4(H.264)가 필요하면 `--mp4` 를 준다. ffmpeg 가 있으면 그것으로 만들고, 없으면
프레임을 풀어 놓고 **그대로 붙여 쓸 ffmpeg 명령**을 출력한다.

왜 AVI 가 기본인가 — MJPEG 은 AVI 컨테이너에서 가장 널리 재생되고, 규격이 단순해
표준 라이브러리만으로 정확히 쓸 수 있다. MP4 에 MJPEG 을 담는 것은 플레이어 지원이
고르지 않고, H.264 로 바꾸려면 인코더(= ffmpeg)가 반드시 필요하다.

같이 나오는 `frames.csv` 가 정렬의 정본이다. 카메라 프레임 간격은 명목 0.1초지만
실측 편차가 있고 AVI 는 고정 프레임레이트라, **영상의 재생 시각을 데이터 정렬에
쓰면 안 된다.** `frames.csv` 의 `epoch_us` 는 `gt.csv` 의 `t_sim_us` 와 같은
시계다(실측 확인).
"""
from __future__ import annotations

import argparse
import csv
import struct
import subprocess
import sys
from pathlib import Path

# ── 카메라 UDP payload 규격 (실측)
#
#   MOR (3B) | <uint32 sec><uint64 nsec> (12B, epoch) | <uint32 len> (4B)
#   | JPEG(len) | 패딩 | EI (2B)
#
# 패킷은 65000B 고정이고, JPEG 이 담을 수 있는 최대치(65000-19-2 = 64979)를 넘으면
# 다음 MOR 패킷에 뒷부분이 이어진다. 같은 포트로 181B 짜리 `#CollisionData$` 도
# 함께 들어오므로 머리 3바이트로 걸러야 한다.
MAGIC = b"MOR"
HDR = 19                      # MOR(3) + sec(4) + nsec(8) + len(4)
SOI, EOI = b"\xff\xd8", b"\xff\xd9"


def packets(path: Path):
    """캡처 파일의 겉껍데기를 벗긴다 → (host_epoch_ns, payload)."""
    with path.open("rb") as fh:
        while True:
            head = fh.read(12)
            if len(head) < 12:
                return
            size, host_ns = struct.unpack("<IQ", head)
            body = fh.read(size)
            if len(body) < size:
                return                     # 마지막 패킷이 잘렸다
            yield host_ns, body


def frames(path: Path, verbose: bool = False):
    """JPEG 프레임을 복원한다 → (epoch_us, host_ns, jpeg bytes)."""
    buf = b""
    stamp = None
    stats = {"packets": 0, "camera": 0, "other": 0, "frames": 0,
             "joined": 0, "dropped": 0}
    for host_ns, body in packets(path):
        stats["packets"] += 1
        if body[:3] != MAGIC:
            stats["other"] += 1
            continue
        stats["camera"] += 1
        sec, nsec = struct.unpack("<I", body[3:7])[0], struct.unpack("<Q", body[7:15])[0]
        size = struct.unpack("<I", body[15:19])[0]
        chunk = body[HDR:HDR + size]
        if buf:
            buf += chunk                   # 앞 패킷에서 이어지는 조각
            stats["joined"] += 1
        else:
            buf, stamp = chunk, sec * 1_000_000 + nsec // 1000
        if buf[:2] != SOI:
            if verbose:
                print(f"  ! SOI 없는 조각 {len(buf)}B 버린다", file=sys.stderr)
            stats["dropped"] += 1
            buf = b""
            continue
        if buf[-2:] != EOI:
            continue                       # 아직 안 끝났다. 다음 패킷을 기다린다
        stats["frames"] += 1
        yield stamp, host_ns, buf
        buf = b""
    if buf:
        stats["dropped"] += 1
    frames.stats = stats                   # 호출부에서 읽는다


def jpeg_size(jpg: bytes) -> tuple[int, int]:
    """SOF 마커에서 해상도를 읽는다. meta 파일에 의존하지 않으려고 직접 읽는다."""
    i = 2
    while i + 9 < len(jpg):
        if jpg[i] != 0xFF:
            i += 1
            continue
        marker, seg = jpg[i + 1], struct.unpack(">H", jpg[i + 2:i + 4])[0]
        if marker in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
                      0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            h, w = struct.unpack(">HH", jpg[i + 5:i + 9])
            return w, h
        i += 2 + seg
    raise ValueError("JPEG SOF 마커를 찾지 못했다")


# ────────────────────────────────────────────────────────── MJPEG / AVI
def write_avi(out: Path, jpegs: list[bytes], w: int, h: int, fps: float) -> None:
    """MJPEG/AVI 를 표준 라이브러리만으로 쓴다.

    구조 — RIFF('AVI ') > LIST('hdrl') > avih + LIST('strl') > strh + strf,
    그 뒤 LIST('movi') 에 '00dc' 청크로 JPEG 을 이어 담고 마지막에 idx1 인덱스.
    청크는 짝수 바이트로 패딩한다(RIFF 규약).
    """
    scale, rate = 1000, max(1, int(round(fps * 1000)))     # fps = rate / scale
    usec = int(round(1_000_000 / fps))
    biggest = max(len(j) for j in jpegs)

    def chunk(fcc: bytes, payload: bytes) -> bytes:
        pad = b"\x00" if len(payload) & 1 else b""
        return fcc + struct.pack("<I", len(payload)) + payload + pad

    avih = struct.pack("<14I",
                       usec, 0, 0, 0x10,          # AVIF_HASINDEX
                       len(jpegs), 0, 1, biggest,
                       w, h, 0, 0, 0, 0)
    strh = (b"vids" + b"MJPG" + struct.pack("<I", 0) + struct.pack("<HH", 0, 0)
            + struct.pack("<6I", 0, scale, rate, 0, len(jpegs), biggest)
            + struct.pack("<iI", -1, 0) + struct.pack("<4h", 0, 0, w, h))
    strf = struct.pack("<IiiHH", 40, w, h, 1, 24) + b"MJPG" + \
        struct.pack("<5I", w * h * 3, 0, 0, 0, 0)

    strl = chunk(b"LIST", b"strl" + chunk(b"strh", strh) + chunk(b"strf", strf))
    hdrl = chunk(b"LIST", b"hdrl" + chunk(b"avih", avih) + strl)

    movi = bytearray(b"movi")
    idx = bytearray()
    for j in jpegs:
        # dwChunkOffset 은 'movi' FOURCC 바로 뒤를 0 으로 보는 상대 위치다.
        idx += b"00dc" + struct.pack("<3I", 0x10, len(movi) - 4, len(j))
        movi += chunk(b"00dc", j)

    body = b"AVI " + hdrl + chunk(b"LIST", bytes(movi)) + chunk(b"idx1", bytes(idx))
    with out.open("wb") as fh:
        fh.write(b"RIFF" + struct.pack("<I", len(body)) + body)


def verify_avi(path: Path, count: int) -> str:
    """방금 쓴 파일을 되읽어 구조를 확인한다."""
    raw = path.read_bytes()
    if raw[:4] != b"RIFF" or raw[8:12] != b"AVI ":
        return "RIFF/AVI 서명이 아니다"
    size = struct.unpack("<I", raw[4:8])[0]
    if size + 8 != len(raw):
        return f"RIFF 크기 불일치 {size + 8} != {len(raw)}"
    pos = raw.find(b"movi")
    if pos < 0:
        return "movi 리스트가 없다"
    n, p = 0, pos + 4
    while p + 8 <= len(raw):
        fcc, ln = raw[p:p + 4], struct.unpack("<I", raw[p + 4:p + 8])[0]
        if fcc == b"idx1":
            break
        if fcc != b"00dc":
            return f"예상 밖 청크 {fcc!r} @ {p}"
        if raw[p + 8:p + 10] != SOI:
            return f"{n}번 청크가 JPEG 이 아니다"
        n += 1
        p += 8 + ln + (ln & 1)
    return "OK" if n == count else f"프레임 수 불일치 {n} != {count}"


# ────────────────────────────────────────────────────────── MP4
def write_mp4(out: Path, frame_dir: Path, fps: float, crf: int) -> bool:
    """ffmpeg 가 있으면 H.264 로 만든다. 없으면 명령만 알려 준다."""
    exe = None
    for cand in ("ffmpeg", "ffmpeg.exe"):
        try:
            subprocess.run([cand, "-version"], capture_output=True, check=True)
            exe = cand
            break
        except (OSError, subprocess.CalledProcessError):
            continue
    cmd = ["ffmpeg", "-y", "-framerate", f"{fps:.3f}",
           "-i", str(frame_dir / "%06d.jpg"),
           "-c:v", "libx264", "-crf", str(crf), "-pix_fmt", "yuv420p", str(out)]
    if not exe:
        print("\n  ffmpeg 가 없어 MP4 는 만들지 못했다. 프레임은 풀어 두었으니")
        print("  ffmpeg 를 설치한 뒤 아래를 그대로 실행하면 된다:\n")
        print("    " + " ".join(cmd) + "\n")
        return False
    cmd[0] = exe
    subprocess.run(cmd, check=True)
    return True


def main() -> int:
    p = argparse.ArgumentParser(
        description="카메라 UDP 덤프 → MJPEG/AVI · JPEG 프레임 · (선택) MP4",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run", type=Path,
                   help="runs/<시각>-collect 디렉터리 또는 camera-*.bin 파일")
    p.add_argument("-o", "--out", type=Path, default=None,
                   help="출력 디렉터리 (기본: 입력과 같은 곳의 video/)")
    p.add_argument("--fps", type=float, default=None,
                   help="AVI 프레임레이트. 기본은 실측 평균 간격에서 구한다")
    p.add_argument("--frames", action="store_true",
                   help="JPEG 프레임을 파일로도 풀어 놓는다 (%%06d.jpg)")
    p.add_argument("--mp4", action="store_true",
                   help="H.264 MP4 도 만든다 (ffmpeg 필요. --frames 를 포함한다)")
    p.add_argument("--crf", type=int, default=20, help="MP4 품질 (낮을수록 고화질)")
    p.add_argument("--no-avi", action="store_true", help="AVI 는 만들지 않는다")
    args = p.parse_args()

    src = args.run
    run_dir = src if src.is_dir() else None
    if src.is_dir():
        # `sensor_capture/udp/` 는 옛 배치다. 지금은 수집 경로별 하위 디렉터리를
        # 두지 않고 `sensor_capture/` 한 곳에 모으므로 둘 다 찾아 준다.
        cams = sorted((src / "sensor_capture").glob("camera-*.bin"))
        if not cams:
            cams = sorted((src / "sensor_capture" / "udp").glob("camera-*.bin"))
        if not cams:
            cams = sorted(src.glob("camera-*.bin"))
        if not cams:
            print(f"실패: {src} 에서 camera-*.bin 을 찾지 못했다", file=sys.stderr)
            return 1
        src = cams[0]
    if not src.exists():
        print(f"실패: {src} 가 없다", file=sys.stderr)
        return 1

    # 배치가 바뀌어도 run 디렉터리 밑에 떨어지게 한다. 디렉터리를 받은 경우는
    # 그것이 run 이고, 파일을 직접 받은 경우는 그 파일 옆에 만든다.
    out = args.out or ((run_dir / "video") if run_dir else src.parent / "video")
    out.mkdir(parents=True, exist_ok=True)
    print(f"입력 {src}  ({src.stat().st_size / 1e6:.1f} MB)")

    jpegs, stamps = [], []
    for epoch_us, _host_ns, jpg in frames(src, verbose=True):
        jpegs.append(jpg)
        stamps.append(epoch_us)
    st = getattr(frames, "stats", {})
    if not jpegs:
        print("실패: JPEG 프레임을 하나도 복원하지 못했다", file=sys.stderr)
        return 1

    w, h = jpeg_size(jpegs[0])
    span = (stamps[-1] - stamps[0]) / 1e6
    fps = args.fps or (len(jpegs) - 1) / span if span > 0 else 10.0
    gaps = [(stamps[i + 1] - stamps[i]) / 1000 for i in range(len(stamps) - 1)]
    print(f"  패킷 {st.get('packets', 0)}개 → 카메라 {st.get('camera', 0)} · "
          f"기타(#CollisionData 등) {st.get('other', 0)}")
    print(f"  프레임 {len(jpegs)}개 (분할 이어붙임 {st.get('joined', 0)} · "
          f"버림 {st.get('dropped', 0)}) · {w}x{h} · {span:.1f}초")
    if gaps:
        print(f"  프레임 간격 평균 {sum(gaps) / len(gaps):.1f} ms "
              f"(최소 {min(gaps):.1f} · 최대 {max(gaps):.1f}) → {fps:.2f} fps")

    # frames.csv 가 정렬의 정본이다. AVI 는 고정 프레임레이트라 실제 시각을 담지 못한다.
    with (out / "frames.csv").open("w", newline="", encoding="utf-8") as fh:
        wr = csv.writer(fh)
        wr.writerow(["frame", "epoch_us", "t_rel_s", "dt_ms", "bytes"])
        for i, (ts, j) in enumerate(zip(stamps, jpegs)):
            wr.writerow([i, ts, f"{(ts - stamps[0]) / 1e6:.6f}",
                         f"{gaps[i - 1]:.3f}" if i else "", len(j)])
    print(f"  → {out / 'frames.csv'}  ({len(jpegs)}행)")

    if args.frames or args.mp4:
        fdir = out / "frames"
        fdir.mkdir(exist_ok=True)
        for i, j in enumerate(jpegs):
            (fdir / f"{i:06d}.jpg").write_bytes(j)
        print(f"  → {fdir}  ({len(jpegs)}개 · "
              f"{sum(len(j) for j in jpegs) / 1e6:.1f} MB)")

    if not args.no_avi:
        avi = out / f"{src.stem}.avi"
        write_avi(avi, jpegs, w, h, fps)
        print(f"  → {avi}  ({avi.stat().st_size / 1e6:.1f} MB) · "
              f"구조 검사 {verify_avi(avi, len(jpegs))}")

    if args.mp4:
        write_mp4(out / f"{src.stem}.mp4", out / "frames", fps, args.crf)
        mp4 = out / f"{src.stem}.mp4"
        if mp4.exists():
            print(f"  → {mp4}  ({mp4.stat().st_size / 1e6:.1f} MB)")

    # 콘솔이 cp949 라 em-dash(U+2014) 는 print 에 쓸 수 없다. 실측으로 확인한
    # 함정이고, 여기서 죽으면 변환은 다 끝난 뒤라 더 헷갈린다.
    print("\n주의 : AVI/MP4 는 고정 프레임레이트다. 데이터 정렬에는 영상의 재생 시각이")
    print("아니라 frames.csv 의 epoch_us 를 쓸 것. gt.csv 의 t_sim_us 와 같은 시계다.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
