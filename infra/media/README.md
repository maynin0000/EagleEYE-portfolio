# 로컬 MediaMTX 검증

운영 목표는 ROS 영상 브리지에서 EC2 MediaMTX로 H.264/WHIP을 송출하고,
관제 브라우저가 WHEP으로 읽는 것이다. 이 디렉터리는 같은 프로토콜과 경로를
한 PC에서 먼저 검증하기 위한 설정이다.

고정 버전:

- MediaMTX 1.21.0
- FFmpeg 8.1.2 GPL 정적 빌드(BtbN, WHIP muxer 포함)

Ubuntu 22.04 기본 GStreamer는 MediaMTX 공식 WHIP 예제가 요구하는 1.22보다
낮다. 로컬 테스트와 첫 ROS 송출 어댑터는 FFmpeg를 사용한다. MediaMTX와
프런트엔드의 계약은 그대로 `WHIP /pv_001/whip`, `WHEP /pv_001/whep`이다.

```bash
bash infra/media/install-local-tools.sh
~/.local/bin/mediamtx infra/media/mediamtx.local.yml
```

테스트 패턴 송출:

```bash
~/.local/bin/ffmpeg-whip -re \
  -f lavfi -i testsrc=size=640x480:rate=10 \
  -f lavfi -i anullsrc=channel_layout=stereo:sample_rate=48000 \
  -c:v libx264 -profile:v baseline -pix_fmt yuv420p \
  -preset ultrafast -tune zerolatency -g 10 -b:v 1000k \
  -c:a libopus -ar 48000 -ac 2 -b:a 32k \
  -f whip http://127.0.0.1:8889/pv_001/whip
```

Windows 브라우저에서 `http://127.0.0.1:8889/pv_001`을 열어 WHEP 재생을
확인한다. 이 설정은 인증과 TLS를 의도적으로 생략한 로컬 전용 설정이다.
