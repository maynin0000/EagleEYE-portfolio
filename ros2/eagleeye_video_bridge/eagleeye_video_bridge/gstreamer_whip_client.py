"""stdin의 MJPEG를 GStreamer webrtcbin으로 MediaMTX WHIP에 송출한다."""

from __future__ import annotations

import argparse
import base64
import os
import signal
import ssl
import sys
import urllib.error
import urllib.parse
import urllib.request


def build_pipeline_description(
    fps: int,
    video_bitrate_kbps: int,
    gop_size: int,
) -> str:
    """저지연 H.264 Baseline RTP 파이프라인을 만든다."""
    return ' '.join([
        'fdsrc fd=0 do-timestamp=true',
        '! multipart/x-mixed-replace,boundary=eagleeye-frame',
        '! multipartdemux single-stream=true',
        '! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 '
        'leaky=downstream',
        f'! image/jpeg,framerate={fps}/1',
        '! jpegparse',
        '! jpegdec',
        '! videoconvert',
        f'! video/x-raw,format=I420,framerate={fps}/1',
        '! x264enc speed-preset=ultrafast tune=zerolatency '
        f'bitrate={video_bitrate_kbps} key-int-max={gop_size} '
        'bframes=0 byte-stream=true aud=true',
        '! video/x-h264,profile=baseline',
        '! h264parse config-interval=-1',
        '! rtph264pay pt=96 config-interval=1',
        '! application/x-rtp,media=video,encoding-name=H264,'
        'payload=96,clock-rate=90000',
        '! webrtcbin name=webrtc bundle-policy=max-bundle',
    ])


def resolve_resource_url(endpoint: str, location: str | None) -> str | None:
    if not location:
        return None
    return urllib.parse.urljoin(endpoint, location)


def split_credentials(url: str) -> tuple[str, str | None]:
    """URL 에서 자격증명을 떼어내 `(주소, Authorization 헤더)` 로 가른다.

    **배포 MediaMTX 는 계정을 쓰지 않는다** — 송출 PC 의 공인 IP 로만 거른다(MEDIA_PUBLISH_IPS).
    2026-09-21 에 `WWW-Authenticate: Basic` 과 함께 온 401 을 계정 요구로 읽었으나, 허용 목록 밖
    익명 요청에 대한 기본 응답이었다(2026-09-25 서버 설정 확인). 계정을 주지 않으면 이 함수가
    `(url, None)` 을 돌려준다 — 운영과 로컬 모두 그 경로다. 인증을 거는 서버를 위해 남겨 둔다.

    **비밀번호는 환경변수를 먼저 본다.** `--whip-url` 로 넘기면 `ps` 에 그대로 보이고,
    launch 인자로 적으면 리포에 남는다. URL 안의 `user:pass@` 는 로컬에서 손으로 시험할
    때를 위해 받아만 준다.

    떼어낸 주소를 돌려주는 이유 — `urlopen` 은 userinfo 가 박힌 URL 을 거절하고,
    `resolve_resource_url` 이 이 주소를 기준으로 Location 을 푼다.
    """
    parts = urllib.parse.urlsplit(url)
    user, password = parts.username, parts.password
    if parts.username is not None:
        host = parts.hostname or ''
        if parts.port:
            host = f'{host}:{parts.port}'
        url = urllib.parse.urlunsplit(
            (parts.scheme, host, parts.path, parts.query, parts.fragment))
    env_user = os.environ.get('EAGLEEYE_WHIP_USER')
    if env_user:
        user, password = env_user, os.environ.get('EAGLEEYE_WHIP_PASS', '')
    if not user:
        return url, None
    raw = f'{user}:{password or ""}'.encode('utf-8')
    return url, 'Basic ' + base64.b64encode(raw).decode('ascii')


class WhipHttpClient:
    def __init__(
        self,
        endpoint: str,
        timeout_sec: int,
    ) -> None:
        self.endpoint, self.authorization = split_credentials(endpoint)
        self.timeout_sec = timeout_sec
        self.resource_url: str | None = None

    def publish(self, offer_sdp: str) -> str:
        headers = {
            'Accept': 'application/sdp',
            'Content-Type': 'application/sdp',
        }
        if self.authorization:
            headers['Authorization'] = self.authorization
        request = urllib.request.Request(
            self.endpoint,
            data=offer_sdp.encode('utf-8'),
            headers=headers,
            method='POST',
        )
        with urllib.request.urlopen(
            request,
            timeout=self.timeout_sec,
            context=ssl.create_default_context(),
        ) as response:
            answer = response.read().decode('utf-8')
            self.resource_url = resolve_resource_url(
                self.endpoint, response.headers.get('Location'))
            return answer

    def close(self) -> None:
        if not self.resource_url:
            return
        request = urllib.request.Request(
            self.resource_url,
            headers={'Authorization': self.authorization} if self.authorization else {},
            method='DELETE',
        )
        try:
            urllib.request.urlopen(
                request,
                timeout=self.timeout_sec,
                context=ssl.create_default_context(),
            ).close()
        except (OSError, urllib.error.URLError):
            pass
        finally:
            self.resource_url = None


class GStreamerWhipClient:
    def __init__(self, args: argparse.Namespace) -> None:
        try:
            import gi
            gi.require_version('Gst', '1.0')
            gi.require_version('GstSdp', '1.0')
            gi.require_version('GstWebRTC', '1.0')
            from gi.repository import GLib, Gst, GstSdp, GstWebRTC
        except (ImportError, ValueError) as exc:
            raise RuntimeError(
                'GStreamer WebRTC Python 패키지가 없습니다. '
                'scripts/install_gstreamer_webrtc.sh를 먼저 실행하세요') from exc

        self.GLib = GLib
        self.Gst = Gst
        self.GstSdp = GstSdp
        self.GstWebRTC = GstWebRTC
        Gst.init(None)

        self.http = WhipHttpClient(
            args.whip_url,
            args.connect_timeout_sec,
        )
        self.loop = GLib.MainLoop()
        self.pipeline = Gst.parse_launch(build_pipeline_description(
            args.fps,
            args.video_bitrate_kbps,
            args.gop_size,
        ))
        self.webrtc = self.pipeline.get_by_name('webrtc')
        if self.webrtc is None:
            raise RuntimeError('webrtcbin을 생성하지 못했습니다')
        # PyGObject 3.42에서 borrowed GstWebRTCICE 래퍼가 조기 해제되지
        # 않도록 클라이언트 수명 동안 참조를 유지한다.
        self.ice_agent = self.webrtc.get_property('ice-agent')
        if self.ice_agent is None:
            raise RuntimeError('GStreamer ICE agent를 생성하지 못했습니다')
        self.ice_agent.set_property('ice-udp', False)
        self.ice_agent.set_property('ice-tcp', True)
        self._offer_started = False
        self._posted_offer = False
        self.exit_code = 0

        self.webrtc.connect(
            'on-negotiation-needed', self._on_negotiation_needed)
        self.webrtc.connect(
            'notify::ice-gathering-state', self._on_ice_gathering_state)
        self.webrtc.connect(
            'notify::connection-state', self._on_connection_state)

        bus = self.pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect('message', self._on_bus_message)

    def run(self) -> int:
        result = self.pipeline.set_state(self.Gst.State.PLAYING)
        if result == self.Gst.StateChangeReturn.FAILURE:
            raise RuntimeError('GStreamer 파이프라인을 시작하지 못했습니다')
        print(
            'GStreamer WHIP 시작: ICE-UDP 비활성화, ICE-TCP 전용',
            file=sys.stderr,
            flush=True,
        )
        # 일부 GStreamer 1.20 환경에서는 parse_launch()와 signal 연결 사이에
        # negotiation-needed가 먼저 발생한다. 명시적으로 한 번 시작해 누락을
        # 방지하고, 시그널 경로와는 아래 guard로 중복 생성을 막는다.
        self.GLib.idle_add(self._start_offer)
        self.loop.run()
        self.http.close()
        self.pipeline.set_state(self.Gst.State.NULL)
        return self.exit_code

    def stop(self) -> None:
        self.loop.quit()

    def _on_negotiation_needed(self, _element) -> None:
        self._start_offer()

    def _start_offer(self) -> bool:
        if self._offer_started:
            return False
        self._offer_started = True
        print('WebRTC offer 생성 시작', file=sys.stderr, flush=True)
        promise = self.Gst.Promise.new_with_change_func(
            self._on_offer_created, None, None)
        self.webrtc.emit('create-offer', None, promise)
        return False

    def _on_offer_created(self, promise, _unused, _unused2) -> None:
        reply = promise.get_reply()
        offer = reply.get_value('offer')
        self.webrtc.emit(
            'set-local-description', offer, self.Gst.Promise.new())

    def _on_ice_gathering_state(self, element, _property) -> None:
        state = element.get_property('ice-gathering-state')
        print(
            f'ICE gathering-state={state.value_nick}',
            file=sys.stderr,
            flush=True,
        )
        if state != self.GstWebRTC.WebRTCICEGatheringState.COMPLETE:
            return
        if self._posted_offer:
            return
        self._posted_offer = True
        try:
            description = element.get_property('local-description')
            if description is None:
                raise RuntimeError('ICE 수집 후 local SDP가 없습니다')
            answer_sdp = self.http.publish(description.sdp.as_text())
            result, message = self.GstSdp.SDPMessage.new()
            if result != self.GstSdp.SDPResult.OK:
                raise RuntimeError('SDPMessage 생성 실패')
            result = self.GstSdp.sdp_message_parse_buffer(
                answer_sdp.encode('utf-8'), message)
            if result != self.GstSdp.SDPResult.OK:
                raise RuntimeError('MediaMTX SDP answer 파싱 실패')
            answer = self.GstWebRTC.WebRTCSessionDescription.new(
                self.GstWebRTC.WebRTCSDPType.ANSWER, message)
            element.emit(
                'set-remote-description', answer, self.Gst.Promise.new())
            print('WHIP SDP 교환 완료; ICE 연결 대기 중', file=sys.stderr)
        except Exception as exc:
            print(f'WHIP 연결 실패: {exc}', file=sys.stderr, flush=True)
            self.exit_code = 1
            self.loop.quit()

    def _on_connection_state(self, element, _property) -> None:
        state = element.get_property('connection-state')
        print(f'WebRTC connection-state={state.value_nick}', file=sys.stderr)
        if state == self.GstWebRTC.WebRTCPeerConnectionState.FAILED:
            self.exit_code = 1
            self.loop.quit()

    def _on_bus_message(self, _bus, message) -> None:
        if message.type == self.Gst.MessageType.ERROR:
            error, debug = message.parse_error()
            print(f'GStreamer 오류: {error}; {debug}', file=sys.stderr)
            self.exit_code = 1
            self.loop.quit()
        elif message.type == self.Gst.MessageType.EOS:
            self.loop.quit()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument('--whip-url', required=True)
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--video-bitrate-kbps', type=int, default=1000)
    parser.add_argument('--gop-size', type=int, default=10)
    parser.add_argument('--connect-timeout-sec', type=int, default=15)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        client = GStreamerWhipClient(args)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
        return 1

    signal.signal(signal.SIGTERM, lambda _signum, _frame: client.stop())
    signal.signal(signal.SIGINT, lambda _signum, _frame: client.stop())
    try:
        return client.run()
    except (RuntimeError, OSError, urllib.error.URLError) as exc:
        print(f'GStreamer WHIP 종료: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
