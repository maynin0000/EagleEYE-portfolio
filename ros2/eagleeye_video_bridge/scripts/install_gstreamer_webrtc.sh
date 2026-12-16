#!/usr/bin/env bash
set -euo pipefail

# Ubuntu 22.04 / ROS 2 Humble용. WHIP HTTP는 ROS 패키지의 Python helper가
# 처리하며 GStreamer 1.20의 webrtcbin과 libnice가 ICE-UDP/ICE-TCP를 담당한다.
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
    python3-gi \
    gir1.2-gstreamer-1.0 \
    gir1.2-gst-plugins-bad-1.0 \
    gstreamer1.0-tools \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly \
    gstreamer1.0-nice

gst-launch-1.0 --version
for element in fdsrc jpegparse jpegdec x264enc rtph264pay webrtcbin; do
    gst-inspect-1.0 "${element}" >/dev/null
done
echo 'GStreamer WebRTC prerequisites: OK'
