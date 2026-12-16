#!/usr/bin/env bash
set -eo pipefail

# 로컬 검증용으로만 홈 디렉터리에 설치한다. EC2 배포는 별도 Story에서
# 동일 버전의 바이너리/컨테이너와 TLS·공인 ICE 설정을 사용한다.
MEDIAMTX_VERSION="1.21.0"
MEDIAMTX_ARCHIVE="mediamtx_v${MEDIAMTX_VERSION}_linux_amd64.tar.gz"
MEDIAMTX_BASE="https://github.com/bluenviron/mediamtx/releases/download/v${MEDIAMTX_VERSION}"

FFMPEG_RELEASE="autobuild-2026-09-15-13-18"
FFMPEG_ARCHIVE="ffmpeg-n8.1.2-53-g1005b294ff-linux64-gpl-8.1.tar.xz"
FFMPEG_BASE="https://github.com/BtbN/FFmpeg-Builds/releases/download/${FFMPEG_RELEASE}"

CACHE_DIR="${HOME}/.cache/eagleeye-media"
TOOLS_DIR="${HOME}/.local/opt/eagleeye-media"
BIN_DIR="${HOME}/.local/bin"

mkdir -p "${CACHE_DIR}" "${TOOLS_DIR}" "${BIN_DIR}"

download_and_verify() {
    local base="$1"
    local archive="$2"
    local checksum_file="$3"

    if [ ! -f "${CACHE_DIR}/${archive}" ]; then
        curl -fL "${base}/${archive}" -o "${CACHE_DIR}/${archive}"
    fi
    curl -fL "${base}/checksums.sha256" -o "${CACHE_DIR}/${checksum_file}"
    (
        cd "${CACHE_DIR}"
        grep -E "[ *]${archive}$" "${checksum_file}" | sha256sum --check -
    )
}

download_and_verify "${MEDIAMTX_BASE}" "${MEDIAMTX_ARCHIVE}" "mediamtx-checksums.sha256"
MEDIAMTX_DIR="${TOOLS_DIR}/mediamtx-${MEDIAMTX_VERSION}"
mkdir -p "${MEDIAMTX_DIR}"
tar -xzf "${CACHE_DIR}/${MEDIAMTX_ARCHIVE}" -C "${MEDIAMTX_DIR}"
ln -sfn "${MEDIAMTX_DIR}/mediamtx" "${BIN_DIR}/mediamtx"

download_and_verify "${FFMPEG_BASE}" "${FFMPEG_ARCHIVE}" "ffmpeg-checksums.sha256"
FFMPEG_DIR="${TOOLS_DIR}/ffmpeg-8.1.2"
mkdir -p "${FFMPEG_DIR}"
tar -xJf "${CACHE_DIR}/${FFMPEG_ARCHIVE}" \
    --strip-components=1 -C "${FFMPEG_DIR}"
ln -sfn "${FFMPEG_DIR}/bin/ffmpeg" "${BIN_DIR}/ffmpeg-whip"
ln -sfn "${FFMPEG_DIR}/bin/ffprobe" "${BIN_DIR}/ffprobe-whip"

echo "MediaMTX: $("${BIN_DIR}/mediamtx" --version)"
echo "FFmpeg:   $("${BIN_DIR}/ffmpeg-whip" -version | head -n 1)"
"${BIN_DIR}/ffmpeg-whip" -hide_banner -formats 2>/dev/null | grep -E '^[[:space:]]*E[[:space:]]+whip' >/dev/null
echo "WHIP muxer: OK"
