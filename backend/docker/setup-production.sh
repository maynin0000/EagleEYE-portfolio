#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ -e .env.production ]]; then
  echo '.env.production이 이미 있습니다. 기존 비밀번호를 보존하기 위해 중단합니다.' >&2
  exit 1
fi
command -v openssl >/dev/null
umask 077
# noclobber also protects against two setup processes racing.
set -o noclobber
{
  printf 'POSTGRES_USER=eagleeye\nPOSTGRES_DB=eagleeye\n'
  printf 'POSTGRES_PASSWORD=%s\n' "$(openssl rand -hex 32)"
  printf 'JWT_SECRET=%s\n' "$(openssl rand -hex 32)"
  printf 'INTERNAL_TOKEN=%s\n' "$(openssl rand -hex 32)"
  printf 'JWT_EXPIRES_IN=12h\nHEARTBEAT_DEGRADED_SEC=6\nHEARTBEAT_OFFLINE_SEC=20\n'
  printf 'STREAM_URLS=PV_001=https://j15a205.p.ssafy.io/pv_001/whep\n'
  printf 'MEDIA_PUBLIC_HOST=j15a205.p.ssafy.io\n'
  printf 'MEDIA_ALLOWED_ORIGINS=https://j15a205.p.ssafy.io\n'
  printf 'MEDIA_PUBLISH_IPS=CHANGE_ME\n'
  printf 'MEDIA_ADMIN_USER=eagleeye-media-admin\n'
  printf 'MEDIA_ADMIN_PASSWORD=%s\n' "$(openssl rand -hex 32)"
  printf 'NODE_VERSION=22\nPUBLIC_BIND=0.0.0.0\nHTTP_PORT=80\nHTTPS_PORT=443\n'
} > .env.production
echo '.env.production 생성 완료 (소유자만 읽기/쓰기). 비밀값은 출력하지 않았습니다.'
echo 'MEDIA_PUBLISH_IPS의 CHANGE_ME를 ROS 송출 PC의 공인 IP/CIDR로 교체하세요.'
