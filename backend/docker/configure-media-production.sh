#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
env_file=.env.production
[[ -f "${env_file}" ]] || { echo 'missing .env.production' >&2; exit 1; }

publish_ips="${1:-}"
if [[ -z "${publish_ips}" ]]; then
  read -r -p 'ROS 영상 송출 PC의 공인 IP/CIDR: ' publish_ips
fi
[[ "${publish_ips}" =~ ^[0-9A-Fa-f:.,/]+$ && "${publish_ips}" != 0.0.0.0/0 ]] || {
  echo '공인 IP/CIDR 형식이 아니거나 전체 공개 대역입니다.' >&2
  exit 1
}

upsert_env() {
  local key="$1"
  local value="$2"
  local temp
  temp="$(mktemp "${env_file}.XXXXXX")"
  awk -v key="${key}" -v value="${value}" '
    BEGIN { written = 0 }
    index($0, key "=") == 1 {
      if (!written) print key "=" value
      written = 1
      next
    }
    { print }
    END { if (!written) print key "=" value }
  ' "${env_file}" > "${temp}"
  chmod 600 "${temp}"
  mv "${temp}" "${env_file}"
}

admin_password="$(sed -n 's/^MEDIA_ADMIN_PASSWORD=//p' "${env_file}" | tail -n 1)"
if [[ -z "${admin_password}" || "${admin_password}" == CHANGE_ME ]]; then
  admin_password="$(openssl rand -hex 32)"
fi

upsert_env STREAM_URLS 'PV_001=https://j15a205.p.ssafy.io/pv_001/whep'
upsert_env MEDIA_PUBLIC_HOST 'j15a205.p.ssafy.io'
upsert_env MEDIA_ALLOWED_ORIGINS 'https://j15a205.p.ssafy.io'
upsert_env MEDIA_PUBLISH_IPS "${publish_ips}"
upsert_env MEDIA_ADMIN_USER 'eagleeye-media-admin'
upsert_env MEDIA_ADMIN_PASSWORD "${admin_password}"

unset admin_password
chmod 600 "${env_file}"
echo '.env.production의 MediaMTX 항목을 기존 비밀값을 노출하지 않고 갱신했습니다.'
