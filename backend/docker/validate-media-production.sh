#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
env_file="${1:-.env.production}"
[[ -f "${env_file}" ]] || { echo "missing ${env_file}" >&2; exit 1; }

set -a
# shellcheck disable=SC1090
source "${env_file}"
set +a

required=(MEDIA_PUBLIC_HOST MEDIA_ALLOWED_ORIGINS MEDIA_PUBLISH_IPS MEDIA_ADMIN_USER MEDIA_ADMIN_PASSWORD)
for name in "${required[@]}"; do
  [[ -n "${!name:-}" ]] || { echo "${name} is required" >&2; exit 1; }
done

[[ "${MEDIA_PUBLIC_HOST}" != *://* ]] || {
  echo 'MEDIA_PUBLIC_HOST must be a host name without a URL scheme' >&2; exit 1;
}
[[ "${MEDIA_ALLOWED_ORIGINS}" == https://* && "${MEDIA_ALLOWED_ORIGINS}" != *"*"* ]] || {
  echo 'MEDIA_ALLOWED_ORIGINS must contain explicit HTTPS origins' >&2; exit 1;
}
[[ "${MEDIA_PUBLISH_IPS}" != CHANGE_ME && "${MEDIA_PUBLISH_IPS}" != 0.0.0.0/0 ]] || {
  echo 'MEDIA_PUBLISH_IPS must restrict publishing to the ROS host IP/CIDR' >&2; exit 1;
}
(( ${#MEDIA_ADMIN_PASSWORD} >= 16 )) || {
  echo 'MEDIA_ADMIN_PASSWORD must contain at least 16 characters' >&2; exit 1;
}

dc() { docker compose --env-file "${env_file}" -f docker-compose.prod.yml "$@"; }
dc config --quiet
dc run --rm --no-deps mediamtx --validate-conf=/mediamtx.yml
echo 'MediaMTX production configuration validation passed'
