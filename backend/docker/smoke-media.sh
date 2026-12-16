#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
env_file="${1:-.env.production}"
[[ -f "${env_file}" ]] || { echo "missing ${env_file}" >&2; exit 1; }

set -a
# shellcheck disable=SC1090
source "${env_file}"
set +a

base="https://${MEDIA_PUBLIC_HOST}"

for attempt in {1..12}; do
  status="$(curl --silent --output /dev/null --write-out '%{http_code}' \
    --request POST --header 'Content-Type: application/sdp' \
    --data 'invalid-smoke-test-sdp' "${base}/pv_001/whep")"
  if [[ "${status}" == 400 || "${status}" == 404 ]]; then
    break
  fi
  if [[ "${attempt}" == 12 ]]; then
    echo "WHEP endpoint did not become ready; last status=${status}" >&2
    exit 1
  fi
  sleep 5
done

curl --fail --silent --show-error \
  --user "${MEDIA_ADMIN_USER}:${MEDIA_ADMIN_PASSWORD}" \
  http://127.0.0.1:9997/v3/config/global/get --output /dev/null
curl --fail --silent --show-error \
  --user "${MEDIA_ADMIN_USER}:${MEDIA_ADMIN_PASSWORD}" \
  http://127.0.0.1:9998/metrics --output /dev/null

echo 'HTTPS WHEP, MediaMTX API and metrics smoke checks passed'
