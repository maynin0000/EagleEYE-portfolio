#!/usr/bin/env bash
set -euo pipefail

backend="$(cd "$(dirname "$0")/.." && pwd)"
fixture="$(mktemp -d)"
trap 'rm -f "$fixture/previous" "$fixture/next" "$fixture/live"; rmdir "$fixture"' EXIT
printf 'old config\n' > "$fixture/previous"
printf 'new config\n' > "$fixture/next"
printf 'new config\n' > "$fixture/live"

docker() {
  [[ "${1:-}" == exec && "${2:-}" == eagleeye-prod-nginx-1 ]] || return 99
  if [[ "${3:-}" == cat && "${4:-}" == /etc/nginx/conf.d/default.conf ]]; then
    [[ "${MOCK_READ_OK:-0}" == 1 ]] || return 1
    command cat "$fixture/live"
  elif [[ "${3:-}" == nginx && "${4:-}" == -t ]]; then
    [[ "${MOCK_TEST_OK:-0}" == 1 ]]
  else
    return 99
  fi
}
export -f docker
export fixture

guard="$backend/docker/check-nginx-config.sh"

# Unchanged release remains allowed without touching Docker.
MOCK_READ_OK=0 MOCK_TEST_OK=0 bash "$guard" "$fixture/next" "$fixture/next" >/dev/null

# A manually applied, byte-for-byte identical config passes only if valid.
MOCK_READ_OK=1 MOCK_TEST_OK=1 bash "$guard" "$fixture/previous" "$fixture/next" >/dev/null
if MOCK_READ_OK=1 MOCK_TEST_OK=0 bash "$guard" "$fixture/previous" "$fixture/next" >/dev/null 2>&1; then
  echo 'Expected invalid Nginx configuration to be rejected' >&2
  exit 1
fi

# A different live file or failed container read must fail closed.
printf 'different config\n' > "$fixture/live"
if MOCK_READ_OK=1 MOCK_TEST_OK=1 bash "$guard" "$fixture/previous" "$fixture/next" >/dev/null 2>&1; then
  echo 'Expected different live configuration to be rejected' >&2
  exit 1
fi
if MOCK_READ_OK=0 MOCK_TEST_OK=1 bash "$guard" "$fixture/previous" "$fixture/next" >/dev/null 2>&1; then
  echo 'Expected failed container read to be rejected' >&2
  exit 1
fi

echo 'PASS Nginx deployment guard'
