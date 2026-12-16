#!/usr/bin/env bash
set -euo pipefail

previous="${1:?Previous Nginx config required}"
next="${2:?New Nginx config required}"

# The normal case needs no container access. A new config must never be
# deployed by this API-only job; it must already be active on the EC2 host.
if cmp -s "$previous" "$next"; then
  exit 0
fi

if ! docker exec eagleeye-prod-nginx-1 cat /etc/nginx/conf.d/default.conf | cmp -s - "$next"; then
  echo 'Nginx config changed and does not match the running container. Review and deploy it manually.' >&2
  exit 1
fi

if ! docker exec eagleeye-prod-nginx-1 nginx -t >/dev/null 2>&1; then
  echo 'Running Nginx configuration test failed. Deployment stopped.' >&2
  exit 1
fi

echo 'Nginx configuration already applied and validated; continuing API deployment.'
