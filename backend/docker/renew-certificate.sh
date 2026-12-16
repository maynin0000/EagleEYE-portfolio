#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
dc() { docker compose --env-file .env.production -f docker-compose.prod.yml "$@"; }
dc run --rm --no-deps certbot renew --webroot -w /var/www/certbot "$@"
dc exec -T nginx nginx -t
dc exec -T nginx nginx -s reload
