#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
read -r -p '운영 로그인 ID: ' BOOTSTRAP_LOGIN
read -r -p '화면에 표시할 이름: ' BOOTSTRAP_NAME
read -r -s -p '비밀번호 (16자 이상, 입력해도 화면에 안 보임): ' BOOTSTRAP_PASSWORD
printf '\n'
read -r -s -p '같은 비밀번호 다시 입력: ' password_again
printf '\n'
[[ "$BOOTSTRAP_PASSWORD" == "$password_again" ]] || { echo '비밀번호가 다릅니다.' >&2; exit 1; }
export BOOTSTRAP_LOGIN BOOTSTRAP_NAME BOOTSTRAP_PASSWORD
trap 'unset BOOTSTRAP_LOGIN BOOTSTRAP_NAME BOOTSTRAP_PASSWORD password_again' EXIT
# exec env exists only for this process; credentials are not added to API service config.
docker compose --env-file .env.production -f docker-compose.prod.yml exec \
  -e BOOTSTRAP_LOGIN -e BOOTSTRAP_NAME -e BOOTSTRAP_PASSWORD \
  api node docker/bootstrap-production.cjs
