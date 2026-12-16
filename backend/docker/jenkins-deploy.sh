#!/usr/bin/env bash
set -euo pipefail

# Run as the Jenkins service user on the EC2 host. The checkout is a disposable
# source; only tracked backend files are archived into an immutable release.
sha="${1:?Git commit SHA required}"
workspace="${2:?Jenkins workspace required}"
[[ "$sha" =~ ^[0-9a-f]{40}$ ]] || { echo 'Invalid commit SHA' >&2; exit 1; }
[[ -d "$workspace/.git" || -f "$workspace/.git" ]] || { echo 'Not a Git checkout' >&2; exit 1; }

root=/srv/eagleeye
releases="$root/releases"
secret="$root/secrets/backend.env"
live="$releases/current"
release="$releases/$sha"
backend="$release/backend"
compose="$backend/docker-compose.prod.yml"
envfile="$backend/.env.production"
image="eagleeye-api:$sha"
initial="$root/app/backend"

[[ -r "$secret" ]] || { echo 'Production env missing; see backend/JENKINS.md' >&2; exit 1; }
[[ -d "$releases" && -w "$releases" ]] || { echo 'Release directory unavailable' >&2; exit 1; }
cd "$workspace"
test "$(git rev-parse HEAD)" = "$sha"
if [[ ! -e "$release" ]]; then
  mkdir -m 700 "$release"
  git archive "$sha" backend frontend | tar -x -C "$release"
  ln -s "$secret" "$envfile"
else
  [[ -d "$backend" && -d "$release/frontend" && "$(readlink "$envfile")" == "$secret" ]] || {
    echo 'Existing release is incomplete or its env link is unexpected' >&2; exit 1;
  }
fi

previous_backend="$initial"
if [[ -L "$live" ]]; then
  previous_release="$(readlink -f "$live")"
  [[ "$previous_release" == "$releases/"* && -d "$previous_release/backend" ]] || {
    echo 'Invalid current release link' >&2; exit 1;
  }
  previous_backend="$previous_release/backend"
fi

# SQL init files only affect an empty volume; silently deploying a changed SQL
# file would leave the live database on the old schema. Require a manual migration.
for sql in db/init/01_schema.sql db/production/02_reference.sql; do
  cmp -s "$previous_backend/$sql" "$backend/$sql" || {
    echo "Database SQL changed ($sql). Plan a manual migration before deployment." >&2
    exit 1
  }
done

# This job updates only the API. A changed Nginx config is allowed only when
# the operator has already applied that exact file to the running container.
bash "$backend/docker/check-nginx-config.sh" \
  "$previous_backend/docker/nginx/https.conf" "$backend/docker/nginx/https.conf"

dc() { docker compose --env-file "$envfile" -f "$compose" "$@"; }
export APP_IMAGE="$image"
dc config --quiet
dc build api
docker run --rm --entrypoint test "$image" -s /app/public/index.html

# The old image is retained, allowing rollback without a rebuild. On the first
# automated deployment it is the manually built eagleeye-api:prod image.
previous_image="$(docker inspect --format '{{.Config.Image}}' eagleeye-prod-api-1)"
[[ "$previous_image" == eagleeye-api:* ]] || { echo 'Unexpected live API image' >&2; exit 1; }
rollback() {
  echo 'New API failed. Restoring the previous API image.' >&2
  APP_IMAGE="$previous_image" docker compose \
    --env-file "$previous_backend/.env.production" \
    -f "$previous_backend/docker-compose.prod.yml" \
    up -d --no-deps --no-build api || echo 'Automatic rollback failed; intervene manually.' >&2
}
trap rollback ERR

dc up -d --no-deps --no-build api
for attempt in $(seq 1 30); do
  status="$(docker inspect --format '{{.State.Health.Status}}' eagleeye-prod-api-1 2>/dev/null || true)"
  [[ "$status" == healthy ]] && break
  [[ "$status" == unhealthy ]] && { echo 'API container is unhealthy' >&2; false; }
  sleep 2
done
[[ "$(docker inspect --format '{{.State.Health.Status}}' eagleeye-prod-api-1)" == healthy ]]
curl --fail --silent --show-error --max-time 10 https://j15a205.p.ssafy.io/health >/dev/null
curl --fail --silent --show-error --max-time 10 https://j15a205.p.ssafy.io/health/db >/dev/null
curl --fail --silent --show-error --max-time 10 -H 'Accept: text/html' \
  -o /dev/null -w '%{content_type}' https://j15a205.p.ssafy.io/login | grep -qi '^text/html'

ln -s "$release" "$releases/.current-$sha"
mv -Tf "$releases/.current-$sha" "$live"
trap - ERR
echo "Deployed API and frontend commit $sha; previous image: $previous_image"
