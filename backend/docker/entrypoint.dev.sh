#!/bin/sh
set -e

# 컨테이너의 node_modules 는 이미지 빌드 시점에 고정된다.
# prisma/schema.prisma 는 볼륨으로 마운트되므로, 컨테이너가 뜰 때마다
# 현재 스키마 기준으로 Prisma 클라이언트를 다시 만들어 준다.
echo "[entrypoint] prisma generate ..."
npx prisma generate

echo "[entrypoint] 개발 서버 시작"
exec "$@"
