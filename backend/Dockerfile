# ============================================================
# 2단계 빌드
#   dev  — 로컬 개발용. 소스를 볼륨으로 마운트하고 tsx watch 로 자동 재시작한다.
#   prod — EC2 배포용. TypeScript를 컴파일하고 운영 의존성만 남긴다.
# ============================================================

# ── 공통 베이스 ───────────────────────────────────────────────
# Prisma는 OpenSSL이 필요하다. alpine 대신 debian slim 을 쓰는 이유다.
ARG NODE_VERSION=20
FROM node:${NODE_VERSION}-slim AS base
RUN apt-get update \
 && apt-get install -y --no-install-recommends openssl curl \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
ENV NODE_ENV=development


# ── 의존성 설치 ───────────────────────────────────────────────
FROM base AS deps
COPY package.json package-lock.json* ./
RUN npm ci


# ── 개발 ─────────────────────────────────────────────────────
FROM base AS dev
COPY --from=deps /app/node_modules ./node_modules
COPY . .
# 컨테이너가 뜰 때마다 prisma generate 를 먼저 돌린다.
# schema.prisma 는 볼륨 마운트라 이미지 빌드 시점의 결과를 쓸 수 없다.
RUN chmod +x docker/entrypoint.dev.sh
ENTRYPOINT ["docker/entrypoint.dev.sh"]
EXPOSE 3000
# dev:docker 는 폴링 방식으로 파일을 감시한다.
# Windows/macOS 호스트의 볼륨 마운트에서는 inotify 신호가 컨테이너로
# 넘어오지 않아 tsx watch 가 변경을 놓친다.
CMD ["npm", "run", "dev:docker"]


# ── 빌드 ─────────────────────────────────────────────────────
FROM base AS builder
COPY --from=deps /app/node_modules ./node_modules
COPY . .
RUN npx prisma generate && npm run build


# ── 관제 웹 빌드 ──────────────────────────────────────────────
# 운영 Compose가 frontend/를 별도 읽기 전용 build context로 전달한다.
# 개발용 dev target에는 이 단계가 포함되지 않는다.
FROM node:24-slim AS web-builder
WORKDIR /web
RUN npm install --global pnpm@11.9.0
COPY --from=web package.json pnpm-lock.yaml ./
RUN pnpm install --frozen-lockfile
COPY --from=web index.html env.d.ts vite.config.ts vitest.config.ts eslint.config.ts ./
COPY --from=web tsconfig.json tsconfig.app.json tsconfig.node.json tsconfig.vitest.json ./
COPY --from=web src ./src
COPY --from=web public ./public
COPY --from=web img ./img
RUN pnpm build


# ── 운영 ─────────────────────────────────────────────────────
FROM base AS prod
ENV NODE_ENV=production
COPY package.json package-lock.json* ./
RUN npm ci --omit=dev
COPY --from=builder /app/dist ./dist
COPY --from=builder /app/node_modules/.prisma ./node_modules/.prisma
COPY --from=web-builder /web/dist ./public
COPY prisma ./prisma
COPY docker/bootstrap-production.cjs ./docker/bootstrap-production.cjs
EXPOSE 3000
USER node
CMD ["node", "dist/index.js"]
