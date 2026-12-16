import { createServer } from 'node:http';
import { createApp } from './app';
import { env } from './config/env';
import { prisma } from './lib/prisma';
import { startCommandTimeoutWorker } from './services/vehicleCommands';
import { stopMockTimers } from './services/mock';
import { attachRealtime } from './realtime/server';

const app = createApp();
const server = createServer(app);
const realtime = attachRealtime(server);

let stopTimeoutWorker: (() => Promise<void>) | undefined;
async function start() {
  stopTimeoutWorker = await startCommandTimeoutWorker();
  server.listen(env.port, () => {
    console.log(`[eagleeye] API 서버 시작 — http://localhost:${env.port} (${env.nodeEnv})`);
    console.log(`[eagleeye] 상태 확인 — GET /health, GET /health/db`);
  });
}
void start().catch(async error => {
  console.error('[eagleeye] 시작 실패', error);
  await prisma.$disconnect();
  process.exit(1);
});

/** Ctrl+C 나 docker stop 을 받으면 연결을 정리하고 끝낸다. */
async function shutdown(signal: string) {
  stopMockTimers();
  console.log(`[eagleeye] ${signal} 수신 — 종료합니다.`);
  server.close(() => console.log('[eagleeye] HTTP 서버 종료'));
  await realtime.close();
  await stopTimeoutWorker?.();
  await prisma.$disconnect();
  process.exit(0);
}

process.on('SIGTERM', () => void shutdown('SIGTERM'));
process.on('SIGINT', () => void shutdown('SIGINT'));
