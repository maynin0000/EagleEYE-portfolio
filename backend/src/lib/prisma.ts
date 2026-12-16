import { PrismaClient } from '@prisma/client';
import { isProduction } from '../config/env';

/**
 * Prisma 클라이언트는 앱 전체에서 하나만 쓴다.
 * tsx watch 로 파일이 저장될 때마다 새 연결이 쌓이는 것을 막기 위해
 * 개발 환경에서는 전역 객체에 담아 재사용한다.
 */
const globalForPrisma = globalThis as unknown as { prisma?: PrismaClient };

export const prisma =
  globalForPrisma.prisma ??
  new PrismaClient({
    log: isProduction ? ['error'] : ['warn', 'error'],
  });

if (!isProduction) {
  globalForPrisma.prisma = prisma;
}
