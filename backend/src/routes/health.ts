import { Router } from 'express';
import { prisma } from '../lib/prisma';

export const healthRouter = Router();

/**
 * GET /health
 * 서버 프로세스가 살아 있는지만 본다. DB를 건드리지 않는다.
 * 로드밸런서·Docker healthcheck 가 호출한다.
 */
healthRouter.get('/health', (_req, res) => {
  res.json({
    success: true,
    data: { status: 'ok', service: 'eagleeye-backend', checkedAt: new Date().toISOString() },
  });
});

/**
 * GET /health/db
 * DB까지 실제로 왕복한다. 연결 문제를 눈으로 확인할 때 쓴다.
 */
healthRouter.get('/health/db', async (_req, res) => {
  try {
    const [row] = await prisma.$queryRaw<{ now: Date }[]>`SELECT now() AS now`;
    const tables = await prisma.$queryRaw<{ count: bigint }[]>`
      SELECT count(*) AS count
      FROM information_schema.tables
      WHERE table_schema = 'public'
    `;
    res.json({
      success: true,
      data: {
        status: 'ok',
        databaseTime: row.now.toISOString(),
        publicTableCount: Number(tables[0].count),
      },
    });
  } catch (error) {
    res.status(503).json({
      success: false,
      error: {
        code: 'DATABASE_UNAVAILABLE',
        message: error instanceof Error ? error.message : 'DB에 연결할 수 없습니다.',
      },
    });
  }
});
