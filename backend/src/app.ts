import express, { type NextFunction, type Request, type Response } from 'express';
import cors from 'cors';
import { extname, join } from 'node:path';
import { ApiError, fail } from './lib/http';
import { healthRouter } from './routes/health';
import { authRouter } from './routes/auth';
import { patrolVehicleRouter } from './routes/patrolVehicles';
import { patrolRouteRouter } from './routes/patrolRoutes';
import { patrolSessionRouter } from './routes/patrolSessions';
import { vehicleCommandRouter, commandResultRouter } from './routes/vehicleCommands';
import { anomalyRegistrationRouter } from './routes/anomalyRegistration';
import { anomalyQueryRouter } from './routes/anomalyQueries';
import { anomalyDecisionRouter } from './routes/anomalyDecisions';
import { mockRouter } from './routes/mock';
import { devApiEnabled, env } from './config/env';

export function createApp() {
  const app = express();

  app.use(cors());
  app.use(express.json({ limit: '1mb' }));

  // 상태 확인 — /api/v1 아래가 아니라 최상위에 둔다.
  app.use(healthRouter);

  // 관제 화면 API — api명세서_정리.md §4
  app.use('/api/v1/auth', authRouter);
  app.use('/api/v1/patrol-vehicles', patrolVehicleRouter);
  app.use('/api/v1/patrol-routes', patrolRouteRouter);
  app.use('/api/v1/patrol-sessions', patrolSessionRouter);
  app.use('/api/v1/vehicle-commands', vehicleCommandRouter);
  app.use('/api/v1/internal/vehicle-commands', commandResultRouter);
  app.use('/api/v1/internal/anomaly-events', anomalyRegistrationRouter);
  app.use('/api/v1/anomaly-events', anomalyQueryRouter);
  app.use('/api/v1/anomaly-events', anomalyDecisionRouter);
  if (devApiEnabled) app.use('/api/v1/dev/mock', mockRouter);

  // 운영 이미지 안에 함께 빌드한 관제 웹을 제공한다. 개발 환경에서는 Vite가 담당한다.
  if (env.nodeEnv === 'production') {
    const webRoot = join(__dirname, '..', 'public');
    app.use(express.static(webRoot, { index: false }));
    app.get('*', (req, res, next) => {
      if (req.path === '/api' || req.path.startsWith('/api/') ||
        req.path === '/health' || req.path.startsWith('/health/') ||
        req.path === '/ws' || req.path.startsWith('/ws/') ||
        extname(req.path) || !req.accepts('html')) return next();
      res.setHeader('Cache-Control', 'no-store');
      res.sendFile(join(webRoot, 'index.html'), err => { if (err) next(err); });
    });
  }

  // 앞으로 붙일 것
  //   app.use('/api/v1/internal', internalRouter);
  //   app.use('/api/v1/dev', devRouter);   // devApiEnabled 일 때만

  // 없는 경로 — 명세서 §3.3 의 오류 형식을 그대로 쓴다.
  app.use((_req, res) => {
    fail(res, new ApiError('RESOURCE_NOT_FOUND'));
  });

  // 모든 오류가 여기로 모인다. 라우트에서는 throw new ApiError(...) 만 한다.
  app.use((err: unknown, _req: Request, res: Response, _next: NextFunction) => {
    if (err instanceof ApiError) {
      return fail(res, err);
    }

    // express.json() 이 본문을 못 읽은 경우
    if (err instanceof SyntaxError && 'body' in err) {
      return fail(res, new ApiError('INVALID_JSON'));
    }

    // 여기까지 온 것은 우리가 예상하지 못한 예외다. 내부 내용은 노출하지 않는다.
    console.error('[unhandled]', err);
    fail(res, new ApiError('INTERNAL_ERROR'));
  });

  return app;
}
