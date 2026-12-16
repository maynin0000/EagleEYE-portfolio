/**
 * 인증 미들웨어 — api명세서_정리.md §3.4
 *
 * 관제 화면(FE)  : Authorization: Bearer <JWT>
 * AI · 로직 서버 : X-Internal-Token: <secret>
 *
 * 두 토큰은 서로 바꿔 쓸 수 없다. 내부 토큰으로 관제 API를 부르면 403,
 * 관제 JWT로 /internal/... 을 부르면 403 이다.
 */

import type { NextFunction, Request, Response } from 'express';
import jwt from 'jsonwebtoken';
import { env } from '../config/env';
import { ApiError } from '../lib/http';

/** JWT 안에 담는 내용. 담당자 식별에 필요한 최소한만 넣는다. */
export interface OperatorClaims {
  operator_id: string;
  login_id: string;
}

declare global {
  // eslint-disable-next-line @typescript-eslint/no-namespace
  namespace Express {
    interface Request {
      /** requireOperator 를 지난 요청에만 있다. */
      operator?: OperatorClaims;
    }
  }
}

export function signOperatorToken(claims: OperatorClaims): string {
  // expiresIn 은 '12h' 같은 문자열이다. @types/jsonwebtoken 이 리터럴 타입을
  // 요구하므로 SignOptions 의 타입으로 맞춰 준다.
  const expiresIn = env.jwtExpiresIn as jwt.SignOptions['expiresIn'];
  return jwt.sign(claims, env.jwtSecret, { expiresIn });
}

export function verifyOperatorToken(token: string): OperatorClaims {
  const payload = jwt.verify(token, env.jwtSecret);
  if (typeof payload !== 'object' || payload === null) {
    throw new ApiError('UNAUTHORIZED');
  }
  const { operator_id, login_id } = payload as Record<string, unknown>;
  if (typeof operator_id !== 'string' || typeof login_id !== 'string') {
    throw new ApiError('UNAUTHORIZED');
  }
  return { operator_id, login_id };
}

/** 관제 화면용. 실패하면 401. */
export function requireOperator(req: Request, _res: Response, next: NextFunction): void {
  // 내부 토큰으로 관제 API를 부르는 것은 명세상 403 이다.
  if (req.header('x-internal-token')) {
    return next(new ApiError('FORBIDDEN', '내부 토큰으로는 관제 API를 호출할 수 없습니다.'));
  }

  const header = req.header('authorization') ?? '';
  const [scheme, token] = header.split(' ');
  if (scheme?.toLowerCase() !== 'bearer' || !token) {
    return next(new ApiError('UNAUTHORIZED', '로그인이 필요합니다.'));
  }

  try {
    req.operator = verifyOperatorToken(token);
    next();
  } catch {
    next(new ApiError('UNAUTHORIZED', '토큰이 만료되었거나 올바르지 않습니다.'));
  }
}

/** AI · 로직 서버용. 실패하면 401, 관제 JWT를 들고 오면 403. */
export function requireInternal(req: Request, _res: Response, next: NextFunction): void {
  if (req.header('authorization')) {
    return next(new ApiError('FORBIDDEN', '관제 토큰으로는 내부 API를 호출할 수 없습니다.'));
  }

  const token = req.header('x-internal-token');
  if (!token || token !== env.internalToken) {
    return next(new ApiError('UNAUTHORIZED', '내부 토큰이 올바르지 않습니다.'));
  }
  next();
}

/** req.operator 를 확실히 꺼낸다. requireOperator 를 지난 라우트에서만 쓴다. */
export function currentOperator(req: Request): OperatorClaims {
  if (!req.operator) {
    throw new ApiError('UNAUTHORIZED');
  }
  return req.operator;
}
