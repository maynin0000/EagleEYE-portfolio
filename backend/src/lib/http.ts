/**
 * API 응답 형식과 오류를 한곳에서 만든다.
 * 형식은 api명세서_정리.md §3.2, 코드 목록은 §3.3 을 그대로 따른다.
 */

import type { NextFunction, Request, RequestHandler, Response } from 'express';

// ---------------------------------------------------------------------------
// 오류 코드 — 명세서 §3.3
// ---------------------------------------------------------------------------

export const ERROR_STATUS = {
  INVALID_JSON: 400,
  UNAUTHORIZED: 401,
  FORBIDDEN: 403,
  RESOURCE_NOT_FOUND: 404,
  ACTIVE_SESSION_EXISTS: 409,
  VEHICLE_OFFLINE: 409,
  NO_ACTIVE_SESSION: 409,
  DUPLICATE_OPEN_EVENT: 409,
  EVENT_ID_CONFLICT: 409,
  INVALID_STATE: 409,
  VALIDATION_ERROR: 422,
  INTERNAL_ERROR: 500,
} as const;

export type ErrorCode = keyof typeof ERROR_STATUS;

/** 각 코드의 기본 한국어 메시지. 상황에 맞는 설명이 있으면 넘겨서 덮어쓴다. */
const DEFAULT_MESSAGE: Record<ErrorCode, string> = {
  INVALID_JSON: '요청 본문을 읽을 수 없습니다.',
  UNAUTHORIZED: '인증에 실패했습니다.',
  FORBIDDEN: '이 API를 호출할 권한이 없습니다.',
  RESOURCE_NOT_FOUND: '대상을 찾을 수 없습니다.',
  ACTIVE_SESSION_EXISTS: '이 순찰차는 이미 순찰 중입니다.',
  VEHICLE_OFFLINE: '순찰차와 연결되어 있지 않습니다.',
  NO_ACTIVE_SESSION: '진행 중인 순찰 세션이 없습니다.',
  DUPLICATE_OPEN_EVENT: '같은 차량에 이미 처리 중인 사건이 있습니다.',
  EVENT_ID_CONFLICT: '같은 사건 ID로 다른 내용이 등록되어 있습니다.',
  INVALID_STATE: '지금 상태에서는 할 수 없는 요청입니다.',
  VALIDATION_ERROR: '요청 값이 올바르지 않습니다.',
  INTERNAL_ERROR: '서버 내부 오류가 발생했습니다.',
};

/**
 * 서비스 코드에서 이 오류를 throw 하면 app.ts 의 오류 핸들러가
 * 명세 형식으로 응답을 만든다. 직접 res.status(...) 를 쓰지 않는다.
 */
export class ApiError extends Error {
  readonly code: ErrorCode;
  readonly status: number;
  readonly details: unknown;

  constructor(code: ErrorCode, message?: string, details?: unknown) {
    super(message ?? DEFAULT_MESSAGE[code]);
    this.name = 'ApiError';
    this.code = code;
    this.status = ERROR_STATUS[code];
    this.details = details ?? null;
  }
}

// ---------------------------------------------------------------------------
// 응답 helper — 명세서 §3.2
// ---------------------------------------------------------------------------

export function ok<T>(res: Response, data: T, status = 200): void {
  res.status(status).json({ success: true, data });
}

export interface PageInfo {
  page: number;
  size: number;
  total: number;
}

export function okList<T>(res: Response, data: T[], page: PageInfo): void {
  res.status(200).json({ success: true, data, page });
}

export function fail(res: Response, err: ApiError): void {
  res.status(err.status).json({
    success: false,
    error: { code: err.code, message: err.message, details: err.details },
  });
}

// ---------------------------------------------------------------------------
// 목록 조회 파라미터 — 명세서 §3.1 (page 0부터, size 기본 20 최대 100)
// ---------------------------------------------------------------------------

export function parsePaging(query: Record<string, unknown>): { page: number; size: number } {
  const rawPage = Number(query.page ?? 0);
  const rawSize = Number(query.size ?? 20);
  const page = Number.isInteger(rawPage) && rawPage >= 0 ? rawPage : 0;
  const size = Number.isInteger(rawSize) && rawSize >= 1 ? Math.min(rawSize, 100) : 20;
  return { page, size };
}

/**
 * async 라우트 핸들러의 예외를 Express 오류 핸들러로 넘긴다.
 * Express 4는 async 함수가 reject 해도 스스로 잡지 못하므로
 * 모든 async 핸들러는 이 함수로 감싼다.
 */
export function wrap(
  handler: (req: Request, res: Response, next: NextFunction) => Promise<unknown>,
): RequestHandler {
  return (req, res, next) => {
    handler(req, res, next).catch(next);
  };
}
