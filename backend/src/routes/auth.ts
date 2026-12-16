/**
 * 인증 API — api명세서_정리.md §4.1
 *   POST /api/v1/auth/login
 *   GET  /api/v1/auth/me
 */

import { Router, type Request, type Response } from 'express';
import bcrypt from 'bcryptjs';
import { z } from 'zod';
import { prisma } from '../lib/prisma';
import { ApiError, ok, wrap } from '../lib/http';
import { jwtExpiresInSeconds } from '../config/env';
import { currentOperator, requireOperator, signOperatorToken } from '../middleware/auth';

export const authRouter = Router();

const loginBody = z.object({
  login_id: z.string().min(1).max(50),
  password: z.string().min(1).max(200),
});

authRouter.post(
  '/login',
  wrap(async (req: Request, res: Response) => {
    const parsed = loginBody.safeParse(req.body);
    if (!parsed.success) {
      throw new ApiError('VALIDATION_ERROR', '아이디와 비밀번호를 입력하세요.', parsed.error.issues);
    }
    const { login_id, password } = parsed.data;

    const operator = await prisma.operators.findUnique({ where: { login_id } });

    // 아이디가 틀렸는지 비밀번호가 틀렸는지 구분해서 알려주지 않는다 (명세서 §4.1).
    // is_active = false 인 계정도 같은 401 이다.
    // 계정이 없을 때도 해시 비교를 한 번 해서 응답 시간으로 존재 여부가 드러나지 않게 한다.
    const hash = operator?.password_hash ?? '$2a$10$invalidinvalidinvalidinvalidinvalidinvalidinvalidinvalidin';
    const passwordMatches = await bcrypt.compare(password, hash);

    if (!operator || !operator.is_active || !passwordMatches) {
      throw new ApiError('UNAUTHORIZED', '아이디 또는 비밀번호가 올바르지 않습니다.');
    }

    await prisma.operators.update({
      where: { operator_id: operator.operator_id },
      data: { last_login_at: new Date() },
    });

    const access_token = signOperatorToken({
      operator_id: operator.operator_id,
      login_id: operator.login_id,
    });

    ok(res, {
      access_token,
      token_type: 'bearer',
      expires_in: jwtExpiresInSeconds(),
      operator: {
        operator_id: operator.operator_id,
        operator_name: operator.operator_name,
        organization_name: operator.organization_name,
      },
    });
  }),
);

authRouter.get(
  '/me',
  requireOperator,
  wrap(async (req: Request, res: Response) => {
    const claims = currentOperator(req);
    const operator = await prisma.operators.findUnique({
      where: { operator_id: claims.operator_id },
    });

    // 토큰은 살아 있지만 계정이 지워졌거나 비활성화된 경우
    if (!operator || !operator.is_active) {
      throw new ApiError('UNAUTHORIZED', '사용할 수 없는 계정입니다.');
    }

    ok(res, {
      operator_id: operator.operator_id,
      operator_name: operator.operator_name,
      organization_name: operator.organization_name,
    });
  }),
);
