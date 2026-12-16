import 'dotenv/config';

/** 필수 환경변수를 읽는다. 없으면 서버가 뜨지 않고 바로 알려준다. */
function required(key: string): string {
  const value = process.env[key];
  if (!value) {
    throw new Error(`환경변수 ${key} 가 없습니다. .env 파일을 확인하세요.`);
  }
  return value;
}

function num(key: string, fallback: number): number {
  const raw = process.env[key];
  if (!raw) return fallback;
  const parsed = Number(raw);
  return Number.isFinite(parsed) ? parsed : fallback;
}

/**
 * 차량별 영상 스트림 주소. DB에 두지 않고 서버 설정에서 읽는다 (명세서 §7.6).
 * 형식: STREAM_URLS="PV_001=https://stream.example.com/pv_001/whep,PV_002=..."
 */
function streamUrls(): Record<string, string> {
  const raw = process.env.STREAM_URLS;
  if (!raw) return {};
  const map: Record<string, string> = {};
  for (const pair of raw.split(',')) {
    const idx = pair.indexOf('=');
    if (idx <= 0) continue;
    const code = pair.slice(0, idx).trim();
    const url = pair.slice(idx + 1).trim();
    if (code && url) map[code] = url;
  }
  return map;
}

export const env = {
  nodeEnv: process.env.NODE_ENV ?? 'development',
  port: num('PORT', 3000),
  databaseUrl: required('DATABASE_URL'),

  /** 관제 담당자 JWT */
  jwtSecret: required('JWT_SECRET'),
  /** 명세서 §4.1 MVP 기본 12시간. 운영 전에 줄인다. */
  jwtExpiresIn: process.env.JWT_EXPIRES_IN ?? '12h',

  /** AI · 로직 서버가 내부 API를 부를 때 쓰는 토큰 (명세서 §3.4) */
  internalToken: required('INTERNAL_TOKEN'),

  /** 연결 상태 계산 기준 (명세서 §7.3) */
  heartbeat: {
    degradedSec: num('HEARTBEAT_DEGRADED_SEC', 6),
    offlineSec: num('HEARTBEAT_OFFLINE_SEC', 20),
    /** 끊긴 차량을 찾는 주기 */
    sweepMs: num('HEARTBEAT_SWEEP_MS', 2000),
  },

  /** 명령 timeout 초 (명세서 §7.1) */
  commandTimeoutSec: {
    START_PATROL: num('TIMEOUT_START_PATROL_SEC', 30),
    RETURN_TO_PATROL: num('TIMEOUT_RETURN_TO_PATROL_SEC', 90),
    STOP_PATROLLING: num('TIMEOUT_STOP_PATROLLING_SEC', 30),
  },

  /** confirmation_evidence 크기 상한. DB CHECK 와 같은 값을 쓴다. */
  evidenceMaxBytes: num('EVIDENCE_MAX_BYTES', 65536),

  streamUrls: streamUrls(),
} as const;

export const isProduction = env.nodeEnv === 'production';

if (isProduction) {
  for (const value of [env.jwtSecret, env.internalToken]) {
    if (value.length < 32 || /change[-_]?me/i.test(value)) {
      throw new Error('운영 JWT_SECRET/INTERNAL_TOKEN은 각각 새로 생성한 32자 이상의 비밀값이어야 합니다.');
    }
  }
  if (env.jwtSecret === env.internalToken) {
    throw new Error('운영 JWT_SECRET과 INTERNAL_TOKEN은 서로 다른 값을 사용하세요.');
  }
}

/** 개발용 /api/v1/dev/** 를 열어 둘지. 운영에서는 통째로 막는다 (명세서 §8). */
export const devApiEnabled = !isProduction && process.env.ENABLE_DEV_API !== 'false';

/** JWT 만료 시간을 초로. 로그인 응답의 expires_in 에 쓴다. */
export function jwtExpiresInSeconds(): number {
  const raw = env.jwtExpiresIn;
  const m = /^(\d+)([smhd])?$/.exec(raw.trim());
  if (!m) return 43200;
  const value = Number(m[1]);
  switch (m[2]) {
    case 's':
      return value;
    case 'm':
      return value * 60;
    case 'h':
      return value * 3600;
    case 'd':
      return value * 86400;
    default:
      return value;
  }
}
