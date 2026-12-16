import { randomUUID } from 'node:crypto';
import { io } from 'socket.io-client';
import { z } from 'zod';
import { vehicleMessage } from '../realtime/contracts';

const commandSchema = z.object({
  command_id: z.string().uuid(), session_id: z.string().uuid(), vehicle_code: z.string(),
  command_type: z.enum(['START_PATROL', 'RETURN_TO_PATROL', 'STOP_PATROLLING']),
  route_code: z.string(), event_id: z.string().uuid().nullable(),
});
type Command = z.infer<typeof commandSchema>;
type Status = 'IDLE' | 'PATROLLING' | 'TRACKING' | 'RETURNING';
type Result = { result: 'COMPLETED' | 'FAILED'; occurred_at: string; reason: string | null };

/** Development peer: uses only the public transport, never backend services or Prisma. */
export class MockLogicClient {
  readonly socket;
  status: Status = 'IDLE';
  private target: { eventId: string; trackId: string } | null = null;
  private timers = new Set<ReturnType<typeof setTimeout>>();
  private commands = new Map<string, { result?: Result; reporting: boolean }>();
  private failure = false;
  private stopped = false;
  private angle = 0;
  private busy = false;

  constructor(private readonly options: {
    url: string; token: string; vehicleCode: string; delayMs?: number;
    log?: (message: string) => void;
  }) {
    this.socket = io(options.url, { path: '/ws/vehicle', transports: ['websocket'],
      extraHeaders: { 'X-Internal-Token': options.token }, autoConnect: false,
      reconnection: true, reconnectionDelay: 1000, reconnectionDelayMax: 5000 });
    this.socket.on('connect', () => {
      this.log('연결됨');
      this.heartbeat();
      this.statusChanged('COMMAND');
      for (const [id, entry] of this.commands) if (entry.result) void this.report(id);
    });
    this.socket.on('disconnect', reason => this.log(`연결 끊김: ${reason}`));
    this.socket.on('connect_error', () => this.log('연결 실패: 서버 주소와 내부 토큰을 확인하세요.'));
    this.socket.on('message', raw => {
      if (raw?.type === 'message.error') this.log(`서버 오류: ${raw.data?.code}`);
      if (raw?.type !== 'command.request') return;
      const parsed = commandSchema.safeParse(raw.data);
      if (!parsed.success || parsed.data.vehicle_code !== options.vehicleCode) return;
      this.receive(parsed.data);
    });
  }

  private log(message: string) { this.options.log?.(`[mock:${this.options.vehicleCode}] ${message}`); }
  private later(action: () => void, ms: number) {
    const timer = setTimeout(() => { this.timers.delete(timer); if (!this.stopped) action(); }, ms);
    this.timers.add(timer);
  }
  private send(type: string, data: object) {
    if (!this.socket.connected) return; // Never buffer stale telemetry while disconnected.
    this.socket.send(vehicleMessage.parse({ type, message_id: randomUUID(),
      sent_at: new Date().toISOString(), data: { vehicle_code: this.options.vehicleCode, ...data } }));
  }
  private heartbeat() { this.send('vehicle.heartbeat', {}); }
  private statusChanged(reason: 'COMMAND' | 'AUTO_TRACKING' | 'TARGET_LOST') {
    this.send('vehicle.status_changed', { operating_status: this.status, reason,
      target_track_id: this.target?.trackId ?? null, event_id: this.target?.eventId ?? null });
  }
  start() {
    this.stopped = false;
    this.socket.connect();
    const beat = () => { this.heartbeat(); this.later(beat, 2000); };
    const tick = () => {
      if (this.socket.connected) {
        const moving = this.status !== 'IDLE';
        if (moving) this.angle += 0.02;
        this.send('vehicle.telemetry', { operating_status: this.status,
          target_track_id: this.target?.trackId ?? null, speed_kph: moving ? 36 : 0,
          x: 100 * Math.cos(this.angle), y: 100 * Math.sin(this.angle), heading_rad: this.angle + Math.PI / 2 });
        this.send('target.risk_updated', { targets: moving ? [
          { track_id: this.target?.trackId ?? 'MOCK-TRACK-1', risk_score: this.target ? 92 : 35,
            risk_level: this.target ? 'HIGH' : 'LOW', speed_kph: 42, behavior: 'MOCK_LANE_WEAVING' },
          { track_id: 'MOCK-TRACK-2', risk_score: 12, risk_level: 'LOW', speed_kph: 30 },
        ] : [] });
      }
      this.later(tick, 200); // 5 Hz; below the agreed 10 Hz maximum.
    };
    this.later(beat, 2000);
    this.later(tick, 200);
  }
  stop() {
    this.stopped = true;
    for (const timer of this.timers) clearTimeout(timer);
    this.timers.clear();
    this.socket.close();
  }
  reconnect() { this.socket.disconnect(); this.later(() => this.socket.connect(), 1500); }
  failNext() { this.failure = true; this.log('다음 새 명령은 실패합니다.'); }

  private receive(command: Command) {
    if (this.commands.has(command.command_id)) { void this.report(command.command_id); return; }
    const entry: { result?: Result; reporting: boolean } = { reporting: false };
    this.commands.set(command.command_id, entry);
    const failed = this.failure;
    this.failure = false;
    this.log(`명령 수신: ${command.command_type} / ${command.route_code}`);
    this.later(() => {
      if (!failed) {
        this.status = command.command_type === 'STOP_PATROLLING' ? 'IDLE' : 'PATROLLING';
        this.target = null;
      }
      entry.result = { result: failed ? 'FAILED' : 'COMPLETED', occurred_at: new Date().toISOString(),
        reason: failed ? 'MOCK_FAILURE' : null };
      void this.report(command.command_id);
      if (!failed) this.statusChanged('COMMAND');
    }, this.options.delayMs ?? 1000);
  }
  private async post(path: string, body: unknown) {
    const response = await fetch(`${this.options.url.replace(/\/$/, '')}/api/v1/internal${path}`, {
      method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Internal-Token': this.options.token },
      body: JSON.stringify(body), signal: AbortSignal.timeout(5000),
    });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
  }
  private async report(id: string) {
    const entry = this.commands.get(id);
    if (!entry?.result || entry.reporting || this.stopped) return;
    entry.reporting = true;
    try {
      await this.post(`/vehicle-commands/${id}/result`, entry.result);
      this.log(`명령 결과: ${entry.result.result}`);
    } catch (error) {
      this.log(`결과 보고 실패: ${String(error)}`);
      // Network/5xx failures are retryable. Preserve the original occurrence time.
      if (!/HTTP 4\d\d/.test(String(error))) this.later(() => void this.report(id), 2000);
    } finally { entry.reporting = false; }
  }

  async confirm() {
    if (this.busy || this.status !== 'PATROLLING' || !this.socket.connected) {
      this.log('연결된 PATROLLING 상태에서 사건을 생성하세요.'); return;
    }
    this.busy = true;
    const target = { eventId: randomUUID(), trackId: `MOCK-${randomUUID().slice(0, 8)}` };
    try {
      await this.post('/anomaly-events', { event_id: target.eventId, vehicle_code: this.options.vehicleCode,
        track_id: target.trackId, confirmed_score: 92, confirmed_at: new Date().toISOString(),
        location_label: 'MOCK 가상 좌표', evidence: {
          summary: { threshold: 80, window_sec: 3, above_sec: 3, above_ratio: 1, required_ratio: 0.8,
            primary_reason: 'MOCK_LANE_WEAVING', reason_counts: { MOCK_LANE_WEAVING: 3 }, model_version: 'mock-161' },
          timeline: [84, 88, 92].map((score, t) => ({ t, score, reason: 'MOCK_LANE_WEAVING' })),
        } });
      this.target = target;
      this.status = 'TRACKING';
      this.statusChanged('AUTO_TRACKING');
      this.log(`사건 확정: ${target.eventId}`);
    } finally { this.busy = false; }
  }
  loseTarget() {
    if (!this.target || this.status !== 'TRACKING') return;
    this.status = 'RETURNING';
    this.statusChanged('TARGET_LOST');
    this.target = null;
    this.later(() => {
      if (this.status !== 'RETURNING') return;
      this.status = 'PATROLLING'; this.statusChanged('COMMAND');
    }, this.options.delayMs ?? 1000);
  }
}
