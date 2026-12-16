import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { readFileSync } from 'node:fs';
import { createApp } from '../src/app';
import { prisma } from '../src/lib/prisma';
import { signOperatorToken } from '../src/middleware/auth';

test('history shows persisted names and filters all rows before pagination using KST dates', async () => {
  const tag = randomUUID();
  const operator = randomUUID(), formerOperator = randomUUID();
  const vehicle = randomUUID(), route = randomUUID(), otherRoute = randomUUID();
  const ids = Array.from({ length: 5 }, () => randomUUID());
  const operatorName = `김담당-${tag.slice(0, 8)}`;
  const routeName = `${tag} 상암 안전 순찰로`;
  const server = createApp().listen(0, '127.0.0.1');
  await once(server, 'listening');
  const token = signOperatorToken({ operator_id: operator, login_id: tag });
  const request = async (query: Record<string, string> = {}, id?: string) => {
    const suffix = id ? `/${id}` : `?${new URLSearchParams(query)}`;
    const response = await fetch(`http://127.0.0.1:${(server.address() as { port: number }).port}/api/v1/patrol-sessions${suffix}`, {
      headers: { Authorization: `Bearer ${token}` },
    });
    return { status: response.status, ...await response.json() as any };
  };
  try {
    await prisma.operators.createMany({ data: [
      { operator_id: operator, login_id: tag, password_hash: 'must-not-leak', operator_name: '현재 사용자' },
      { operator_id: formerOperator, login_id: `${tag}-former`, password_hash: 'must-not-leak', operator_name: operatorName, is_active: false },
    ] });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicle, vehicle_code: tag, vehicle_name: '테스트 순찰차' } });
    await prisma.patrol_routes.createMany({ data: [
      { route_id: route, route_code: tag, route_name: routeName },
      { route_id: otherRoute, route_code: `${tag}-other`, route_name: `${tag} 100%_구역` },
    ] });
    const base = { patrol_vehicle_id: vehicle, route_id: route, operator_id: formerOperator, session_status: 'COMPLETED' };
    await prisma.patrol_sessions.createMany({ data: [
      { ...base, session_id: ids[0], created_at: new Date('2026-09-21T14:00:00Z'), started_at: new Date('2026-09-21T14:59:59.999Z') },
      { ...base, session_id: ids[1], session_status: 'CANCELLED', created_at: new Date('2026-09-21T15:00:00Z') },
      { ...base, session_id: ids[2], created_at: new Date('2026-09-21T12:00:00Z'), started_at: new Date('2026-09-22T14:59:59.999Z') },
      { ...base, session_id: ids[3], created_at: new Date('2026-09-21T13:00:00Z'), started_at: new Date('2026-09-22T15:00:00Z') },
      { ...base, session_id: ids[4], route_id: otherRoute, operator_id: operator, created_at: new Date('2026-09-21T15:00:00Z'), started_at: new Date('2026-09-21T15:00:00Z') },
    ] });
    await prisma.anomaly_events.createMany({ data: [0, 1].map(index => ({
      event_id: randomUUID(), session_id: ids[2], track_id: `${index}`, confirmed_score: 80,
      confirmed_at: new Date('2026-09-22T14:59:59.999Z'), confirmation_evidence: { secret: 'must-not-leak' },
    })) });

    const all = await request({ route_query: tag, size: '1' });
    assert.equal(all.status, 200);
    assert.equal(all.page.total, 5);
    assert.equal(all.data.length, 1);
    const filter = { route_query: tag, operator_name: operatorName, start_date: '2026-09-22', end_date: '2026-09-22', size: '1' };
    const first = await request(filter);
    assert.equal(first.page.total, 2);
    assert.equal(first.data[0].session_id, ids[1]);
    const second = await request({ ...filter, page: '1' });
    assert.equal(second.page.total, 2);
    assert.equal(second.data[0].session_id, ids[2]);
    for (const response of [first, second]) {
      const row = response.data[0];
      assert.equal(row.operator_name, operatorName); // Another, inactive operator still has a name.
      assert.equal(row.operator_id, formerOperator);
      assert.equal(row.vehicle_code, tag);
      assert.equal(row.vehicle_name, '테스트 순찰차');
      assert.equal(row.route_id, route);
      assert.equal(row.route_code, tag);
      assert.equal(row.session_title, `2026-09-22_${routeName} 순찰 일지`);
      assert.equal(JSON.stringify(response).includes('must-not-leak'), false);
      for (const key of ['password_hash', 'login_id', 'operators', '_count', 'confirmation_evidence']) assert.equal(key in row, false);
    }
    assert.equal(first.data[0].event_count, 0);
    assert.equal(second.data[0].event_count, 2);
    const detail = await request({}, ids[2]);
    assert.deepEqual(detail.data.session, second.data[0]);
    assert.equal(detail.data.events.length, 2);
    assert.equal('confirmation_evidence' in detail.data.events[0], false);
    assert.equal((await request({}, ids[0])).data.session.session_title, `2026-09-21_${routeName} 순찰 일지`);
    assert.equal((await request({}, ids[3])).data.session.session_title, `2026-09-23_${routeName} 순찰 일지`);

    assert.equal((await request({ ...filter, has_events: 'true' })).data[0].session_id, ids[2]);
    assert.equal((await request({ ...filter, has_events: 'false' })).data[0].session_id, ids[1]);
    assert.equal((await request({ ...filter, session_status: 'CANCELLED' })).page.total, 1);
    assert.equal((await request({ ...filter, session_status: 'RUNNING' })).page.total, 0);
    assert.equal((await request({ route_query: tag.toUpperCase() })).page.total, 5);
    assert.equal((await request({ route_query: `${tag} 100%_` })).page.total, 1);
    assert.equal((await request({ route_query: `${tag} 100__` })).page.total, 0);
    assert.equal((await request({ route_query: tag, start_date: '2026-09-23' })).page.total, 1);
    assert.equal((await request({ route_query: tag, end_date: '2026-09-21' })).page.total, 1);
    assert.equal((await request({ route_query: tag, start_date: '2024-02-29', end_date: '2024-02-29' })).status, 200);
    for (const invalid of [
      { start_date: '2026-02-29' }, { end_date: '2026-09-31' }, { start_date: '2026-9-22' },
      { start_date: '2026-09-23', end_date: '2026-09-22' }, { has_events: 'yes' },
      { session_status: 'UNKNOWN' }, { operator_name: '가'.repeat(51) },
    ]) {
      const response = await request(invalid);
      assert.equal(response.status, 422);
      assert.equal(response.error.code, 'VALIDATION_ERROR');
    }
  } finally {
    try {
      await prisma.anomaly_events.deleteMany({ where: { session_id: { in: ids } } });
      await prisma.patrol_sessions.deleteMany({ where: { session_id: { in: ids } } });
      await prisma.patrol_routes.deleteMany({ where: { route_id: { in: [route, otherRoute] } } });
      await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicle } });
      await prisma.operators.deleteMany({ where: { operator_id: { in: [operator, formerOperator] } } });
    } finally {
      server.closeAllConnections();
      await new Promise<void>(resolve => server.close(() => resolve()));
    }
  }
});

test('route data migration preserves identifiers and is repeatable', async () => {
  const script = readFileSync('db/migrations/20260922_patrol_route_names.sql', 'utf8');
  const update = script.slice(script.indexOf('UPDATE patrol_routes'), script.indexOf('\nCOMMIT;')).trim();
  try {
    await prisma.$transaction(async tx => {
      // A connection-local table shadows production tables; nothing escapes this transaction.
      await tx.$executeRawUnsafe('CREATE TEMP TABLE patrol_routes (LIKE public.patrol_routes INCLUDING DEFAULTS) ON COMMIT DROP');
      const names = ['상암 안전 순찰로', '강남 도심 순찰로', '종로 도심 순찰로', '서부권 생활안전로', '동북권 순찰로'];
      for (const letter of ['A', 'B', 'C', 'D', 'E', 'F']) {
        await tx.$executeRaw`INSERT INTO pg_temp.patrol_routes (route_code, route_name, scenario_id, is_active)
          VALUES (${`ROUTE_${letter}`}, ${`${letter} 루트`}, 'keep-scenario', false)`;
      }
      const before = await tx.$queryRaw<any[]>`SELECT * FROM pg_temp.patrol_routes ORDER BY route_code`;
      assert.equal(await tx.$executeRawUnsafe(update), 5);
      const after = await tx.$queryRaw<any[]>`SELECT * FROM pg_temp.patrol_routes ORDER BY route_code`;
      after.forEach((row, index) => assert.deepEqual(row, { ...before[index], route_name: names[index] ?? 'F 루트' }));
      assert.equal(await tx.$executeRawUnsafe(update), 0);
      await tx.$executeRaw`UPDATE pg_temp.patrol_routes SET route_name = '사용자 지정 경로' WHERE route_code = 'ROUTE_A'`;
      assert.equal(await tx.$executeRawUnsafe(update), 0);
    });
  } finally {
    await prisma.$disconnect();
  }
});
