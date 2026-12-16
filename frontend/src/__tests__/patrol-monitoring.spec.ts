import { beforeEach, describe, expect, it, vi } from 'vitest'
import { flushPromises, mount } from '@vue/test-utils'
import { createPinia, setActivePinia } from 'pinia'
import PatrolMonitoringView from '@/views/PatrolMonitoringView.vue'
import { decideAnomalyEvent, getAnomalyEvent } from '@/services/anomaly'
import { getActivePatrol, stopPatrol } from '@/services/patrol'
import { connectMonitoring } from '@/services/monitoring'
import { useAuthStore } from '@/stores/auth'

const push = vi.fn<(to: unknown) => void>()
const replace = vi.fn<(to: unknown) => void>()
const disconnect = vi.fn<() => void>()
const routeState = vi.hoisted(() => ({ query: {}, params: {} as Record<string, string> }))

vi.mock('vue-router', () => ({
  useRoute: () => routeState,
  useRouter: () => ({ push, replace }),
}))
vi.mock('@/services/anomaly', () => ({
  getAnomalyEvent: vi.fn<() => unknown>(),
  decideAnomalyEvent: vi.fn<() => unknown>(),
  completeAnomalyHandover: vi.fn<() => unknown>(),
}))
vi.mock('@/services/patrol', () => ({
  getActivePatrol: vi.fn<() => unknown>(),
  stopPatrol: vi.fn<() => unknown>(),
}))
vi.mock('@/services/monitoring', () => ({
  connectMonitoring: vi.fn<() => unknown>(),
}))

const activePatrol = {
  session: {
    session_id: 'session-1',
    patrol_vehicle_id: 'vehicle-1',
    route_id: 'route-1',
    operator_id: 'operator-1',
    session_status: 'RUNNING' as const,
    route_code: 'R-A01',
    route_name: '도심 중앙 순찰로',
    started_at: '2026-09-16T15:00:00+09:00',
  },
  vehicle: {
    patrol_vehicle_id: 'vehicle-1',
    vehicle_code: 'PV-001',
    vehicle_name: 'Eagle One',
    vehicle_model: 'IONIQ 5',
    connection_status: 'ONLINE' as const,
    operating_status: 'PATROLLING',
    stream_url: null,
  },
  open_events: [],
  pending_commands: [],
}

function renderView() {
  const pinia = createPinia()
  setActivePinia(pinia)
  useAuthStore().operator = {
    operator_id: 'operator-1',
    operator_name: '김관제',
    organization_name: null,
  }
  return mount(PatrolMonitoringView, { global: { plugins: [pinia] } })
}

describe('순찰 현황 화면', () => {
  beforeEach(() => {
    vi.clearAllMocks()
    routeState.params = {}
    vi.mocked(getActivePatrol).mockResolvedValue(activePatrol)
    vi.mocked(connectMonitoring).mockReturnValue({
      on: vi.fn(),
      disconnect,
    } as unknown as ReturnType<typeof connectMonitoring>)
  })

  it('선택 사건의 근거와 현재 처리 상태를 우측 패널에 표시한다', async () => {
    routeState.params = { eventId: 'event-1' }
    vi.mocked(getAnomalyEvent).mockResolvedValue({
      event_id: 'event-1',
      session_id: 'session-1',
      track_id: 'TRACK-17',
      confirmed_score: 82,
      confirmed_at: '2026-09-17T09:08:00+09:00',
      operator_decision: null,
      outcome: null,
      closed_at: null,
      confirmation_evidence: {
        summary: {
          threshold: 65,
          window_sec: 180,
          above_ratio: 0.79,
          primary_reason: '차선 내 좌우 흔들림',
        },
        timeline: [
          { t: 0, score: 42 },
          { t: 180, score: 82 },
        ],
      },
    })

    const wrapper = renderView()
    await flushPromises()

    expect(wrapper.find('.event-detail').text()).toContain('TRACK-17')
    expect(wrapper.find('.event-detail').text()).toContain('차선 내 좌우 흔들림')
    expect(wrapper.find('.event-detail').text()).toContain('79%')
    expect(wrapper.find('.event-detail').text()).toContain('9월 17일 09시 08분')
    expect(wrapper.find('.event-detail').text()).not.toContain('판단 대기')
    expect(wrapper.find('.event-actions').text()).toContain('출동 결정')
  })

  it('출동 결정 후 인계 완료 동작만 활성화한다', async () => {
    routeState.params = { eventId: 'event-1' }
    const event = {
      event_id: 'event-1',
      session_id: 'session-1',
      track_id: 'TRACK-17',
      confirmed_score: 82,
      confirmed_at: '2026-09-17T09:08:00+09:00',
      operator_decision: null,
      outcome: null,
      closed_at: null,
      confirmation_evidence: { timeline: [] },
    }
    vi.mocked(getAnomalyEvent).mockResolvedValue(event)
    vi.mocked(decideAnomalyEvent).mockResolvedValue({
      event: { ...event, operator_decision: 'DISPATCH' },
      command: null,
    })

    const wrapper = renderView()
    await flushPromises()
    await wrapper.find('.event-actions .dispatch').trigger('click')
    await flushPromises()

    expect(decideAnomalyEvent).toHaveBeenCalledWith('event-1', 'DISPATCH', false)
    expect(wrapper.find('.event-actions .handover').exists()).toBe(true)
    expect(wrapper.find('.event-actions .dispatch').exists()).toBe(false)
  })

  it('활성 순찰과 우측 주변 차량 정보를 표시한다', async () => {
    const wrapper = renderView()
    await flushPromises()
    expect(wrapper.text()).toContain('도심 중앙 순찰로')
    expect(wrapper.text()).toContain('주변 차량 정보')
    expect(wrapper.find('.route-map').text()).not.toContain('TRACK-')
  })

  it('실시간 위험도 목록을 우측 패널에 읽기 전용으로 표시한다', async () => {
    let messageHandler: ((message: unknown) => void) | undefined
    vi.mocked(connectMonitoring).mockImplementation((handler) => {
      messageHandler = handler as (message: unknown) => void
      return { on: vi.fn(), disconnect } as unknown as ReturnType<typeof connectMonitoring>
    })
    const wrapper = renderView()
    await flushPromises()
    messageHandler?.({
      type: 'target.risk_updated',
      message_id: 'message-1',
      sent_at: new Date().toISOString(),
      data: {
        vehicle_code: 'PV-001',
        targets: [
          {
            track_id: 'TRACK-17',
            risk_score: 82,
            risk_level: 'HIGH',
            behavior: '차선 내 좌우 흔들림',
            speed_kph: 68,
            bbox: [420, 205, 164, 116],
          },
        ],
      },
    })
    await wrapper.vm.$nextTick()
    const targetCard = wrapper.find('.target-card')
    expect(targetCard.text()).toContain('TRACK-17')
    expect(targetCard.element.tagName).toBe('DIV')
    expect(targetCard.find('.risk-score').text()).toBe('82')
    expect(wrapper.find('.bbox').classes()).not.toContain('selected')
  })

  it('새 이상 주행 사건을 한 번만 알리고 닫은 뒤 열린 사건으로 유지한다', async () => {
    let messageHandler: ((message: unknown) => void) | undefined
    vi.mocked(connectMonitoring).mockImplementation((handler) => {
      messageHandler = handler as (message: unknown) => void
      return { on: vi.fn(), disconnect } as unknown as ReturnType<typeof connectMonitoring>
    })
    const wrapper = renderView()
    await flushPromises()
    messageHandler?.({
      type: 'target.risk_updated',
      message_id: 'target-message',
      sent_at: new Date().toISOString(),
      data: {
        vehicle_code: 'PV-001',
        targets: [
          {
            track_id: 'TRACK-17',
            risk_score: 82,
            risk_level: 'HIGH',
            behavior: '차선 내 좌우 흔들림',
            speed_kph: 68,
          },
        ],
      },
    })
    const anomalyMessage = {
      type: 'anomaly.confirmed',
      message_id: 'anomaly-message',
      sent_at: new Date().toISOString(),
      data: {
        event_id: 'event-1',
        session_id: 'session-1',
        track_id: 'TRACK-17',
        confirmed_score: 82,
        confirmed_at: '2026-09-16T17:00:00+09:00',
        closed_at: null,
      },
    }
    messageHandler?.(anomalyMessage)
    messageHandler?.({ ...anomalyMessage, message_id: 'duplicate-message' })
    await wrapper.vm.$nextTick()

    expect(wrapper.findAll('.anomaly-alert')).toHaveLength(1)
    expect(wrapper.find('.anomaly-alert').text()).toContain('음주 의심 차량 발견')
    expect(wrapper.find('.anomaly-alert').text()).toContain('TRACK-17')
    expect(wrapper.find('.anomaly-alert').text()).not.toContain('차선 내 좌우 흔들림')
    await wrapper.find('.close-button').trigger('click')
    expect(wrapper.find('.anomaly-alert').exists()).toBe(false)
    expect(wrapper.find('.open-event-strip').text()).toContain('TRACK-17')
    await wrapper.find('.open-event-strip').trigger('click')
    expect(push).toHaveBeenCalledWith({
      name: 'anomaly-event-detail',
      params: { eventId: 'event-1' },
    })
  })

  it('정상 종료 요청 후 작업 선택 화면으로 이동한다', async () => {
    vi.mocked(stopPatrol).mockResolvedValue({ session: activePatrol.session, command: null })
    const wrapper = renderView()
    await flushPromises()
    await wrapper.find('.stop-button').trigger('click')
    await wrapper.find('.dialog-actions .normal').trigger('click')
    await flushPromises()
    expect(stopPatrol).toHaveBeenCalledWith('session-1', false, false)
    expect(replace).toHaveBeenCalledWith({ name: 'workspace' })
  })
})


it('카메라 차량별 속도와 준비된 점수를 표시하고 미측정값을 구분한다', async () => {
  vi.mocked(getActivePatrol).mockResolvedValue(activePatrol)
  let receive: ((message: unknown) => void) | undefined
  vi.mocked(connectMonitoring).mockImplementation((handler) => {
    receive = handler as (message: unknown) => void
    return { on: vi.fn(), disconnect } as unknown as ReturnType<typeof connectMonitoring>
  })
  const wrapper = renderView()
  await flushPromises()
  receive?.({ type: 'target.risk_updated', data: { vehicle_code: 'PV-001', targets: [
    { track_id: 'CAM-1', speed_kph: 36, risk_score: 12, risk_level: 'LOW', behavior: '룰 기반 위험도 (영상·센서 위치 매칭)' },
    { track_id: 'CAM-2', speed_kph: 0, risk_score: 0, risk_level: 'LOW', behavior: '룰 기반 위험도 (영상·센서 위치 매칭)' },
    { track_id: 'CAM-3', speed_kph: null, risk_score: 0, risk_level: 'LOW', behavior: '카메라 추적' },
  ] } })
  await wrapper.vm.$nextTick()
  const cards = wrapper.findAll('.target-card')
  expect(cards).toHaveLength(3)
  const card = (id: string) => cards.find(c => c.text().includes(id))!
  expect(card('CAM-1').text()).toContain('36.0 km/h')
  expect(card('CAM-1').find('.risk-score').text()).toBe('12')
  expect(card('CAM-2').text()).toContain('0.0 km/h')
  expect(card('CAM-2').find('.risk-score').text()).toBe('0')
  expect(card('CAM-3').text()).toContain('속도 측정 대기')
  expect(card('CAM-3').text()).toContain('점수 분석 대기')
  expect(card('CAM-3').find('.risk-score').exists()).toBe(false)
  wrapper.unmount()
})
