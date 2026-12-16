import { beforeEach, describe, expect, it, vi } from 'vitest'
import { flushPromises, mount } from '@vue/test-utils'
import { createPinia, setActivePinia } from 'pinia'
import PatrolHistoryView from '@/views/PatrolHistoryView.vue'
import { getAnomalyEvent } from '@/services/anomaly'
import { getPatrolSessionDetail, getPatrolSessionHistory } from '@/services/patrol'
import { useAuthStore } from '@/stores/auth'

const push = vi.fn()
const replace = vi.fn()

vi.mock('vue-router', () => ({
  useRouter: () => ({ push, replace }),
}))
vi.mock('@/services/patrol', () => ({
  getPatrolSessionHistory: vi.fn<() => unknown>(),
  getPatrolSessionDetail: vi.fn<() => unknown>(),
}))
vi.mock('@/services/anomaly', () => ({
  getAnomalyEvent: vi.fn<() => unknown>(),
}))

const historyItem = {
  session_id: 'session-1',
  patrol_vehicle_id: 'vehicle-1',
  route_id: 'route-1',
  operator_id: 'operator-1',
  session_status: 'COMPLETED' as const,
  route_code: 'R-A01',
  route_name: '도심 중앙 순찰로',
  started_at: '2026-09-17T09:00:00+09:00',
  ended_at: '2026-09-17T09:42:00+09:00',
  vehicle_code: 'PV-001',
  vehicle_name: 'Eagle One',
  event_count: 1,
}

const detail = {
  session: historyItem,
  events: [
    {
      event_id: 'event-1',
      session_id: 'session-1',
      track_id: 'TRACK-17',
      confirmed_score: 82,
      confirmed_at: '2026-09-17T09:08:00+09:00',
      operator_decision: 'DISPATCH',
      outcome: 'HANDED_OVER',
      closed_at: '2026-09-17T09:18:00+09:00',
    },
  ],
  commands: [
    {
      command_id: 'command-1',
      session_id: 'session-1',
      command_type: 'START_PATROL',
      command_status: 'COMPLETED',
      requested_at: '2026-09-17T09:00:00+09:00',
    },
    {
      command_id: 'command-2',
      session_id: 'session-1',
      command_type: 'RETURN_TO_PATROL',
      command_status: 'COMPLETED',
      requested_at: '2026-09-17T09:18:00+09:00',
    },
  ],
}

function renderView() {
  const pinia = createPinia()
  setActivePinia(pinia)
  useAuthStore().operator = {
    operator_id: 'operator-1',
    operator_name: '김관제',
    organization_name: 'Eagle Eye',
  }
  return mount(PatrolHistoryView, { global: { plugins: [pinia] } })
}

describe('순찰 기록 화면', () => {
  beforeEach(() => {
    vi.clearAllMocks()
    vi.mocked(getPatrolSessionHistory).mockResolvedValue({
      items: [historyItem],
      page: 0,
      size: 6,
      total: 1,
    })
    vi.mocked(getPatrolSessionDetail).mockResolvedValue(detail)
    vi.mocked(getAnomalyEvent).mockResolvedValue({
      event_id: 'event-1',
      session_id: 'session-1',
      track_id: 'TRACK-17',
      confirmed_score: 82,
      confirmed_at: '2026-09-17T09:08:00+09:00',
      operator_decision: 'DISPATCH',
      outcome: 'HANDED_OVER',
      closed_at: '2026-09-17T09:18:00+09:00',
      confirmation_evidence: {
        summary: {
          threshold: 65,
          window_sec: 180,
          above_ratio: 0.79,
          primary_reason: '차선 내 좌우 흔들림',
        },
        timeline: [],
      },
    })
  })

  it('순찰일지 목록과 선택 세션 상세를 표시한다', async () => {
    const wrapper = renderView()
    await flushPromises()

    expect(wrapper.find('.session-row').text()).toContain(
      '2026-09-17_09-00_도심 중앙 순찰로_순찰기록',
    )
    expect(wrapper.find('.session-row').text()).toContain('완료')
    expect(wrapper.find('.session-row').text()).toContain('1건')
    expect(wrapper.find('.session-row').text()).toContain('김관제')
    expect(wrapper.find('.session-row').text()).not.toContain('Eagle One')
    expect(wrapper.find('.detail-panel').exists()).toBe(false)
    await wrapper.find('.session-row').trigger('click')
    await flushPromises()
    expect(wrapper.find('.detail-panel').text()).toContain('김관제')
    expect(wrapper.find('.detail-panel').text()).toContain('TRACK-17')
    expect(wrapper.find('.detail-panel').text()).toContain('현장 인계')
    expect(wrapper.find('.command-list').text()).toContain('순찰 시작')
    expect(wrapper.find('.command-list').text()).toContain('순찰 복귀')
  })

  it('검색어와 이상 알림 조건으로 기록 목록을 필터링한다', async () => {
    const wrapper = renderView()
    await flushPromises()

    await wrapper.find('input[type="search"]').setValue('일치하지 않는 기록')
    expect(wrapper.find('.session-row').exists()).toBe(false)
    expect(wrapper.find('.filter-empty').text()).toContain('조건에 맞는 순찰 기록이 없습니다')

    await wrapper.find('input[type="search"]').setValue('2026-09-17_09-00')
    expect(wrapper.find('.session-row').text()).toContain('도심 중앙 순찰로_순찰기록')

    await wrapper.find('input[type="search"]').setValue('session-1')
    expect(wrapper.find('.session-id').attributes('title')).toBe('원본 ID: session-1')
  })

  it('다른 계정의 순찰 기록도 서버가 제공한 담당자 이름으로 표시한다', async () => {
    const otherHistoryItem = { ...historyItem, operator_id: 'operator-2', operator_name: '이관제' }
    vi.mocked(getPatrolSessionHistory).mockResolvedValue({
      items: [otherHistoryItem], page: 0, size: 10, total: 1,
    })
    vi.mocked(getPatrolSessionDetail).mockResolvedValue({
      ...detail, session: otherHistoryItem,
    })
    const wrapper = renderView()
    await flushPromises()
    expect(wrapper.find('.session-row').text()).toContain('이관제')
    expect(wrapper.find('.session-row').text()).not.toContain('ID operator')
    await wrapper.find('.session-row').trigger('click')
    await flushPromises()
    expect(wrapper.find('.detail-panel').text()).toContain('이관제')
  })

  it('사건 선택 시 기록 화면 내부에 사건 상세를 표시한다', async () => {
    const wrapper = renderView()
    await flushPromises()
    await wrapper.find('.session-row').trigger('click')
    await flushPromises()
    await wrapper.find('.event-row').trigger('click')
    await flushPromises()

    expect(getAnomalyEvent).toHaveBeenCalledWith('event-1', false)
    expect(push).not.toHaveBeenCalled()
    expect(wrapper.find('.event-detail-head').text()).toContain('TRACK-17')
    expect(wrapper.find('.event-evidence').text()).toContain('차선 내 좌우 흔들림')
    await wrapper.find('.event-detail-head button').trigger('click')
    expect(wrapper.find('.event-detail-head').exists()).toBe(false)
    expect(wrapper.find('.detail-head').text()).toContain('도심 중앙 순찰로')
  })

  it('기록이 없으면 빈 상태를 표시한다', async () => {
    vi.mocked(getPatrolSessionHistory).mockResolvedValue({
      items: [],
      page: 0,
      size: 6,
      total: 0,
    })
    const wrapper = renderView()
    await flushPromises()

    expect(wrapper.find('.state-card').text()).toContain('기록 없음')
    expect(wrapper.find('.state-card').text()).toContain('완료된 순찰 없음')
  })
})
