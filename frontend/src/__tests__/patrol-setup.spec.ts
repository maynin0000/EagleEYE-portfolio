import { beforeEach, describe, expect, it, vi } from 'vitest'
import { flushPromises, mount } from '@vue/test-utils'
import { createPinia, setActivePinia } from 'pinia'
import PatrolSetupView from '@/views/PatrolSetupView.vue'
import MGeoMapCanvas from '@/components/MGeoMapCanvas.vue'
import { getPatrolRoutes, getPatrolVehicles, startPatrol } from '@/services/patrol'
import { useAuthStore } from '@/stores/auth'

const push = vi.fn<(to: unknown) => void>()
const replace = vi.fn<(to: unknown) => void>()

vi.mock('vue-router', () => ({ useRouter: () => ({ push, replace }) }))
vi.mock('@/services/patrol', () => ({
  getPatrolRoutes: vi.fn<() => unknown>(),
  getPatrolVehicles: vi.fn<() => unknown>(),
  startPatrol: vi.fn<() => unknown>(),
}))

const routes = [
  { route_id: 'route-1', route_code: 'R-01', route_name: '중앙 순찰로' },
  { route_id: 'route-2', route_code: 'R-02', route_name: '외곽 순찰로' },
]
const vehicles = [
  {
    patrol_vehicle_id: 'vehicle-1',
    vehicle_code: 'PV-001',
    vehicle_name: 'Eagle One',
    vehicle_model: 'IONIQ 5',
    operating_status: 'STANDBY',
    status_changed_at: '2026-09-16T10:00:00+09:00',
    connection_status: 'ONLINE' as const,
    last_heartbeat_at: '2026-09-16T10:00:00+09:00',
    active_session_id: null,
    stream_url: null,
  },
  {
    patrol_vehicle_id: 'vehicle-2',
    vehicle_code: 'PV-002',
    vehicle_name: 'Eagle Two',
    vehicle_model: 'NEXO',
    operating_status: 'OFFLINE',
    status_changed_at: '2026-09-16T10:00:00+09:00',
    connection_status: 'OFFLINE' as const,
    last_heartbeat_at: null,
    active_session_id: null,
    stream_url: null,
  },
  {
    patrol_vehicle_id: 'vehicle-3',
    vehicle_code: 'PV-003',
    vehicle_name: 'Eagle Three',
    vehicle_model: 'GV70',
    operating_status: 'IDLE',
    status_changed_at: '2026-09-16T10:00:00+09:00',
    connection_status: 'OFFLINE' as const,
    last_heartbeat_at: '2026-09-16T10:00:00+09:00',
    active_session_id: null,
    stream_url: null,
  },
]

function renderView() {
  const pinia = createPinia()
  setActivePinia(pinia)
  useAuthStore().operator = {
    operator_id: 'operator-1',
    operator_name: '김관제',
    organization_name: null,
  }
  return mount(PatrolSetupView, { global: { plugins: [pinia] } })
}

describe('순찰 설정 화면', () => {
  beforeEach(() => {
    vi.clearAllMocks()
    vi.mocked(getPatrolRoutes).mockResolvedValue(routes)
    vi.mocked(getPatrolVehicles).mockResolvedValue(vehicles)
  })

  it('루트와 차량 목록 및 연결 상태를 표시한다', async () => {
    const wrapper = renderView()
    await flushPromises()
    expect(wrapper.text()).toContain('중앙 순찰로')
    expect(wrapper.text()).toContain('Eagle One')
    expect(wrapper.text()).toContain('PV-001')
    expect(wrapper.text()).toContain('IONIQ 5')
    expect(wrapper.find('[aria-label="차량 상태: 양호"]').exists()).toBe(true)
    expect(wrapper.find('[aria-label="차량 상태: 연결 대기"]').exists()).toBe(true)
    expect(wrapper.find('[aria-label="차량 상태: 연결 끊김"]').exists()).toBe(true)
    expect(wrapper.findAll('.vehicle-card em')[1]!.classes()).toContain('pending')
  })

  it('루트를 선택하기 전에는 차량을 선택할 수 없다', async () => {
    const wrapper = renderView()
    await flushPromises()
    expect(wrapper.findAll('.steps li')[0]!.classes()).toContain('active')
    expect(wrapper.findAll('.vehicle-card')[0]!.attributes('disabled')).toBeDefined()
    expect(wrapper.find('.vehicle-panel').classes()).toContain('locked')
    expect(wrapper.find('.summary-panel').classes()).toContain('locked')
  })

  it('연결 대기 차량은 선택할 수 있지만 순찰을 시작할 수 없다', async () => {
    const wrapper = renderView()
    await flushPromises()
    await wrapper.findAll('.route-card')[0]!.trigger('click')
    expect(wrapper.findAll('.steps li')[0]!.classes()).toContain('done')
    expect(wrapper.findAll('.steps li')[1]!.classes()).toContain('active')
    expect(wrapper.findAll('.vehicle-card')[0]!.attributes('disabled')).toBeUndefined()
    expect(wrapper.findAll('.vehicle-card')[1]!.attributes('disabled')).toBeUndefined()
    expect(wrapper.findAll('.vehicle-card')[2]!.attributes('disabled')).toBeDefined()
    await wrapper.findAll('.vehicle-card')[1]!.trigger('click')
    expect(wrapper.find('.summary-panel').text()).toContain('Eagle Two')
    expect(wrapper.find('.start-button').attributes('disabled')).toBeDefined()
    await wrapper.find('.start-button').trigger('click')
    expect(startPatrol).not.toHaveBeenCalled()
  })

  it('경로 선택 시 예상 정보와 같은 지도 좌표만 미리보기에 전달한다', async () => {
    const points: [number, number][] = [[10, 20], [30, 40]]
    vi.mocked(getPatrolRoutes).mockResolvedValue([
      { ...routes[0]!, estimated_duration_minutes: 90, estimated_distance_meters: 42000, patrol_areas: ['상암', '마포'], preview_map_name: 'R_KR_PR_Sangam_NoBuildings', preview_points: points },
      { ...routes[1]!, estimated_duration_minutes: 25, estimated_distance_meters: 5100, patrol_areas: ['강남'], preview_map_name: 'R_KR_PG_K-City', preview_points: points },
    ])
    const wrapper = renderView()
    await flushPromises()
    await wrapper.findAll('.route-card')[0]!.trigger('click')
    expect(wrapper.find('.summary-panel').text()).toContain('약 1시간 30분')
    expect(wrapper.find('.summary-panel').text()).toContain('약 42 km')
    expect(wrapper.find('.summary-panel').text()).toContain('상암 · 마포')
    expect(wrapper.findComponent(MGeoMapCanvas).props('routePoints')).toEqual(points)
    await wrapper.findAll('.route-card')[1]!.trigger('click')
    expect(wrapper.findComponent(MGeoMapCanvas).props('routePoints')).toEqual([])
    expect(wrapper.find('.preview-unavailable').exists()).toBe(true)
  })

  it('선택 정보로 순찰을 시작하고 현황 화면으로 이동한다', async () => {
    vi.mocked(startPatrol).mockResolvedValue({
      session: {
        session_id: 'session-1',
        patrol_vehicle_id: 'vehicle-1',
        route_id: 'route-1',
        operator_id: 'operator-1',
        session_status: 'CREATED',
        route_code: 'R-01',
        route_name: '중앙 순찰로',
        started_at: null,
      },
      command: { command_id: 'command-1', command_status: 'PENDING' },
    })
    const wrapper = renderView()
    await flushPromises()
    await wrapper.findAll('.route-card')[0]!.trigger('click')
    await wrapper.findAll('.vehicle-card')[0]!.trigger('click')
    expect(wrapper.findAll('.steps li')[1]!.classes()).toContain('done')
    expect(wrapper.findAll('.steps li')[2]!.classes()).toContain('active')
    expect(wrapper.find('.summary-panel').text()).toContain('Eagle One')
    expect(wrapper.find('.summary-panel').text()).not.toContain('IONIQ 5, 양호')
    await wrapper.find('.start-button').trigger('click')
    expect(wrapper.findAll('.steps li')[2]!.classes()).toContain('active')
    await flushPromises()
    expect(startPatrol).toHaveBeenCalledWith('vehicle-1', 'route-1', false)
    expect(replace).toHaveBeenCalledWith({ name: 'workspace', query: { view: 'monitoring' } })
  })
})
