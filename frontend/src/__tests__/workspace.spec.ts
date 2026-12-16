import { beforeEach, describe, expect, it, vi } from 'vitest'
import { flushPromises, mount } from '@vue/test-utils'
import { createPinia, setActivePinia } from 'pinia'
import WorkspaceView from '@/views/WorkspaceView.vue'
import { getActivePatrol, getVehicleCommand, stopPatrol } from '@/services/patrol'
import { connectMonitoring } from '@/services/monitoring'
import { useAuthStore } from '@/stores/auth'

const push = vi.fn()
const replace = vi.fn()

vi.mock('vue-router', () => ({ useRouter: () => ({ push, replace }) }))
vi.mock('@/services/patrol', () => ({ getActivePatrol: vi.fn(), getVehicleCommand: vi.fn(), stopPatrol: vi.fn() }))
vi.mock('@/services/monitoring', () => ({
  connectMonitoring: vi.fn(() => ({ disconnect: vi.fn() })),
}))

const mockedGetActivePatrol = vi.mocked(getActivePatrol)
const mockedStopPatrol = vi.mocked(stopPatrol)
const mockedGetVehicleCommand = vi.mocked(getVehicleCommand)

function renderWorkspace() {
  const pinia = createPinia()
  setActivePinia(pinia)
  const auth = useAuthStore()
  auth.operator = {
    operator_id: 'operator-1',
    operator_name: '김관제',
    organization_name: 'Eagle Eye',
  }
  return mount(WorkspaceView, {
    global: {
      plugins: [pinia],
      stubs: {
        MGeoMapCanvas: {
          name: 'MGeoMapCanvas',
          props: ['x', 'y', 'headingRad', 'routePoints', 'initialZoom'],
          template: '<div class="map-stub" />',
        },
      },
    },
  })
}

describe('메인 대시보드', () => {
  beforeEach(() => {
    vi.clearAllMocks()
    mockedGetActivePatrol.mockResolvedValue(null)
  })

  it('활성 순찰이 없을 때 대기 화면과 주요 메뉴를 표시한다', async () => {
    const wrapper = renderWorkspace()
    await flushPromises()
    expect(wrapper.text()).toContain('현재 진행 중인 순찰이 없습니다.')
    expect(wrapper.text()).toContain('메인 대시보드')
    expect(wrapper.text()).toContain('순찰 관제')
    expect(wrapper.text()).toContain('순찰 기록')
    expect(wrapper.find('.primary-action').text()).toContain('순찰 시작하기')
  })

  it('활성 순찰이 없으면 시작 버튼과 관제 메뉴 모두 설정 화면으로 이동한다', async () => {
    const wrapper = renderWorkspace()
    await flushPromises()
    await wrapper.find('.primary-action').trigger('click')
    expect(push).toHaveBeenCalledWith({ name: 'patrol-setup' })

    push.mockClear()
    await wrapper.find('.nav-item.status').trigger('click')
    expect(push).toHaveBeenCalledWith({ name: 'patrol-setup' })
  })

  it('활성 순찰이 있으면 현황 보기 안내를 표시하고 버튼을 누르면 관제 화면을 연다', async () => {
    mockedGetActivePatrol.mockResolvedValue({
      session: {
        session_id: 'session-1', patrol_vehicle_id: 'vehicle-1', route_id: 'route-1',
        operator_id: 'operator-1', session_status: 'RUNNING', route_code: 'R-01',
        route_name: '상암 DMC 순찰로', started_at: '2026-09-16T10:00:00+09:00',
      },
      vehicle: {
        patrol_vehicle_id: 'vehicle-1', vehicle_code: 'PV-01', vehicle_name: 'Eagle One',
        connection_status: 'ONLINE', stream_url: '/streams/vehicle-1.mp4',
      },
      open_events: [],
      pending_commands: [],
    })
    const wrapper = renderWorkspace()
    await flushPromises()
    expect(wrapper.text()).toContain('현재 순찰이 진행 중입니다.')
    expect(wrapper.find('.primary-action').text()).toContain('현황 보기')
    expect(wrapper.text()).not.toContain('주변 차량 정보')
    expect(wrapper.text()).toContain('상암 DMC 순찰로')
    expect(wrapper.text()).toContain('Eagle One')
    expect(wrapper.find('video').exists()).toBe(true)
    await wrapper.find('.primary-action').trigger('click')
    expect(wrapper.text()).toContain('주변 차량 정보')
    expect(wrapper.find('.primary-action').exists()).toBe(false)
    await wrapper.find('.nav-item').trigger('click')
    expect(wrapper.find('.primary-action').text()).toContain('현황 보기')
    await wrapper.find('.nav-item.status').trigger('click')
    expect(push).toHaveBeenCalledWith({ name: 'patrol-setup' })
  })

  it('각 차량의 속도와 실제 AI 0점을 표시하고 미수신 점수는 대기로 표시한다', async () => {
    mockedGetActivePatrol.mockResolvedValue({
      session: { session_id: 'session-1', patrol_vehicle_id: 'vehicle-1', route_id: 'route-1', operator_id: 'operator-1', session_status: 'RUNNING', route_code: 'R-01', route_name: '상암 DMC', started_at: '2026-09-16T10:00:00+09:00' },
      vehicle: { patrol_vehicle_id: 'vehicle-1', vehicle_code: 'PV-01', vehicle_name: 'Eagle One', connection_status: 'ONLINE' },
      open_events: [], pending_commands: [],
    })
    const wrapper = renderWorkspace()
    await flushPromises()
    await wrapper.find('.primary-action').trigger('click')
    const onMessage = vi.mocked(connectMonitoring).mock.calls[0]?.[0]
    onMessage?.({ type: 'target.risk_updated', message_id: 'targets-1', sent_at: new Date().toISOString(), data: { vehicle_code: 'PV-01', targets: [
      { track_id: 'CAM-1', speed_kph: 54, risk_score: 78, risk_level: 'HIGH', behavior: 'AI 이상주행 점수' },
      { track_id: 'CAM-2', speed_kph: 0, risk_score: 0, risk_level: 'LOW', behavior: 'AI 이상주행 점수' },
      { track_id: 'CAM-3', speed_kph: null, risk_score: 0, risk_level: 'LOW', behavior: 'AI 점수 미수신 / 센서 분석 대기' },
    ] } })
    await wrapper.vm.$nextTick()
    const rows = wrapper.findAll('.nearby-list > div')
    expect(rows).toHaveLength(3)
    expect(rows[0]!.text()).toContain('54.0 km/h')
    expect(rows[0]!.find('b').text()).toBe('78')
    expect(rows[1]!.text()).toContain('0.0 km/h')
    expect(rows[1]!.find('b').text()).toBe('0')
    expect(rows[2]!.text()).toContain('속도 측정 대기')
    expect(rows[2]!.text()).toContain('AI 점수 대기')
    expect(rows[2]!.find('b').text()).toBe('—')
    wrapper.unmount()
  })

  it('좌측 메뉴에서 순찰 기록으로 이동한다', async () => {
    const wrapper = renderWorkspace()
    await flushPromises()
    await wrapper.find('.nav-history').trigger('click')
    expect(push).toHaveBeenCalledWith({ name: 'patrol-history' })
  })

  it('차량 연결 변경 이벤트에 따라 실제 상태 문구를 갱신한다', async () => {
    mockedGetActivePatrol.mockResolvedValue({
      session: { session_id: 'session-1', patrol_vehicle_id: 'vehicle-1', route_id: 'route-1', operator_id: 'operator-1', session_status: 'RUNNING', route_code: 'R-01', route_name: '상암 DMC', started_at: '2026-09-16T10:00:00+09:00' },
      vehicle: { patrol_vehicle_id: 'vehicle-1', vehicle_code: 'PV-01', vehicle_name: 'Eagle One', connection_status: 'ONLINE' },
      open_events: [], pending_commands: [],
    })
    const wrapper = renderWorkspace()
    await flushPromises()
    await wrapper.find('.primary-action').trigger('click')
    expect(wrapper.text()).toContain('정상 연결')
    const onMessage = vi.mocked(connectMonitoring).mock.calls[0]?.[0]
    onMessage?.({ type: 'vehicle.connection_changed', message_id: '1', sent_at: new Date().toISOString(), data: { vehicle_code: 'PV-01', connection_status: 'OFFLINE', last_heartbeat_at: null } })
    await wrapper.vm.$nextTick()
    expect(wrapper.text()).toContain('연결 끊김')
  })

  it('차량 텔레메트리 좌표를 두 지도에 모두 넘기고 상태 변경에도 위치를 유지한다', async () => {
    mockedGetActivePatrol.mockResolvedValue({
      session: { session_id: 'session-1', patrol_vehicle_id: 'vehicle-1', route_id: 'route-1', operator_id: 'operator-1', session_status: 'RUNNING', route_code: 'R-01', route_name: '상암 DMC', started_at: '2026-09-16T10:00:00+09:00' },
      vehicle: { patrol_vehicle_id: 'vehicle-1', vehicle_code: 'PV-01', vehicle_name: 'Eagle One', connection_status: 'ONLINE' },
      open_events: [], pending_commands: [],
    })
    const wrapper = renderWorkspace()
    await flushPromises()
    const onMessage = vi.mocked(connectMonitoring).mock.calls[0]?.[0]
    const mapProps = () => wrapper.findComponent({ name: 'MGeoMapCanvas' }).props()

    expect(mapProps().x).toBeUndefined()
    onMessage?.({ type: 'vehicle.telemetry', message_id: '1', sent_at: new Date().toISOString(), data: { vehicle_code: 'PV-01', operating_status: 'PATROLLING', target_track_id: null, speed_kph: 30, x: 533.6, y: -34.3, heading_rad: 1.2 } })
    await wrapper.vm.$nextTick()
    expect(mapProps()).toMatchObject({ x: 533.6, y: -34.3, headingRad: 1.2 })

    // 다른 차량의 좌표는 무시한다.
    onMessage?.({ type: 'vehicle.telemetry', message_id: '2', sent_at: new Date().toISOString(), data: { vehicle_code: 'PV-02', operating_status: 'PATROLLING', target_track_id: null, speed_kph: 30, x: 1, y: 2, heading_rad: 0 } })
    // 상태 변경에는 좌표가 없다 — 마지막 위치를 유지한다.
    onMessage?.({ type: 'vehicle.status_changed', message_id: '3', sent_at: new Date().toISOString(), data: { vehicle_code: 'PV-01', operating_status: 'TRACKING', target_track_id: 'TRACK-7', speed_kph: 40 } })
    await wrapper.vm.$nextTick()
    expect(mapProps()).toMatchObject({ x: 533.6, y: -34.3, headingRad: 1.2 })

    // 관제 화면(카메라 옆 미니맵)도 같은 좌표를 받는다.
    await wrapper.find('.primary-action').trigger('click')
    expect(wrapper.find('.camera-map').findComponent({ name: 'MGeoMapCanvas' }).props()).toMatchObject({ x: 533.6, y: -34.3, headingRad: 1.2 })
  })

  it('종료 명령 접수만으로 순찰을 완료 처리하지 않는다', async () => {
    const session = { session_id: 'session-1', patrol_vehicle_id: 'vehicle-1', route_id: 'route-1', operator_id: 'operator-1', session_status: 'RUNNING' as const, route_code: 'R-01', route_name: '상암 DMC', started_at: '2026-09-16T10:00:00+09:00' }
    mockedGetActivePatrol.mockResolvedValue({ session, vehicle: { patrol_vehicle_id: 'vehicle-1', vehicle_code: 'PV-01', vehicle_name: 'Eagle One', connection_status: 'ONLINE' }, open_events: [], pending_commands: [] })
    mockedStopPatrol.mockResolvedValue({ session, command: { command_id: 'command-1', session_id: 'session-1', command_type: 'STOP_PATROLLING', command_status: 'PENDING' } })
    mockedGetVehicleCommand.mockResolvedValue({ command_id: 'command-1', session_id: 'session-1', command_type: 'STOP_PATROLLING', command_status: 'PENDING' })
    const wrapper = renderWorkspace()
    await flushPromises()
    await wrapper.find('.primary-action').trigger('click')
    await wrapper.find('.stop-patrol').trigger('click')
    await wrapper.find('.dashboard-stop-dialog button:last-child').trigger('click')
    await flushPromises()
    expect(wrapper.text()).toContain('종료 요청 중')
    expect(wrapper.find('.fleet-panel').exists()).toBe(true)
  })

  it('종료 명령 실패는 상단 알림 없이 종료 버튼에 표시한다', async () => {
    const session = { session_id: 'session-1', patrol_vehicle_id: 'vehicle-1', route_id: 'route-1', operator_id: 'operator-1', session_status: 'RUNNING' as const, route_code: 'R-01', route_name: '상암 DMC', started_at: '2026-09-16T10:00:00+09:00' }
    mockedGetActivePatrol.mockResolvedValue({ session, vehicle: { patrol_vehicle_id: 'vehicle-1', vehicle_code: 'PV-01', vehicle_name: 'Eagle One', connection_status: 'OFFLINE' }, open_events: [], pending_commands: [] })
    mockedStopPatrol.mockResolvedValue({ session, command: { command_id: 'command-1', session_id: 'session-1', command_type: 'STOP_PATROLLING', command_status: 'PENDING' } })
    mockedGetVehicleCommand.mockResolvedValue({ command_id: 'command-1', session_id: 'session-1', command_type: 'STOP_PATROLLING', command_status: 'FAILED', failure_reason: 'VEHICLE_OFFLINE' })
    const wrapper = renderWorkspace()
    await flushPromises()
    await wrapper.find('.primary-action').trigger('click')
    await wrapper.find('.stop-patrol').trigger('click')
    await wrapper.find('.dashboard-stop-dialog button:last-child').trigger('click')
    await flushPromises()
    expect(wrapper.find('.stop-patrol').text()).toContain('종료 요청')
    expect(wrapper.find('.stop-failure-toast').text()).toBe('종료 요청에 실패했습니다.')
    expect(wrapper.find('.notice').exists()).toBe(false)
    expect(wrapper.find('.fleet-panel').text()).toContain('순찰 중')
  })
})
