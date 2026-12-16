import { api } from '@/services/api'
import type { ApiSuccess } from '@/types/auth'
import type {
  ActivePatrol,
  PaginatedResult,
  PatrolRoute,
  PatrolSessionDetail,
  PatrolSessionHistoryItem,
  PatrolSessionSummary,
  PatrolStartResult,
  PatrolStopResult,
  PatrolVehicle,
  VehicleCommand,
} from '@/types/patrol'

const mockRoutes: PatrolRoute[] = [
  { route_id: 'mock-route-1', route_code: 'R-A01', route_name: '상암 DMC 순찰로' },
  { route_id: 'mock-route-2', route_code: 'R-B02', route_name: '월드컵공원 순찰로' },
  { route_id: 'mock-route-3', route_code: 'R-C03', route_name: '디지털미디어시티 순찰로' },
]

const mockVehicles: PatrolVehicle[] = [
  {
    patrol_vehicle_id: 'mock-vehicle-1',
    vehicle_code: 'PV-001',
    vehicle_name: 'Eagle One',
    vehicle_model: 'IONIQ 5',
    operating_status: 'STANDBY',
    status_changed_at: new Date().toISOString(),
    connection_status: 'ONLINE',
    last_heartbeat_at: new Date().toISOString(),
    active_session_id: null,
    stream_url: null,
  },
  {
    patrol_vehicle_id: 'mock-vehicle-2',
    vehicle_code: 'PV-002',
    vehicle_name: 'Eagle Two',
    vehicle_model: 'IONIQ 5',
    operating_status: 'STANDBY',
    status_changed_at: new Date().toISOString(),
    connection_status: 'DEGRADED',
    last_heartbeat_at: new Date(Date.now() - 15_000).toISOString(),
    active_session_id: null,
    stream_url: null,
  },
  {
    patrol_vehicle_id: 'mock-vehicle-3',
    vehicle_code: 'PV-003',
    vehicle_name: 'Eagle Three',
    vehicle_model: 'NEXO',
    operating_status: 'OFFLINE',
    status_changed_at: new Date().toISOString(),
    connection_status: 'OFFLINE',
    last_heartbeat_at: null,
    active_session_id: null,
    stream_url: null,
  },
  {
    patrol_vehicle_id: 'mock-vehicle-4',
    vehicle_code: 'PV-004',
    vehicle_name: 'Eagle Four',
    vehicle_model: 'NEXO',
    operating_status: 'PATROLLING',
    status_changed_at: new Date().toISOString(),
    connection_status: 'ONLINE',
    last_heartbeat_at: new Date().toISOString(),
    active_session_id: 'mock-active-session',
    stream_url: null,
  },
]

let mockActivePatrol: ActivePatrol | null = null

const mockHistorySessions: PatrolSessionHistoryItem[] = Array.from({ length: 10 }, (_, index) => {
  const started = new Date(Date.now() - (index + 1) * 86_400_000)
  const vehicle = mockVehicles[index % mockVehicles.length]!
  const route = mockRoutes[index % mockRoutes.length]!
  return {
    session_id: `mock-history-${index + 1}`,
    patrol_vehicle_id: vehicle.patrol_vehicle_id,
    route_id: route.route_id,
    operator_id: 'mock-operator',
    session_status: index === 2 ? 'FAILED' : 'COMPLETED',
    route_code: route.route_code,
    route_name: route.route_name,
    started_at: started.toISOString(),
    ended_at: new Date(started.getTime() + (42 + index * 3) * 60_000).toISOString(),
    end_reason: index === 2 ? 'FORCE_STOPPED_BY_OPERATOR' : 'COMPLETED',
    created_at: started.toISOString(),
    vehicle_code: vehicle.vehicle_code,
    vehicle_name: vehicle.vehicle_name,
    event_count: index % 4,
  }
})

function mockHistoryDetail(session: PatrolSessionHistoryItem): PatrolSessionDetail {
  const events = Array.from({ length: session.event_count }, (_, index) => ({
    event_id: `mock-event-${session.session_id}-${index + 1}`,
    session_id: session.session_id,
    track_id: `TRACK-${String(17 + index).padStart(2, '0')}`,
    confirmed_score: 82 - index * 9,
    confirmed_at: new Date(Date.parse(session.started_at ?? '') + (index + 1) * 8 * 60_000).toISOString(),
    location_label: session.route_name,
    operator_decision: index % 2 ? 'DISPATCH' : 'WITHDRAW',
    outcome: index % 2 ? 'HANDED_OVER' : 'WITHDRAWN',
    closed_at: new Date(Date.parse(session.started_at ?? '') + (index + 1) * 10 * 60_000).toISOString(),
  }))
  return {
    session,
    events,
    commands: [
      {
        command_id: `${session.session_id}-start`,
        session_id: session.session_id,
        command_type: 'START_PATROL',
        command_status: 'COMPLETED',
        requested_at: session.started_at ?? undefined,
        completed_at: session.started_at ?? null,
      },
      {
        command_id: `${session.session_id}-stop`,
        session_id: session.session_id,
        command_type: 'STOP_PATROLLING',
        command_status: session.session_status === 'FAILED' ? 'FAILED' : 'COMPLETED',
        requested_at: session.ended_at ?? undefined,
        completed_at: session.session_status === 'FAILED' ? null : session.ended_at,
        failed_at: session.session_status === 'FAILED' ? session.ended_at : null,
        failure_reason:
          session.session_status === 'FAILED' ? 'FORCE_STOPPED_BY_OPERATOR' : null,
      },
    ],
  }
}

interface ApiListSuccess<T> {
  success: true
  data: T[]
  page: { page: number; size: number; total: number }
}

export async function getActivePatrol(useMock = false): Promise<ActivePatrol | null> {
  if (useMock) return mockActivePatrol
  const response = await api.get<ApiSuccess<ActivePatrol | null>>('/patrol-sessions/active')
  return response.data.data
}

export async function getPatrolRoutes(useMock = false): Promise<PatrolRoute[]> {
  if (useMock) return Promise.resolve(mockRoutes)
  const response = await api.get<ApiSuccess<PatrolRoute[]>>('/patrol-routes')
  return response.data.data
}

export async function getPatrolVehicles(useMock = false): Promise<PatrolVehicle[]> {
  if (useMock) return Promise.resolve(mockVehicles)
  const response = await api.get<ApiSuccess<PatrolVehicle[]>>('/patrol-vehicles')
  return response.data.data
}

export async function startPatrol(
  patrolVehicleId: string,
  routeId: string,
  useMock = false,
): Promise<PatrolStartResult> {
  if (useMock) {
    const result: PatrolStartResult = {
      session: {
        session_id: 'mock-session-new',
        patrol_vehicle_id: patrolVehicleId,
        route_id: routeId,
        operator_id: 'mock-operator',
        session_status: 'CREATED',
        route_code: mockRoutes.find((route) => route.route_id === routeId)?.route_code ?? '',
        route_name: mockRoutes.find((route) => route.route_id === routeId)?.route_name ?? '',
        started_at: null,
      },
      command: { command_id: 'mock-command', command_status: 'PENDING' },
    }
    const selectedVehicle = mockVehicles.find((vehicle) => vehicle.patrol_vehicle_id === patrolVehicleId) ?? mockVehicles[0]!
    mockActivePatrol = {
      session: result.session,
      vehicle: {
        patrol_vehicle_id: selectedVehicle.patrol_vehicle_id,
        vehicle_code: selectedVehicle.vehicle_code,
        vehicle_name: selectedVehicle.vehicle_name,
        vehicle_model: selectedVehicle.vehicle_model,
        connection_status: selectedVehicle.connection_status,
        operating_status: 'STANDBY',
        stream_url: selectedVehicle.stream_url,
        last_heartbeat_at: selectedVehicle.last_heartbeat_at,
      },
      open_events: [],
      pending_commands: [
        {
          command_id: result.command.command_id,
          session_id: result.session.session_id,
          command_type: 'START_PATROL',
          command_status: result.command.command_status,
        },
      ],
    }
    return Promise.resolve(result)
  }
  const response = await api.post<ApiSuccess<PatrolStartResult>>('/patrol-sessions', {
    patrol_vehicle_id: patrolVehicleId,
    route_id: routeId,
  })
  return response.data.data
}

export async function stopPatrol(
  sessionId: string,
  force = false,
  useMock = false,
): Promise<PatrolStopResult> {
  if (useMock) {
    const result: PatrolStopResult = {
      session: {
        session_id: sessionId,
        patrol_vehicle_id: mockVehicles[0]!.patrol_vehicle_id,
        route_id: mockRoutes[0]!.route_id,
        operator_id: 'mock-operator',
        session_status: force ? 'FAILED' : 'COMPLETED',
        route_code: mockRoutes[0]!.route_code,
        route_name: mockRoutes[0]!.route_name,
        started_at: new Date(Date.now() - 18 * 60_000).toISOString(),
        ended_at: new Date().toISOString(),
        end_reason: force ? 'FORCE_STOPPED_BY_OPERATOR' : 'COMPLETED',
      },
      command: force
        ? null
        : {
            command_id: 'mock-stop-command',
            session_id: sessionId,
            command_type: 'STOP_PATROLLING',
            command_status: 'COMPLETED',
          },
    }
    mockActivePatrol = null
    return Promise.resolve(result)
  }
  const response = await api.post<ApiSuccess<PatrolStopResult>>(
    `/patrol-sessions/${sessionId}/stop`,
    { force },
  )
  return response.data.data
}

export async function getVehicleCommand(commandId: string): Promise<VehicleCommand> {
  const response = await api.get<ApiSuccess<VehicleCommand>>(`/vehicle-commands/${commandId}`)
  return response.data.data
}

export async function getPatrolSessionDetail(
  sessionId: string,
  useMock = false,
): Promise<PatrolSessionDetail> {
  if (useMock) {
    const session = mockHistorySessions.find((item) => item.session_id === sessionId)
    if (!session) throw new Error('SESSION_NOT_FOUND')
    return mockHistoryDetail(session)
  }
  const response = await api.get<ApiSuccess<PatrolSessionDetail>>(`/patrol-sessions/${sessionId}`)
  return response.data.data
}

export async function getPatrolSessionHistory(
  page = 0,
  size = 6,
  useMock = false,
): Promise<PaginatedResult<PatrolSessionHistoryItem>> {
  if (useMock) {
    const start = page * size
    return {
      items: mockHistorySessions.slice(start, start + size),
      page,
      size,
      total: mockHistorySessions.length,
    }
  }

  const [sessionResponse, vehicles] = await Promise.all([
    api.get<ApiListSuccess<PatrolSessionSummary>>('/patrol-sessions', { params: { page, size } }),
    getPatrolVehicles(),
  ])
  const vehicleMap = new Map(vehicles.map((vehicle) => [vehicle.patrol_vehicle_id, vehicle]))
  const details = await Promise.all(
    sessionResponse.data.data.map((session) => getPatrolSessionDetail(session.session_id)),
  )
  return {
    items: sessionResponse.data.data.map((session, index) => {
      const vehicle = vehicleMap.get(session.patrol_vehicle_id)
      return {
        ...session,
        vehicle_code: vehicle?.vehicle_code,
        vehicle_name: vehicle?.vehicle_name,
        event_count: details[index]?.events.length ?? 0,
      }
    }),
    ...sessionResponse.data.page,
  }
}
