import { api } from '@/services/api'
import type { ApiSuccess } from '@/types/auth'
import type {
  AnomalyDecisionResult,
  AnomalyEventDetail,
  AnomalyEventSummary,
} from '@/types/patrol'

const mockEvents = new Map<string, AnomalyEventDetail>()

function mockEvent(eventId: string): AnomalyEventDetail {
  const stored = mockEvents.get(eventId)
  if (stored) return stored
  const created: AnomalyEventDetail = {
    event_id: eventId,
    session_id: 'mock-session-active',
    track_id: 'TRACK-17',
    confirmed_score: 82,
    confirmed_at: new Date(Date.now() - 4 * 60_000).toISOString(),
    location_label: '도심 중앙 순찰로',
    operator_decision: null,
    outcome: null,
    closed_at: null,
    confirmation_evidence: {
      summary: {
        threshold: 65,
        window_sec: 180,
        above_sec: 142,
        above_ratio: 0.79,
        required_ratio: 0.6,
        primary_reason: '차선 내 좌우 흔들림',
        model_version: 'risk-v1',
      },
      timeline: Array.from({ length: 30 }, (_, index) => ({
        t: index * 6,
        score: Math.round(48 + index * 1.1 + Math.sin(index / 2) * 17),
        reason: index > 9 ? '차선 내 좌우 흔들림' : null,
      })),
    },
  }
  mockEvents.set(eventId, created)
  return created
}

export async function getAnomalyEvent(
  eventId: string,
  useMock = false,
): Promise<AnomalyEventDetail> {
  if (useMock) return structuredClone(mockEvent(eventId))
  const response = await api.get<ApiSuccess<AnomalyEventDetail>>(`/anomaly-events/${eventId}`)
  return response.data.data
}

export async function decideAnomalyEvent(
  eventId: string,
  decision: 'WITHDRAW' | 'DISPATCH',
  useMock = false,
): Promise<AnomalyDecisionResult> {
  if (useMock) {
    const event = mockEvent(eventId)
    const next: AnomalyEventDetail = {
      ...event,
      operator_decision: decision,
      decided_at: new Date().toISOString(),
      outcome: decision === 'WITHDRAW' ? 'WITHDRAWN' : null,
      closed_at: decision === 'WITHDRAW' ? new Date().toISOString() : null,
    }
    mockEvents.set(eventId, next)
    return { event: structuredClone(next), command: null }
  }
  const response = await api.post<ApiSuccess<AnomalyDecisionResult>>(
    `/anomaly-events/${eventId}/decision`,
    { decision },
  )
  return response.data.data
}

export async function completeAnomalyHandover(
  eventId: string,
  useMock = false,
): Promise<AnomalyDecisionResult> {
  if (useMock) {
    const event = mockEvent(eventId)
    const next: AnomalyEventDetail = {
      ...event,
      operator_decision: 'DISPATCH',
      outcome: 'HANDED_OVER',
      closed_at: new Date().toISOString(),
    }
    mockEvents.set(eventId, next)
    return { event: structuredClone(next), command: null }
  }
  const response = await api.post<ApiSuccess<AnomalyDecisionResult>>(
    `/anomaly-events/${eventId}/handover`,
    {},
  )
  return response.data.data
}
