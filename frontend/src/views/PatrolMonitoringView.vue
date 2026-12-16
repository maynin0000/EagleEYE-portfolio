<script setup lang="ts">
import axios from 'axios'
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import type { Socket } from 'socket.io-client'
import MGeoMapCanvas from '@/components/MGeoMapCanvas.vue'
import AnomalyAlertModal from '@/components/AnomalyAlertModal.vue'
import { completeAnomalyHandover, decideAnomalyEvent, getAnomalyEvent } from '@/services/anomaly'
import { connectMonitoring } from '@/services/monitoring'
import { hasTargetScore, targetScorePending } from '@/services/targetMeasurements'
import { getActivePatrol, stopPatrol } from '@/services/patrol'
import { useAuthStore } from '@/stores/auth'
import type {
  ActivePatrol,
  AnomalyEventDetail,
  AnomalyEventSummary,
  MonitoringSnapshot,
  MonitoringTarget,
  MonitoringTelemetry,
  PatrolSessionSummary,
  PatrolVehicleSummary,
  RealtimeEnvelope,
  VehicleCommand,
} from '@/types/patrol'
import logoWhite from '../../img/eagle_eye_logo_white.png'

const auth = useAuthStore()
const currentRoute = useRoute()
const router = useRouter()
const useMock = computed(() => auth.isMockAuthEnabled)
const activePatrol = ref<ActivePatrol | null>(null)
const session = ref<PatrolSessionSummary | null>(null)
const vehicle = ref<PatrolVehicleSummary | null>(null)
const telemetry = ref<MonitoringTelemetry | null>(null)
const targets = ref<MonitoringTarget[]>([])
const selectedTrackId = ref<string | null>(null)
const latestCommand = ref<VehicleCommand | null>(null)
const openEvents = ref<AnomalyEventSummary[]>([])
const alertQueue = ref<AnomalyEventSummary[]>([])
const selectedEvent = ref<AnomalyEventDetail | null>(null)
const isEventLoading = ref(false)
const eventAction = ref<'WITHDRAW' | 'DISPATCH' | 'HANDOVER' | null>(null)
const eventMessage = ref('')
const connectionStatus = ref<'checking' | 'online' | 'offline'>('checking')
const videoStatus = ref<'loading' | 'playing' | 'unavailable' | 'error'>('loading')
const isLoading = ref(true)
const isStopping = ref(false)
const stopDialogOpen = ref(false)
const errorMessage = ref('')
const now = ref(Date.now())
const videoElement = ref<HTMLVideoElement | null>(null)
let socket: Socket | null = null
let clockTimer: number | null = null
let mockTimer: number | null = null
let mockAlertTimer: number | null = null
let peer: RTCPeerConnection | null = null
const knownEventIds = new Set<string>()

const mockTargets: MonitoringTarget[] = [
  {
    vehicle_code: 'PV-001',
    track_id: 'TRACK-17',
    risk_score: 82,
    risk_level: 'HIGH',
    behavior: '차선 내 좌우 흔들림',
    speed_kph: 68,
    bbox: [420, 205, 164, 116],
  },
  {
    vehicle_code: 'PV-001',
    track_id: 'TRACK-08',
    risk_score: 58,
    risk_level: 'MEDIUM',
    behavior: '급격한 감속 반복',
    speed_kph: 43,
    bbox: [145, 258, 122, 86],
  },
  {
    vehicle_code: 'PV-001',
    track_id: 'TRACK-24',
    risk_score: 21,
    risk_level: 'LOW',
    behavior: '특이 행동 없음',
    speed_kph: 51,
    bbox: [690, 275, 105, 73],
  },
]

const sortedTargets = computed(() => [...targets.value].sort((a, b) => b.risk_score - a.risk_score))
const selectedTarget = computed(
  () => targets.value.find((target) => target.track_id === selectedTrackId.value) ?? null,
)
const currentAlert = computed(() => alertQueue.value[0] ?? null)
const evidenceSummary = computed(() => selectedEvent.value?.confirmation_evidence?.summary)
const evidenceTimeline = computed(() => selectedEvent.value?.confirmation_evidence?.timeline ?? [])
const timelinePoints = computed(() => {
  const samples = evidenceTimeline.value
  if (!samples.length) return ''
  const maxTime = Math.max(...samples.map((sample) => sample.t), 1)
  return samples
    .map(
      (sample) =>
        `${(sample.t / maxTime) * 100},${34 - (Math.max(0, Math.min(100, sample.score)) / 100) * 30}`,
    )
    .join(' ')
})
const thresholdY = computed(() => {
  const threshold = evidenceSummary.value?.threshold ?? 65
  return 34 - (Math.max(0, Math.min(100, threshold)) / 100) * 30
})
const elapsed = computed(() => {
  if (!session.value?.started_at) return '시작 대기'
  const seconds = Math.max(0, Math.floor((now.value - Date.parse(session.value.started_at)) / 1000))
  const hours = String(Math.floor(seconds / 3600)).padStart(2, '0')
  const minutes = String(Math.floor((seconds % 3600) / 60)).padStart(2, '0')
  const remain = String(seconds % 60).padStart(2, '0')
  return `${hours}:${minutes}:${remain}`
})
const dateText = computed(() =>
  new Intl.DateTimeFormat('ko-KR', { year: 'numeric', month: '2-digit', day: '2-digit', weekday: 'short' }).format(new Date(now.value)),
)
const timeText = computed(() =>
  new Intl.DateTimeFormat('ko-KR', { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false }).format(new Date(now.value)),
)

function operatingLabel(status?: string) {
  const labels: Record<string, string> = {
    IDLE: '대기',
    PATROLLING: '순찰 중',
    TRACKING: '대상 추적 중',
    RETURNING: '순찰 복귀 중',
    ERROR: '오류',
  }
  return labels[status ?? ''] ?? '상태 확인 중'
}

function commandLabel(command: VehicleCommand | null) {
  if (!command) return '처리 중인 명령 없음'
  const type =
    command.command_type === 'START_PATROL'
      ? '순찰 시작'
      : command.command_type === 'STOP_PATROLLING'
        ? '순찰 종료'
        : '순찰 복귀'
  const status =
    command.command_status === 'PENDING'
      ? '처리 중'
      : command.command_status === 'COMPLETED'
        ? '완료'
        : '실패'
  return `${type} ${status}`
}

function applyActivePatrol(data: ActivePatrol) {
  activePatrol.value = data
  const isNewMockSession = useMock.value && currentRoute.query.session === 'mock-session-new'
  session.value = isNewMockSession
    ? {
        ...data.session,
        session_id: 'mock-session-new',
        session_status: 'CREATED',
        started_at: null,
      }
    : data.session
  vehicle.value = isNewMockSession ? { ...data.vehicle, operating_status: 'STANDBY' } : data.vehicle
  latestCommand.value = data.pending_commands[0] ?? null
  openEvents.value = [...data.open_events]
  data.open_events.forEach((event) => knownEventIds.add(event.event_id))
}

function registerAnomaly(event: AnomalyEventSummary, showAlert = true) {
  const existingIndex = openEvents.value.findIndex((item) => item.event_id === event.event_id)
  if (event.closed_at) {
    if (existingIndex >= 0) openEvents.value.splice(existingIndex, 1)
    alertQueue.value = alertQueue.value.filter((item) => item.event_id !== event.event_id)
    return
  }
  if (existingIndex >= 0) openEvents.value.splice(existingIndex, 1, event)
  else openEvents.value.unshift(event)
  if (selectedEvent.value?.event_id === event.event_id) {
    selectedEvent.value = { ...selectedEvent.value, ...event }
  }
  if (knownEventIds.has(event.event_id)) return
  knownEventIds.add(event.event_id)
  if (showAlert) alertQueue.value.push(event)
}

function closeAlert() {
  alertQueue.value.shift()
}

async function showEventDetail(eventId: string) {
  closeAlert()
  await router.push({ name: 'anomaly-event-detail', params: { eventId } })
}

function formatEventTime(value?: string | null) {
  if (!value) return '-'
  const date = new Date(value)
  const month = date.getMonth() + 1
  const day = date.getDate()
  const hour = String(date.getHours()).padStart(2, '0')
  const minute = String(date.getMinutes()).padStart(2, '0')
  return `${month}월 ${day}일 ${hour}시 ${minute}분`
}

async function loadEventDetail(eventId: string) {
  if (!eventId) {
    selectedEvent.value = null
    eventMessage.value = ''
    return
  }
  isEventLoading.value = true
  eventMessage.value = ''
  try {
    selectedEvent.value = await getAnomalyEvent(eventId, useMock.value)
  } catch {
    selectedEvent.value = null
    eventMessage.value = '사건 정보 조회 실패'
  } finally {
    isEventLoading.value = false
  }
}

async function handleEventAction(action: 'WITHDRAW' | 'DISPATCH' | 'HANDOVER') {
  if (!selectedEvent.value || eventAction.value) return
  eventAction.value = action
  eventMessage.value = ''
  try {
    const result =
      action === 'HANDOVER'
        ? await completeAnomalyHandover(selectedEvent.value.event_id, useMock.value)
        : await decideAnomalyEvent(selectedEvent.value.event_id, action, useMock.value)
    selectedEvent.value = {
      ...selectedEvent.value,
      ...result.event,
      confirmation_evidence: selectedEvent.value.confirmation_evidence,
    }
    registerAnomaly(result.event, false)
    eventMessage.value =
      action === 'DISPATCH' ? '출동 결정 완료' : action === 'HANDOVER' ? '인계 완료' : '철회 완료'
  } catch (error) {
    if (axios.isAxiosError(error) && error.response?.status === 409) {
      eventMessage.value = '상태 변경 감지, 최신 정보 반영'
      await loadEventDetail(selectedEvent.value.event_id)
    } else {
      eventMessage.value = '처리 요청 실패'
    }
  } finally {
    eventAction.value = null
  }
}

async function closeEventDetail() {
  await router.push({
    name: 'patrol-monitoring',
    query: session.value?.session_id ? { session: session.value.session_id } : undefined,
  })
}

function handleRealtime(message: RealtimeEnvelope) {
  if (message.type === 'auth.ok') {
    connectionStatus.value = 'online'
    return
  }
  if (message.type === 'auth.error') {
    connectionStatus.value = 'offline'
    errorMessage.value = '실시간 관제 인증에 실패했습니다.'
    return
  }
  if (message.type === 'monitoring.snapshot') {
    const snapshot = message.data as MonitoringSnapshot
    if (snapshot.active_session) session.value = snapshot.active_session
    const currentVehicle = snapshot.vehicles.find(
      (item) => item.patrol_vehicle_id === snapshot.active_session?.patrol_vehicle_id,
    )
    if (currentVehicle) vehicle.value = currentVehicle
    targets.value = snapshot.targets.filter(
      (target) => !vehicle.value || target.vehicle_code === vehicle.value.vehicle_code,
    )
    latestCommand.value = snapshot.pending_commands[0] ?? null
    openEvents.value = [...snapshot.open_events]
    snapshot.open_events.forEach((event) => knownEventIds.add(event.event_id))
    return
  }
  if (message.type === 'anomaly.confirmed') {
    registerAnomaly(message.data as AnomalyEventSummary)
    return
  }
  if (message.type === 'anomaly.updated') {
    registerAnomaly(message.data as AnomalyEventSummary, false)
    return
  }
  if (message.type === 'vehicle.telemetry') {
    const next = message.data as MonitoringTelemetry
    if (next.vehicle_code === vehicle.value?.vehicle_code) telemetry.value = next
    return
  }
  if (message.type === 'target.risk_updated') {
    const next = message.data as { vehicle_code: string; targets: MonitoringTarget[] }
    if (next.vehicle_code !== vehicle.value?.vehicle_code) return
    targets.value = next.targets.map((target) => ({ ...target, vehicle_code: next.vehicle_code }))
    if (selectedTrackId.value && !targets.value.some((t) => t.track_id === selectedTrackId.value)) {
      selectedTrackId.value = null
    }
    return
  }
  if (message.type === 'session.updated') session.value = message.data as PatrolSessionSummary
  if (message.type === 'command.updated') latestCommand.value = message.data as VehicleCommand
  if (message.type === 'vehicle.status_changed') {
    const next = message.data as MonitoringTelemetry
    if (next.vehicle_code === vehicle.value?.vehicle_code)
      telemetry.value = { ...telemetry.value, ...next }
  }
}

async function startWhep(url: string) {
  peer?.close()
  peer = new RTCPeerConnection()
  peer.addTransceiver('video', { direction: 'recvonly' })
  peer.ontrack = (event) => {
    if (!videoElement.value) return
    videoElement.value.srcObject = event.streams[0] ?? new MediaStream([event.track])
    videoStatus.value = 'playing'
  }
  peer.onconnectionstatechange = () => {
    if (peer?.connectionState === 'failed' || peer?.connectionState === 'disconnected') {
      videoStatus.value = 'error'
    }
  }
  const offer = await peer.createOffer()
  await peer.setLocalDescription(offer)
  const response = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/sdp' },
    body: offer.sdp,
  })
  if (!response.ok) throw new Error('WHEP 연결 실패')
  await peer.setRemoteDescription({ type: 'answer', sdp: await response.text() })
}

function startMockRealtime() {
  connectionStatus.value = 'offline'
  videoStatus.value = 'unavailable'
  targets.value = mockTargets
  const isWaiting = session.value?.session_status !== 'RUNNING'
  telemetry.value = {
    vehicle_code: vehicle.value?.vehicle_code ?? 'PV-001',
    operating_status: isWaiting ? 'IDLE' : 'PATROLLING',
    target_track_id: null,
    speed_kph: 42,
    x: 35.51,
    y: 1877.7,
    heading_rad: 1.84,
  }
  mockTimer = window.setInterval(() => {
    targets.value = targets.value.map((target, index) => ({
      ...target,
      risk_score: Math.max(0, Math.min(100, target.risk_score + (index === 0 ? 1 : -1))),
    }))
  }, 3000)
  mockAlertTimer = window.setTimeout(() => {
    registerAnomaly({
      event_id: 'mock-anomaly-1',
      session_id: session.value?.session_id ?? 'mock-session-new',
      track_id: 'TRACK-17',
      confirmed_score: 82,
      confirmed_at: new Date().toISOString(),
      location_label: '도심 중앙 순찰로',
      operator_decision: null,
      outcome: null,
      closed_at: null,
    })
  }, 900)
}

async function loadMonitoring() {
  isLoading.value = true
  errorMessage.value = ''
  try {
    const active = await getActivePatrol(useMock.value)
    if (!active) {
      errorMessage.value = '진행 중인 순찰이 없습니다.'
      return
    }
    applyActivePatrol(active)
    await nextTick()
    if (useMock.value) {
      startMockRealtime()
    } else {
      socket = connectMonitoring(handleRealtime)
      socket.on('connect_error', () => {
        connectionStatus.value = 'offline'
        errorMessage.value = '실시간 관제 서버에 연결할 수 없습니다.'
      })
      if (active.vehicle.stream_url) {
        startWhep(active.vehicle.stream_url).catch(() => (videoStatus.value = 'error'))
      } else {
        videoStatus.value = 'unavailable'
      }
    }
  } catch {
    connectionStatus.value = 'offline'
    errorMessage.value = '순찰 현황을 불러오지 못했습니다.'
  } finally {
    isLoading.value = false
  }
}

async function finishPatrol(force: boolean) {
  if (!session.value || isStopping.value) return
  isStopping.value = true
  errorMessage.value = ''
  try {
    await stopPatrol(session.value.session_id, force, useMock.value)
    stopDialogOpen.value = false
    await router.replace({ name: 'workspace' })
  } catch (error) {
    errorMessage.value =
      axios.isAxiosError(error) && error.response?.status === 409
        ? '현재 상태에서는 순찰을 종료할 수 없습니다.'
        : '순찰 종료 요청에 실패했습니다.'
  } finally {
    isStopping.value = false
  }
}

async function logout() {
  socket?.disconnect()
  peer?.close()
  auth.logout()
  await router.replace('/login')
}

onMounted(() => {
  clockTimer = window.setInterval(() => (now.value = Date.now()), 1000)
  loadMonitoring()
})

watch(
  () => String(currentRoute.params?.eventId ?? ''),
  (eventId) => loadEventDetail(eventId),
  { immediate: true },
)

onBeforeUnmount(() => {
  if (clockTimer) window.clearInterval(clockTimer)
  if (mockTimer) window.clearInterval(mockTimer)
  if (mockAlertTimer) window.clearTimeout(mockAlertTimer)
  socket?.disconnect()
  peer?.close()
})
</script>

<template>
  <main class="monitoring-page">
    <aside class="monitor-sidebar">
      <div class="monitor-brand"><img :src="logoWhite" alt="Eagle Eye" /></div>
      <nav aria-label="주요 메뉴">
        <button class="monitor-nav" type="button" @click="router.push({ name: 'workspace' })"><svg viewBox="0 0 24 24"><path d="M3 11.5 12 4l9 7.5M5.5 10v10h5v-6h3v6h5V10" /></svg><strong>메인 대시보드</strong></button>
        <button class="monitor-nav active" type="button"><svg viewBox="0 0 24 24"><path d="M4 5.5 9 3l6 2.5L20 3v15.5L15 21l-6-2.5L4 21zM9 3v15.5M15 5.5V21" /></svg><strong>순찰 관제</strong></button>
        <button class="monitor-nav" type="button" @click="router.push({ name: 'patrol-history' })"><svg viewBox="0 0 24 24"><path d="M6 3h9l4 4v14H6zM15 3v5h4M9 12h7M9 16h7" /></svg><strong>순찰 기록</strong></button>
      </nav>
    </aside>

    <section class="monitor-shell">
      <header class="monitor-topbar">
        <h1>AI 기반 자율순찰 관제 시스템</h1>
        <div class="monitor-meta"><span class="monitor-clock"><small>{{ dateText }}</small><strong>{{ timeText }}</strong></span><div class="monitor-operator"><span>{{ (auth.operator?.operator_name ?? '관').slice(0, 1) }}</span><span><strong>{{ auth.operator?.operator_name ?? '관제 담당자' }}</strong><small>관제 운영자</small></span><button type="button" aria-label="로그아웃" @click="logout"><svg viewBox="0 0 24 24"><path d="M14 8V5H5v14h9v-3M10 12h10M17 9l3 3-3 3" /></svg></button></div></div>
      </header>

    <section class="monitoring-content" aria-label="순찰 현황">
      <div v-if="isLoading" class="state-card" role="status">순찰 현황을 불러오는 중입니다.</div>
      <div v-else-if="!activePatrol" class="state-card error" role="alert">
        <strong>{{ errorMessage }}</strong>
        <button type="button" @click="router.push('/patrol/setup')">순찰 설정으로 이동</button>
      </div>

      <div v-else class="monitor-grid">
        <section class="glass-card video-panel" aria-labelledby="video-title">
          <div class="panel-title">
            <h2 id="video-title">실시간 순찰 영상</h2>
            <div class="headline-status">
              <span class="live-dot"></span>
              <strong>{{
                operatingLabel(telemetry?.operating_status ?? vehicle?.operating_status)
              }}</strong>
              <span>{{ elapsed }}</span>
            </div>
          </div>
          <div class="video-stage">
            <video ref="videoElement" autoplay muted playsinline></video>
            <div
              class="road-scene"
              :class="{ hidden: videoStatus === 'playing' }"
              aria-hidden="true"
            >
              <div class="road-glow"></div>
              <div class="lane left"></div>
              <div class="lane right"></div>
              <span>CAM 01</span>
            </div>
            <button
              v-for="target in targets.filter((item) => item.bbox)"
              :key="target.track_id"
              type="button"
              class="bbox"
              :class="[
                target.risk_level.toLowerCase(),
                { selected: selectedTrackId === target.track_id },
              ]"
              :style="{
                left: `${(target.bbox![0] / 960) * 100}%`,
                top: `${(target.bbox![1] / 540) * 100}%`,
                width: `${(target.bbox![2] / 960) * 100}%`,
                height: `${(target.bbox![3] / 540) * 100}%`,
              }"
              :aria-label="`${target.track_id} 영상 위치 선택`"
              @click="selectedTrackId = target.track_id"
            >
              <span>{{ target.track_id }}{{ hasTargetScore(target) ? ` · ${Math.round(target.risk_score)}` : '' }}</span>
            </button>
            <div v-if="videoStatus !== 'playing'" class="video-message">
              <strong>{{ useMock ? '개발용 영상 영역' : '영상 신호 대기 중' }}</strong>
              <span>실제 스트림 연결 시 WHEP 영상이 표시됩니다.</span>
            </div>
          </div>
          <div class="video-footer">
            <span>{{ vehicle?.vehicle_name }}  |  {{ vehicle?.vehicle_code }}</span>
            <span>{{ telemetry?.speed_kph ?? '-' }} km/h</span>
          </div>
        </section>

        <div class="right-column">
          <section class="glass-card route-panel" aria-labelledby="route-title">
            <div class="panel-title">
              <h2 id="route-title">순찰 경로</h2>
            </div>
            <div class="route-map" aria-label="순찰 차량 경로 위치">
              <MGeoMapCanvas
                :x="telemetry?.x"
                :y="telemetry?.y"
                :heading-rad="telemetry?.heading_rad"
                :route-points="session?.route_points"
              />
            </div>
            <div class="session-summary">
              <strong>{{ session?.route_name }}</strong>
              <span aria-hidden="true">|</span>
              <strong>{{ session?.session_status }}</strong>
            </div>
            <p class="command-state">{{ commandLabel(latestCommand) }}</p>
          </section>

          <aside
            class="glass-card target-panel"
            :class="{ 'event-mode': isEventLoading || selectedEvent || eventMessage }"
            aria-labelledby="target-title"
          >
            <template v-if="isEventLoading || selectedEvent || eventMessage">
              <div class="panel-title event-title">
                <h2 id="target-title">사건 처리</h2>
                <div class="event-title-actions">
                  <p v-if="selectedEvent && eventMessage" class="event-message" role="status">
                    {{ eventMessage }}
                  </p>
                  <button
                    type="button"
                    aria-label="주변 차량 정보로 돌아가기"
                    @click="closeEventDetail"
                  >
                    ×
                  </button>
                </div>
              </div>
              <div v-if="isEventLoading" class="event-state" role="status">사건 정보 확인 중</div>
              <div v-else-if="selectedEvent" class="event-detail">
                <div class="event-overview">
                  <div>
                    <small>차량 ID</small>
                    <strong>{{ selectedEvent.track_id }}</strong>
                  </div>
                  <div>
                    <small>일시</small>
                    <strong>{{ formatEventTime(selectedEvent.confirmed_at) }}</strong>
                  </div>
                  <div>
                    <small>위험 점수</small>
                    <strong class="event-score">{{ Math.round(selectedEvent.confirmed_score) }}</strong>
                  </div>
                  <div>
                    <small>주요 근거</small>
                    <strong>{{ evidenceSummary?.primary_reason ?? '근거 확인 중' }}</strong>
                  </div>
                  <div>
                    <small>기준 초과</small>
                    <strong>{{ Math.round((evidenceSummary?.above_ratio ?? 0) * 100) }}%</strong>
                  </div>
                </div>

                <div class="evidence-chart" aria-label="위험도 근거 타임라인">
                  <div class="chart-caption">
                    <span>위험도 추이</span>
                    <b>기준 {{ evidenceSummary?.threshold ?? 65 }}</b>
                  </div>
                  <svg viewBox="0 0 100 36" preserveAspectRatio="none" role="img">
                    <line x1="0" :y1="thresholdY" x2="100" :y2="thresholdY" />
                    <polyline v-if="timelinePoints" :points="timelinePoints" />
                  </svg>
                  <div class="chart-axis">
                    <span>-{{ evidenceSummary?.window_sec ?? 180 }}초</span>
                  </div>
                </div>

                <div v-if="!selectedEvent.closed_at" class="event-actions">
                  <button
                    type="button"
                    class="withdraw"
                    :disabled="Boolean(eventAction)"
                    @click="handleEventAction('WITHDRAW')"
                  >
                    철회
                  </button>
                  <button
                    v-if="selectedEvent.operator_decision !== 'DISPATCH'"
                    type="button"
                    class="dispatch"
                    :disabled="Boolean(eventAction)"
                    @click="handleEventAction('DISPATCH')"
                  >
                    출동 결정
                  </button>
                  <button
                    v-else
                    type="button"
                    class="handover"
                    :disabled="Boolean(eventAction)"
                    @click="handleEventAction('HANDOVER')"
                  >
                    인계 완료
                  </button>
                </div>
              </div>
              <div v-else class="event-state error" role="alert">{{ eventMessage }}</div>
            </template>

            <template v-else>
              <div class="panel-title">
                <h2 id="target-title">주변 차량 정보</h2>
                <b>{{ sortedTargets.length }}</b>
              </div>
              <div class="target-list">
                <div
                  v-for="target in sortedTargets"
                  :key="target.track_id"
                  class="target-card"
                  :class="target.risk_level.toLowerCase()"
                >
                  <span class="target-copy"
                    ><strong>{{ target.track_id }}</strong></span
                  >
                  <span class="target-meta">
                    <span class="target-details">
                      <b>{{ target.behavior ?? '행동 분석 중' }}</b>
                      <small>{{ target.speed_kph == null ? '속도 측정 대기' : `${target.speed_kph.toFixed(1)} km/h` }}</small>
                    </span>
                    <span v-if="hasTargetScore(target)" class="risk-score">{{ Math.round(target.risk_score) }}</span>
                    <span v-else class="risk-pending">{{ targetScorePending(target) }}</span>
                  </span>
                </div>
                <p v-if="!sortedTargets.length" class="empty-target">탐지 차량 없음</p>
              </div>
              <div v-if="selectedTarget" class="selected-target">
                <span>선택 대상</span><strong>{{ selectedTarget.track_id }}</strong>
                <small>{{ selectedTarget.behavior }} , {{ selectedTarget.speed_kph }} km/h</small>
              </div>
              <p v-if="errorMessage" class="error-message" role="alert">{{ errorMessage }}</p>
              <button
                v-if="openEvents.length"
                type="button"
                class="open-event-strip"
                @click="showEventDetail(openEvents[0]!.event_id)"
              >
                <span>열린 사건 {{ openEvents.length }}</span>
                <strong>{{ openEvents[0]!.track_id }}</strong>
                <span>사건 확인 →</span>
              </button>
              <button type="button" class="stop-button" @click="stopDialogOpen = true">
                순찰 종료
              </button>
            </template>
          </aside>
        </div>
      </div>
    </section>
    </section>

    <AnomalyAlertModal
      v-if="currentAlert"
      :event="currentAlert"
      @close="closeAlert"
      @detail="showEventDetail"
    />

    <div
      v-if="stopDialogOpen"
      class="dialog-backdrop"
      role="presentation"
      @click.self="stopDialogOpen = false"
    >
      <section class="stop-dialog" role="dialog" aria-modal="true" aria-labelledby="stop-title">
        <h2 id="stop-title">현재 순찰을 종료할까요?</h2>
        <p>종료 시 차량에 복귀 명령을 전달합니다.</p>
        <div class="dialog-actions">
          <button
            type="button"
            class="cancel"
            :disabled="isStopping"
            @click="stopDialogOpen = false"
          >
            취소
          </button>

          <button type="button" class="normal" :disabled="isStopping" @click="finishPatrol(false)">
            {{ isStopping ? '요청 중' : '종료' }}
          </button>
        </div>
      </section>
    </div>
  </main>
</template>

<style scoped>
.monitoring-page {
  --navy: #081a33;
  --blue: #2f62f3;
  --red: #ef4653;
  height: 100vh;
  overflow: hidden;
  color: #fff;
  background: #0b1f36;
}
.monitoring-content {
  width: min(1400px, calc(100% - 44px));
  height: calc(100vh - 82px);
  margin: 0 auto;
  padding: 12px 0 14px;
  display: flex;
  flex-direction: column;
  box-sizing: border-box;
}
.headline-status {
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 6px 10px;
  border: 1px solid rgba(255, 255, 255, 0.9);
  border-radius: 4px;
  background: rgba(255, 255, 255, 0.72);
  box-shadow: 0 12px 30px rgba(26, 45, 76, 0.08);
}
.headline-status span:last-child {
  color: #65758b;
  font-variant-numeric: tabular-nums;
}
.live-dot {
  width: 9px;
  height: 9px;
  border-radius: 50%;
  background: #20a66f;
  box-shadow: 0 0 0 5px rgba(32, 166, 111, 0.12);
}
.monitor-grid {
  display: grid;
  min-height: 0;
  flex: 1;
  grid-template-columns: minmax(0, 1.35fr) minmax(340px, 0.9fr);
  gap: 14px;
}
.right-column {
  display: grid;
  min-height: 0;
  grid-template-rows: minmax(0, 0.9fr) minmax(0, 1.1fr);
  gap: 12px;
}
.glass-card,
.state-card {
  border: 1px solid rgba(255, 255, 255, 0.88);
  border-radius: 6px;
  background: #fff;
  color: var(--navy);
  box-shadow:
    0 20px 50px rgba(20, 41, 73, 0.1),
    inset 0 1px 0 #fff;
}
.glass-card {
  min-height: 0;
  padding: 15px;
  overflow: hidden;
}
.panel-title {
  display: flex;
  align-items: center;
  justify-content: space-between;
  margin-bottom: 8px;
}
.panel-title h2 {
  margin: 0;
  font-size: 17px;
}
.video-panel .panel-title {
  min-height: 36px;
}
.panel-title > b {
  display: grid;
  width: 25px;
  height: 25px;
  place-items: center;
  border-radius: 9px;
  background: #e9efff;
  color: var(--blue);
}
.video-panel {
  display: flex;
  flex-direction: column;
}
.video-stage {
  position: relative;
  min-height: 0;
  flex: 1;
  overflow: hidden;
  border-radius: 4px;
  background: #081426;
}
.video-stage video,
.road-scene {
  position: absolute;
  width: 100%;
  height: 100%;
  inset: 0;
  object-fit: cover;
}
.road-scene {
  overflow: hidden;
  background: linear-gradient(#254365 0 45%, #121c2b 45% 100%);
}
.road-scene.hidden {
  display: none;
}
.road-glow {
  position: absolute;
  width: 65%;
  height: 50%;
  bottom: -12%;
  left: 18%;
  background: linear-gradient(90deg, transparent, #59616d, transparent);
  transform: perspective(220px) rotateX(55deg);
}
.lane {
  position: absolute;
  width: 4px;
  height: 68%;
  bottom: -12%;
  background: linear-gradient(#fff, transparent);
}
.lane.left {
  left: 36%;
  transform: rotate(13deg);
}
.lane.right {
  right: 36%;
  transform: rotate(-13deg);
}
.road-scene > span {
  position: absolute;
  top: 14px;
  left: 16px;
  color: #91a6c0;
  font-size: 10px;
  letter-spacing: 0.16em;
}
.video-message {
  position: absolute;
  top: 50%;
  left: 50%;
  display: grid;
  gap: 6px;
  color: #d7e2ef;
  text-align: center;
  transform: translate(-50%, -50%);
}
.video-message span {
  color: #8799af;
  font-size: 11px;
}
.bbox {
  position: absolute;
  z-index: 2;
  padding: 0;
  border: 2px solid #f0b429;
  background: rgba(240, 180, 41, 0.05);
  cursor: pointer;
}
.bbox.high {
  border-color: #ef4653;
}
.bbox.low {
  border-color: #4a8ef1;
}
.bbox.selected {
  border-width: 3px;
  box-shadow: 0 0 0 3px rgba(255, 255, 255, 0.6);
}
.bbox span {
  position: absolute;
  top: -21px;
  left: -2px;
  padding: 3px 6px;
  background: currentColor;
  color: #fff;
  font-size: 9px;
  white-space: nowrap;
}
.video-footer {
  display: flex;
  justify-content: space-between;
  padding: 9px 3px 0;
  color: #60738b;
  font-size: 12px;
  font-weight: 800;
}
.route-panel {
  display: flex;
  flex-direction: column;
}
.route-map {
  position: relative;
  min-height: 0;
  flex: 1;
  border-radius: 4px;
  border: 1px solid rgba(255, 255, 255, 0.72);
  background: rgba(225, 234, 247, 0.4);
  box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 8px 20px rgba(8, 26, 51, 0.09);
  backdrop-filter: blur(12px) saturate(1.08);
  overflow: hidden;
}
.session-summary {
  display: flex;
  align-items: center;
  gap: 8px;
  margin-top: 7px;
  font-size: 12px;
}
.session-summary span {
  color: #a1adbc;
}
.command-state {
  margin: 3px 0 0;
  color: #62748b;
  font-size: 11px;
  font-weight: 800;
}
.target-panel {
  display: flex;
  flex-direction: column;
}
.target-panel.event-mode {
  border-color: rgba(239, 70, 83, 0.2);
  background: #fff;
}
.event-title-actions {
  display: flex;
  align-items: center;
  gap: 7px;
}
.event-title h2 {
  font-size: 20px;
}
.event-title-actions button {
  display: grid;
  width: 28px;
  height: 28px;
  padding: 0 0 2px;
  place-items: center;
  border: 0;
  border-radius: 9px;
  background: #edf1f7;
  color: #5f6f83;
  font-size: 20px;
  line-height: 1;
  cursor: pointer;
}
.event-state {
  display: grid;
  min-height: 180px;
  flex: 1;
  place-items: center;
  color: #718197;
  font-size: 14px;
  font-weight: 800;
}
.event-state.error {
  color: #c72c38;
}
.event-detail {
  display: flex;
  min-height: 0;
  flex: 1;
  flex-direction: column;
  gap: 9px;
}
.event-overview {
  display: grid;
  grid-template-columns: 0.85fr 1.35fr 0.7fr 1.35fr 0.7fr;
  gap: 7px;
  padding: 4px 0;
}
.event-overview > div {
  display: grid;
  min-width: 0;
  align-content: center;
  gap: 4px;
  padding: 8px 9px;
  border: 1px solid rgba(255, 255, 255, 0.76);
  border-radius: 4px;
  background: rgba(225, 234, 247, 0.4);
  box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 6px 14px rgba(8, 26, 51, 0.07);
  backdrop-filter: blur(12px) saturate(1.08);
}
.event-overview small {
  color: #738197;
  font-size: 11px;
  font-weight: 700;
}
.event-overview strong {
  overflow: hidden;
  font-size: 13px;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.event-overview .event-score,
.event-overview > div:last-child strong {
  color: #c72c38;
  font-size: 16px;
  font-weight: 900;
}
.evidence-chart {
  min-height: 0;
  flex: 1;
  padding: 9px 10px 7px;
  border: 1px solid rgba(255, 255, 255, 0.76);
  border-radius: 4px;
  background: rgba(225, 234, 247, 0.4);
  box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 6px 14px rgba(8, 26, 51, 0.07);
  backdrop-filter: blur(12px) saturate(1.08);
}
.chart-caption,
.chart-axis {
  display: flex;
  justify-content: space-between;
  color: #7b899a;
  font-size: 11px;
  font-weight: 800;
}
.chart-caption b {
  color: #c72c38;
}
.evidence-chart svg {
  display: block;
  width: 100%;
  height: calc(100% - 31px);
  min-height: 48px;
  margin: 4px 0;
  overflow: visible;
}
.evidence-chart line {
  stroke: #ef9da4;
  stroke-width: 0.7;
  stroke-dasharray: 3 2;
}
.evidence-chart polyline {
  fill: none;
  stroke: var(--red);
  stroke-width: 2;
  stroke-linecap: round;
  stroke-linejoin: round;
  vector-effect: non-scaling-stroke;
}
.event-message {
  margin: 0;
  padding: 5px 8px;
  border-radius: 8px;
  background: #e8f6ef;
  color: #16825d;
  font-size: 10px;
  font-weight: 800;
  white-space: nowrap;
}
.event-actions {
  display: grid;
  grid-template-columns: 0.75fr 1.25fr;
  gap: 8px;
}
.event-actions button {
  min-height: 37px;
  border: 0;
  border-radius: 4px;
  font-size: 14px;
  font-weight: 900;
  cursor: pointer;
}
.event-actions button:disabled {
  cursor: wait;
  opacity: 0.55;
}
.event-actions .withdraw {
  background: #e9edf3;
  color: #526176;
}
.event-actions .dispatch,
.event-actions .handover {
  background: var(--navy);
  color: #fff;
}
.target-list {
  display: grid;
  min-height: 0;
  align-content: start;
  flex: 1;
  gap: 7px;
  overflow-y: auto;
  scrollbar-width: thin;
}
.target-card {
  display: flex;
  align-items: center;
  padding: 8px 9px;
  border: 1px solid rgba(255, 255, 255, 0.76);
  border-radius: 4px;
  background: rgba(225, 234, 247, 0.4);
  color: var(--navy);
  text-align: left;
  box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.94), 0 7px 16px rgba(8, 26, 51, 0.08);
  backdrop-filter: blur(12px) saturate(1.08);
}
.risk-pending { color: #8da4c3; font-size: 12px; white-space: nowrap; }
.risk-score {
  display: grid;
  width: 34px;
  height: 34px;
  place-items: center;
  border-radius: 4px;
  background: #e8f0ff;
  color: #3474da;
  font-size: 13px;
  font-weight: 900;
}
.target-card.medium .risk-score {
  background: #fff2cf;
  color: #a36f00;
}
.target-card.high .risk-score {
  background: #ffe4e7;
  color: #cf3340;
}
.target-copy {
  min-width: 0;
  flex: 0 0 74px;
}
.target-copy strong {
  font-size: 12px;
}
.target-meta {
  display: flex;
  align-items: center;
  min-width: 0;
  flex: 1;
  gap: 10px;
}
.target-details {
  display: grid;
  min-width: 0;
  flex: 1;
  justify-items: end;
  gap: 3px;
}
.target-details b {
  overflow: hidden;
  min-width: 0;
  max-width: 100%;
  color: #718197;
  font-size: 11px;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.target-details small {
  color: #7b899a;
  font-size: 11px;
  white-space: nowrap;
}
.empty-target {
  padding: 30px 8px;
  color: #8492a4;
  font-size: 11px;
  text-align: center;
}
.selected-target {
  display: grid;
  margin-top: 10px;
  padding: 11px;
  border-radius: 4px;
  background: #eef3ff;
}
.selected-target span {
  color: #657a98;
  font-size: 9px;
}
.selected-target strong {
  margin: 3px 0;
  font-size: 13px;
}
.selected-target small {
  color: #5e7088;
  font-size: 10px;
}
.open-event-strip {
  display: grid;
  grid-template-columns: auto 1fr auto;
  align-items: center;
  gap: 8px;
  width: 100%;
  margin-top: 8px;
  padding: 9px 11px;
  border: 1px solid #ffd2d6;
  border-radius: 4px;
  background: #fff3f4;
  color: #c72c38;
  text-align: left;
  cursor: pointer;
}
.open-event-strip span {
  font-size: 10px;
  font-weight: 800;
}
.open-event-strip strong {
  overflow: hidden;
  color: #081a33;
  font-size: 11px;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.stop-button {
  width: 100%;
  min-height: 40px;
  margin-top: 8px;
  border: 0;
  border-radius: 4px;
  background: var(--navy);
  color: #fff;
  font-weight: 900;
  cursor: pointer;
}
.error-message {
  margin: 9px 0 0;
  color: #c72c38;
  font-size: 10px;
}
.state-card {
  display: grid;
  min-height: 420px;
  place-items: center;
  padding: 30px;
  color: #66778d;
}
.state-card.error {
  align-content: center;
  gap: 14px;
}
.state-card button {
  padding: 10px 14px;
  border: 0;
  border-radius: 9px;
  background: var(--navy);
  color: #fff;
  cursor: pointer;
}
.dialog-backdrop {
  position: fixed;
  z-index: 20;
  inset: 0;
  display: grid;
  place-items: center;
  padding: 20px;
  background: rgba(4, 14, 29, 0.46);
  backdrop-filter: blur(7px);
}
.stop-dialog {
  width: min(460px, 100%);
  padding: 28px;
  border: 1px solid rgba(255, 255, 255, 0.9);
  border-radius: 6px;
  background: #fff;
  color: var(--navy);
  box-shadow: 0 24px 80px rgba(5, 19, 41, 0.25);
}
.stop-dialog > span {
  color: var(--red);
  font-size: 10px;
  font-weight: 900;
  letter-spacing: 0.16em;
}
.stop-dialog h2 {
  margin: 8px 0;
  color: var(--navy);
}
.stop-dialog p {
  color: #68778b;
  font-size: 15px;
  line-height: 1.7;
}
.dialog-actions {
  display: flex;
  justify-content: flex-end;
  gap: 8px;
  margin-top: 22px;
}
.dialog-actions button {
  padding: 10px 13px;
  border: 0;
  border-radius: 9px;
  font-weight: 800;
  cursor: pointer;
}
.dialog-actions .force {
  background: #fff0f1;
  color: #c72c38;
}
.dialog-actions .normal {
  background: var(--navy);
  color: #fff;
}
@media (max-width: 1050px) {
  .monitor-grid {
    grid-template-columns: minmax(0, 1.3fr) minmax(320px, 0.9fr);
  }
}
@media (max-width: 720px) {
  .monitoring-page {
    height: auto;
    min-height: 100vh;
    overflow: visible;
  }
  .monitoring-content {
    width: calc(100% - 26px);
    height: auto;
    min-height: calc(100vh - 70px);
  }
  .monitor-grid {
    height: auto;
    grid-template-columns: 1fr;
  }
  .video-panel {
    grid-column: auto;
    min-height: 420px;
  }
  .right-column {
    grid-template-rows: auto auto;
  }
  .route-panel,
  .target-panel {
    min-height: 400px;
  }
  .route-map {
    min-height: 220px;
  }
  .dialog-actions {
    flex-wrap: wrap;
  }
  .dialog-actions button {
    flex: 1;
  }
}
@media(max-width:850px){.monitor-sidebar nav{grid-template-columns:repeat(3,1fr)}}
</style>

<style scoped>
.monitoring-page{display:flex;width:100%;height:100dvh;overflow:hidden;background:radial-gradient(circle at 48% -10%,#0b3765 0,transparent 38%),#041326;color:#eef7ff}.monitor-sidebar{display:flex;width:176px;flex:0 0 176px;flex-direction:column;border-right:1px solid #123c64;background:rgba(3,17,34,.97)}.monitor-brand{display:grid;height:86px;place-items:center;border-bottom:1px solid #123c64}.monitor-brand img{width:108px;max-height:65px;object-fit:contain}.monitor-sidebar nav{display:grid;gap:8px;padding:22px 9px}.monitor-nav{display:flex;align-items:center;gap:11px;padding:14px 12px;border:1px solid transparent;border-radius:5px;background:transparent;color:#a9bfdc;text-align:left;cursor:pointer;white-space:nowrap}.monitor-nav svg{width:24px;height:24px;flex:0 0 24px;fill:none;stroke:#a9c9ed;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}.monitor-nav.active{border-color:#2384d1;background:linear-gradient(90deg,#086dc8,#3d42c8);color:#fff;box-shadow:0 0 18px rgba(34,111,255,.3)}.monitor-nav.active svg{stroke:#fff;filter:drop-shadow(0 0 4px #fff)}
.monitor-shell{display:flex;min-width:0;height:100dvh;flex:1;flex-direction:column;overflow:hidden}.monitor-topbar{display:flex;min-height:86px;align-items:center;justify-content:space-between;padding:0 26px;border-bottom:1px solid #17466f;background:rgba(3,20,39,.78)}.monitor-topbar h1{margin:0;font-size:24px}.monitor-meta{display:flex;align-items:center;gap:22px}.monitor-clock{display:grid;gap:3px;text-align:right}.monitor-clock small{color:#819dbc}.monitor-clock strong{color:#a9d3ff;font-size:19px}.monitor-operator{display:flex;align-items:center;gap:9px;padding-left:20px;border-left:1px solid #245076}.monitor-operator>span:first-child{display:grid;width:34px;height:34px;place-items:center;border:1px solid #2874b7;border-radius:50%;background:#0b3159;color:#a8d1ff}.monitor-operator>span:nth-child(2){display:grid;min-width:90px}.monitor-operator small{color:#6f8cab;font-size:10px}.monitor-operator button{display:grid;width:36px;height:36px;place-items:center;border:1px solid #24577f;border-radius:4px;background:#092541;color:#8eb9e4;cursor:pointer}.monitor-operator button svg{width:20px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}
.monitoring-content{width:auto;height:auto;min-height:0;flex:1;margin:0;padding:12px 16px 16px}.monitor-grid{display:grid;min-height:0;grid-template-columns:minmax(340px,1.08fr) minmax(350px,1.1fr) minmax(290px,.92fr);grid-template-rows:minmax(0,1fr);gap:10px}.right-column{display:contents}.video-panel{grid-column:2;grid-row:1}.route-panel{grid-column:1;grid-row:1}.target-panel{grid-column:3;grid-row:1}.glass-card,.state-card{border:1px solid #174d7d;border-radius:5px;background:rgba(6,28,54,.94);color:#edf6ff;box-shadow:inset 0 1px rgba(99,172,239,.06)}.glass-card{padding:12px}.panel-title{min-height:34px;margin-bottom:8px;border-bottom:1px solid #16466f}.panel-title h2{font-size:16px}.headline-status{border:1px solid #24577f;background:#092541;color:#d9edff;box-shadow:none}.headline-status span:last-child{color:#8ba9ca}.route-map{border:1px solid #174d7d;background:#061a31;box-shadow:none;filter:brightness(.62) saturate(.8) hue-rotate(178deg)}.session-summary,.video-footer{color:#b4cce4}.command-state{color:#7897b8}.target-card{border:1px solid #17466f;background:#082440;color:#e6f1fc;box-shadow:none}.target-details b,.target-details small{color:#93afd0}.target-panel.event-mode{border-color:#78414a;background:#071d38}.event-overview>div,.evidence-chart{border-color:#17466f;background:#082440;color:#eef7ff}.event-overview small,.chart-caption,.chart-axis{color:#8eaac8}.selected-target{background:#0a2d51}.selected-target span,.selected-target small{color:#8eaac8}.open-event-strip{border-color:#a6404b;background:#32151d;color:#ff7b85}.open-event-strip strong{color:#fff}.stop-button{background:#0879ed}.state-card{min-height:0;height:100%}
@media(max-width:1150px){.monitoring-page{height:auto;min-height:100dvh;overflow:visible}.monitor-shell{height:auto;min-height:100dvh;overflow:visible}.monitor-grid{grid-template-columns:1fr 1fr;grid-template-rows:430px auto}.route-panel{grid-column:1}.video-panel{grid-column:2}.target-panel{grid-column:1/-1;grid-row:2;min-height:380px}.right-column{display:contents}}
@media(max-width:850px){.monitoring-page{display:block;padding-bottom:66px}.monitor-sidebar{position:fixed;z-index:30;right:0;bottom:0;left:0;width:auto;height:66px;flex-direction:row;border-top:1px solid #174d7d}.monitor-brand{display:none}.monitor-sidebar nav{display:grid;width:100%;grid-template-columns:repeat(4,1fr);padding:5px}.monitor-nav{justify-content:center;padding:8px}.monitor-nav strong{display:none}.monitor-topbar{min-height:88px;padding:0 15px}.monitor-topbar h1{font-size:19px}.monitor-clock{display:none}.monitor-grid{grid-template-columns:1fr;grid-template-rows:360px 360px auto}.route-panel,.video-panel,.target-panel{grid-column:1}.route-panel{grid-row:1}.video-panel{grid-row:2}.target-panel{grid-row:3}.monitoring-content{padding:10px}.monitor-operator>span:nth-child(2){display:none}}
</style>

<style scoped>
.headline-status,
.glass-card,
.state-card,
.video-stage,
.route-map,
.event-overview > div,
.evidence-chart,
.target-card,
.selected-target,
.open-event-strip,
.stop-dialog {
  border-radius: 2px;
}
</style>
