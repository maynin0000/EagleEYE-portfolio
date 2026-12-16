<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import type { Socket } from 'socket.io-client'
import AnomalyAlertModal from '@/components/AnomalyAlertModal.vue'
import MGeoMapCanvas from '@/components/MGeoMapCanvas.vue'
import AppSidebar from '@/components/AppSidebar.vue'
import OperatorHeaderMeta from '@/components/OperatorHeaderMeta.vue'
import { completeAnomalyHandover, decideAnomalyEvent, getAnomalyEvent } from '@/services/anomaly'
import { connectMonitoring } from '@/services/monitoring'
import { hasTargetScore, targetScorePending } from '@/services/targetMeasurements'
import { getActivePatrol, getVehicleCommand, stopPatrol } from '@/services/patrol'
import { useAuthStore } from '@/stores/auth'
import type { ActivePatrol, AnomalyEventDetail, AnomalyEventSummary, MonitoringSnapshot, MonitoringTarget, MonitoringTelemetry, RealtimeEnvelope } from '@/types/patrol'

const router = useRouter()
const auth = useAuthStore()
const activePatrol = ref<ActivePatrol | null>(null)
const isLoading = ref(true)
const notice = ref('')
const selectedEventId = ref<string | null>(null)
const selectedEventDetail = ref<AnomalyEventDetail | null>(null)
const eventAction = ref<'WITHDRAW' | 'DISPATCH' | 'HANDOVER' | null>(null)
const targets = ref<MonitoringTarget[]>([])
// 지도에 그릴 차량 위치 · 방향. vehicle.telemetry(5 Hz)와 vehicle.status_changed 로 갱신한다.
const telemetry = ref<MonitoringTelemetry | null>(null)
const lastTargetUpdateAt = ref<number | null>(null)
const alertQueue = ref<AnomalyEventSummary[]>([])
const RECENT_ALERTS_KEY = 'eagle-eye-recent-alerts'
function loadRecentAlerts() {
  try {
    return JSON.parse(localStorage.getItem(RECENT_ALERTS_KEY) ?? '[]') as AnomalyEventSummary[]
  } catch {
    return []
  }
}
const recentAlerts = ref<AnomalyEventSummary[]>(loadRecentAlerts())
const stopDialogOpen = ref(false)
const withdrawDialogOpen = ref(false)
const dispatchDialogOpen = ref(false)
const handoverDialogOpen = ref(false)
const isStopping = ref(false)
const stopPending = ref(false)
const stopFailed = ref(false)
const stopFailureToast = ref(false)
const isMonitoringView = ref(new URLSearchParams(window.location.search).get('view') === 'monitoring')
const videoElement = ref<HTMLVideoElement | null>(null)
const videoStatus = ref<'waiting' | 'playing' | 'error'>('waiting')
const now = ref(new Date())
let clockTimer: number | undefined
let mockAlertTimer: number | undefined
let mockRiskTimer: number | undefined
let stopPollTimer: number | undefined
let stopTimeoutTimer: number | undefined
let stopFailureToastTimer: number | undefined
let stopCommandId: string | null = null
let socket: Socket | null = null
let peer: RTCPeerConnection | null = null
let videoStream: MediaStream | null = null

const mockTargets: MonitoringTarget[] = [
  { vehicle_code: 'PV-001', track_id: 'TRACK-17', risk_score: 82, risk_level: 'HIGH', behavior: '차선 내 좌우 흔들림', speed_kph: 68 },
  { vehicle_code: 'PV-001', track_id: 'TRACK-08', risk_score: 58, risk_level: 'MEDIUM', behavior: '급격한 감속 반복', speed_kph: 43 },
  { vehicle_code: 'PV-001', track_id: 'TRACK-24', risk_score: 21, risk_level: 'LOW', behavior: '특이 행동 없음', speed_kph: 51 },
]

const routePoints = computed(() => activePatrol.value?.session.route_points ?? [])
const selectedEvent = computed(() => {
  const events = activePatrol.value?.open_events ?? []
  return events.find((event) => event.event_id === selectedEventId.value) ?? events[0] ?? null
})
const liveEventTarget = computed(() => targets.value.find((target) =>
  target.vehicle_code === activePatrol.value?.vehicle.vehicle_code && target.track_id === selectedEvent.value?.track_id,
))
const hasLiveEventScore = computed(() =>
  Boolean(liveEventTarget.value && lastTargetUpdateAt.value && now.value.getTime() - lastTargetUpdateAt.value < 10_000),
)
const currentAlert = computed(() => alertQueue.value[0] ?? null)
const connectionLabel = computed(() => {
  switch (activePatrol.value?.vehicle.connection_status) {
    case 'ONLINE': return '정상 연결'
    case 'DEGRADED': return '연결 불안정'
    case 'OFFLINE': return '연결 끊김'
    default: return '상태 확인 중'
  }
})
const evidenceTimeline = computed(() => selectedEventDetail.value?.confirmation_evidence?.timeline ?? [])
const evidenceThreshold = computed(() => selectedEventDetail.value?.confirmation_evidence?.summary?.threshold ?? 65)
const riskTrendPoints = computed(() => {
  const samples = evidenceTimeline.value
  if (!samples.length) return ''
  const maxTime = Math.max(...samples.map((sample) => sample.t), 1)
  return samples
    .map((sample) => `${(sample.t / maxTime) * 100},${39 - (Math.max(0, Math.min(100, sample.score)) / 100) * 34}`)
    .join(' ')
})
const thresholdY = computed(() => 39 - (evidenceThreshold.value / 100) * 34)

function rememberAlert(event: AnomalyEventSummary) {
  recentAlerts.value = [event, ...recentAlerts.value.filter((item) => item.event_id !== event.event_id)].slice(0, 5)
  localStorage.setItem(RECENT_ALERTS_KEY, JSON.stringify(recentAlerts.value))
}

function formatTime(value: string | null | undefined) {
  if (!value) return '-'
  return new Intl.DateTimeFormat('ko-KR', {
    month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit', hour12: false,
  }).format(new Date(value))
}

function formatDetectionTime(value: string | null | undefined) {
  if (!value) return '-'
  const date = new Date(value)
  if (Number.isNaN(date.getTime())) return '-'
  const twoDigits = (number: number) => String(number).padStart(2, '0')
  return `${twoDigits(date.getMonth() + 1)}월 ${twoDigits(date.getDate())}일 ${twoDigits(date.getHours())}시 ${twoDigits(date.getMinutes())}분`
}

async function loadDashboard() {
  isLoading.value = true
  try {
    activePatrol.value = await getActivePatrol(auth.isMockAuthEnabled)
    const pendingStop = activePatrol.value?.pending_commands.find((command) => command.command_type === 'STOP_PATROLLING')
    if (pendingStop) beginStopTracking(pendingStop.command_id)
    if (activePatrol.value && auth.isMockAuthEnabled) startMockDashboard()
    else if (activePatrol.value) {
      socket = connectMonitoring(handleRealtime)
      if (activePatrol.value.vehicle.stream_url) {
        await nextTick()
        startWhep(activePatrol.value.vehicle.stream_url).catch(() => (videoStatus.value = 'error'))
      }
    }
  } catch {
    activePatrol.value = null
  } finally {
    isLoading.value = false
  }
}

function clearCompletedPatrol() {
  activePatrol.value = null
  targets.value = []
  telemetry.value = null
  stopPending.value = false
  stopFailed.value = false
  stopFailureToast.value = false
  stopCommandId = null
  window.clearInterval(stopPollTimer)
  window.clearTimeout(stopTimeoutTimer)
  window.clearTimeout(stopFailureToastTimer)
  stopPollTimer = undefined
  stopTimeoutTimer = undefined
  stopFailureToastTimer = undefined
  socket?.disconnect()
  socket = null
  peer?.close()
  peer = null
  videoStream = null
  videoStatus.value = 'waiting'
  isMonitoringView.value = false
}

function beginStopTracking(commandId: string) {
  stopCommandId = commandId
  stopPending.value = true
  stopFailed.value = false
  stopFailureToast.value = false
  notice.value = ''
  window.clearInterval(stopPollTimer)
  window.clearTimeout(stopTimeoutTimer)
  window.clearTimeout(stopFailureToastTimer)
  if (auth.isMockAuthEnabled) return
  stopPollTimer = window.setInterval(() => { void checkStopResult() }, 3000)
  stopTimeoutTimer = window.setTimeout(markStopFailed, 30_000)
  void checkStopResult()
}

function markStopFailed() {
  stopPending.value = false
  stopFailed.value = true
  stopFailureToast.value = true
  stopCommandId = null
  window.clearInterval(stopPollTimer)
  window.clearTimeout(stopTimeoutTimer)
  window.clearTimeout(stopFailureToastTimer)
  stopPollTimer = undefined
  stopTimeoutTimer = undefined
  stopFailureToastTimer = window.setTimeout(() => {
    stopFailureToast.value = false
    stopFailureToastTimer = undefined
  }, 3000)
}

async function checkStopResult() {
  if (!stopCommandId) return
  const commandId = stopCommandId
  try {
    const command = await getVehicleCommand(commandId)
    if (stopCommandId !== commandId) return
    if (command.command_status === 'COMPLETED') {
      clearCompletedPatrol()
    } else if (command.command_status === 'FAILED') {
      markStopFailed()
    }
  } catch { /* 응답 대기 중에는 버튼 상태만 유지한다. */ }
}

async function startWhep(url: string) {
  peer?.close()
  videoStatus.value = 'waiting'
  peer = new RTCPeerConnection()
  peer.addTransceiver('video', { direction: 'recvonly' })
  peer.ontrack = (event) => {
    videoStream = event.streams[0] ?? new MediaStream([event.track])
    if (videoElement.value) videoElement.value.srcObject = videoStream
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

function startMockDashboard() {
  if (!activePatrol.value) return
  targets.value = mockTargets.map((target) => ({ ...target, vehicle_code: activePatrol.value!.vehicle.vehicle_code }))
  lastTargetUpdateAt.value = Date.now()
  mockRiskTimer = window.setInterval(() => {
    targets.value = targets.value.map((target) => target.track_id === 'TRACK-17'
      ? { ...target, risk_score: Math.max(0, Math.min(100, target.risk_score + (Math.random() - 0.5) * 12)) }
      : target)
    lastTargetUpdateAt.value = Date.now()
  }, 3000)
  const event: AnomalyEventSummary = {
    event_id: 'mock-dashboard-anomaly-1',
    session_id: activePatrol.value.session.session_id,
    track_id: 'TRACK-17',
    confirmed_score: 82,
    confirmed_at: new Date().toISOString(),
    location_label: activePatrol.value.session.route_name,
    operator_decision: null,
    outcome: null,
    closed_at: null,
  }
  if (!activePatrol.value.open_events.some((item) => item.event_id === event.event_id)) {
    activePatrol.value.open_events.unshift(event)
  }
  mockAlertTimer = window.setTimeout(() => {
    rememberAlert(event)
    alertQueue.value.push(event)
  }, 650)
}

function handleRealtime(message: RealtimeEnvelope) {
  if (message.type === 'vehicle.connection_changed' && activePatrol.value) {
    const update = message.data as { vehicle_code: string; connection_status: ActivePatrol['vehicle']['connection_status']; last_heartbeat_at: string | null }
    if (update.vehicle_code === activePatrol.value.vehicle.vehicle_code) {
      activePatrol.value.vehicle.connection_status = update.connection_status
      activePatrol.value.vehicle.last_heartbeat_at = update.last_heartbeat_at
    }
    return
  }
  if (message.type === 'session.updated' && activePatrol.value) {
    const session = message.data as ActivePatrol['session']
    if (session.session_id === activePatrol.value.session.session_id && !['CREATED', 'RUNNING'].includes(session.session_status)) {
      clearCompletedPatrol()
      if (session.session_status !== 'COMPLETED' && session.session_status !== 'CANCELLED') {
        notice.value = '순찰이 비정상 종료되었습니다.'
      }
      return
    }
  }
  if (message.type === 'command.updated' && stopCommandId) {
    const command = message.data as ActivePatrol['pending_commands'][number]
    if (command.command_id === stopCommandId) void checkStopResult()
  }
  if (message.type === 'monitoring.snapshot') {
    const snapshot = message.data as MonitoringSnapshot
    targets.value = snapshot.targets
    if (activePatrol.value) {
      activePatrol.value.open_events = snapshot.open_events
      const vehicle = snapshot.vehicles.find((item) => item.vehicle_code === activePatrol.value?.vehicle.vehicle_code)
      if (vehicle) {
        activePatrol.value.vehicle.connection_status = vehicle.connection_status
        activePatrol.value.vehicle.last_heartbeat_at = vehicle.last_heartbeat_at
      }
    }
    return
  }
  if (message.type === 'vehicle.telemetry' || message.type === 'vehicle.status_changed') {
    // status_changed 에는 좌표가 없으므로 덮어쓰지 않고 합친다 — 마지막 위치를 유지한다.
    const update = message.data as MonitoringTelemetry
    if (update.vehicle_code === activePatrol.value?.vehicle.vehicle_code) {
      telemetry.value = { ...telemetry.value, ...update }
    }
    return
  }
  if (message.type === 'target.risk_updated') {
    const update = message.data as { vehicle_code: string; targets: Omit<MonitoringTarget, 'vehicle_code'>[] }
    targets.value = update.targets.map((target) => ({ ...target, vehicle_code: update.vehicle_code }))
    lastTargetUpdateAt.value = Date.now()
    return
  }
  if (message.type === 'anomaly.confirmed') {
    const event = message.data as AnomalyEventSummary
    if (activePatrol.value && !activePatrol.value.open_events.some((item) => item.event_id === event.event_id)) {
      activePatrol.value.open_events.unshift(event)
    }
    rememberAlert(event)
    alertQueue.value.push(event)
  }
}

function closeAlert() { alertQueue.value.shift() }
async function showEventDetail(eventId: string) {
  selectedEventId.value = eventId
  selectedEventDetail.value = null
  isMonitoringView.value = true
  await router.push({ name: 'workspace', query: { view: 'monitoring' } })
  try {
    selectedEventDetail.value = await getAnomalyEvent(eventId, auth.isMockAuthEnabled)
  } catch {
    notice.value = '위험 점수 변화 기록을 불러오지 못했습니다.'
  }
}

function openAlertDetail(eventId: string) {
  closeAlert()
  void showEventDetail(eventId)
}

function openPendingAlert() {
  const event = activePatrol.value?.open_events[0]
  if (event) void showEventDetail(event.event_id)
}

async function openRecentAlert(event: AnomalyEventSummary) {
  if (activePatrol.value?.open_events.some((item) => item.event_id === event.event_id)) {
    selectedEventId.value = event.event_id
    selectedEventDetail.value = null
    isMonitoringView.value = true
    await router.push({ name: 'workspace', query: { view: 'monitoring' } })
    try {
      selectedEventDetail.value = await getAnomalyEvent(event.event_id, auth.isMockAuthEnabled)
    } catch {
      notice.value = '위험 점수 변화 기록을 불러오지 못했습니다.'
    }
    return
  }
  await router.push({ name: 'patrol-history' })
}

async function finishPatrol(force = false) {
  if (!activePatrol.value || isStopping.value) return
  isStopping.value = true
  stopFailed.value = false
  notice.value = ''
  try {
    const result = await stopPatrol(activePatrol.value.session.session_id, force, auth.isMockAuthEnabled)
    stopDialogOpen.value = false
    if (result.session.session_status === 'COMPLETED' || result.session.session_status === 'FAILED' || result.session.session_status === 'CANCELLED') {
      clearCompletedPatrol()
      if (result.session.session_status === 'FAILED') {
        notice.value = '순찰이 비정상 종료되었습니다. 순찰 기록에서 종료 상태를 확인하세요.'
      }
    } else if (result.command?.command_status === 'PENDING') {
      beginStopTracking(result.command.command_id)
    } else {
      markStopFailed()
    }
  } catch {
    markStopFailed()
  } finally {
    isStopping.value = false
  }
}

async function openPatrol() {
  notice.value = ''
  await router.push({ name: 'patrol-setup' })
}

async function openMonitoring() {
  if (!activePatrol.value) return
  isMonitoringView.value = true
  await router.push({ name: 'workspace', query: { view: 'monitoring' } })
}

function openDashboardSummary() {
  isMonitoringView.value = false
}

function closeEventDetail() {
  selectedEventId.value = null
  selectedEventDetail.value = null
}

async function handleEventDecision(action: 'WITHDRAW' | 'DISPATCH') {
  if (!selectedEvent.value || eventAction.value) return
  eventAction.value = action
  notice.value = ''
  try {
    const result = await decideAnomalyEvent(selectedEvent.value.event_id, action, auth.isMockAuthEnabled)
    if (action === 'WITHDRAW') {
      if (activePatrol.value) {
        activePatrol.value.open_events = activePatrol.value.open_events.filter(
          (event) => event.event_id !== result.event.event_id,
        )
      }
      closeEventDetail()
      withdrawDialogOpen.value = false
    } else {
      if (activePatrol.value) {
        activePatrol.value.open_events = activePatrol.value.open_events.map((event) =>
          event.event_id === result.event.event_id ? { ...event, ...result.event } : event,
        )
      }
      selectedEventDetail.value = result.event
      dispatchDialogOpen.value = false
    }
  } catch {
    notice.value = '사건 처리 요청에 실패했습니다.'
  } finally {
    eventAction.value = null
  }
}

async function completeHandover() {
  if (!selectedEvent.value || eventAction.value) return
  eventAction.value = 'HANDOVER'
  try {
    const result = await completeAnomalyHandover(selectedEvent.value.event_id, auth.isMockAuthEnabled)
    if (activePatrol.value) {
      activePatrol.value.open_events = activePatrol.value.open_events.filter(
        (event) => event.event_id !== result.event.event_id,
      )
    }
    handoverDialogOpen.value = false
    closeEventDetail()
  } catch {
    notice.value = '현장 인계 완료 요청에 실패했습니다.'
  } finally {
    eventAction.value = null
  }
}

async function logout() {
  auth.logout()
  await router.replace('/login')
}

onMounted(() => {
  loadDashboard()
  clockTimer = window.setInterval(() => (now.value = new Date()), 1000)
})
watch(isMonitoringView, async () => {
  await nextTick()
  if (videoElement.value && videoStream) videoElement.value.srcObject = videoStream
})
onBeforeUnmount(() => {
  window.clearInterval(clockTimer)
  window.clearInterval(mockRiskTimer)
  window.clearTimeout(mockAlertTimer)
  window.clearInterval(stopPollTimer)
  window.clearTimeout(stopTimeoutTimer)
  window.clearTimeout(stopFailureToastTimer)
  socket?.disconnect()
  peer?.close()
})
</script>

<template>
  <main class="dashboard-page">
    <AppSidebar active="workspace" @workspace="openDashboardSummary" />

    <section class="dashboard-shell">
      <header class="topbar">
        <div>
          <h1>AI 기반 자율순찰 관제 시스템</h1>
        </div>
        <OperatorHeaderMeta :operator-name="auth.operator?.operator_name ?? '관제 담당자'" @logout="logout" />
      </header>

      <div v-if="notice" class="notice" role="alert">
        <span>{{ notice }}</span><button type="button" aria-label="안내 닫기" @click="notice = ''">×</button>
      </div>

      <div class="dashboard-content" :class="{ 'active-dashboard': isMonitoringView }">
        <section v-if="!isMonitoringView" class="overview panel">
          <div class="overview-copy">
            <h2 v-if="isLoading">순찰 현황을 확인하고 있습니다.</h2>
            <h2 v-else-if="activePatrol">현재 순찰이 진행 중입니다.</h2>
            <h2 v-else>현재 진행 중인 순찰이 없습니다.</h2>
            <p v-if="activePatrol">실시간 순찰 현황과 차량 정보를 확인하세요.</p>
            <p v-else>새로운 순찰을 시작하세요.</p>
          </div>
          <button class="primary-action" type="button" :disabled="isLoading" @click="activePatrol ? openMonitoring() : openPatrol()">
            {{ activePatrol ? '현황 보기' : '순찰 시작하기' }} <span>→</span>
          </button>
        </section>

        <div v-if="isMonitoringView && activePatrol" class="active-monitor-grid">
          <section class="panel active-camera">
            <div class="camera-body">
              <span class="camera-live-badge">● LIVE</span>
              <template v-if="activePatrol.vehicle.stream_url"><video ref="videoElement" autoplay muted playsinline></video><div v-if="videoStatus !== 'playing'" class="camera-stream-wait"><strong>{{ videoStatus === 'error' ? '영상 연결 확인 필요' : '영상 신호 연결 중' }}</strong><small>차량의 실시간 스트림을 불러오고 있습니다.</small></div></template>
              <div v-else class="mock-road"><div class="mock-lane left"></div><div class="mock-lane right"></div><strong>개발용 영상 영역</strong><small>실제 스트림 연결 시 WHEP 영상이 표시됩니다.</small></div>
              <div class="camera-map"><MGeoMapCanvas :x="telemetry?.x" :y="telemetry?.y" :heading-rad="telemetry?.heading_rad" :route-points="routePoints" :initial-zoom="6.5" /></div>
            </div>
          </section>

          <div class="active-right-rail">
            <section class="panel fleet-panel">
              <header class="panel-heading"><div><svg class="heading-icon" viewBox="0 0 24 24" aria-hidden="true"><path d="M9 5V3h6v2M5 12l1.5-5h11l1.5 5M4 12h16v6H4zM7 18v2M17 18v2"/><path d="M10 9h4M12 7v4"/><circle cx="7.5" cy="15" r="1"/><circle cx="16.5" cy="15" r="1"/></svg><h2>순찰 차량 현황</h2></div></header>
              <dl class="fleet-detail-list">
                <div class="fleet-pair-row"><div><dt>차량</dt><dd :title="activePatrol.vehicle.vehicle_name">{{ activePatrol.vehicle.vehicle_name }}</dd></div><div><dt>지도</dt><dd :title="activePatrol.session.route_name">{{ activePatrol.session.route_name }}</dd></div></div>
                <div class="fleet-pair-row"><div><dt>순찰 상태</dt><dd class="running">순찰 중</dd></div><div><dt>연결 상태</dt><dd :class="{ online: activePatrol.vehicle.connection_status === 'ONLINE' }">{{ connectionLabel }}</dd></div></div>
                <div class="fleet-alert-row"><dt>미처리 알림</dt><dd :class="{ 'has-pending-alert': activePatrol.open_events.length > 0 }">{{ activePatrol.open_events.length }}건<button v-if="activePatrol.open_events.length" type="button" aria-label="미처리 알림 상세 보기" title="상세 보기" @click="openPendingAlert">»</button></dd></div>
              </dl>
              <div class="fleet-actions">
                <button class="stop-patrol" type="button" :disabled="stopPending" @click="stopDialogOpen = true">
                  <span v-if="stopPending" class="button-spinner" aria-hidden="true"></span>
                  {{ stopPending ? '종료 요청 중' : stopFailed ? '종료 요청' : '순찰 종료' }}
                </button>
              </div>
            </section>

            <section v-if="!selectedEventId" class="panel nearby-panel">
              <header class="panel-heading"><div><svg class="heading-icon" viewBox="0 0 24 24" aria-hidden="true"><path d="M3 17h18M5 17l1-5h12l1 5M8 12l1-3h6l1 3M6 17v2M18 17v2"/><circle cx="8" cy="15" r="1"/><circle cx="16" cy="15" r="1"/></svg><h2>주변 차량 정보</h2></div><small>{{ targets.length }}대</small></header>
              <div v-if="targets.length" class="nearby-list">
                <div v-for="target in targets" :key="target.track_id">
                  <strong>{{ target.track_id }}</strong>
                  <span>{{ target.behavior ?? '행동 분석 중' }}
                    <small>{{ target.speed_kph != null && Number.isFinite(target.speed_kph) ? `${target.speed_kph.toFixed(1)} km/h` : '속도 측정 대기' }}</small>
                    <small v-if="!hasTargetScore(target)">{{ targetScorePending(target) }}</small>
                  </span>
                  <b v-if="hasTargetScore(target)" :class="target.risk_level.toLowerCase()">{{ Math.round(target.risk_score) }}</b>
                  <b v-else aria-label="점수 분석 대기">—</b>
                </div>
              </div>
              <div v-else class="dashboard-empty">탐지된 주변 차량이 없습니다.</div>
            </section>
            <section v-else class="panel event-log-panel">
              <header class="panel-heading"><div><svg class="heading-icon warning-icon" viewBox="0 0 24 24" aria-hidden="true"><path d="M12 3 2.5 20h19z"/><path d="M12 9v5M12 17h.01"/></svg><h2>의심 차량 상세 로그</h2></div><button type="button" aria-label="주변 차량 정보로 돌아가기" @click="closeEventDetail">×</button></header>
              <div class="event-log-scroll">
              <dl v-if="selectedEvent" class="suspect-detail"><div><dt>차량 ID</dt><dd>{{ selectedEvent.track_id }}</dd></div><div><dt>실시간 위험 점수</dt><dd v-if="hasLiveEventScore && liveEventTarget" class="danger" aria-live="polite">{{ Math.round(liveEventTarget.risk_score) }}%</dd><dd v-else class="score-waiting">신호 대기</dd></div><div><dt>탐지 위치</dt><dd>{{ selectedEvent.location_label ?? activePatrol.session.route_name }}</dd></div><div><dt>탐지 시각</dt><dd>{{ formatDetectionTime(selectedEvent.confirmed_at) }}</dd></div><div><dt>판단 근거</dt><dd>차선 내 좌우 흔들림</dd></div></dl>
              <div class="risk-trend" aria-label="위험 점수 변화 그래프">
                <div><strong>이상 점수 추이</strong><span>기준 {{ evidenceThreshold }}</span></div>
                <svg viewBox="0 0 100 42" preserveAspectRatio="none" role="img">
                  <line x1="0" :y1="thresholdY" x2="100" :y2="thresholdY" />
                  <polyline v-if="riskTrendPoints" :points="riskTrendPoints" />
                </svg>
                <div class="risk-trend-axis"><span>-180초</span><span>탐지 시점</span></div>
                <p v-if="!riskTrendPoints">점수 변화 기록을 불러오는 중입니다.</p>
              </div>
              </div>
              <div v-if="selectedEventDetail?.operator_decision === 'DISPATCH'" class="decision-actions handover-action"><button type="button" class="dispatch" :disabled="Boolean(eventAction)" @click="handoverDialogOpen = true">현장 인계 완료</button></div>
              <div v-else class="decision-actions"><button type="button" class="dispatch" :disabled="Boolean(eventAction)" @click="dispatchDialogOpen = true">현장 출동</button><button type="button" class="withdraw" :disabled="Boolean(eventAction)" @click="withdrawDialogOpen = true">철회</button></div>
            </section>
          </div>
        </div>

        <div v-if="!isMonitoringView" class="main-grid">
          <section class="panel map-panel">
            <header class="panel-heading"><div><svg class="heading-icon" viewBox="0 0 24 24" aria-hidden="true"><path d="M20 10c0 5-8 11-8 11S4 15 4 10a8 8 0 1 1 16 0Z"/><circle cx="12" cy="10" r="2.5"/></svg><h2>실시간 순찰 현황</h2></div><small>상암</small></header>
            <div class="map-body">
              <MGeoMapCanvas :x="telemetry?.x" :y="telemetry?.y" :heading-rad="telemetry?.heading_rad" :route-points="routePoints" />
              <div v-if="!activePatrol && !isLoading" class="empty-overlay">
                <strong>대기 중</strong><span>순찰을 시작하면 경로가 지도에 표시됩니다.</span>
              </div>
            </div>
          </section>

          <section class="panel camera-panel">
            <header class="panel-heading"><div><svg class="heading-icon" viewBox="0 0 24 24" aria-hidden="true"><path d="m5 11 1.5-5h11l1.5 5M4 11h16v7H4zM7 18v2M17 18v2"/><circle cx="7.5" cy="14.5" r="1"/><circle cx="16.5" cy="14.5" r="1"/></svg><h2>차량 시점 카메라</h2></div><small>{{ activePatrol ? 'PATROLLING' : 'STANDBY' }}</small></header>
            <div class="camera-body">
              <template v-if="activePatrol?.vehicle.stream_url"><video ref="videoElement" autoplay muted playsinline></video><div v-if="videoStatus !== 'playing'" class="camera-stream-wait"><strong>{{ videoStatus === 'error' ? '영상 연결 확인 필요' : '영상 신호 연결 중' }}</strong><small>차량의 실시간 스트림을 불러오고 있습니다.</small></div></template>
              <div v-else-if="activePatrol" class="mock-road"><div class="mock-lane left"></div><div class="mock-lane right"></div><strong>개발용 영상 영역</strong><small>차량 스트림이 연결되면 실시간 영상이 표시됩니다.</small></div>
              <div v-else class="camera-empty"><span aria-hidden="true"></span><strong>대기 중</strong><small>순찰 시작 후 실시간 영상이 표시됩니다.</small></div>
            </div>
          </section>

          <section class="panel status-panel">
            <header class="panel-heading"><div><svg class="heading-icon" viewBox="0 0 24 24" aria-hidden="true"><path d="M4 19V9M10 19V5M16 19v-7M22 19V3M2 19h21"/></svg><h2>운영 현황</h2></div></header>
            <dl>
              <div><dt>순찰 상태</dt><dd>{{ activePatrol ? '순찰 중' : '-' }}</dd></div>
              <div><dt>차량</dt><dd>{{ activePatrol?.vehicle.vehicle_name ?? '-' }}</dd></div>
              <div><dt>순찰 경로</dt><dd>{{ activePatrol?.session.route_name ?? '-' }}</dd></div>
              <div><dt>시작 시각</dt><dd>{{ formatTime(activePatrol?.session.started_at) }}</dd></div>
              <div><dt>미처리 알림</dt><dd>{{ activePatrol ? `${activePatrol.open_events.length}건` : '-' }}</dd></div>
            </dl>
          </section>
        </div>

        <section v-if="!isMonitoringView" class="panel alerts-panel">
          <header class="panel-heading"><div><svg class="heading-icon" viewBox="0 0 24 24" aria-hidden="true"><path d="M18 8a6 6 0 0 0-12 0c0 7-3 7-3 9h18c0-2-3-2-3-9M9.5 20h5"/></svg><h2>최근 이상 알림</h2></div><button type="button" @click="router.push({ name: 'patrol-history' })">전체 기록 보기 →</button></header>
          <div v-if="recentAlerts.length" class="alert-list">
            <button v-for="event in recentAlerts" :key="event.event_id" type="button" @click="openRecentAlert(event)">
              <time>{{ formatTime(event.confirmed_at) }}</time>
              <strong>{{ event.track_id }}</strong>
              <span>{{ event.location_label ?? '위치 확인 중' }}</span>
              <span>{{ Math.round(event.confirmed_score) }}%</span>
              <i>{{ event.outcome === 'WITHDRAWN' ? '철회' : event.outcome === 'HANDED_OVER' ? '현장 인계' : '확인 필요' }}</i>
            </button>
          </div>
          <div v-else class="alerts-empty"><span>최근 수신된 이상 알림이 없습니다.</span></div>
        </section>
      </div>
    </section>

    <AnomalyAlertModal v-if="currentAlert" :event="currentAlert" @close="closeAlert" @detail="openAlertDetail" />

    <div v-if="stopFailureToast" class="stop-failure-toast" role="alert">종료 요청에 실패했습니다.</div>

    <div v-if="stopDialogOpen" class="dashboard-dialog-backdrop" @click.self="stopDialogOpen = false">
      <section class="dashboard-stop-dialog" role="dialog" aria-modal="true" aria-labelledby="dashboard-stop-title"><h2 id="dashboard-stop-title">현재 순찰을 종료할까요?</h2><p>종료 시 차량에 복귀 명령을 전달합니다.</p><div><button type="button" @click="stopDialogOpen = false">취소</button><button type="button" :disabled="isStopping" @click="finishPatrol(false)">{{ isStopping ? '요청 중' : '순찰 종료' }}</button></div></section>
    </div>

    <div v-if="withdrawDialogOpen" class="dashboard-dialog-backdrop" @click.self="withdrawDialogOpen = false">
      <section class="dashboard-stop-dialog withdraw-confirm-dialog" role="dialog" aria-modal="true" aria-labelledby="withdraw-confirm-title"><h2 id="withdraw-confirm-title">철회하시겠습니까?</h2><p>이상 차량 알림을 철회하면 주변 차량 현황으로 돌아갑니다.</p><div><button type="button" :disabled="Boolean(eventAction)" @click="withdrawDialogOpen = false">아니오</button><button type="button" :disabled="Boolean(eventAction)" @click="handleEventDecision('WITHDRAW')">{{ eventAction ? '처리 중' : '예' }}</button></div></section>
    </div>

    <div v-if="dispatchDialogOpen" class="dashboard-dialog-backdrop" @click.self="dispatchDialogOpen = false">
      <section class="dashboard-stop-dialog action-confirm-dialog" role="dialog" aria-modal="true" aria-labelledby="dispatch-confirm-title"><h2 id="dispatch-confirm-title">현장 출동을 요청하시겠습니까?</h2><p>가까운 지구대에 출동 요청을 전달합니다.</p><div><button type="button" :disabled="Boolean(eventAction)" @click="dispatchDialogOpen = false">아니오</button><button type="button" :disabled="Boolean(eventAction)" @click="handleEventDecision('DISPATCH')">{{ eventAction ? '처리 중' : '예' }}</button></div></section>
    </div>

    <div v-if="handoverDialogOpen" class="dashboard-dialog-backdrop" @click.self="handoverDialogOpen = false">
      <section class="dashboard-stop-dialog action-confirm-dialog" role="dialog" aria-modal="true" aria-labelledby="handover-confirm-title"><h2 id="handover-confirm-title">정상적으로 인계가 완료되었나요?</h2><p>완료 처리 시 해당 사건이 종료됩니다.</p><div><button type="button" :disabled="Boolean(eventAction)" @click="handoverDialogOpen = false">아니오</button><button type="button" :disabled="Boolean(eventAction)" @click="completeHandover">{{ eventAction ? '처리 중' : '예' }}</button></div></section>
    </div>
  </main>
</template>

<style scoped>
.dashboard-page{--bg:#041326;--panel:#071d38;--panel-2:#092542;--line:#174d7d;--blue:#1686ff;--text:#f3f8ff;--muted:#8eacd0;display:flex;width:100%;height:100dvh;overflow:hidden;background:radial-gradient(circle at 50% -10%,#0b3765 0,transparent 38%),var(--bg);color:var(--text)}
button{font:inherit}.sidebar{position:sticky;top:0;display:flex;width:176px;height:100vh;flex:0 0 176px;flex-direction:column;border-right:1px solid #123c64;background:rgba(3,17,34,.96)}
.brand{display:grid;height:112px;place-items:center;border-bottom:1px solid #123c64}.brand img{width:108px;max-height:70px;object-fit:contain}
nav{display:grid;gap:8px;padding:22px 9px}.nav-item{display:flex;align-items:center;gap:11px;padding:14px 12px;border:1px solid transparent;border-radius:5px;background:transparent;color:#a9bfdc;text-align:left;cursor:pointer;white-space:nowrap}.nav-item svg{width:24px;height:24px;flex:0 0 24px;fill:none;stroke:#a9c9ed;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}.nav-item:hover{background:#0a294a;color:#fff}.nav-item.active{border-color:#2384d1;background:linear-gradient(90deg,#086dc8,#3d42c8);color:#fff;box-shadow:0 0 18px rgba(34,111,255,.3)}.nav-item.active svg{stroke:#fff;filter:drop-shadow(0 0 4px #fff)}
.operator-avatar{display:grid;width:34px;height:34px;place-items:center;border:1px solid #2874b7;border-radius:50%;background:#0b3159;color:#a8d1ff}.dashboard-shell{display:flex;min-width:0;height:100dvh;flex:1;flex-direction:column;overflow:hidden}.topbar{display:flex;min-height:86px;align-items:center;justify-content:space-between;padding:0 28px;border-bottom:1px solid #17466f;background:rgba(3,20,39,.78)}.topbar p{margin:0 0 5px;color:#459bea;font-size:11px;font-weight:800;letter-spacing:.19em}.topbar h1{margin:0;font-size:25px;letter-spacing:-.03em}.topbar-meta{display:flex;align-items:center;gap:24px}.clock{display:grid;gap:4px;text-align:right}.clock small{color:#819dbc}.clock strong{color:#a9d3ff;font-size:20px}.header-operator{display:flex;align-items:center;gap:9px;padding-left:20px;border-left:1px solid #245076}.header-operator>span:nth-child(2){display:grid;min-width:90px}.header-operator small{margin-top:2px;color:#6f8cab;font-size:10px}.header-operator button{display:grid;width:36px;height:36px;place-items:center;border:1px solid #24577f;border-radius:4px;background:#092541;color:#8eb9e4;cursor:pointer}.header-operator button:hover{border-color:#3889c9;color:#fff}.header-operator svg{width:20px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}
.notice{display:flex;align-items:center;justify-content:space-between;margin:10px 18px -2px;padding:9px 14px;border:1px solid #a7711c;background:#2e2410;color:#ffd888;font-size:13px}.notice button{border:0;background:transparent;color:inherit;font-size:21px;cursor:pointer}.dashboard-content{display:grid;min-height:0;flex:1;grid-template-rows:minmax(104px,.75fr) minmax(260px,2.25fr) minmax(112px,.85fr);gap:10px;padding:12px 18px 16px}.dashboard-content.active-dashboard{grid-template-rows:minmax(0,1fr)}.panel{min-height:0;overflow:hidden;border:1px solid var(--line);border-radius:5px;background:rgba(6,28,54,.92);box-shadow:inset 0 1px rgba(99,172,239,.05)}
.overview{display:grid;grid-template-columns:auto 1fr auto;align-items:center;gap:18px;padding:14px 22px;background:linear-gradient(90deg,rgba(7,34,65,.96),rgba(6,26,50,.96))}.overview.running{border-color:#1b6b9e}.overview-icon{display:grid;width:56px;height:56px;place-items:center;border:1px solid #1a5d91;border-radius:50%;background:#092c50;color:#69afff;font-size:25px}.eyebrow{color:#4f9ae4;font-size:9px;font-weight:800;letter-spacing:.17em}.overview h2{margin:5px 0;font-size:22px}.overview p{margin:0;color:#91afd0;font-size:13px}.primary-action{padding:12px 20px;border:1px solid #26a8ff;border-radius:4px;background:#0879ed;color:#fff;font-weight:800;cursor:pointer;box-shadow:0 0 20px rgba(0,130,255,.2)}.primary-action span{margin-left:18px;font-size:20px}.primary-action:disabled{opacity:.55;cursor:wait}
.patrol-strip{display:grid;grid-template-columns:1.45fr 1fr .7fr .8fr auto;align-items:center;gap:18px;padding:11px 18px}.patrol-strip>div{display:flex;align-items:center;gap:10px;min-width:0}.patrol-strip>div:first-child i{width:10px;height:10px;flex:0 0 10px;border-radius:50%;background:#3be39d;box-shadow:0 0 10px #3be39d}.patrol-strip span,.patrol-strip>div:not(:first-child){display:grid}.patrol-strip small{color:#7795b6;font-size:9px}.patrol-strip strong{overflow:hidden;margin-top:3px;color:#eef7ff;font-size:13px;text-overflow:ellipsis;white-space:nowrap}.patrol-strip em{color:#7192b6;font-size:10px;font-style:normal}.patrol-strip .running-label{color:#3be39d}.patrol-strip .danger{color:#ff6873}.patrol-strip button{padding:10px 14px;border:1px solid #2771aa;border-radius:3px;background:#092b4c;color:#9dcbf7;font-size:11px;cursor:pointer}
.main-grid{display:grid;min-height:0;grid-template-columns:minmax(330px,1.1fr) minmax(300px,.9fr) 330px;gap:10px}.panel-heading{display:flex;height:48px;align-items:center;justify-content:space-between;padding:0 15px;border-bottom:1px solid #174d7d}.panel-heading>div{display:flex;align-items:center;gap:10px}.panel-heading span{color:#62aaff;font-size:19px}.panel-heading h2{margin:0;font-size:16px}.panel-heading small{color:#6f91b8;font-size:10px;font-weight:800;letter-spacing:.08em}.panel-heading small.live{color:#ff6672}.panel-heading button{border:0;background:transparent;color:#77b8f5;cursor:pointer}
.map-body,.camera-body{position:relative;height:calc(100% - 48px)}.map-body :deep(.mgeo-map){filter:none}.empty-overlay{position:absolute;inset:0;display:grid;place-content:center;gap:8px;background:rgba(2,16,31,.42);text-align:center;pointer-events:none}.empty-overlay strong{font-size:19px}.empty-overlay span{color:#91aaca;font-size:12px}.camera-body{background:radial-gradient(circle at 50% 35%,#153a5e,#041322 67%)}.camera-body video{width:100%;height:100%;object-fit:cover}.camera-empty{display:grid;height:100%;place-content:center;gap:7px;text-align:center}.camera-empty>span{color:#4a7da9;font-size:34px}.camera-empty strong{font-size:18px}.camera-empty small{color:#7895b6}
.status-panel dl{margin:0;padding:4px 16px}.status-panel dl div{display:flex;align-items:center;justify-content:space-between;gap:20px;padding:15px 2px;border-bottom:1px solid rgba(31,83,126,.65)}.status-panel dl div:last-child{border:0}.status-panel dt{color:#7f9dbc;font-size:13px}.status-panel dd{margin:0;max-width:190px;overflow:hidden;color:#dceaff;font-size:13px;text-align:right;text-overflow:ellipsis;white-space:nowrap}.status-panel dd.positive{color:#4be7a4}.status-panel dd.danger{color:#ff6571;font-weight:800}
.alerts-panel{min-height:0}.alert-list{display:grid}.alert-list button{display:grid;grid-template-columns:1fr 1.5fr 1fr 1fr auto;gap:16px;align-items:center;padding:9px 15px;border:0;border-bottom:1px solid rgba(31,83,126,.55);background:transparent;color:#adc2db;text-align:left;cursor:pointer}.alert-list button:hover{background:#0a2b4c}.alert-list strong{color:#fff}.alert-list i{padding:5px 9px;border:1px solid #a9464d;border-radius:3px;background:#39151d;color:#ff737d;font-size:11px;font-style:normal}.alerts-empty{display:grid;height:calc(100% - 48px);place-items:center;color:#718dac;font-size:13px}
.active-monitor-grid{display:grid;min-height:0;grid-template-columns:minmax(0,1.8fr) minmax(300px,.72fr);gap:10px}.active-camera{display:flex;min-height:0;flex-direction:column}.active-camera .camera-body{min-height:0;flex:1;height:auto;overflow:hidden}.active-right-rail{display:grid;min-height:0;grid-template-rows:minmax(138px,.38fr) minmax(0,1.62fr);gap:10px}.mock-road{position:absolute;inset:0;display:grid;place-content:center;gap:7px;overflow:hidden;background:linear-gradient(#193752 0 43%,#101a28 43%);text-align:center}.mock-road strong{z-index:1;font-size:19px}.mock-road small{z-index:1;color:#89a4bf}.mock-lane{position:absolute;bottom:-18%;width:3px;height:68%;background:#eef4f8;transform-origin:bottom}.mock-lane.left{left:42%;transform:rotate(12deg)}.mock-lane.right{right:42%;transform:rotate(-12deg)}.camera-map{position:absolute;z-index:3;top:14px;right:14px;width:32%;height:31%;overflow:hidden;border:1px solid #4296d5;border-radius:3px;background:#071a2c;box-shadow:0 8px 22px rgba(0,0,0,.45)}.camera-map :deep(.mgeo-map){width:100%;height:100%;filter:none}.fleet-row{display:grid;grid-template-columns:1.2fr .8fr .7fr;gap:8px;align-items:center;padding:10px 12px;border-bottom:1px solid #17466f;font-size:11px}.fleet-row span{width:max-content;padding:4px 7px;border:1px solid #29bf87;border-radius:14px;color:#43e3a5}.fleet-row em{color:#42e2a4;font-size:9px;font-style:normal}.fleet-compact{display:grid;grid-template-columns:.7fr 1.3fr .9fr;gap:7px;padding:9px 12px;color:#86a4c3;font-size:9px}.fleet-compact span,.fleet-compact time{overflow:hidden;text-overflow:ellipsis;white-space:nowrap}.stop-patrol{padding:5px 8px!important;border:1px solid #a9444d!important;border-radius:3px;background:#35171d!important;color:#ff7780!important;font-size:9px!important}.nearby-panel,.event-log-panel{display:flex;min-height:0;flex-direction:column}.nearby-list{min-height:0;overflow:auto}.nearby-list>div{display:grid;grid-template-columns:.8fr 1.4fr 35px;gap:8px;align-items:center;padding:10px 12px;border-bottom:1px solid #153e62}.nearby-list strong{font-size:10px}.nearby-list span{display:grid;overflow:hidden;color:#91acca;font-size:9px;text-overflow:ellipsis;white-space:nowrap}.nearby-list small{color:#6f8bab}.nearby-list b{display:grid;width:31px;height:31px;place-items:center;border-radius:3px;background:#15395d;color:#78b4f3;font-size:10px}.nearby-list b.medium{background:#3b3012;color:#ffc94f}.nearby-list b.high{background:#3b171e;color:#ff6873}.dashboard-empty{display:grid;height:calc(100% - 48px);place-items:center;padding:16px;color:#708daf;font-size:11px;text-align:center}.suspect-detail{min-height:0;margin:0;padding:4px 14px;overflow:auto}.suspect-detail div{display:grid;grid-template-columns:90px 1fr;padding:11px 0;border-bottom:1px solid #153e62}.suspect-detail dt{color:#7897b7;font-size:10px}.suspect-detail dd{margin:0;color:#e7f2fd;font-size:11px}.suspect-detail .danger{color:#ff5e69;font-size:18px;font-weight:900}.decision-actions{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin:auto 10px 10px;padding-top:10px}.decision-actions button{height:43px;border-radius:3px;color:#fff;font-weight:800;cursor:pointer}.decision-actions .dispatch{border:1px solid #28a5ff;background:#0879ed}.decision-actions .withdraw{border:1px solid #55728d;background:#18344f}.dashboard-dialog-backdrop{position:fixed;z-index:40;inset:0;display:grid;place-items:center;padding:20px;background:rgba(1,9,20,.68)}.dashboard-stop-dialog{width:min(390px,100%);padding:24px;border:1px solid #245c88;border-radius:3px;background:#071d38;color:#fff;box-shadow:0 24px 70px rgba(0,0,0,.5)}.dashboard-stop-dialog h2{margin:0 0 8px;font-size:20px}.dashboard-stop-dialog p{margin:0 0 20px;color:#8ea8c5;font-size:12px}.dashboard-stop-dialog>div{display:grid;grid-template-columns:1fr 1fr;gap:8px}.dashboard-stop-dialog button{height:42px;border:1px solid #315c80;border-radius:3px;background:#102d49;color:#cbe0f5;font-weight:800;cursor:pointer}.dashboard-stop-dialog button:last-child{border-color:#a9444d;background:#411a21;color:#ff838b}
@media(max-width:1200px){.main-grid{grid-template-columns:1fr 1fr}.status-panel{grid-column:1/-1}.status-panel dl{display:grid;grid-template-columns:repeat(5,1fr)}.status-panel dl div{display:grid;justify-content:start;border-right:1px solid rgba(31,83,126,.65);border-bottom:0}.status-panel dd{text-align:left}.active-monitor-grid{grid-template-columns:minmax(0,1.55fr) minmax(280px,.75fr)}}
@media(max-width:850px){.dashboard-page{display:block;height:auto;min-height:100dvh;overflow:visible;padding-bottom:70px}.dashboard-shell{height:auto;min-height:100dvh;overflow:visible}.sidebar{position:fixed;z-index:20;right:0;bottom:0;left:0;top:auto;width:auto;height:66px;flex-direction:row;border-top:1px solid #174d7d;border-right:0}.brand{display:none}.sidebar nav{display:grid;width:100%;grid-template-columns:repeat(4,1fr);padding:5px}.nav-item{justify-content:center;padding:8px}.nav-item strong{display:none}.topbar{min-height:92px;padding:0 16px}.topbar h1{font-size:20px}.clock{display:none}.dashboard-content,.dashboard-content.active-dashboard{display:grid;grid-template-rows:auto;padding:14px}.active-monitor-grid{grid-template-columns:1fr;grid-template-rows:390px auto}.active-right-rail{grid-template-rows:auto 310px}.camera-map{width:38%;height:34%}.main-grid{grid-template-columns:1fr}.map-body,.camera-body{height:280px}.status-panel{grid-column:auto}.status-panel dl{display:block}.status-panel dl div{display:flex;border-right:0;border-bottom:1px solid rgba(31,83,126,.65)}.status-panel dd{text-align:right}.overview{grid-template-columns:auto 1fr}.overview-icon{display:none}.primary-action{grid-column:1/-1}.alert-list button{grid-template-columns:1fr 1fr auto}.alert-list button span:nth-of-type(2),.alert-list time{display:none}.alerts-empty{height:90px}}
@media(max-width:520px){.topbar p{display:none}.topbar h1{font-size:17px}.header-operator>span{display:none}.header-operator{padding-left:8px}.overview{padding:20px}.overview h2{font-size:21px}.map-body,.camera-body{height:245px}}
.overview{grid-template-columns:1fr auto}.heading-icon{width:22px;height:22px;flex:0 0 22px;fill:none;stroke:#62aaff;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}.heading-icon.warning-icon{stroke:#ff6973}
.camera-stream-wait{position:absolute;z-index:2;inset:0;display:grid;place-content:center;gap:7px;background:rgba(4,19,34,.78);color:#eef7ff;text-align:center;pointer-events:none}.camera-stream-wait small{color:#7895b6}
@media(min-width:851px){.dashboard-content:not(.active-dashboard){grid-template-rows:82px minmax(220px,1fr) minmax(190px,.72fr)}.overview{padding:10px 18px}.overview h2{margin:2px 0 4px;font-size:19px}.overview p{font-size:11px}.primary-action{padding:9px 15px;font-size:12px}.primary-action span{margin-left:12px;font-size:17px}.alerts-panel{min-height:190px}.alert-list{max-height:calc(100% - 48px);overflow:auto}.alert-list button{min-height:35px;padding:7px 15px}}
.fleet-panel{display:flex;min-height:0;flex-direction:column}.fleet-status-list{min-height:0;margin:0;padding:2px 14px}.fleet-status-list>div{display:grid;grid-template-columns:92px minmax(0,1fr);align-items:center;min-height:35px;border-bottom:1px solid #17466f}.fleet-status-list>div:last-child{border-bottom:0}.fleet-status-list dt{color:#7898ba;font-size:10px}.fleet-status-list dd{overflow:hidden;margin:0;color:#f0f7ff;font-size:11px;text-align:right;text-overflow:ellipsis;white-space:nowrap}.fleet-status-list dd.running,.fleet-status-list dd.online{color:#42e2a4}.fleet-actions{display:flex;justify-content:flex-end;margin-top:auto;padding:5px 12px 10px}.fleet-actions .stop-patrol{min-width:82px;height:31px;padding:0 13px!important;border:1px solid #28a5ff!important;background:#0879ed!important;color:#fff!important;font-size:10px!important;font-weight:800}@media(min-width:851px){.active-right-rail{grid-template-rows:minmax(178px,.5fr) minmax(0,1.5fr)}}
.fleet-status-list .pending-alert-value{display:flex;align-items:center;justify-content:flex-end;gap:10px;overflow:visible}.pending-alert-value.has-pending-alert span{color:#ff838b;font-weight:800}.pending-alert-value button{padding:5px 9px;border:1px solid #4296d5;border-radius:3px;background:#124274;color:#eaf5ff;font-size:10px;font-weight:800;cursor:pointer}.pending-alert-value button:hover{background:#1c5b98}@media(min-width:851px){.active-right-rail{grid-template-rows:minmax(205px,.55fr) minmax(0,1.45fr)}}
.event-log-panel .suspect-detail{flex:0 0 auto;max-height:205px;padding-top:2px;overflow:auto}.event-log-panel .suspect-detail div{padding:7px 0}.risk-trend{position:relative;flex:1 1 118px;min-height:105px;margin:5px 12px 0;padding:8px 10px 5px;border:1px solid #254f78;border-radius:3px;background:#081d37}.risk-trend>div:first-child{display:flex;align-items:center;justify-content:space-between;color:#dcecff;font-size:10px}.risk-trend>div:first-child span{color:#ff737d}.risk-trend svg{display:block;width:100%;height:70px;margin-top:3px;overflow:visible}.risk-trend line{stroke:#ff9ca3;stroke-width:1;stroke-dasharray:3 2;vector-effect:non-scaling-stroke}.risk-trend polyline{fill:none;stroke:#ff5965;stroke-width:2;stroke-linecap:round;stroke-linejoin:round;vector-effect:non-scaling-stroke}.risk-trend-axis{display:flex;justify-content:space-between;color:#6f8eae;font-size:8px}.risk-trend p{position:absolute;inset:0;display:grid;margin:0;place-items:center;color:#718dac;font-size:9px}.event-log-panel .decision-actions{flex:0 0 auto;margin-top:7px}
.withdraw-confirm-dialog button:last-child{border-color:#28a5ff;background:#0879ed;color:#fff}
.action-confirm-dialog button:last-child{border-color:#28a5ff;background:#0879ed;color:#fff}.decision-actions.handover-action{grid-template-columns:1fr}.handover-action .dispatch{width:100%}
.camera-live-badge{position:absolute;z-index:5;top:14px;left:16px;padding:5px 8px;border-radius:3px;background:rgba(4,16,30,.68);color:#ff6973;font-size:10px;font-weight:900;letter-spacing:.08em;pointer-events:none}
.panel-heading .fleet-summary{max-width:55%;overflow:hidden;color:#9ab7d5;font-size:9px;font-weight:600;letter-spacing:0;text-overflow:ellipsis;white-space:nowrap}
.fleet-panel .panel-heading h2,.nearby-panel .panel-heading h2{font-size:18px}.fleet-panel .panel-heading small,.nearby-panel .panel-heading small{font-size:12px}.fleet-panel .panel-heading{gap:8px}.fleet-panel .panel-heading>div{min-width:0}.fleet-panel .panel-heading h2{white-space:nowrap}.fleet-panel .panel-heading .fleet-summary{min-width:0;max-width:50%;font-size:12px}.fleet-status-list>div{grid-template-columns:100px minmax(0,1fr);min-height:42px}.fleet-status-list dt{font-size:13px}.fleet-status-list dd{font-size:14px}.pending-alert-value button{font-size:12px}.fleet-actions .stop-patrol{min-width:90px;height:34px;font-size:12px!important}.nearby-list>div{grid-template-columns:minmax(72px,.8fr) minmax(0,1.4fr) 42px;gap:8px;min-height:63px}.nearby-list strong{font-size:14px}.nearby-list span{font-size:13px;line-height:1.4}.nearby-list small{font-size:12px}.nearby-list b{width:38px;height:38px;font-size:14px}
.dashboard-dialog-backdrop{background:rgba(4,17,34,.36);backdrop-filter:blur(5px);-webkit-backdrop-filter:blur(5px)}
.dashboard-stop-dialog{width:min(420px,100%);padding:22px 24px 18px;border:1px solid rgba(255,255,255,.78);border-radius:22px;background:linear-gradient(145deg,rgba(255,255,255,.88),rgba(235,244,255,.76));color:#17263c;box-shadow:0 18px 48px rgba(0,10,28,.26),inset 0 1px 1px rgba(255,255,255,.85);backdrop-filter:blur(24px) saturate(150%);-webkit-backdrop-filter:blur(24px) saturate(150%)}
.dashboard-stop-dialog h2{margin-bottom:7px;color:#15253a;font-size:19px;font-weight:800}.dashboard-stop-dialog p{margin-bottom:18px;color:#45576d;font-size:13px;line-height:1.5}.dashboard-stop-dialog>div{gap:10px}.dashboard-stop-dialog button{height:42px;border:1px solid rgba(90,119,155,.3);border-radius:12px;background:rgba(255,255,255,.55);color:#223751;font-size:14px;font-weight:700}.dashboard-stop-dialog button:hover{background:rgba(255,255,255,.82)}.dashboard-stop-dialog button:last-child,.withdraw-confirm-dialog button:last-child,.action-confirm-dialog button:last-child{border-color:rgba(48,109,211,.5);background:rgba(48,109,211,.88);color:#fff}.dashboard-stop-dialog button:last-child:hover{background:#2869d1}.dashboard-stop-dialog button:disabled{opacity:.55;cursor:wait}
.event-log-panel .suspect-detail{max-height:235px}.suspect-detail dd.score-waiting{color:#a8bfd8;font-size:11px}
.fleet-detail-list{min-height:0;margin:0;padding:0 14px}.fleet-detail-list>div{min-height:46px;border-bottom:1px solid #17466f}.fleet-detail-list>div:last-child{border-bottom:0}.fleet-pair-row{display:grid;grid-template-columns:1fr 1fr;gap:14px;align-items:center}.fleet-pair-row>div{display:flex;min-width:0;align-items:center;justify-content:space-between;gap:5px}.fleet-detail-list dt{flex:0 0 auto;color:#7898ba;font-size:12px}.fleet-detail-list dd{min-width:0;margin:0;overflow:hidden;color:#f0f7ff;font-size:13px;text-align:right;text-overflow:ellipsis;white-space:nowrap}.fleet-detail-list dd.running,.fleet-detail-list dd.online{color:#42e2a4}.fleet-alert-row{display:flex;align-items:center;justify-content:space-between;gap:12px}.fleet-alert-row dd{display:flex;align-items:center;gap:8px;overflow:visible}.fleet-alert-row dd.has-pending-alert{color:#ff838b;font-weight:800}.fleet-alert-row button{display:grid;width:29px;height:29px;flex:0 0 29px;place-items:center;border:1px solid #4296d5;border-radius:4px;background:#124274;color:#eaf5ff;font-size:21px;line-height:1;cursor:pointer}.fleet-alert-row button:hover{background:#1c5b98}.fleet-panel .fleet-actions{flex:0 0 auto;margin-top:auto;padding:8px 14px 12px}.fleet-panel .fleet-actions .stop-patrol{height:34px}@media(min-width:851px){.active-right-rail{grid-template-rows:minmax(250px,.64fr) minmax(0,1.36fr)}}@media(max-width:1100px){.fleet-pair-row{gap:8px}.fleet-pair-row>div{display:block}.fleet-pair-row dd{text-align:left}}
.fleet-alert-row button{border:0;border-radius:0;background:transparent;color:#9cc8ff}.fleet-alert-row button:hover{background:transparent;color:#fff}
.fleet-panel .panel-heading,.event-log-panel .panel-heading,.nearby-panel .panel-heading{flex:0 0 48px;box-sizing:border-box}.fleet-detail-list>div{min-height:40px}.fleet-panel .fleet-actions{padding:5px 14px 8px}.fleet-panel .fleet-actions .stop-patrol{min-width:76px;height:30px;padding:0 10px!important;font-size:11px!important}@media(min-width:851px){.active-right-rail{grid-template-rows:minmax(215px,auto) minmax(0,1fr)}}
.fleet-panel .fleet-actions .stop-patrol{display:inline-flex;align-items:center;justify-content:center;gap:6px}.button-spinner{width:10px;height:10px;box-sizing:border-box;border:2px solid rgba(255,255,255,.35);border-top-color:#fff;border-radius:50%;animation:stop-spin .75s linear infinite}@keyframes stop-spin{to{transform:rotate(360deg)}}
.stop-failure-toast{position:fixed;z-index:60;top:24%;left:50%;width:max-content;max-width:calc(100vw - 40px);padding:13px 20px;border:1px solid rgba(255,105,115,.88);border-radius:4px;background:linear-gradient(145deg,rgba(255,255,255,.94),rgba(255,232,235,.88));color:#9f2631;font-size:14px;font-weight:800;box-shadow:0 0 0 1px rgba(255,74,88,.18),0 0 24px rgba(255,55,72,.42),0 14px 38px rgba(91,6,18,.3),inset 0 1px rgba(255,255,255,.92);backdrop-filter:blur(18px) saturate(145%);-webkit-backdrop-filter:blur(18px) saturate(145%);transform:translateX(-50%)}
.event-log-scroll{min-height:0;flex:1 1 auto;overflow-y:auto;overflow-x:hidden}.event-log-scroll .suspect-detail{max-height:none;overflow:visible}.event-log-scroll .risk-trend{min-height:105px;margin-bottom:8px}.event-log-panel .decision-actions{flex:0 0 auto;margin:0 10px 10px;padding-top:8px;background:#071d38}
.event-log-scroll .suspect-detail{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));column-gap:14px}.event-log-scroll .suspect-detail div:nth-child(-n+2){display:flex;min-width:0;flex-direction:column;align-items:flex-start;gap:4px;padding:8px 0}.event-log-scroll .suspect-detail div:nth-child(n+3){grid-column:1/-1;padding:7px 0}.event-log-scroll .suspect-detail dt,.event-log-scroll .suspect-detail dd{min-width:0}.event-log-scroll .risk-trend{min-height:88px;margin-top:4px;margin-bottom:4px}.event-log-scroll .risk-trend svg{height:52px}.event-log-scroll .risk-trend-axis{font-size:9px}
.event-log-scroll{display:flex;flex-direction:column}.event-log-scroll .suspect-detail{flex:0 0 auto}.event-log-scroll .risk-trend{display:flex;min-height:112px;flex:1 0 112px;flex-direction:column;justify-content:center;box-sizing:border-box;margin:0 14px;padding:12px 0;border:0;border-radius:0;background:transparent}.event-log-scroll .risk-trend svg{height:60px;flex:0 0 60px;margin-top:4px}.event-log-scroll .risk-trend-axis{flex:0 0 auto}
</style>
