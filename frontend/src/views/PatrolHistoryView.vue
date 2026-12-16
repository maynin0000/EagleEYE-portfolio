<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import AppSidebar from '@/components/AppSidebar.vue'
import OperatorHeaderMeta from '@/components/OperatorHeaderMeta.vue'
import { getAnomalyEvent } from '@/services/anomaly'
import { getPatrolSessionDetail, getPatrolSessionHistory } from '@/services/patrol'
import { useAuthStore } from '@/stores/auth'
import type {
  AnomalyEventDetail,
  AnomalyEventSummary,
  PatrolSessionDetail,
  PatrolSessionHistoryItem,
  VehicleCommand,
} from '@/types/patrol'

const PAGE_SIZE = 10
const router = useRouter()
const auth = useAuthStore()
const useMock = computed(() => auth.isMockAuthEnabled)
const sessions = ref<PatrolSessionHistoryItem[]>([])
const selected = ref<PatrolSessionDetail | null>(null)
const selectedVehicle = ref<PatrolSessionHistoryItem | null>(null)
const selectedEvent = ref<AnomalyEventDetail | null>(null)
const page = ref(0)
const total = ref(0)
const isLoading = ref(true)
const isDetailLoading = ref(false)
const isEventDetailLoading = ref(false)
const errorMessage = ref('')
const eventErrorMessage = ref('')
const sessionIdQuery = ref('')
const operatorQuery = ref('')
const routeQuery = ref('')
const startDate = ref('')
const endDate = ref('')
const anomalyFilter = ref('ALL')
const connectionStatus = ref<'checking' | 'online' | 'offline'>('checking')
const pageCount = computed(() => Math.max(1, Math.ceil(total.value / PAGE_SIZE)))
const eventEvidence = computed(() => selectedEvent.value?.confirmation_evidence?.summary)
const filteredSessions = computed(() => {
  const sessionId = sessionIdQuery.value.trim().toLocaleLowerCase('ko-KR')
  const operator = operatorQuery.value.trim().toLocaleLowerCase('ko-KR')
  const route = routeQuery.value.trim().toLocaleLowerCase('ko-KR')
  return sessions.value.filter((session) => {
    const matchesSessionId =
      !sessionId ||
      [session.session_id, patrolRecordId(session)].some((value) =>
        value.toLocaleLowerCase('ko-KR').includes(sessionId),
      )
    const matchesOperator = !operator || operatorLabel(session).toLocaleLowerCase('ko-KR').includes(operator)
    const matchesRoute =
      !route ||
      [session.route_name, session.route_code].some((value) =>
        value?.toLocaleLowerCase('ko-KR').includes(route),
      )
    const sessionDate = new Date(session.started_at ?? session.created_at ?? '').getTime()
    const startTime = startDate.value ? new Date(`${startDate.value}T00:00:00`).getTime() : null
    const endTime = endDate.value ? new Date(`${endDate.value}T23:59:59.999`).getTime() : null
    const matchesDate =
      (!startTime || sessionDate >= startTime) && (!endTime || sessionDate <= endTime)
    const matchesAnomaly =
      anomalyFilter.value === 'ALL' ||
      (anomalyFilter.value === 'WITH' ? session.event_count > 0 : session.event_count === 0)
    return matchesSessionId && matchesOperator && matchesRoute && matchesDate && matchesAnomaly
  })
})

function formatDate(value?: string | null) {
  if (!value) return '-'
  return new Intl.DateTimeFormat('ko-KR', {
    year: '2-digit',
    month: '2-digit',
    day: '2-digit',
  }).format(new Date(value))
}

function formatTime(value?: string | null) {
  if (!value) return '-'
  return new Intl.DateTimeFormat('ko-KR', {
    hour: '2-digit',
    minute: '2-digit',
    hour12: false,
  }).format(new Date(value))
}

function patrolRecordId(session: PatrolSessionHistoryItem) {
  const timestamp = session.started_at ?? session.created_at
  const routeName = session.route_name || session.route_code || '미지정 루트'
  if (!timestamp) return `날짜미상_시간미상_${routeName}_순찰기록`

  const date = new Date(timestamp)
  if (Number.isNaN(date.getTime())) return `날짜미상_시간미상_${routeName}_순찰기록`

  const year = date.getFullYear()
  const month = String(date.getMonth() + 1).padStart(2, '0')
  const day = String(date.getDate()).padStart(2, '0')
  const hour = String(date.getHours()).padStart(2, '0')
  const minute = String(date.getMinutes()).padStart(2, '0')
  return `${year}-${month}-${day}_${hour}-${minute}_${routeName}_순찰기록`
}

function formatDateTime(value?: string | null) {
  if (!value) return '-'
  const date = new Date(value)
  const month = date.getMonth() + 1
  const day = date.getDate()
  const hour = String(date.getHours()).padStart(2, '0')
  const minute = String(date.getMinutes()).padStart(2, '0')
  return `${month}월 ${day}일 ${hour}시 ${minute}분`
}

function statusLabel(status: string) {
  const labels: Record<string, string> = {
    CREATED: '시작 대기',
    RUNNING: '순찰 중',
    COMPLETED: '완료',
    CANCELLED: '취소',
    FAILED: '비정상 종료',
  }
  return labels[status] ?? status
}

function outcomeLabel(event: AnomalyEventSummary) {
  const labels: Record<string, string> = {
    WITHDRAWN: '철회',
    HANDED_OVER: '현장 인계',
    UNRESOLVED: '미처리 종료',
  }
  if (event.outcome) return labels[event.outcome] ?? event.outcome
  if (event.operator_decision === 'DISPATCH') return '출동 결정'
  return '판단 대기'
}

function commandLabel(command: VehicleCommand) {
  const labels: Record<string, string> = {
    START_PATROL: '순찰 시작',
    STOP_PATROLLING: '순찰 종료',
    RETURN_TO_PATROL: '순찰 복귀',
  }
  return labels[command.command_type] ?? command.command_type
}

function commandStatus(status: string) {
  return status === 'COMPLETED' ? '완료' : status === 'FAILED' ? '실패' : '처리 중'
}

function operatorLabel(session: PatrolSessionHistoryItem) {
  if (session.operator_name) return session.operator_name
  if (session.operator_id === auth.operator?.operator_id || session.operator_id === 'mock-operator') {
    return auth.operator?.operator_name ?? '관제 담당자'
  }
  return '담당자 정보 없음'
}

async function selectSession(item: PatrolSessionHistoryItem) {
  selectedEvent.value = null
  eventErrorMessage.value = ''
  selectedVehicle.value = item
  isDetailLoading.value = true
  errorMessage.value = ''
  try {
    selected.value = await getPatrolSessionDetail(item.session_id, useMock.value)
  } catch {
    selected.value = null
    errorMessage.value = '상세 조회 실패'
  } finally {
    isDetailLoading.value = false
  }
}

async function loadPage(nextPage = page.value) {
  isLoading.value = true
  errorMessage.value = ''
  try {
    const result = await getPatrolSessionHistory(nextPage, PAGE_SIZE, useMock.value)
    sessions.value = result.items
    page.value = result.page
    total.value = result.total
    connectionStatus.value = useMock.value ? 'offline' : 'online'
    selected.value = null
    selectedVehicle.value = null
    selectedEvent.value = null
  } catch {
    sessions.value = []
    selected.value = null
    connectionStatus.value = 'offline'
    errorMessage.value = '순찰 기록 조회 실패'
  } finally {
    isLoading.value = false
  }
}

async function showEvent(eventId: string) {
  isEventDetailLoading.value = true
  eventErrorMessage.value = ''
  try {
    selectedEvent.value = await getAnomalyEvent(eventId, useMock.value)
  } catch {
    selectedEvent.value = null
    eventErrorMessage.value = '사건 상세 조회 실패'
  } finally {
    isEventDetailLoading.value = false
  }
}

function closeEvent() {
  selectedEvent.value = null
  eventErrorMessage.value = ''
}

function closeDetail() {
  selected.value = null
  selectedVehicle.value = null
  selectedEvent.value = null
  eventErrorMessage.value = ''
  errorMessage.value = ''
}

async function logout() {
  auth.logout()
  await router.replace('/login')
}

onMounted(() => loadPage())
</script>

<template>
  <main class="history-page">
    <AppSidebar active="history" />

    <div class="history-shell">
      <header class="history-topbar">
        <div><h1>순찰 이력</h1></div>
        <OperatorHeaderMeta :operator-name="auth.operator?.operator_name ?? '관제 담당자'" @logout="logout" />
      </header>

      <section class="history-content" aria-label="순찰 기록">
      <div v-if="isLoading" class="state-card" role="status">기록 조회 중</div>
      <div v-else-if="!sessions.length" class="state-card" role="status">
        <strong>기록 없음</strong>
        <span>{{ errorMessage || '완료된 순찰 없음' }}</span>
      </div>

      <div v-else class="history-grid" :class="{ 'detail-open': selectedVehicle }">
        <div v-if="!selectedVehicle" class="list-view">
          <section class="filter-panel" role="search" aria-label="순찰 기록 검색 및 필터">
            <div class="history-filters">
              <label class="search-field">
                <span class="sr-only">순찰 ID</span>
                <input v-model="sessionIdQuery" type="search" placeholder="순찰 기록명 검색" />
              </label>
              <label class="search-field">
                <span class="sr-only">담당자</span>
                <input v-model="operatorQuery" type="search" placeholder="담당자 검색" />
              </label>
              <label class="search-field">
                <span class="sr-only">경로</span>
                <input v-model="routeQuery" type="search" placeholder="경로명 또는 코드" />
              </label>
              <div class="filter-control date-filter">
                <span class="sr-only">일자</span>
                <div>
                  <input v-model="startDate" type="date" aria-label="검색 시작일" :max="endDate || undefined" />
                  <i aria-hidden="true">–</i>
                  <input v-model="endDate" type="date" aria-label="검색 종료일" :min="startDate || undefined" />
                </div>
              </div>
              <label>
                <span class="sr-only">이상 알림</span>
                <select v-model="anomalyFilter">
                  <option value="ALL">전체</option>
                  <option value="WITH">알림 있음</option>
                  <option value="WITHOUT">알림 없음</option>
                </select>
              </label>
            </div>
          </section>

          <section class="glass-card list-panel" aria-label="순찰일지 목록">
            <div class="list-head" aria-hidden="true">
            <span>순찰 ID</span><span>이상 알림</span><span>상태</span><span>담당자</span><span>일자</span>
          </div>
          <div class="session-list">
            <button
              v-for="item in filteredSessions"
              :key="item.session_id"
              type="button"
              class="session-row"
              @click="selectSession(item)"
            >
              <strong class="session-id" :title="`원본 ID: ${item.session_id}`">
                {{ patrolRecordId(item) }}
              </strong>
              <span class="event-count" :class="{ detected: item.event_count > 0 }">{{ item.event_count }}건</span>
              <span class="session-state" :class="item.session_status.toLowerCase()">
                <b>{{ statusLabel(item.session_status) }}</b>
              </span>
              <span class="operator-name">{{ operatorLabel(item) }}</span>
              <time>{{ formatDate(item.started_at ?? item.created_at) }}</time>
            </button>
            <p v-if="!filteredSessions.length" class="filter-empty">조건에 맞는 순찰 기록이 없습니다.</p>
          </div>
          <nav class="pagination" aria-label="순찰 기록 페이지">
            <button type="button" :disabled="page === 0" @click="loadPage(page - 1)">‹</button>
            <span>{{ page + 1 }} / {{ pageCount }}</span>
            <button type="button" :disabled="page + 1 >= pageCount" @click="loadPage(page + 1)">
              ›
            </button>
            </nav>
          </section>
        </div>

        <div v-else class="history-detail-backdrop" @click.self="closeDetail">
        <aside class="glass-card detail-panel" role="dialog" aria-modal="true" aria-label="선택 순찰 상세">
          <div v-if="isEventDetailLoading" class="detail-state" role="status">사건 상세 조회 중</div>
          <template v-else-if="selectedEvent">
            <header class="detail-head event-detail-head">
              <div>
                <span>사건 상세</span>
                <h2>{{ selectedEvent.track_id }}</h2>
              </div>
              <button type="button" aria-label="순찰 상세로 돌아가기" @click="closeEvent">×</button>
            </header>

            <dl class="event-summary-grid">
              <div><dt>위험 점수</dt><dd class="danger">{{ Math.round(selectedEvent.confirmed_score) }}</dd></div>
              <div><dt>발생 일시</dt><dd>{{ formatDateTime(selectedEvent.confirmed_at) }}</dd></div>
              <div><dt>처리 결과</dt><dd>{{ outcomeLabel(selectedEvent) }}</dd></div>
            </dl>

            <section class="event-evidence" aria-labelledby="event-evidence-title">
              <div class="section-title"><h3 id="event-evidence-title">판단 근거</h3></div>
              <dl>
                <div><dt>주요 근거</dt><dd>{{ eventEvidence?.primary_reason ?? '기록 없음' }}</dd></div>
                <div><dt>판단 기준</dt><dd>{{ eventEvidence?.threshold ?? '-' }}</dd></div>
                <div><dt>기준 초과율</dt><dd>{{ eventEvidence?.above_ratio != null ? `${Math.round(eventEvidence.above_ratio * 100)}%` : '-' }}</dd></div>
                <div><dt>분석 구간</dt><dd>{{ eventEvidence?.window_sec ?? '-' }}초</dd></div>
              </dl>
            </section>
          </template>
          <div v-else-if="eventErrorMessage" class="detail-state error" role="alert">
            <span>{{ eventErrorMessage }}</span>
            <button type="button" @click="closeEvent">순찰 상세로 돌아가기</button>
          </div>
          <div v-else-if="isDetailLoading" class="detail-state" role="status">상세 조회 중</div>
          <template v-else-if="selected && selectedVehicle">
            <header class="detail-head">
              <div>
                <span>{{ selected.session.route_code }}</span>
                <h2>{{ selected.session.route_name }}</h2>
              </div>
              <div class="detail-head-actions">
                <b :class="selected.session.session_status.toLowerCase()">
                  {{ statusLabel(selected.session.session_status) }}
                </b>
                <button type="button" aria-label="순찰일지 목록으로 돌아가기" @click="closeDetail">×</button>
              </div>
            </header>

            <dl class="summary-grid">
              <div><dt>차량</dt><dd>{{ selectedVehicle.vehicle_name ?? selectedVehicle.vehicle_code ?? '-' }}</dd></div>
              <div><dt>담당</dt><dd>{{ operatorLabel(selectedVehicle) }}</dd></div>
              <div><dt>시작</dt><dd>{{ formatTime(selected.session.started_at) }}</dd></div>
              <div><dt>종료</dt><dd>{{ formatTime(selected.session.ended_at) }}</dd></div>
            </dl>

            <div class="detail-columns">
              <section class="detail-section event-section" aria-labelledby="event-history-title">
                <div class="section-title">
                  <h3 id="event-history-title">사건</h3><b>{{ selected.events.length }}</b>
                </div>
                <div v-if="selected.events.length" class="event-list">
                  <button
                    v-for="event in selected.events"
                    :key="event.event_id"
                    type="button"
                    class="event-row"
                    @click="showEvent(event.event_id)"
                  >
                    <span class="event-score">{{ Math.round(event.confirmed_score) }}</span>
                    <span><strong>{{ event.track_id }}</strong><small>{{ formatTime(event.confirmed_at) }}</small></span>
                    <b>{{ outcomeLabel(event) }}</b>
                    <i aria-hidden="true">›</i>
                  </button>
                </div>
                <p v-else class="empty-row">사건 없음</p>
              </section>

              <section class="detail-section command-section" aria-labelledby="command-history-title">
                <div class="section-title"><h3 id="command-history-title">처리 이력</h3></div>
                <ol class="command-list">
                  <li v-for="command in selected.commands" :key="command.command_id">
                    <span :class="command.command_status.toLowerCase()"></span>
                    <div><strong>{{ commandLabel(command) }}</strong><small>{{ formatTime(command.requested_at) }}</small></div>
                    <b>{{ commandStatus(command.command_status) }}</b>
                  </li>
                </ol>
              </section>
            </div>
          </template>
          <div v-else class="detail-state">{{ errorMessage || '기록 선택' }}</div>
        </aside>
        </div>
      </div>
      </section>
    </div>
  </main>
</template>

<style scoped>
.history-page {
  --navy: #081a33;
  --blue: #2f62f3;
  --red: #e64653;
  height: 100vh;
  overflow: hidden;
  color: #fff;
  background: #0b1f36;
}
.history-content {
  display: flex;
  width: min(1240px, calc(100% - 64px));
  height: calc(100vh - 82px);
  margin: 0 auto;
  padding: clamp(28px, 5vh, 52px) 0;
  flex-direction: column;
  box-sizing: border-box;
}
.heading {
  display: flex;
  align-items: end;
  justify-content: space-between;
  margin-bottom: clamp(18px, 3vh, 30px);
}
.heading span {
  color: #b9c5d3;
  font-size: 12px;
  font-weight: 900;
  letter-spacing: 0.14em;
}
.heading h1 {
  margin: 2px 0 0;
  font-size: 31px;
}
.heading > b {
  padding: 7px 11px;
  border-radius: 4px;
  background: rgba(255, 255, 255, 0.72);
  color: #64758b;
  font-size: 13px;
}
.history-grid {
  display: grid;
  min-height: 0;
  flex: 1;
  grid-template-columns: 1fr;
  place-items: center;
}
.history-grid.detail-open {
  grid-template-columns: 1fr;
}
.glass-card,
.state-card {
  width: 100%;
  height: min(620px, 100%);
  min-height: 0;
  border: 1px solid rgba(255, 255, 255, 0.9);
  border-radius: 6px;
  background: #fff;
  color: var(--navy);
  box-shadow: 0 20px 50px rgba(20, 41, 73, 0.09), inset 0 1px 0 #fff;
}
.state-card {
  display: grid;
  flex: 1;
  place-content: center;
  gap: 6px;
  color: #78879a;
  text-align: center;
}
.list-panel,
.detail-panel {
  display: flex;
  padding: clamp(22px, 3vw, 32px);
  flex-direction: column;
  overflow: hidden;
}
.list-view {
  display: grid;
  width: 100%;
  max-width: 1240px;
  height: min(620px, 100%);
  min-height: 0;
  grid-template-rows: auto minmax(0, 1fr);
  gap: 14px;
}
.list-panel { max-width: 1240px; height: 100%; padding-bottom: 12px; box-shadow: none; }
.detail-panel { max-width: 960px; }
.list-head,
.session-row {
  display: grid;
  grid-template-columns: minmax(220px, 1fr) repeat(4, minmax(95px, 140px));
  align-items: center;
  column-gap: 20px;
}
.history-filters {
  display: grid;
  grid-template-columns: repeat(3, minmax(140px, 1fr)) minmax(280px, 1.55fr) auto;
  gap: 10px;
  align-items: center;
}
.filter-panel {
  width: 100%;
  padding: 12px 16px;
  border: 1px solid rgba(255, 255, 255, 0.9);
  border-radius: 6px;
  background: #fff;
  color: var(--navy);
  box-shadow: none;
}
.history-filters label {
  display: flex;
  min-width: 0;
  align-items: center;
  gap: 7px;
}
.history-filters label > span:not(.sr-only),
.filter-control > span {
  color: #64758b;
  font-size: 13px;
  font-weight: 900;
  white-space: nowrap;
}
.filter-control {
  display: flex;
  min-width: 0;
  align-items: center;
  gap: 7px;
}
.date-filter > div {
  display: grid;
  min-width: 0;
  flex: 1;
  grid-template-columns: minmax(112px, 1fr) auto minmax(112px, 1fr);
  align-items: center;
  gap: 5px;
}
.date-filter i {
  color: #7a899d;
  font-style: normal;
}
.date-filter input {
  padding: 0 8px;
}
.search-field {
  position: relative;
}
.history-filters input,
.history-filters select {
  height: 40px;
  border: 1px solid rgba(255, 255, 255, 0.78);
  border-radius: 4px;
  outline: none;
  background: rgba(225, 234, 247, 0.4);
  color: var(--navy);
  font: inherit;
  font-size: 14px;
  font-weight: 700;
  box-shadow: none;
  backdrop-filter: blur(12px) saturate(1.08);
}
.history-filters input {
  width: 100%;
  min-width: 0;
  padding: 0 12px;
}
.history-filters select {
  min-width: 112px;
  padding: 0 30px 0 10px;
}
.history-filters input:focus,
.history-filters select:focus {
  border-color: var(--blue);
  box-shadow: 0 0 0 3px rgba(47, 98, 243, 0.1);
}
.sr-only {
  position: absolute;
  width: 1px;
  height: 1px;
  padding: 0;
  overflow: hidden;
  clip: rect(0, 0, 0, 0);
  white-space: nowrap;
  border: 0;
}
.list-head {
  padding: 0 14px 8px;
  color: #8a98aa;
  font-size: 15px;
  font-weight: 900;
}
.list-head span:not(:first-child),
.session-row > :not(:first-child) {
  width: 100%;
  justify-self: stretch;
  text-align: center;
}
.list-head span,
.session-row > * {
  min-width: 0;
}
.session-list {
  display: grid;
  min-height: 0;
  flex: 1;
  grid-template-rows: repeat(6, minmax(46px, 1fr));
  row-gap: 9px;
  overflow: hidden;
}
.session-row {
  width: 100%;
  min-height: 46px;
  padding: 6px 20px;
  border: 1px solid #e2e7ef;
  border-radius: 4px;
  background: rgba(225, 234, 247, 0.4);
  color: var(--navy);
  overflow: hidden;
  text-align: left;
  cursor: pointer;
  box-shadow: none;
  backdrop-filter: blur(12px) saturate(1.08);
}
.session-row:hover,
.session-row.selected {
  border-color: var(--blue);
  background: #f5f7ff;
  box-shadow: none;
}
.session-id {
  overflow: hidden;
  font-size: 16px;
  font-weight: 900;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.session-row time {
  overflow: hidden;
  font-size: 15px;
  font-weight: 400;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.session-row small {
  overflow: hidden;
  color: #7c8b9e;
  font-size: 14px;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.event-count {
  overflow: hidden;
  color: #62748a;
  font-size: 14px;
  font-weight: 400;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.event-count.detected {
  color: #c93440;
}
.operator-name {
  overflow: hidden;
  color: #40536c;
  font-size: 15px;
  font-weight: 400;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.filter-empty {
  display: grid;
  grid-row: 1 / -1;
  margin: 0;
  place-items: center;
  color: #7c8b9e;
  font-size: 15px;
  font-weight: 800;
}
.session-state {
  display: grid;
  width: 100%;
  justify-items: center;
}
.session-state b,
.detail-head > b,
.detail-head-actions > b {
  padding: 4px 7px;
  border-radius: 7px;
  background: #e9f7f1;
  color: #187c58;
  font-size: 13px;
  font-weight: 400;
}
.session-state.failed b,
.detail-head > b.failed,
.detail-head-actions > b.failed {
  background: #ffe7e9;
  color: #bf3340;
}
.session-state.running b,
.detail-head > b.running,
.detail-head-actions > b.running {
  background: #e8efff;
  color: #2f62f3;
}
.pagination {
  display: flex;
  min-height: 56px;
  flex: 0 0 56px;
  align-items: center;
  justify-content: center;
  gap: 12px;
  margin-top: 12px;
  padding: 0;
}
.pagination button {
  display: grid;
  width: 30px;
  height: 30px;
  place-items: center;
  border: 0;
  border-radius: 9px;
  background: #eaf0fa;
  color: #41546d;
  font-size: 18px;
  cursor: pointer;
}
.pagination button:disabled { opacity: 0.35; cursor: default; }
.pagination span { color: #718197; font-size: 14px; font-weight: 900; }
.detail-state { display: grid; flex: 1; place-items: center; color: #7c8b9e; font-size: 15px; font-weight: 800; }
.detail-state.error { align-content: center; gap: 10px; color: #bf3340; }
.detail-state.error button { padding: 8px 12px; border: 0; border-radius: 9px; background: #eaf0fa; color: #41546d; font-weight: 800; cursor: pointer; }
.detail-head { display: flex; align-items: center; justify-content: space-between; }
.detail-head span { color: var(--blue); font-size: 15px; font-weight: 900; }
.detail-head h2 { margin: 3px 0 0; font-size: 24px; }
.detail-head-actions { display: flex; align-items: center; gap: 10px; }
.event-detail-head button,
.detail-head-actions button { display: grid; width: 32px; height: 32px; padding: 0 0 2px; place-items: center; border: 0; border-radius: 4px; background: #edf1f7; color: #5f6f83; font-size: 21px; cursor: pointer; }
.event-summary-grid { display: grid; grid-template-columns: 0.7fr 1.5fr 1fr; gap: 10px; margin: 16px 0; padding: 0; }
.event-summary-grid div { min-width: 0; padding: 12px; border: 1px solid rgba(255, 255, 255, 0.76); background: rgba(225, 234, 247, 0.4); box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 6px 14px rgba(8, 26, 51, 0.07); backdrop-filter: blur(12px) saturate(1.08); }
.event-summary-grid dt,
.event-evidence dt { color: #8795a8; font-size: 13px; font-weight: 900; }
.event-summary-grid dd { overflow: hidden; margin: 5px 0 0; font-size: 15px; font-weight: 900; text-overflow: ellipsis; white-space: nowrap; }
.event-summary-grid dd.danger { color: #c93440; font-size: 18px; }
.event-evidence { min-height: 0; }
.event-evidence dl { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin: 0; padding: 0; }
.event-evidence dl div { min-width: 0; padding: 12px; border: 1px solid rgba(255, 255, 255, 0.76); background: rgba(225, 234, 247, 0.4); box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 6px 14px rgba(8, 26, 51, 0.07); backdrop-filter: blur(12px) saturate(1.08); }
.event-evidence dd { overflow: hidden; margin: 6px 0 0; font-size: 15px; font-weight: 900; text-overflow: ellipsis; white-space: nowrap; }
.summary-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 10px;
  margin: 18px 0;
  padding: 0;
}
.summary-grid div { min-width: 0; padding: 12px 14px; border: 1px solid rgba(255, 255, 255, 0.76); background: rgba(225, 234, 247, 0.4); box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 6px 14px rgba(8, 26, 51, 0.07); backdrop-filter: blur(12px) saturate(1.08); }
.summary-grid dt { color: #8795a8; font-size: 14px; font-weight: 900; }
.summary-grid dd { overflow: hidden; margin: 4px 0 0; font-size: 16px; font-weight: 900; text-overflow: ellipsis; white-space: nowrap; }
.detail-columns { display: grid; min-height: 0; flex: 1; grid-template-columns: minmax(0, 1.15fr) minmax(0, 0.85fr); gap: 24px; }
.detail-section { min-width: 0; min-height: 0; }
.event-section,
.command-section { display: flex; flex-direction: column; }
.command-section { padding-left: 24px; border-left: 1px solid #e4e9f0; }
.section-title { display: flex; align-items: center; justify-content: space-between; margin-bottom: 6px; }
.section-title h3 { margin: 0; font-size: 17px; }
.section-title b { display: grid; width: 26px; height: 26px; place-items: center; border-radius: 8px; background: #e9efff; color: var(--blue); font-size: 13px; }
.event-list,
.command-list { min-height: 0; overflow-y: auto; scrollbar-width: thin; }
.event-list { display: grid; align-content: start; gap: 5px; }
.event-row {
  display: grid;
  grid-template-columns: 32px minmax(0, 1fr) auto 10px;
  align-items: center;
  gap: 8px;
  padding: 7px 8px;
  border: 1px solid #e4e8ee;
  border-radius: 4px;
  background: rgba(225, 234, 247, 0.4);
  color: var(--navy);
  text-align: left;
  cursor: pointer;
  box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 6px 14px rgba(8, 26, 51, 0.08);
  backdrop-filter: blur(12px) saturate(1.08);
}
.event-score { display: grid; width: 34px; height: 34px; place-items: center; border-radius: 4px; background: #ffe5e7; color: #c93440; font-size: 13px; font-weight: 900; }
.event-row > span:nth-child(2) { display: grid; gap: 2px; }
.event-row strong { font-size: 16px; }
.event-row small { color: #8391a3; font-size: 14px; }
.event-row b { color: #52647b; font-size: 14px; }
.event-row i { color: #8d9aac; font-size: 16px; font-style: normal; }
.empty-row { display: grid; min-height: 56px; margin: 0; place-items: center; border-radius: 4px; background: #f4f6f9; color: #8996a6; font-size: 12px; }
.command-list { display: grid; align-content: start; gap: 6px; margin: 0; padding: 0; list-style: none; }
.command-list li { display: grid; grid-template-columns: 10px minmax(0, 1fr) auto; align-items: center; gap: 8px; padding: 9px 10px; border: 1px solid rgba(255, 255, 255, 0.76); background: rgba(225, 234, 247, 0.4); box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.92), 0 6px 14px rgba(8, 26, 51, 0.07); backdrop-filter: blur(12px) saturate(1.08); }
.command-list li > span { width: 8px; height: 8px; border-radius: 50%; background: #f0b429; box-shadow: 0 0 0 4px rgba(240, 180, 41, 0.11); }
.command-list li > span.completed { background: #25a574; box-shadow: 0 0 0 4px rgba(37, 165, 116, 0.1); }
.command-list li > span.failed { background: var(--red); box-shadow: 0 0 0 4px rgba(230, 70, 83, 0.1); }
.command-list div { display: flex; align-items: center; gap: 8px; }
.command-list strong { font-size: 16px; }
.command-list small { color: #8996a6; font-size: 14px; }
.command-list b { color: #66768b; font-size: 14px; }
@media (max-width: 850px) {
  .history-page { height: auto; min-height: 100vh; overflow: visible; }
  .history-content { width: calc(100% - 26px); height: auto; min-height: calc(100vh - 70px); padding: 24px 0; }
  .history-grid { grid-template-columns: 1fr; }
  .list-panel,
  .detail-panel { min-height: 500px; height: auto; }
  .list-view { height: auto; }
  .detail-columns { grid-template-columns: 1fr; gap: 18px; }
  .command-section { padding: 18px 0 0; border-top: 1px solid #e4e9f0; border-left: 0; }
  .history-filters { grid-template-columns: 1fr 1fr; }
  .search-field { grid-column: 1 / -1; }
  .date-filter { grid-column: 1 / -1; }
}
@media (max-width: 560px) {
  .list-head { display: none; }
  .session-row { grid-template-columns: minmax(0, 1.3fr) 0.7fr 1fr; }
  .session-row .operator-name,
  .session-row time { font-size: 13px; }
  .session-state { grid-column: 3; }
  .history-filters { grid-template-columns: 1fr; }
  .search-field { grid-column: auto; }
  .date-filter { grid-column: auto; }
  .history-filters label:not(.search-field) { justify-content: space-between; }
  .summary-grid { grid-template-columns: 1fr 1fr; gap: 10px; }
  .event-summary-grid,
  .event-evidence dl { grid-template-columns: 1fr; }
  .event-summary-grid div,
  .event-evidence dl div { padding: 10px; }
}
</style>

<style scoped>
.history-page {
  --navy: #edf6ff;
  --blue: #2687ff;
  --red: #ff5966;
  display: flex;
  height: 100dvh;
  overflow: hidden;
  background: radial-gradient(circle at 54% -15%, #0b3865 0, transparent 38%), #041326;
  color: #edf6ff;
}
.history-sidebar {
  display: flex;
  width: 176px;
  height: 100dvh;
  flex: 0 0 176px;
  flex-direction: column;
  border-right: 1px solid #123f69;
  background: rgba(3, 17, 34, .96);
}
.history-brand {
  display: grid;
  height: 112px;
  place-items: center;
  border-bottom: 1px solid #123f69;
}
.history-brand img {
  width: 108px;
  max-height: 70px;
  object-fit: contain;
}
.history-sidebar nav {
  display: grid;
  gap: 8px;
  padding: 22px 9px;
}
.history-sidebar button {
  display: flex;
  align-items: center;
  gap: 11px;
  padding: 14px 12px;
  border: 1px solid transparent;
  border-radius: 5px;
  background: transparent;
  color: #a9bfdc;
  font: inherit;
  text-align: left;
  cursor: pointer;
}
.history-sidebar button span {
  display: grid;
  width: 24px;
  height: 24px;
  flex: 0 0 24px;
  place-items: center;
  color: #9bc7f6;
  font-size: 21px;
}
.history-sidebar button svg {
  width: 24px;
  height: 24px;
  flex: 0 0 24px;
  fill: none;
  stroke: #a9c9ed;
  stroke-width: 1.7;
  stroke-linecap: round;
  stroke-linejoin: round;
}
.history-sidebar button.active {
  border-color: #2384d1;
  background: linear-gradient(90deg, #086dc8, #3d42c8);
  color: #fff;
  box-shadow: 0 0 18px rgba(34, 111, 255, .3);
}
.history-sidebar button.active svg { stroke: #fff; filter: drop-shadow(0 0 4px #fff); }
.history-shell {
  display: flex;
  min-width: 0;
  height: 100dvh;
  flex: 1;
  flex-direction: column;
  overflow: hidden;
}
.history-topbar {
  display: flex;
  min-height: 86px;
  align-items: center;
  justify-content: space-between;
  padding: 0 28px;
  border-bottom: 1px solid #17466f;
  background: rgba(3, 20, 39, .78);
}
.history-topbar span {
  color: #459bea;
  font-size: 10px;
  font-weight: 800;
  letter-spacing: .18em;
}
.history-topbar h1 {
  margin: 4px 0 0;
  font-size: 25px;
}
.history-operator {
  display: flex;
  align-items: center;
  gap: 14px;
}
.history-operator > span {
  color: #d8e9fb;
  font-size: 13px;
  letter-spacing: 0;
}
.history-operator button {
  display: grid;
  width: 36px;
  height: 36px;
  place-items: center;
  border: 1px solid #24577f;
  border-radius: 4px;
  background: #092541;
  color: #8eb9e4;
  font-size: 20px;
  cursor: pointer;
}
.history-content {
  width: 100%;
  height: calc(100dvh - 86px);
  margin: 0;
  padding: 14px 18px 16px;
}
.history-grid,
.history-grid.detail-open {
  width: 100%;
  place-items: stretch;
}
.list-view {
  width: 100%;
  max-width: none;
  height: 100%;
  gap: 10px;
}
.filter-panel,
.glass-card,
.state-card {
  border: 1px solid #174d7d;
  border-radius: 4px;
  background: rgba(6, 28, 54, .94);
  color: #edf6ff;
  box-shadow: inset 0 1px rgba(99, 172, 239, .05);
}
.filter-panel {
  padding: 11px 13px;
}
.history-filters {
  grid-template-columns: repeat(3, minmax(130px, 1fr)) minmax(265px, 1.45fr) 116px;
  gap: 9px;
}
.history-filters input,
.history-filters select {
  height: 42px;
  border-color: #24577f;
  background: #082541;
  color: #dcecff;
  font-weight: 600;
  color-scheme: dark;
}
.history-filters input::placeholder { color: #7896b6; }
.history-filters input:focus,
.history-filters select:focus {
  border-color: #2c94ee;
  box-shadow: 0 0 0 2px rgba(39, 139, 233, .16);
}
.date-filter i { color: #7896b6; }
.list-panel {
  max-width: none;
  padding: 11px 18px 8px;
}
.list-head,
.session-row {
  grid-template-columns: minmax(180px, 1fr) repeat(4, minmax(92px, 135px));
  column-gap: 10px;
}
.list-head {
  padding: 0 17px 8px;
  border-bottom: 1px solid #174d7d;
  color: #86a6c7;
  font-size: 13px;
}
.session-list {
  grid-template-rows: repeat(10, minmax(38px, 1fr));
  padding-top: 7px;
  row-gap: 5px;
}
.session-row {
  min-height: 38px;
  padding: 4px 16px;
  border-color: #17466f;
  border-radius: 3px;
  background: #08233e;
  color: #eaf4ff;
}
.session-row:hover,
.session-row.selected {
  border-color: #2c91e8;
  background: #0b3156;
}
.session-id { font-size: 15px; }
.event-count { color: #86a4c3; }
.event-count.detected { color: #ff626e; }
.operator-name { color: #b5cbe1; }
.session-row time { color: #d7e6f5; }
.session-state b,
.detail-head-actions > b {
  border: 1px solid #2c6e95;
  border-radius: 14px;
  background: #102f49;
  color: #bcd7ee;
}
.session-state.running b,
.detail-head-actions > b.running {
  border-color: #20c88a;
  background: #073c36;
  color: #47e7ad;
}
.session-state.failed b,
.detail-head-actions > b.failed {
  border-color: #c44650;
  background: #3b1820;
  color: #ff7a83;
}
.session-state b,
.session-state.running b,
.session-state.failed b {
  padding: 0;
  border: 0;
  border-radius: 0;
  background: transparent;
}
.pagination { min-height: 42px; flex-basis: 42px; margin-top: 5px; }
.pagination button {
  border: 1px solid #24577f;
  border-radius: 3px;
  background: #092541;
  color: #9fc9f2;
}
.pagination span { color: #8faac8; }
.detail-panel {
  width: min(1120px, 100%);
  max-width: 1120px;
  padding: 22px 26px;
}
.history-detail-backdrop {
  position: fixed;
  z-index: 50;
  inset: 0;
  display: grid;
  place-items: center;
  padding: 24px;
  background: rgba(3, 12, 27, .58);
  backdrop-filter: blur(7px);
}
.history-detail-backdrop .detail-panel {
  width: min(920px, 100%);
  max-width: 920px;
  height: min(760px, calc(100dvh - 48px));
  max-height: calc(100dvh - 48px);
  margin: 0;
  border: 1px solid rgba(255, 255, 255, .82);
  border-radius: 0;
  background: rgba(247, 250, 255, .88);
  box-shadow: 0 22px 70px rgba(0, 0, 0, .42);
  backdrop-filter: blur(28px) saturate(1.18);
}
@media (max-width: 680px) {
  .history-detail-backdrop { padding: 12px; }
  .history-detail-backdrop .detail-panel { height: min(760px, calc(100dvh - 24px)); max-height: calc(100dvh - 24px); padding: 18px; }
}
.detail-head span { color: #58a8f6; }
.detail-head h2 { color: #f1f7ff; }
.event-detail-head button,
.detail-head-actions button {
  border: 1px solid #315c80;
  background: #102d49;
  color: #b9d2e9;
}
.summary-grid div,
.event-summary-grid div,
.event-evidence dl div,
.event-row,
.command-list li {
  border-color: #17466f;
  background: #08233e;
  color: #eaf4ff;
  box-shadow: none;
}
.summary-grid dt,
.event-summary-grid dt,
.event-evidence dt { color: #7e9dbc; }
.summary-grid dd,
.event-summary-grid dd,
.event-evidence dd { color: #edf6ff; }
.command-section { border-left-color: #17466f; }
.section-title h3 { color: #f1f7ff; }
.section-title b { background: #10375b; color: #6eb6ff; }
.event-score { background: #3b1820; color: #ff6d77; }
.event-row small,
.command-list small { color: #7896b6; }
.event-row b,
.command-list b { color: #aec4da; }
.empty-row { background: #08233e; color: #7896b6; }
.filter-empty,
.detail-state { color: #809dbc; }
.history-detail-backdrop .detail-panel { color: #1b2b43; }
.history-detail-backdrop .detail-head {
  padding-bottom: 18px;
  border-bottom: 2px solid rgba(55, 78, 108, .3);
}
.history-detail-backdrop .detail-head span { color: #496789; }
.history-detail-backdrop .detail-head h2 { color: #14243b; font-weight: 900; }
.history-detail-backdrop .detail-head-actions > b {
  padding: 0 12px 0 0;
  border: 0;
  border-right: 1px solid #9aaabe;
  border-radius: 0;
  background: transparent;
  color: #285d50;
  font-weight: 900;
}
.history-detail-backdrop .detail-head-actions > b.running { border-color: #9aaabe; background: transparent; color: #187c58; }
.history-detail-backdrop .detail-head-actions > b.failed { border-color: #9aaabe; background: transparent; color: #b73944; }
.history-detail-backdrop .event-detail-head button,
.history-detail-backdrop .detail-head-actions button {
  border: 0;
  background: transparent;
  color: #455c76;
}
.history-detail-backdrop .summary-grid,
.history-detail-backdrop .event-summary-grid {
  gap: 0;
  margin: 14px 0 20px;
  border-bottom: 1px solid #aab9ca;
}
.history-detail-backdrop .summary-grid div,
.history-detail-backdrop .event-summary-grid div,
.history-detail-backdrop .event-evidence dl div {
  padding: 12px 14px;
  border: 0;
  border-radius: 0;
  background: transparent;
  box-shadow: none;
  backdrop-filter: none;
}
.history-detail-backdrop .summary-grid div:nth-child(odd),
.history-detail-backdrop .event-summary-grid div:not(:last-child) { border-right: 1px solid #aab9ca; }
.history-detail-backdrop .summary-grid div:nth-child(-n+2) { border-bottom: 1px solid #aab9ca; }
.history-detail-backdrop .summary-grid dt,
.history-detail-backdrop .event-summary-grid dt,
.history-detail-backdrop .event-evidence dt { color: #5d718b; }
.history-detail-backdrop .summary-grid dd,
.history-detail-backdrop .event-summary-grid dd,
.history-detail-backdrop .event-evidence dd { color: #172940; font-weight: 900; }
.history-detail-backdrop .event-summary-grid dd.danger { color: #b93944; }
.history-detail-backdrop .section-title { padding-bottom: 9px; border-bottom: 2px solid #9eafc1; }
.history-detail-backdrop .section-title h3 { color: #14243b; font-weight: 900; }
.history-detail-backdrop .section-title b { width: auto; height: auto; border-radius: 0; background: transparent; color: #496789; }
.history-detail-backdrop .command-section { border-left-color: #9eafc1; }
.history-detail-backdrop .event-list,
.history-detail-backdrop .command-list { gap: 0; }
.history-detail-backdrop .event-row,
.history-detail-backdrop .command-list li {
  min-height: 54px;
  padding: 10px 8px;
  border: 0;
  border-bottom: 1px solid #bbc8d6;
  border-radius: 0;
  background: transparent;
  color: #172940;
  box-shadow: none;
  backdrop-filter: none;
}
.history-detail-backdrop .event-row:hover { background: rgba(255, 255, 255, .5); }
.history-detail-backdrop .event-score { width: auto; height: auto; background: transparent; color: #bd404b; }
.history-detail-backdrop .event-row small,
.history-detail-backdrop .command-list small { color: #647890; }
.history-detail-backdrop .event-row b,
.history-detail-backdrop .command-list b { color: #384d66; }
.history-detail-backdrop .empty-row { border-radius: 0; background: transparent; color: #61758d; }
.history-detail-backdrop .event-evidence dl { gap: 0; border-top: 1px solid #aab9ca; }
.history-detail-backdrop .event-evidence dl div { border-bottom: 1px solid #aab9ca; }
.history-detail-backdrop .event-evidence dl div:nth-child(odd) { border-right: 1px solid #aab9ca; }
.history-detail-backdrop .detail-state { color: #536b85; }
@media (max-width: 850px) {
  .history-page { padding-bottom: 66px; }
  .history-sidebar { position: fixed; z-index: 20; right: 0; bottom: 0; left: 0; width: auto; height: 66px; flex-direction: row; border-top: 1px solid #174d7d; border-right: 0; }
  .history-brand { display: none; }
  .history-sidebar nav { display: grid; width: 100%; grid-template-columns: repeat(4, 1fr); padding: 5px; }
  .history-sidebar button { justify-content: center; padding: 8px; }
  .history-sidebar button strong { display: none; }
  .history-shell { height: auto; min-height: calc(100dvh - 66px); }
  .history-topbar { min-height: 78px; padding: 0 16px; }
  .history-content { width: 100%; height: auto; min-height: calc(100dvh - 144px); padding: 12px; }
  .history-filters { grid-template-columns: 1fr 1fr; }
  .history-filters .search-field { grid-column: auto; }
  .history-filters .date-filter { grid-column: 1 / -1; }
}
@media (max-width: 560px) {
  .history-topbar h1 { font-size: 20px; }
  .history-operator > span { display: none; }
  .history-filters { grid-template-columns: 1fr; }
  .history-filters .date-filter { grid-column: auto; }
  .session-row { grid-template-columns: minmax(0, 1.2fr) .55fr .8fr; }
  .session-row .operator-name,
  .session-row time { display: none; }
}
</style>

<style scoped>
.glass-card,
.state-card,
.filter-panel,
.session-row,
.event-summary-grid > div,
.event-evidence dl div,
.summary-grid div,
.event-row,
.event-score,
.empty-row,
.command-list li {
  border-radius: 2px;
}
.session-state {
  justify-items: center;
}
</style>
