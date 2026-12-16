<script setup lang="ts">
import axios from 'axios'
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import MGeoMapCanvas from '@/components/MGeoMapCanvas.vue'
import AppSidebar from '@/components/AppSidebar.vue'
import OperatorHeaderMeta from '@/components/OperatorHeaderMeta.vue'
import { getPatrolRoutes, getPatrolVehicles, startPatrol } from '@/services/patrol'
import { useAuthStore } from '@/stores/auth'
import type { ApiFailure } from '@/types/auth'
import type { PatrolRoute, PatrolVehicle } from '@/types/patrol'

const auth = useAuthStore()
const router = useRouter()
const routes = ref<PatrolRoute[]>([])
const vehicles = ref<PatrolVehicle[]>([])
const selectedRoute = ref<PatrolRoute | null>(null)
const selectedVehicle = ref<PatrolVehicle | null>(null)
const routeQuery = ref('')
const vehicleQuery = ref('')
const vehicleFilter = ref<'ALL' | PatrolVehicle['connection_status']>('ALL')
const isLoading = ref(true)
const isStarting = ref(false)
const startConfirmed = ref(false)
const errorMessage = ref('')
const now = ref(new Date())
let clockTimer: number | undefined
const useMock = computed(() => auth.isMockAuthEnabled)
const canStart = computed(() => Boolean(selectedRoute.value && selectedVehicle.value && selectedVehicle.value.connection_status !== 'OFFLINE') && !isStarting.value)
const filteredRoutes = computed(() => {
  const query = routeQuery.value.trim().toLowerCase()
  if (!query) return routes.value
  return routes.value.filter((route) => `${route.route_name} ${route.route_code}`.toLowerCase().includes(query))
})
const filteredVehicles = computed(() => {
  const query = vehicleQuery.value.trim().toLowerCase()
  return vehicles.value.filter((vehicle) => {
    const matchesQuery = !query || `${vehicle.vehicle_name} ${vehicle.vehicle_code} ${vehicle.vehicle_model}`.toLowerCase().includes(query)
    return matchesQuery && (vehicleFilter.value === 'ALL' || vehicle.connection_status === vehicleFilter.value)
  })
})
const dateText = computed(() => new Intl.DateTimeFormat('ko-KR', { year: 'numeric', month: '2-digit', day: '2-digit', weekday: 'short' }).format(now.value))
const timeText = computed(() => new Intl.DateTimeFormat('ko-KR', { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false }).format(now.value))
const currentStep = computed(() => selectedVehicle.value ? 3 : selectedRoute.value ? 2 : 1)
const previewPoints = computed<[number, number][]>(() =>
  selectedRoute.value?.preview_map_name === 'R_KR_PR_Sangam_NoBuildings'
    ? selectedRoute.value.preview_points ?? []
    : [],
)
const durationText = computed(() => {
  const minutes = selectedRoute.value?.estimated_duration_minutes
  if (!minutes) return '-'
  const hours = Math.floor(minutes / 60)
  const remainder = minutes % 60
  return hours ? `약 ${hours}시간${remainder ? ` ${remainder}분` : ''}` : `약 ${remainder}분`
})
const distanceText = computed(() => {
  const meters = selectedRoute.value?.estimated_distance_meters
  return meters ? `약 ${(meters / 1000).toLocaleString('ko-KR', { maximumFractionDigits: 1 })} km` : '-'
})
const areasText = computed(() => selectedRoute.value?.patrol_areas?.join(' · ') || '-')

function vehicleDisabled(vehicle: PatrolVehicle) {
  return Boolean(vehicle.active_session_id) || (vehicle.connection_status === 'OFFLINE' && vehicle.last_heartbeat_at !== null)
}
function vehicleStatusLabel(vehicle: PatrolVehicle) {
  if (vehicle.active_session_id) return '다른 순찰 중'
  if (vehicle.connection_status === 'ONLINE') return '양호'
  if (vehicle.connection_status === 'DEGRADED') return '불안정'
  if (vehicle.last_heartbeat_at === null) return '연결 대기'
  return '연결 끊김'
}
function vehicleStatusClass(vehicle: PatrolVehicle) {
  return vehicle.connection_status === 'OFFLINE' && vehicle.last_heartbeat_at === null
    ? 'pending'
    : vehicle.connection_status.toLowerCase()
}

async function loadSetupData() {
  isLoading.value = true
  errorMessage.value = ''
  try {
    const [routeData, vehicleData] = await Promise.all([getPatrolRoutes(useMock.value), getPatrolVehicles(useMock.value)])
    routes.value = routeData
    vehicles.value = vehicleData
    if (selectedRoute.value) selectedRoute.value = routeData.find((route) => route.route_id === selectedRoute.value?.route_id) ?? null
    if (selectedVehicle.value) selectedVehicle.value = vehicleData.find((vehicle) => vehicle.patrol_vehicle_id === selectedVehicle.value?.patrol_vehicle_id) ?? null
  } catch {
    errorMessage.value = '순찰 설정 정보를 불러오지 못했습니다. 서버 연결을 확인해 주세요.'
  } finally {
    isLoading.value = false
  }
}

function chooseRoute(route: PatrolRoute) {
  selectedRoute.value = route
  selectedVehicle.value = null
  startConfirmed.value = false
  errorMessage.value = ''
}
function chooseVehicle(vehicle: PatrolVehicle) {
  if (vehicleDisabled(vehicle) || !selectedRoute.value) return
  selectedVehicle.value = vehicle
  startConfirmed.value = false
  errorMessage.value = ''
}
function startFailureMessage(error: unknown) {
  if (!axios.isAxiosError<ApiFailure>(error)) return '순찰 시작에 실패했습니다. 다시 시도해 주세요.'
  const code = error.response?.data?.error.code
  if (code === 'VEHICLE_OFFLINE') return '선택한 차량이 오프라인 상태입니다.'
  if (code === 'ACTIVE_SESSION_EXISTS') return '선택한 차량에 이미 진행 중인 순찰이 있습니다.'
  if (code === 'RESOURCE_NOT_FOUND') return '선택한 차량 또는 경로를 찾을 수 없습니다.'
  return error.response?.data?.error.message || '순찰 시작에 실패했습니다. 다시 시도해 주세요.'
}
async function submitPatrol() {
  if (!canStart.value || !selectedRoute.value || !selectedVehicle.value) return
  startConfirmed.value = true
  isStarting.value = true
  errorMessage.value = ''
  try {
    await startPatrol(selectedVehicle.value.patrol_vehicle_id, selectedRoute.value.route_id, useMock.value)
    await router.replace({ name: 'workspace', query: { view: 'monitoring' } })
  } catch (error) {
    errorMessage.value = startFailureMessage(error)
  } finally {
    isStarting.value = false
  }
}
async function logout() { auth.logout(); await router.replace('/login') }
onMounted(() => { loadSetupData(); clockTimer = window.setInterval(() => (now.value = new Date()), 1000) })
onBeforeUnmount(() => window.clearInterval(clockTimer))
</script>

<template>
  <main class="setup-page">
    <AppSidebar active="setup" />

    <section class="setup-shell">
      <header class="topbar">
        <div><h1>AI 기반 자율순찰 관제 시스템</h1></div>
        <OperatorHeaderMeta :operator-name="auth.operator?.operator_name ?? '관제 담당자'" @logout="logout" />
      </header>

      <section class="setup-content" aria-label="순찰 설정">
        <ol class="steps" aria-label="순찰 설정 단계">
          <li v-for="(step, index) in ['순찰 경로 선택', '차량 선택', '시작 확인']" :key="step" :class="{ active: currentStep === index + 1, done: currentStep > index + 1 }"><b>{{ index + 1 }}</b><span><strong>{{ step }}</strong></span></li>
        </ol>

        <div v-if="isLoading" class="loading" role="status"><span></span>순찰 설정 정보를 불러오는 중입니다.</div>
        <div v-else class="setup-grid">
          <section class="panel route-panel">
            <div class="tools"><label><span>⌕</span><input v-model="routeQuery" aria-label="경로 검색" placeholder="경로명, 경로코드로 검색" /></label><button type="button" @click="loadSetupData">↻ 새로고침</button></div>
            <div class="route-list">
              <button v-for="route in filteredRoutes" :key="route.route_id" class="route-card" :class="{ selected: selectedRoute?.route_id === route.route_id }" type="button" :aria-pressed="selectedRoute?.route_id === route.route_id" @click="chooseRoute(route)"><i></i><span>{{ route.route_code }}</span><strong>{{ route.route_name }}</strong></button>
              <p v-if="!filteredRoutes.length">검색 조건에 맞는 순찰 경로가 없습니다.</p>
            </div>
            <div class="map-preview"><h4>선택 경로 미리보기</h4><div><MGeoMapCanvas :route-points="previewPoints" /><p v-if="selectedRoute && previewPoints.length < 2" class="preview-unavailable">표시할 경로 좌표가 없습니다.</p></div></div>
          </section>

          <section class="panel vehicle-panel" :class="{ locked: !selectedRoute }">
            <div class="tools"><label><span>⌕</span><input v-model="vehicleQuery" aria-label="차량 검색" placeholder="차량명, 차량코드로 검색" /></label><select v-model="vehicleFilter" aria-label="연결 상태 필터"><option value="ALL">전체 상태</option><option value="ONLINE">온라인</option><option value="DEGRADED">불안정</option><option value="OFFLINE">오프라인</option></select></div>
            <div class="vehicle-head"><span>선택</span><span>차량명</span><span>차량코드</span><span>차종</span><span>연결 상태</span></div>
            <div class="vehicle-list">
              <button v-for="vehicle in filteredVehicles" :key="vehicle.patrol_vehicle_id" class="vehicle-card" :class="{ selected: selectedVehicle?.patrol_vehicle_id === vehicle.patrol_vehicle_id }" type="button" :disabled="!selectedRoute || vehicleDisabled(vehicle)" :aria-pressed="selectedVehicle?.patrol_vehicle_id === vehicle.patrol_vehicle_id" @click="chooseVehicle(vehicle)"><i :aria-label="`차량 상태: ${vehicleStatusLabel(vehicle)}`">{{ selectedVehicle?.patrol_vehicle_id === vehicle.patrol_vehicle_id ? '✓' : '' }}</i><strong>{{ vehicle.vehicle_name }}</strong><span>{{ vehicle.vehicle_code }}</span><span>{{ vehicle.vehicle_model }}</span><em :class="vehicleStatusClass(vehicle)"><b></b>{{ vehicleStatusLabel(vehicle) }}</em></button>
              <p v-if="!filteredVehicles.length">검색 조건에 맞는 차량이 없습니다.</p>
            </div>
          </section>

          <aside class="panel summary-panel" :class="{ locked: !selectedVehicle }">
            <section><h4>선택 정보</h4><dl><div><dt>선택 경로</dt><dd><strong>{{ selectedRoute?.route_code ?? '-' }}</strong>{{ selectedRoute?.route_name ?? '' }}</dd></div><div><dt>선택 차량</dt><dd><strong>{{ selectedVehicle?.vehicle_name ?? '-' }}</strong>{{ selectedVehicle ? `(${selectedVehicle.vehicle_code})` : '' }}</dd></div></dl></section>
            <section><h4>예상 순찰 정보</h4><dl><div><dt>예상 소요 시간</dt><dd>{{ durationText }}</dd></div><div><dt>예상 주행 거리</dt><dd>{{ distanceText }}</dd></div><div><dt>주요 순찰 구역</dt><dd>{{ areasText }}</dd></div></dl></section>
            <section><h4>운영 정보</h4><dl><div><dt>운영자</dt><dd>{{ auth.operator?.operator_name ?? '관제 담당자' }}</dd></div><div><dt>시작 예정 시각</dt><dd>{{ dateText }} {{ timeText.slice(0, 5) }}</dd></div></dl></section>
            <p v-if="errorMessage" class="error-message" role="alert">{{ errorMessage }}</p>
            <button class="start-button" type="button" :disabled="!canStart" @click="submitPatrol">{{ isStarting ? '순찰 시작 요청 중' : '▶ 순찰 시작' }}</button>
          </aside>
        </div>
      </section>
    </section>
  </main>
</template>

<style scoped>
.setup-page{--bg:#041326;--panel:#071d38;--panel2:#092542;--line:#174d7d;--blue:#1686ff;--text:#eff7ff;--muted:#86a3c3;display:flex;height:100dvh;overflow:hidden;background:radial-gradient(circle at 48% -10%,#0b3765 0,transparent 38%),var(--bg);color:var(--text)}button,input,select{font:inherit}.sidebar{display:flex;width:176px;flex:0 0 176px;flex-direction:column;border-right:1px solid #123c64;background:rgba(3,17,34,.97)}.brand{display:grid;height:111px;place-items:center;border-bottom:1px solid #123c64}.brand img{width:108px;max-height:70px;object-fit:contain}nav{display:grid;gap:8px;padding:22px 9px}.nav-item{display:flex;align-items:center;gap:11px;padding:14px 12px;border:1px solid transparent;border-radius:5px;background:transparent;color:#a9bfdc;text-align:left;cursor:pointer;white-space:nowrap}.nav-item svg{width:24px;height:24px;flex:0 0 24px;fill:none;stroke:#a9c9ed;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}.nav-item.active{border-color:#2384d1;background:linear-gradient(90deg,#086dc8,#3d42c8);color:#fff;box-shadow:0 0 18px rgba(34,111,255,.3)}.nav-item.active svg{stroke:#fff;filter:drop-shadow(0 0 4px #fff)}.avatar{display:grid;width:34px;height:34px;place-items:center;border:1px solid #2874b7;border-radius:50%;background:#0b3159}
.setup-shell{display:flex;min-width:0;flex:1;flex-direction:column}.topbar{display:flex;min-height:110px;align-items:center;justify-content:space-between;padding:0 28px;border-bottom:1px solid #17466f;background:rgba(3,20,39,.78)}.topbar p{margin:0 0 5px;color:#459bea;font-size:11px;font-weight:800;letter-spacing:.19em}.topbar h1{margin:0;font-size:25px}.topbar-meta{display:flex;align-items:center;gap:22px}.clock{display:grid;gap:4px;text-align:right}.clock small{color:#819dbc}.clock strong{color:#a9d3ff;font-size:20px}.header-operator{display:flex;align-items:center;gap:9px;padding-left:20px;border-left:1px solid #245076}.header-operator>span:nth-child(2){display:grid;min-width:90px;font-size:12px}.header-operator small{margin-top:2px;color:#6f8cab;font-size:10px}.header-operator button{display:grid;width:36px;height:36px;place-items:center;border:1px solid #24577f;border-radius:4px;background:#092541;color:#8eb9e4;cursor:pointer}.header-operator button:hover{border-color:#3889c9;color:#fff}.header-operator svg{width:20px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}.setup-content{display:flex;min-height:0;flex:1;flex-direction:column;padding:17px 20px 20px}
.steps{display:grid;grid-template-columns:1.05fr 1fr .96fr;gap:10px;margin:0 0 10px;padding:0;list-style:none}.steps li{position:relative;display:flex;align-items:center;gap:10px;height:48px;padding:0 16px;border:1px solid #164871;background:#061b34;color:#7895b6}.steps li b{display:grid;width:28px;height:28px;place-items:center;border-radius:50%;background:#153a60;color:#b5d5f4}.steps li span{display:grid;gap:3px}.steps li strong{color:#afc5dd;font-size:13px}.steps li small{font-size:10px}.steps li.active{border-color:#1686ff;background:#082c58}.steps li.active b{background:#117af0;color:white}.steps li.active strong,.steps li.done strong{color:#fff}.steps li.done b{background:#0a579b;color:#fff}
.loading{display:flex;flex:1;align-items:center;justify-content:center;gap:10px;border:1px solid var(--line);background:var(--panel);color:var(--muted)}.loading span{width:18px;height:18px;border:2px solid #376387;border-top-color:#38a2ff;border-radius:50%;animation:spin .7s linear infinite}.setup-grid{display:grid;min-height:0;flex:1;grid-template-columns:1.05fr 1fr .96fr;gap:12px}.panel{display:flex;min-height:0;flex-direction:column;overflow:hidden;border:1px solid var(--line);border-radius:5px;background:rgba(6,28,54,.94)}.tools{display:flex;gap:9px;padding:12px}.tools label{display:flex;min-width:0;flex:1;align-items:center;border:1px solid #22567f;border-radius:4px;background:#08223f}.tools label span{padding-left:12px;color:#69a9eb}.tools input,.tools select,.tools button,.tools select{height:38px;border:1px solid #22567f;border-radius:4px;background-color:#08223f;color:#d8eaff}.tools input{min-width:0;flex:1;padding:0 10px;border:0;background:transparent;outline:none}.tools input::placeholder{color:#6685a7}.tools button{padding:0 12px;cursor:pointer}.tools select{min-width:116px;padding:0 36px 0 12px;appearance:none;background-image:url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='12' height='8' viewBox='0 0 12 8'%3E%3Cpath d='M1 1l5 5 5-5' fill='none' stroke='%238eb4da' stroke-width='1.5'/%3E%3C/svg%3E");background-repeat:no-repeat;background-position:right 13px center}
.route-list,.vehicle-list{min-height:0;overflow:auto;padding:0 12px;scrollbar-color:#2c5d88 transparent;scrollbar-width:thin}.route-card{display:grid;width:100%;grid-template-columns:24px 65px 1fr;align-items:center;padding:11px 10px;border:0;border-bottom:1px solid #174266;background:transparent;color:#d8e9fb;text-align:left;cursor:pointer}.route-card i{width:17px;height:17px;border:1px solid #86a9d3;border-radius:50%}.route-card strong{font-size:13px}.route-card span{color:#a9c3df;font-size:12px}.route-card.selected{background:#07386e;box-shadow:inset 0 0 0 1px #1686ff}.route-card.selected i{border:5px solid #1686ff}.route-list>p,.vehicle-list>p{color:#718eae;font-size:12px;text-align:center}.map-preview{margin-top:auto;padding:10px 12px 12px}.map-preview h4{margin:0;padding:8px 10px;border:1px solid #174d7d;border-bottom:0;font-size:12px}.map-preview>div{position:relative;height:185px;border:1px solid #174d7d}.map-preview :deep(.mgeo-map){filter:none}
.vehicle-head,.vehicle-card{display:grid;grid-template-columns:42px 1.2fr .9fr 1fr 1.15fr;align-items:center}.vehicle-head{padding:8px 12px;border-top:1px solid #174266;border-bottom:1px solid #174266;color:#718eae;font-size:10px}.vehicle-card{width:100%;min-height:52px;padding:0 12px;border:0;border-bottom:1px solid #174266;background:transparent;color:#cfe1f4;text-align:left;cursor:pointer}.vehicle-card:hover:not(:disabled){background:#0a2d51}.vehicle-card.selected{background:#07386e;box-shadow:inset 0 0 0 1px #1686ff}.vehicle-card:disabled{cursor:not-allowed;opacity:.45}.vehicle-card i{display:grid;width:18px;height:18px;place-items:center;border:1px solid #8baacf;border-radius:50%;font-size:10px;font-style:normal}.vehicle-card.selected i{border-color:#1686ff;background:#1686ff;color:white}.vehicle-card strong,.vehicle-card span{overflow:hidden;font-size:11px;text-overflow:ellipsis;white-space:nowrap}.vehicle-card em{display:flex;align-items:center;gap:6px;color:#3ee39b;font-size:10px;font-style:normal}.vehicle-card em.degraded{color:#ffbf2d}.vehicle-card em.offline{color:#ff5662}.vehicle-card em.pending{color:#91aed0}.vehicle-card em b{width:8px;height:8px;border-radius:50%;background:currentColor}.locked{opacity:.55}
.summary-panel{gap:0;padding:8px 16px 10px}.summary-panel>section{margin:0;padding:11px 4px 13px}.summary-panel>section+section{border-top:1px solid #28547b}.summary-panel section h4{margin:0;padding:0 0 12px;font-size:16px}.summary-panel dl{margin:0;padding:0}.summary-panel dl div{display:grid;grid-template-columns:112px 1fr;gap:10px;padding:11px 0;border-bottom:1px solid #143d61}.summary-panel dl div:last-child{border:0}.summary-panel dt{color:#91aed0;font-size:13px}.summary-panel dd{display:flex;flex-wrap:wrap;gap:7px;margin:0;color:#d3e4f5;font-size:14px;line-height:1.45}.summary-panel dd strong{color:#fff}.summary-panel dd small{width:100%;color:#8aa6c5;font-size:12px}.start-button{min-height:50px;margin:auto 0 0;border:1px solid #28a9ff;border-radius:4px;background:#0b7df4;color:#fff;font-weight:900;cursor:pointer}.start-button:disabled{border-color:#234a6c;background:#102b47;color:#607d9b;cursor:not-allowed}.error-message{margin:0;padding:8px;border:1px solid #a84651;background:#37171e;color:#ff7c87;font-size:10px}
@keyframes spin{to{transform:rotate(360deg)}}
@media(max-width:1200px){.setup-page{height:auto;min-height:100dvh;overflow:visible}.setup-grid{grid-template-columns:1fr 1fr}.summary-panel{grid-column:1/-1}.route-panel,.vehicle-panel{min-height:620px}}
@media(max-width:850px){.setup-page{display:block;padding-bottom:67px}.sidebar{position:fixed;z-index:20;right:0;bottom:0;left:0;width:auto;height:66px;flex-direction:row;border-top:1px solid #174d7d}.brand{display:none}.sidebar nav{display:grid;width:100%;grid-template-columns:repeat(4,1fr);padding:5px}.nav-item{justify-content:center;padding:8px}.nav-item strong{display:none}.topbar{min-height:88px;padding:0 15px}.clock{display:none}.topbar h1{font-size:19px}.setup-grid{grid-template-columns:1fr}.summary-panel{grid-column:auto}.steps small{display:none}.route-panel,.vehicle-panel{min-height:570px}}
@media(max-width:520px){.setup-content{padding:12px 9px}.steps li{justify-content:center;padding:0}.steps li span{display:none}.setup-grid{gap:9px}.vehicle-head,.vehicle-card{grid-template-columns:36px 1.3fr .9fr 1.1fr}.vehicle-head span:nth-child(4),.vehicle-card>span:nth-child(4){display:none}}
.summary-panel{overflow-y:auto}.summary-panel>section{flex:0 0 auto;padding:7px 4px 8px}.summary-panel section h4{padding-bottom:7px}.summary-panel dl div{padding:7px 0}.start-button{flex:0 0 42px;min-height:42px;margin-top:auto}.topbar{min-height:86px}
.preview-unavailable{position:absolute;right:8px;bottom:8px;left:8px;margin:0;padding:5px 8px;border-radius:4px;background:rgba(4,19,38,.8);color:#fff;font-size:11px;text-align:center;pointer-events:none}
</style>
