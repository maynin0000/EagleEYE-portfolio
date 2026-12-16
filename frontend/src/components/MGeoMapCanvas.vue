<script setup lang="ts">
import { nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'

interface MGeoLink {
  i: string
  v: number
  p: [number, number][]
}

interface MGeoSignal {
  i: string
  p: [number, number]
}

interface MGeoLane {
  i: string
  c: string
  s: string
  w: number
  p: [number, number][]
}

interface MGeoCrosswalk {
  i: string
  p: [number, number][]
}

interface MGeoMapPayload {
  map: string
  bounds: [number, number, number, number]
  links: MGeoLink[]
  lanes: MGeoLane[]
  crosswalks: MGeoCrosswalk[]
  signals: MGeoSignal[]
}

const props = withDefaults(
  defineProps<{
    x?: number | null
    y?: number | null
    headingRad?: number | null
    routePoints?: [number, number][]
    initialZoom?: number
  }>(),
  { x: null, y: null, headingRad: null, routePoints: () => [], initialZoom: 2.2 },
)

// 프로젝트 지도는 상암으로 고정한다. 백엔드는 지도 원본이 아닌 경로와 차량 좌표만 전달한다.
const SANGAM_MAP_URL = '/maps/sangam.json'

const canvas = ref<HTMLCanvasElement | null>(null)
const map = ref<MGeoMapPayload | null>(null)
const state = ref<'loading' | 'ready' | 'error'>('loading')
const zoom = ref(props.initialZoom)
const panX = ref(0)
const panY = ref(0)
const isDragging = ref(false)
let dragStart: [number, number] = [0, 0]
let resizeObserver: ResizeObserver | null = null

const MIN_ZOOM = 0.75
const MAX_ZOOM = 10

function changeZoom(delta: number) {
  zoom.value = Math.min(MAX_ZOOM, Math.max(MIN_ZOOM, zoom.value + delta))
}

function handleWheel(event: WheelEvent) {
  event.preventDefault()
  changeZoom(event.deltaY < 0 ? 0.5 : -0.5)
}

function handlePointerDown(event: PointerEvent) {
  isDragging.value = true
  dragStart = [event.clientX, event.clientY]
  canvas.value?.setPointerCapture(event.pointerId)
}

function handlePointerMove(event: PointerEvent) {
  if (!isDragging.value) return
  panX.value += event.clientX - dragStart[0]
  panY.value += event.clientY - dragStart[1]
  dragStart = [event.clientX, event.clientY]
}

function handlePointerUp(event: PointerEvent) {
  isDragging.value = false
  if (canvas.value?.hasPointerCapture(event.pointerId)) {
    canvas.value.releasePointerCapture(event.pointerId)
  }
}

function resetView() {
  zoom.value = props.initialZoom
  panX.value = 0
  panY.value = 0
}

function draw() {
  const element = canvas.value
  const data = map.value
  if (!element || !data) return

  const rect = element.getBoundingClientRect()
  const width = Math.max(1, rect.width)
  const height = Math.max(1, rect.height)
  const dpr = window.devicePixelRatio || 1
  element.width = Math.round(width * dpr)
  element.height = Math.round(height * dpr)

  const context = element.getContext('2d')
  if (!context) return
  context.setTransform(dpr, 0, 0, dpr, 0, 0)
  context.clearRect(0, 0, width, height)

  const [minX, minY, maxX, maxY] = data.bounds
  const hasVehicle =
    props.x != null &&
    props.x >= minX &&
    props.x <= maxX &&
    props.y != null &&
    props.y >= minY &&
    props.y <= maxY
  const hasRoutePreview = !hasVehicle && props.routePoints.length >= 2
  const routeXs = hasRoutePreview ? props.routePoints.map(([x]) => x) : []
  const routeYs = hasRoutePreview ? props.routePoints.map(([, y]) => y) : []
  const routeMinX = hasRoutePreview ? Math.min(...routeXs) : 0
  const routeMaxX = hasRoutePreview ? Math.max(...routeXs) : 0
  const routeMinY = hasRoutePreview ? Math.min(...routeYs) : 0
  const routeMaxY = hasRoutePreview ? Math.max(...routeYs) : 0
  const vehicleX = hasVehicle ? props.x! : hasRoutePreview ? (routeMinX + routeMaxX) / 2 : (minX + maxX) / 2
  const vehicleY = hasVehicle ? props.y! : hasRoutePreview ? (routeMinY + routeMaxY) / 2 : (minY + maxY) / 2

  // 차량 좌표가 있으면 주변 도로를 확대하고, 없으면 상암 지도를 한 화면에 맞춘다.
  const mapHeight = maxY - minY
  const mapWidth = maxX - minX
  const fittedHeight = Math.max(mapHeight, mapWidth / (width / height)) * 1.08
  // Preview mode centers and fits the selected polyline; the default view keeps its original zoom.
  const routeFitHeight = Math.max(routeMaxX - routeMinX, (routeMaxY - routeMinY) / (width / height), 150) * 1.25
  const viewHeight = hasVehicle ? 210 / zoom.value : hasRoutePreview ? routeFitHeight * props.initialZoom / zoom.value : fittedHeight / zoom.value
  const viewWidth = viewHeight * (width / height)
  const scale = height / viewHeight
  const rotation = (props.headingRad ?? 0) - Math.PI / 2
  const cos = Math.cos(rotation)
  const sin = Math.sin(rotation)
  const toScreen = (x: number, y: number): [number, number] => {
    const dx = (x - vehicleX) * scale
    const dy = -(y - vehicleY) * scale
    return [
      width / 2 + panX.value + dx * cos - dy * sin,
      height / 2 + panY.value + dx * sin + dy * cos,
    ]
  }

  context.lineCap = 'round'
  context.lineJoin = 'round'

  // 내비게이션 지도처럼 전체 도로망은 가늘고 낮은 대비로 표시한다.
  context.strokeStyle = '#8994a3'
  context.lineWidth = Math.max(4, 5.5 * zoom.value)
  context.beginPath()
  for (const link of data.links) {
    link.p.forEach(([x, y], index) => {
      const [screenX, screenY] = toScreen(x, y)
      if (index === 0) context.moveTo(screenX, screenY)
      else context.lineTo(screenX, screenY)
    })
  }
  context.stroke()

  // 제한 속도가 있는 간선 도로만 한 단계 더 강조한다.
  context.strokeStyle = '#657283'
  context.lineWidth = Math.max(5, 7 * zoom.value)
  context.beginPath()
  for (const link of data.links) {
    if (!link.v) continue
    link.p.forEach(([x, y], index) => {
      const [screenX, screenY] = toScreen(x, y)
      if (index === 0) context.moveTo(screenX, screenY)
      else context.lineTo(screenX, screenY)
    })
  }
  context.stroke()

  // 백엔드가 실제 경로 좌표를 전달한 경우에만 예정 경로를 표시한다.
  if (props.routePoints.length >= 2) {
    context.strokeStyle = 'rgba(43, 112, 255, 0.3)'
    context.lineWidth = Math.max(7, 9 * zoom.value)
    context.setLineDash([])
    context.beginPath()
    props.routePoints.forEach(([x, y], index) => {
      const [screenX, screenY] = toScreen(x, y)
      if (index === 0) context.moveTo(screenX, screenY)
      else context.lineTo(screenX, screenY)
    })
    context.stroke()
    context.strokeStyle = '#4285ff'
    context.lineWidth = Math.max(3, 4 * zoom.value)
    context.beginPath()
    props.routePoints.forEach(([x, y], index) => {
      const [screenX, screenY] = toScreen(x, y)
      if (index === 0) context.moveTo(screenX, screenY)
      else context.lineTo(screenX, screenY)
    })
    context.stroke()
  }

  // 중앙선은 노란색으로, 나머지 차선은 흰색으로 구분한다.
  for (const lane of data.lanes ?? []) {
    context.strokeStyle = lane.c.includes('yellow') ? '#f2bd25' : '#ffffff'
    context.lineWidth = Math.max(0.8, Math.min(1.7, lane.w * scale))
    context.setLineDash(lane.s.includes('broken') ? [7, 6] : [])
    context.beginPath()
    lane.p.forEach(([x, y], index) => {
      const [screenX, screenY] = toScreen(x, y)
      if (index === 0) context.moveTo(screenX, screenY)
      else context.lineTo(screenX, screenY)
    })
    context.stroke()
  }
  context.setLineDash([])

  if (!hasVehicle) return

  const [vehicleScreenX, vehicleScreenY] = toScreen(vehicleX, vehicleY)
  context.save()
  context.translate(vehicleScreenX, vehicleScreenY)
  context.shadowColor = 'rgba(50, 126, 255, 0.85)'
  context.shadowBlur = 16
  context.fillStyle = '#397df2'
  context.beginPath()
  context.arc(0, 0, 12, 0, Math.PI * 2)
  context.fill()
  context.shadowBlur = 0
  context.fillStyle = '#ffffff'
  context.beginPath()
  context.moveTo(0, -7)
  context.lineTo(5.5, 6)
  context.lineTo(0, 3.5)
  context.lineTo(-5.5, 6)
  context.closePath()
  context.fill()
  context.restore()
}

async function loadMap() {
  state.value = 'loading'
  try {
    const response = await fetch(SANGAM_MAP_URL)
    if (!response.ok) throw new Error('지도 요청 실패')
    map.value = (await response.json()) as MGeoMapPayload
    state.value = 'ready'
    await nextTick()
    draw()
  } catch {
    state.value = 'error'
  }
}

watch(
  () => [props.x, props.y, props.headingRad, props.routePoints, zoom.value, panX.value, panY.value],
  draw,
  { deep: true },
)
onMounted(() => {
  loadMap()
  if (canvas.value && typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(draw)
    resizeObserver.observe(canvas.value)
  }
})

onBeforeUnmount(() => resizeObserver?.disconnect())
</script>

<template>
  <div class="mgeo-map">
    <canvas
      ref="canvas"
      aria-label="상암 MGeo 순찰 지도"
      :class="{ dragging: isDragging }"
      @wheel="handleWheel"
      @pointerdown="handlePointerDown"
      @pointermove="handlePointerMove"
      @pointerup="handlePointerUp"
      @pointercancel="handlePointerUp"
    ></canvas>
    <div class="zoom-controls" aria-label="지도 배율 조절">
      <button type="button" aria-label="지도 확대" :disabled="zoom >= MAX_ZOOM" @click="changeZoom(0.25)">
        +
      </button>
      <button type="button" aria-label="지도 축소" :disabled="zoom <= MIN_ZOOM" @click="changeZoom(-0.25)">
        −
      </button>
      <button type="button" aria-label="지도 위치 초기화" @click="resetView">⌖</button>
    </div>
    <p v-if="state !== 'ready'" class="map-state" :class="state">
      {{ state === 'loading' ? '지도 불러오는 중' : '지도를 불러오지 못했습니다.' }}
    </p>
  </div>
</template>

<style scoped>
.mgeo-map {
  position: relative;
  width: 100%;
  height: 100%;
  overflow: hidden;
  background: #ffffff;
}
canvas {
  display: block;
  width: 100%;
  height: 100%;
  cursor: grab;
  touch-action: none;
}
canvas.dragging {
  cursor: grabbing;
}
.zoom-controls {
  position: absolute;
  right: 10px;
  bottom: 9px;
  display: flex;
  overflow: hidden;
  border: 1px solid rgba(16, 40, 72, 0.14);
  border-radius: 8px;
  background: rgba(255, 255, 255, 0.9);
  box-shadow: 0 4px 12px rgba(16, 40, 72, 0.1);
}
.zoom-controls button {
  width: 27px;
  height: 27px;
  border: 0;
  background: transparent;
  color: #18304f;
  font-size: 17px;
  font-weight: 800;
  line-height: 1;
  cursor: pointer;
}
.zoom-controls button + button {
  border-left: 1px solid rgba(16, 40, 72, 0.12);
}
.zoom-controls button:hover:not(:disabled) {
  background: #edf2ff;
  color: #2f62f3;
}
.zoom-controls button:disabled {
  color: #aeb9c8;
  cursor: default;
}
.map-state {
  position: absolute;
  inset: 0;
  display: grid;
  margin: 0;
  place-items: center;
  color: #73849a;
  font-size: 10px;
  font-weight: 800;
}
.map-state.error {
  color: #c72c38;
}
</style>
