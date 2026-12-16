<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import type { AnomalyEventSummary } from '@/types/patrol'

const props = defineProps<{
  event: AnomalyEventSummary
}>()

const emit = defineEmits<{
  close: []
  detail: [eventId: string]
}>()

const dialog = ref<HTMLElement | null>(null)
const formattedTime = computed(() => {
  const date = new Date(props.event.confirmed_at)
  if (Number.isNaN(date.getTime())) return props.event.confirmed_at
  const twoDigits = (value: number) => String(value).padStart(2, '0')
  return `${twoDigits(date.getMonth() + 1)}월 ${twoDigits(date.getDate())}일 ${twoDigits(date.getHours())}시 ${twoDigits(date.getMinutes())}분`
})

function handleKeydown(event: KeyboardEvent) {
  if (event.key === 'Escape') emit('close')
}

async function playAlertSound() {
  if (!window.AudioContext) return
  try {
    const context = new AudioContext()
    if (context.state === 'suspended') await context.resume()
    const startAt = context.currentTime
    const toneDuration = 0.62
    const pauseDuration = 0.18
    const repeatCount = 3
    const endAt = startAt + toneDuration * repeatCount + pauseDuration * (repeatCount - 1)
    const gain = context.createGain()
    gain.gain.setValueAtTime(0.0001, startAt)
    for (let index = 0; index < repeatCount; index += 1) {
      const toneStart = startAt + index * (toneDuration + pauseDuration)
      const toneEnd = toneStart + toneDuration
      gain.gain.setValueAtTime(0.0001, toneStart)
      gain.gain.exponentialRampToValueAtTime(0.062, toneStart + 0.035)
      gain.gain.setValueAtTime(0.062, toneEnd - 0.06)
      gain.gain.exponentialRampToValueAtTime(0.0001, toneEnd)
    }
    gain.connect(context.destination)

    const oscillator = context.createOscillator()
    oscillator.type = 'triangle'
    oscillator.frequency.setValueAtTime(430, startAt)
    oscillator.connect(gain)
    oscillator.start(startAt)
    oscillator.stop(endAt)
    window.setTimeout(() => void context.close(), 2500)
  } catch {
    // 자동 재생이 제한된 환경에서는 시각 알림만 유지
  }
}

onMounted(() => {
  document.addEventListener('keydown', handleKeydown)
  void playAlertSound()
})

onBeforeUnmount(() => document.removeEventListener('keydown', handleKeydown))
</script>

<template>
  <div class="alert-backdrop" role="presentation">
    <section
      ref="dialog"
      class="anomaly-alert"
      role="alertdialog"
      aria-labelledby="anomaly-alert-title"
    >
      <div class="alert-body">
        <svg class="warning-symbol" aria-hidden="true" viewBox="0 0 64 58">
          <path d="M27.7 4.5a5 5 0 0 1 8.6 0l26.2 45.4a5 5 0 0 1-4.3 7.5H5.8a5 5 0 0 1-4.3-7.5L27.7 4.5Z" />
          <path d="M32 18v20" />
          <circle cx="32" cy="47" r="2.7" />
        </svg>

        <div class="alert-copy">
          <h2 id="anomaly-alert-title">음주 의심 차량 발견</h2>
          <p>
            <strong :aria-label="`차량 ID ${event.track_id}`">{{ event.track_id }}</strong>
            <span aria-hidden="true">|</span>
            <span :aria-label="`발생 시각 ${formattedTime}`">{{ formattedTime }}</span>
          </p>
        </div>

        <button
          type="button"
          class="close-button"
          aria-label="알림 닫기"
          @click="emit('close')"
        >
          <svg aria-hidden="true" viewBox="0 0 24 24">
            <path d="m6 6 12 12M18 6 6 18" />
          </svg>
        </button>
      </div>

      <div class="alert-actions">
        <button type="button" class="detail-button" @click="emit('detail', event.event_id)">
          상세 보기
        </button>
      </div>
    </section>
  </div>
</template>

<style scoped>
.alert-backdrop {
  position: fixed;
  z-index: 30;
  inset: 0;
  display: grid;
  place-items: center;
  padding: 20px;
  background: rgba(2, 10, 22, 0.5);
  pointer-events: auto;
  backdrop-filter: blur(2px);
}
.anomaly-alert {
  position: relative;
  box-sizing: border-box;
  width: min(520px, 100%);
  padding: 26px 28px 22px;
  border: 2px solid #ff4d59;
  border-radius: 4px;
  outline: none;
  background: #0b1f36;
  color: #fff;
  box-shadow:
    0 0 0 8px rgba(255, 54, 68, 0.16),
    0 0 42px rgba(255, 54, 68, 0.58),
    0 28px 72px rgba(0, 0, 0, 0.52);
  animation: alert-enter 220ms ease-out, alarm-pulse 1.24s ease-in-out infinite;
}
.alert-body {
  display: grid;
  grid-template-columns: 62px 1fr;
  align-items: center;
  gap: 17px;
  padding-right: 24px;
}
.warning-symbol {
  width: 60px;
  height: 52px;
  overflow: visible;
  fill: #df5057;
  filter: drop-shadow(0 0 10px rgba(255, 68, 82, 0.68));
  animation: warning-shake 0.62s ease-in-out infinite;
}
.warning-symbol path:nth-child(2) {
  fill: none;
  stroke: #fff;
  stroke-width: 6;
  stroke-linecap: round;
}
.warning-symbol circle {
  fill: #fff;
}
.alert-copy {
  min-width: 0;
}
.alert-copy h2 {
  margin: 0;
  color: #fff;
  font-size: 24px;
  letter-spacing: -0.04em;
}
.alert-copy p {
  display: flex;
  align-items: center;
  gap: 9px;
  margin: 8px 0 0;
  color: #d4dce8;
  font-size: 15px;
  white-space: nowrap;
}
.alert-copy p strong {
  overflow: hidden;
  color: #ff737d;
  text-overflow: ellipsis;
}
.alert-actions {
  display: flex;
  justify-content: flex-end;
  margin-top: 13px;
}
.alert-actions button {
  min-height: 32px;
  border: 0;
  border-radius: 3px;
  font-weight: 900;
  cursor: pointer;
}
.close-button {
  position: absolute;
  top: 9px;
  right: 10px;
  display: grid;
  width: 26px;
  height: 26px;
  flex: 0 0 auto;
  place-items: center;
  border: 0;
  border-radius: 2px;
  background: rgba(255, 255, 255, 0.1);
  color: #dbe4ef;
  cursor: pointer;
}
.close-button svg {
  display: block;
  width: 16px;
  height: 16px;
  fill: none;
  stroke: currentColor;
  stroke-width: 2;
  stroke-linecap: round;
}
.alert-actions .detail-button {
  min-width: 120px;
  min-height: 40px;
  padding: 0 18px;
  border-radius: 3px;
  background: #d94852;
  color: #fff;
  font-size: 14px;
}
@keyframes alert-enter {
  from {
    opacity: 0;
    transform: scale(0.86);
  }
  to {
    opacity: 1;
    transform: translateY(0);
  }
}
@keyframes alarm-pulse {
  0%, 100% { box-shadow: 0 0 0 8px rgba(255, 54, 68, 0.12), 0 0 28px rgba(255, 54, 68, 0.35), 0 28px 72px rgba(0, 0, 0, 0.52); }
  50% { box-shadow: 0 0 0 14px rgba(255, 54, 68, 0.24), 0 0 64px rgba(255, 54, 68, 0.78), 0 28px 72px rgba(0, 0, 0, 0.52); }
}
@keyframes warning-shake {
  0%, 100% { transform: rotate(-2deg) scale(1); }
  50% { transform: rotate(2deg) scale(1.07); }
}
@media (prefers-reduced-motion: reduce) {
  .anomaly-alert, .warning-symbol { animation: none; }
}
@media (max-width: 520px) {
  .alert-backdrop {
    padding: 14px;
  }
  .anomaly-alert {
    width: 100%;
    padding: 18px 17px 14px;
  }
}
</style>

<style scoped>
.anomaly-alert {
  border-radius: 2px;
}
</style>
