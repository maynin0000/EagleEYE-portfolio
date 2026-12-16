<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'

const props = defineProps<{ operatorName: string }>()
const emit = defineEmits<{ logout: [] }>()

const now = ref(new Date())
let clockTimer: number | undefined
const dateText = computed(() => new Intl.DateTimeFormat('ko-KR', {
  year: 'numeric', month: '2-digit', day: '2-digit', weekday: 'short',
}).format(now.value))
const timeText = computed(() => new Intl.DateTimeFormat('ko-KR', {
  hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false,
}).format(now.value))

onMounted(() => { clockTimer = window.setInterval(() => { now.value = new Date() }, 1000) })
onBeforeUnmount(() => window.clearInterval(clockTimer))
</script>

<template>
  <div class="operator-header-meta">
    <div class="operator-header-clock"><small>{{ dateText }}</small><strong>{{ timeText }}</strong></div>
    <div class="operator-header-identity">
      <span class="operator-header-avatar" aria-hidden="true">{{ props.operatorName.slice(0, 1) }}</span>
      <span class="operator-header-copy"><strong>{{ props.operatorName }}</strong><small>관제 운영자</small></span>
      <button type="button" aria-label="로그아웃" title="로그아웃" @click="emit('logout')">
        <svg viewBox="0 0 24 24" aria-hidden="true"><path d="M14 8V5H5v14h9v-3M10 12h10M17 9l3 3-3 3" /></svg>
      </button>
    </div>
  </div>
</template>

<style scoped>
.operator-header-meta{display:flex;align-items:center;gap:24px;flex:0 0 auto}.operator-header-clock{display:grid;gap:4px;text-align:right}.operator-header-clock small{color:#819dbc;font-size:12px}.operator-header-clock strong{color:#a9d3ff;font-size:20px}.operator-header-identity{display:flex;align-items:center;gap:9px;padding-left:20px;border-left:1px solid #245076}.operator-header-avatar{display:grid;width:34px;height:34px;flex:0 0 34px;place-items:center;border:1px solid #2874b7;border-radius:50%;background:#0b3159;color:#a8d1ff}.operator-header-copy{display:grid;min-width:90px;gap:2px}.operator-header-copy strong{color:#f3f8ff;font-size:14px}.operator-header-copy small{color:#6f8cab;font-size:10px}.operator-header-identity button{display:grid;width:36px;height:36px;flex:0 0 36px;place-items:center;margin-left:8px;padding:0;border:1px solid #24577f;border-radius:4px;background:#092541;color:#8eb9e4;cursor:pointer}.operator-header-identity button:hover{border-color:#3889c9;color:#fff}.operator-header-identity svg{width:20px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}
@media(max-width:850px){.operator-header-clock{display:none}.operator-header-identity{padding-left:0;border-left:0}}
@media(max-width:520px){.operator-header-copy{display:none}.operator-header-identity button{margin-left:0}}
</style>
