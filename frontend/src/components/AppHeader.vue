<script setup lang="ts">
import logoUrl from '../../img/eagle_eye_logo.png'

defineProps<{
  operatorName: string
  connectionStatus: 'checking' | 'online' | 'offline'
  showBack?: boolean
}>()

defineEmits<{ logout: []; back: [] }>()
</script>

<template>
  <header class="app-header">
    <div class="brand-area">
      <button
        v-if="showBack"
        type="button"
        class="back-button"
        aria-label="작업 선택으로 돌아가기"
        @click="$emit('back')"
      >
        <svg aria-hidden="true" viewBox="0 0 24 24">
          <path d="m15 5-7 7 7 7M8 12h11" />
        </svg>
      </button>
      <img class="brand" :src="logoUrl" alt="Eagle Eye" />
    </div>
    <div class="operator-area">
      <div class="operator-copy">
        <strong>{{ operatorName }}</strong>
      </div>
      <button type="button" class="logout-button" aria-label="로그아웃" @click="$emit('logout')">
        <svg aria-hidden="true" viewBox="0 0 24 24">
          <path d="M14 8V5H5v14h9v-3M10 12h10M17 9l3 3-3 3" />
        </svg>
      </button>
    </div>
  </header>
</template>

<style scoped>
.app-header {
  position: relative;
  z-index: 5;
  display: flex;
  min-height: 82px;
  align-items: center;
  justify-content: space-between;
  padding: 13px clamp(24px, 4vw, 64px);
  border-bottom: 1px solid rgba(255, 255, 255, 0.78);
  background: rgba(255, 255, 255, 0.72);
  box-shadow: 0 8px 32px rgba(17, 37, 68, 0.06);
  backdrop-filter: blur(18px) saturate(1.15);
}
.brand {
  display: block;
  width: 138px;
  height: 54px;
  object-fit: contain;
}
.brand-area {
  display: flex;
  align-items: center;
  gap: 12px;
}
.back-button {
  display: grid;
  width: 38px;
  height: 38px;
  flex: 0 0 auto;
  place-items: center;
  padding: 0;
  border: 1px solid #dce2e9;
  border-radius: 11px;
  background: rgba(255, 255, 255, 0.58);
  color: #62748b;
  cursor: pointer;
  transition: 0.2s ease;
}
.back-button svg {
  width: 20px;
  fill: none;
  stroke: currentColor;
  stroke-width: 1.8;
  stroke-linecap: round;
  stroke-linejoin: round;
}
.back-button:hover {
  border-color: #b9c8db;
  color: #245edb;
  transform: translateX(-1px);
}
.operator-area {
  display: flex;
  align-items: center;
  gap: 14px;
  color: #263b55;
}
.operator-copy {
  display: grid;
  min-width: 90px;
  gap: 2px;
}
.operator-copy strong {
  color: #081a33;
  font-size: 14px;
}
.logout-button {
  display: grid;
  width: 38px;
  height: 38px;
  place-items: center;
  padding: 0;
  border: 1px solid #dce2e9;
  border-radius: 11px;
  background: rgba(255, 255, 255, 0.72);
  color: #66758a;
  cursor: pointer;
  transition: 0.2s ease;
}
.logout-button svg {
  width: 19px;
  fill: none;
  stroke: currentColor;
  stroke-width: 1.8;
  stroke-linecap: round;
  stroke-linejoin: round;
}
.logout-button:hover {
  border-color: #efb1b7;
  color: #d92d3a;
  transform: translateY(-1px);
}
@media (max-width: 640px) {
  .app-header {
    min-height: 70px;
    padding: 10px 16px;
  }
  .brand {
    width: 105px;
    height: 44px;
  }
  .operator-area {
    gap: 8px;
  }
  .operator-copy {
    min-width: 0;
  }
}
</style>
