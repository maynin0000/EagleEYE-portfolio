<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import AppHeader from '@/components/AppHeader.vue'
import { getActivePatrol } from '@/services/patrol'
import { useAuthStore } from '@/stores/auth'

const route = useRoute()
const router = useRouter()
const auth = useAuthStore()
const title = computed(() => String(route.meta.title ?? '준비 중인 화면'))
const connectionStatus = ref<'checking' | 'online' | 'offline'>('checking')

onMounted(async () => {
  try {
    await getActivePatrol()
    connectionStatus.value = 'online'
  } catch {
    connectionStatus.value = 'offline'
  }
})

async function logout() {
  auth.logout()
  await router.replace('/login')
}
</script>

<template>
  <main class="placeholder-page">
    <AppHeader
      :operator-name="auth.operator?.operator_name ?? '관제 담당자'"
      :connection-status="connectionStatus"
      show-back
      @back="router.push({ name: 'workspace' })"
      @logout="logout"
    />
    <section>
      <span>COMING SOON</span>
      <h1>{{ title }}</h1>
      <p>선택한 작업의 상세 화면은 다음 구현 단계에서 연결됩니다.</p>
    </section>
  </main>
</template>

<style scoped>
.placeholder-page {
  min-height: 100vh;
  color: #fff;
  background: #0b1f36;
}
section {
  display: grid;
  min-height: calc(100vh - 82px);
  place-content: center;
  justify-items: center;
  padding: 32px;
  text-align: center;
}
span {
  color: #aab8c9;
  font-size: 11px;
  font-weight: 900;
  letter-spacing: 0.22em;
}
h1 {
  margin: 14px 0 10px;
  font-size: clamp(32px, 5vw, 48px);
}
p {
  margin: 0;
  color: #bac5d2;
}
</style>
