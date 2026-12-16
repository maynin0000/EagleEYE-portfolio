<script setup lang="ts">
import { useRouter } from 'vue-router'
import logoUrl from '../../img/eagle_eye_logo_white.png'

defineProps<{ active: 'workspace' | 'setup' | 'history' }>()
defineEmits<{ workspace: [] }>()
const router = useRouter()
</script>

<template>
  <aside class="app-sidebar">
    <div class="sidebar-brand"><img :src="logoUrl" alt="Eagle Eye" /></div>
    <nav aria-label="주요 메뉴">
      <button class="nav-item" :class="{ active: active === 'workspace' }" type="button" aria-label="메인 대시보드" title="메인 대시보드" @click="$emit('workspace'); router.push({ name: 'workspace' })"><svg viewBox="0 0 24 24"><path d="M3 11.5 12 4l9 7.5M5.5 10v10h5v-6h3v6h5V10" /></svg><strong>메인 대시보드</strong></button>
      <button class="nav-item status" :class="{ active: active === 'setup' }" type="button" aria-label="순찰 관제" title="순찰 관제" @click="router.push({ name: 'patrol-setup' })"><svg viewBox="0 0 24 24"><path d="M4 5.5 9 3l6 2.5L20 3v15.5L15 21l-6-2.5L4 21zM9 3v15.5M15 5.5V21" /></svg><strong>순찰 관제</strong></button>
      <button class="nav-item nav-history" :class="{ active: active === 'history' }" type="button" aria-label="순찰 기록" title="순찰 기록" @click="router.push({ name: 'patrol-history' })"><svg viewBox="0 0 24 24"><path d="M6 3h9l4 4v14H6zM15 3v5h4M9 12h7M9 16h7" /></svg><strong>순찰 기록</strong></button>
    </nav>
  </aside>
</template>

<style scoped>
.app-sidebar{display:flex;width:160px;height:100dvh;flex:0 0 160px;flex-direction:column;border-right:1px solid #123c64;background:rgba(3,17,34,.97)}.sidebar-brand{display:grid;height:86px;flex:0 0 86px;place-items:center;box-sizing:border-box;border-bottom:1px solid #17466f}.sidebar-brand img{width:88px;max-height:55px;object-fit:contain}nav{display:grid;gap:8px;padding:20px 7px}button{display:flex;align-items:center;gap:8px;padding:12px 9px;border:1px solid transparent;border-radius:5px;background:transparent;color:#a9bfdc;font:inherit;font-size:13px;text-align:left;cursor:pointer;white-space:nowrap}button:hover{background:#0a294a;color:#fff}svg{width:21px;height:21px;flex:0 0 21px;fill:none;stroke:#a9c9ed;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}button.active{border-color:#2384d1;background:linear-gradient(90deg,#086dc8,#3d42c8);color:#fff;box-shadow:0 0 18px rgba(34,111,255,.3)}button.active svg{stroke:#fff;filter:drop-shadow(0 0 4px #fff)}
.app-sidebar{width:72px;flex-basis:72px;border-right:0}.sidebar-brand img{width:54px;max-height:42px}nav{padding:18px 8px}button{justify-content:center;min-height:52px;padding:12px}button strong{position:absolute;width:1px;height:1px;overflow:hidden;clip-path:inset(50%);white-space:nowrap}svg{width:26px;height:26px;flex-basis:26px}
.app-sidebar nav{flex:1 1 auto;align-content:start;grid-auto-rows:max-content;border-right:1px solid #123c64}
@media(max-width:850px){.app-sidebar nav{border-right:0}}
@media(max-width:850px){.app-sidebar{position:fixed;z-index:20;right:0;bottom:0;left:0;top:auto;width:auto;height:66px;flex-direction:row;border-top:1px solid #174d7d;border-right:0}.sidebar-brand{display:none}nav{display:grid;width:100%;grid-template-columns:repeat(4,1fr);padding:5px}button{justify-content:center;padding:8px}button strong{display:none}}
@media(max-width:850px){.app-sidebar nav{grid-template-columns:repeat(3,1fr)}}
</style>
