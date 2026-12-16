import { createRouter, createWebHistory } from 'vue-router'
import { useAuthStore } from '@/stores/auth'

const router = createRouter({
  history: createWebHistory(import.meta.env.BASE_URL),
  routes: [
    {
      path: '/login',
      name: 'login',
      component: () => import('@/views/LoginView.vue'),
      meta: { guestOnly: true },
    },
    {
      path: '/',
      name: 'workspace',
      component: () => import('@/views/WorkspaceView.vue'),
      meta: { requiresAuth: true },
    },
    {
      path: '/patrol/setup',
      name: 'patrol-setup',
      component: () => import('@/views/PatrolSetupView.vue'),
      meta: { requiresAuth: true, title: '순찰 시작' },
    },
    {
      path: '/patrol/monitoring',
      name: 'patrol-monitoring',
      redirect: { name: 'workspace' },
    },
    {
      path: '/patrol/history',
      name: 'patrol-history',
      component: () => import('@/views/PatrolHistoryView.vue'),
      meta: { requiresAuth: true, title: '기록 확인' },
    },
    {
      path: '/events/:eventId',
      name: 'anomaly-event-detail',
      redirect: { name: 'workspace' },
    },
    { path: '/:pathMatch(.*)*', redirect: '/' },
  ],
})

router.beforeEach(async (to) => {
  const auth = useAuthStore()
  if (auth.hasToken && !auth.operator && !auth.sessionChecked) await auth.restoreSession()
  if (to.meta.requiresAuth && !auth.isAuthenticated)
    return { name: 'login', query: { redirect: to.fullPath } }
  if (to.meta.guestOnly && auth.isAuthenticated) return { name: 'workspace' }
})

export default router
