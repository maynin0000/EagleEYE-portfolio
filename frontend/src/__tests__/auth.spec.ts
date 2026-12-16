import { beforeEach, describe, expect, it, vi } from 'vitest'
import { createPinia, setActivePinia } from 'pinia'
import { api } from '@/services/api'
import { useAuthStore } from '@/stores/auth'

describe('auth store', () => {
  beforeEach(() => {
    vi.unstubAllEnvs()
    sessionStorage.clear()
    setActivePinia(createPinia())
  })
  it('개발용 목업 인증이 활성화되면 API 요청 없이 로그인한다', async () => {
    vi.stubEnv('VITE_USE_MOCK_AUTH', 'true')
    const post = vi.spyOn(api, 'post')
    const auth = useAuthStore()
    await auth.login('mock', 'mock')
    expect(auth.isAuthenticated).toBe(true)
    expect(auth.operator?.operator_name).toBe('개발 관제자')
    expect(post).not.toHaveBeenCalled()
  })
  it('로그인 성공 시 토큰과 관제자 정보를 저장한다', async () => {
    vi.spyOn(api, 'post').mockResolvedValue({
      data: {
        success: true,
        data: {
          access_token: 'test-token',
          token_type: 'bearer',
          expires_in: 3600,
          operator: {
            operator_id: 'operator-1',
            operator_name: '테스트 관제자',
            organization_name: 'Eagle Eye',
          },
        },
      },
    })
    const auth = useAuthStore()
    await auth.login('operator01', 'password')
    expect(auth.isAuthenticated).toBe(true)
    expect(auth.operator?.operator_name).toBe('테스트 관제자')
    expect(sessionStorage.getItem('eagleeye_access_token')).toBe('test-token')
  })
  it('로그아웃 시 인증 정보를 제거한다', () => {
    sessionStorage.setItem('eagleeye_access_token', 'test-token')
    const auth = useAuthStore()
    auth.logout()
    expect(auth.isAuthenticated).toBe(false)
    expect(sessionStorage.getItem('eagleeye_access_token')).toBeNull()
  })
})
