import axios from 'axios'
import { computed, ref } from 'vue'
import { defineStore } from 'pinia'
import { api, TOKEN_KEY } from '@/services/api'
import type { ApiFailure, ApiSuccess, LoginResponse, Operator } from '@/types/auth'

const FALLBACK_ERROR = '로그인에 실패했습니다. 잠시 후 다시 시도해 주세요.'
const MOCK_TOKEN = 'eagleeye-development-mock-token'
const MOCK_OPERATOR: Operator = {
  operator_id: 'mock-operator',
  operator_name: '개발 관제자',
  organization_name: 'Eagle Eye',
}

function useMockAuth() {
  return import.meta.env.DEV && import.meta.env.VITE_USE_MOCK_AUTH === 'true'
}

export const useAuthStore = defineStore('auth', () => {
  const accessToken = ref(sessionStorage.getItem(TOKEN_KEY))
  const operator = ref<Operator | null>(null)
  const isLoading = ref(false)
  const errorMessage = ref('')
  const sessionChecked = ref(false)
  const hasToken = computed(() => Boolean(accessToken.value))
  const isAuthenticated = computed(() => hasToken.value && Boolean(operator.value))
  const isMockAuthEnabled = computed(useMockAuth)

  function saveToken(token: string) {
    accessToken.value = token
    sessionStorage.setItem(TOKEN_KEY, token)
  }

  function logout() {
    accessToken.value = null
    operator.value = null
    sessionChecked.value = true
    sessionStorage.removeItem(TOKEN_KEY)
  }

  async function login(loginId: string, password: string) {
    isLoading.value = true
    errorMessage.value = ''
    try {
      if (useMockAuth()) {
        saveToken(MOCK_TOKEN)
        operator.value = MOCK_OPERATOR
        sessionChecked.value = true
        return
      }
      const response = await api.post<ApiSuccess<LoginResponse>>('/auth/login', {
        login_id: loginId,
        password,
      })
      saveToken(response.data.data.access_token)
      operator.value = response.data.data.operator
      sessionChecked.value = true
    } catch (error) {
      logout()
      errorMessage.value =
        axios.isAxiosError<ApiFailure>(error) && error.response?.status === 401
          ? '아이디 또는 비밀번호를 확인해 주세요.'
          : FALLBACK_ERROR
      throw error
    } finally {
      isLoading.value = false
    }
  }

  async function restoreSession() {
    if (!accessToken.value) {
      sessionChecked.value = true
      return
    }
    if (useMockAuth() && accessToken.value === MOCK_TOKEN) {
      operator.value = MOCK_OPERATOR
      sessionChecked.value = true
      return
    }
    try {
      const response = await api.get<ApiSuccess<Operator>>('/auth/me')
      operator.value = response.data.data
    } catch {
      logout()
    } finally {
      sessionChecked.value = true
    }
  }

  return {
    accessToken,
    operator,
    isLoading,
    errorMessage,
    sessionChecked,
    hasToken,
    isAuthenticated,
    isMockAuthEnabled,
    login,
    logout,
    restoreSession,
  }
})
