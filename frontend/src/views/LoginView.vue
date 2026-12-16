<script setup lang="ts">
import { computed, ref } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import { useAuthStore } from '@/stores/auth'
import logoUrl from '../../img/eagle_eye_logo_white.png'

const auth = useAuthStore()
const route = useRoute()
const router = useRouter()
const loginId = ref('')
const password = ref('')
const showPassword = ref(false)
const validationMessage = ref('')
const canSubmit = computed(
  () => loginId.value.trim().length > 0 && password.value.length > 0 && !auth.isLoading,
)

async function submitLogin() {
  validationMessage.value = ''
  if (!loginId.value.trim() || !password.value) {
    validationMessage.value = '아이디와 비밀번호를 모두 입력해 주세요.'
    return
  }

  try {
    await auth.login(loginId.value.trim(), password.value)
    const redirect = typeof route.query.redirect === 'string' ? route.query.redirect : '/'
    await router.replace(redirect)
  } catch {
    password.value = ''
  }
}
</script>

<template>
  <main class="login-page">
    <div class="login-shell">
      <section class="login-card" aria-labelledby="login-title">
        <div class="brand-lockup">
          <img class="eagle-logo" :src="logoUrl" alt="Eagle Eye" />
        </div>
        <h1 id="login-title">LOGIN</h1>
        <p class="login-subtitle">도로 위의 안전한 일상, 이글아이가 함께합니다.</p>

        <p v-if="auth.isMockAuthEnabled" class="mock-notice">
          개발용 목업 로그인입니다. 아이디와 비밀번호에 아무 값이나 입력해 주세요.
        </p>

        <form novalidate @submit.prevent="submitLogin">
          <div class="field-group">
            <label class="sr-only" for="login-id">아이디</label>
            <div class="input-wrap">
              <svg aria-hidden="true" viewBox="0 0 24 24">
                <path d="M12 12a4 4 0 1 0 0-8 4 4 0 0 0 0 8Zm7 8a7 7 0 0 0-14 0" />
              </svg>
              <input
                id="login-id"
                v-model="loginId"
                name="login-id"
                type="text"
                autocomplete="username"
                maxlength="50"
                placeholder="아이디"
                :disabled="auth.isLoading"
              />
            </div>
          </div>

          <div class="field-group">
            <label class="sr-only" for="password">비밀번호</label>
            <div class="input-wrap">
              <svg aria-hidden="true" viewBox="0 0 24 24">
                <path d="M7 11V8a5 5 0 0 1 10 0v3M6 11h12v9H6z" />
              </svg>
              <input
                id="password"
                v-model="password"
                name="password"
                :type="showPassword ? 'text' : 'password'"
                autocomplete="current-password"
                maxlength="200"
                placeholder="비밀번호"
                :disabled="auth.isLoading"
              />
              <button
                class="password-toggle"
                type="button"
                :aria-label="showPassword ? '비밀번호 숨기기' : '비밀번호 보기'"
                :aria-pressed="showPassword"
                @click="showPassword = !showPassword"
              >
                <svg v-if="showPassword" aria-hidden="true" viewBox="0 0 24 24">
                  <path
                    d="M3 3l18 18M10.6 10.7a2 2 0 0 0 2.7 2.7M9.9 4.2A10.8 10.8 0 0 1 12 4c5.5 0 9 5.5 9 5.5a15.7 15.7 0 0 1-2.2 2.8M6.5 6.5C4.3 8 3 9.5 3 9.5S6.5 15 12 15a9.8 9.8 0 0 0 3.4-.6"
                  />
                </svg>
                <svg v-else aria-hidden="true" viewBox="0 0 24 24">
                  <path d="M3 12s3.5-5.5 9-5.5S21 12 21 12s-3.5 5.5-9 5.5S3 12 3 12Z" />
                  <circle cx="12" cy="12" r="2.5" />
                </svg>
              </button>
            </div>
          </div>

          <p v-if="validationMessage || auth.errorMessage" class="error-message" role="alert">
            {{ validationMessage || auth.errorMessage }}
          </p>

          <button class="login-button" type="submit" :disabled="!canSubmit">
            <span v-if="auth.isLoading" class="spinner" aria-hidden="true"></span>
            <svg v-else aria-hidden="true" viewBox="0 0 24 24">
              <path d="M5 12h14m-5-5 5 5-5 5" />
            </svg>
            {{ auth.isLoading ? '로그인 중' : '로그인' }}
          </button>
        </form>
      </section>
      <p class="login-footer">EE COMPANY</p>
    </div>
  </main>
</template>

<style scoped>
.login-page {
  --navy: #062653;
  --blue: #1683ff;
  --cyan: #27bdff;
  position: relative;
  display: grid;
  min-height: 100vh;
  place-items: center;
  overflow: hidden;
  padding: 38px 20px 28px;
  background:
    radial-gradient(ellipse 58% 45% at 50% -8%, rgba(55, 153, 255, 0.36), transparent 70%),
    radial-gradient(circle at 50% 42%, rgba(28, 106, 202, 0.24), transparent 36%),
    radial-gradient(circle at 18% 15%, rgba(22, 87, 168, 0.2), transparent 30%),
    #041a3a;
  color: #f6f9ff;
}
.login-page::before {
  position: absolute;
  inset: 0;
  background-image:
    linear-gradient(rgba(44, 118, 201, 0.025) 1px, transparent 1px),
    linear-gradient(90deg, rgba(44, 118, 201, 0.025) 1px, transparent 1px);
  background-size: 56px 56px;
  content: '';
  pointer-events: none;
  mask-image: radial-gradient(circle at center, #000, transparent 72%);
}
.login-shell {
  position: relative;
  z-index: 1;
  display: grid;
  width: min(100%, 520px);
  justify-items: center;
  gap: 34px;
}
.login-card {
  position: relative;
  isolation: isolate;
  width: 100%;
  overflow: hidden;
  padding: 43px 48px 48px;
  border: 1px solid rgba(51, 78, 135, 0.74);
  border-radius: 12px;
  background: rgba(5, 25, 57, 0.68);
  box-shadow:
    0 30px 72px rgba(0, 8, 26, 0.26),
    0 8px 22px rgba(2, 16, 45, 0.2),
    inset 1px 0 0 rgba(112, 149, 207, 0.055),
    inset 0 1px 0 rgba(137, 170, 222, 0.09),
    inset -1px 0 0 rgba(0, 8, 25, 0.28),
    inset 0 -1px 0 rgba(0, 7, 22, 0.42);
  backdrop-filter: blur(18px);
}
.brand-lockup {
  display: grid;
  min-height: 72px;
  place-items: center;
}
.eagle-logo {
  width: 164px;
  height: 82px;
  object-fit: contain;
  filter: drop-shadow(0 8px 18px rgba(0, 0, 0, 0.24));
}
h1 {
  margin: 22px 0 8px;
  text-align: center;
  color: #fff;
  font-size: 30px;
  font-weight: 800;
  letter-spacing: 0.2em;
  text-shadow: 0 0 24px rgba(37, 142, 255, 0.22);
}
.login-subtitle {
  margin: 0 0 30px;
  color: #9cb8d9;
  font-size: 14px;
  letter-spacing: -0.01em;
  text-align: center;
}
.mock-notice {
  margin: -14px 0 22px;
  padding: 9px 12px;
  border: 1px solid rgba(64, 144, 238, 0.22);
  border-radius: 5px;
  background: rgba(32, 104, 190, 0.18);
  color: #9bbce2;
  font-size: 12px;
  line-height: 1.55;
  text-align: center;
}
.field-group {
  margin-bottom: 16px;
}
.sr-only {
  position: absolute;
  width: 1px;
  height: 1px;
  padding: 0;
  margin: -1px;
  overflow: hidden;
  clip: rect(0, 0, 0, 0);
  white-space: nowrap;
  border: 0;
}
.input-wrap {
  position: relative;
}
.input-wrap > svg {
  position: absolute;
  z-index: 1;
  left: 20px;
  top: 50%;
  width: 22px;
  height: 22px;
  transform: translateY(-50%);
  fill: none;
  stroke: #7ca9dd;
  stroke-width: 1.7;
  stroke-linecap: round;
  stroke-linejoin: round;
  pointer-events: none;
}
.input-wrap input {
  width: 100%;
  height: 58px;
  padding: 0 56px 0 58px;
  border: 1px solid rgba(104, 169, 237, 0.56);
  border-radius: 7px;
  outline: none;
  background: linear-gradient(105deg, rgba(30, 85, 145, 0.34), rgba(8, 39, 80, 0.62));
  color: #f7faff;
  font: inherit;
  font-size: 15px;
  box-shadow:
    inset 0 1px 0 rgba(188, 222, 255, 0.12),
    inset 0 -1px 0 rgba(0, 10, 28, 0.48),
    0 9px 22px rgba(0, 7, 24, 0.2);
  transition:
    border-color 0.2s,
    box-shadow 0.2s,
    background 0.2s;
}
.input-wrap input::placeholder {
  color: #89a8cd;
}
.input-wrap input:focus {
  border-color: var(--cyan);
  background: linear-gradient(105deg, rgba(31, 96, 166, 0.54), rgba(10, 49, 99, 0.82));
  box-shadow: 0 0 0 3px rgba(22, 131, 255, 0.14), 0 0 24px rgba(22, 131, 255, 0.12);
}
.input-wrap input:disabled {
  cursor: not-allowed;
  opacity: 0.7;
}
.password-toggle {
  position: absolute;
  right: 12px;
  top: 50%;
  display: grid;
  width: 36px;
  height: 36px;
  place-items: center;
  padding: 0;
  border: 0;
  background: transparent;
  color: #77a9e7;
  cursor: pointer;
  transform: translateY(-50%);
}
.password-toggle svg {
  width: 21px;
  height: 21px;
  fill: none;
  stroke: currentColor;
  stroke-width: 1.8;
  stroke-linecap: round;
  stroke-linejoin: round;
}
.password-toggle:hover {
  color: #b5d8ff;
}
.password-toggle:focus-visible {
  border-radius: 5px;
  outline: 2px solid var(--cyan);
}
.error-message {
  margin: -3px 0 13px;
  color: #ff7d89;
  font-size: 12px;
  line-height: 1.5;
}
.login-button {
  display: flex;
  width: 100%;
  height: 59px;
  align-items: center;
  justify-content: center;
  gap: 12px;
  margin-top: 22px;
  border: 1px solid #38c6ff;
  border-radius: 7px;
  background: linear-gradient(110deg, #09a7ff 0%, #076df4 52%, #094de7 100%);
  color: #fff;
  font: inherit;
  font-size: 17px;
  font-weight: 900;
  cursor: pointer;
  box-shadow: 0 0 28px rgba(0, 114, 255, 0.27), inset 0 1px 0 rgba(255, 255, 255, 0.24);
  transition:
    transform 0.2s,
    background 0.2s,
    box-shadow 0.2s;
}
.login-button svg {
  width: 24px;
  height: 24px;
  fill: none;
  stroke: currentColor;
  stroke-linecap: round;
  stroke-linejoin: round;
  stroke-width: 1.8;
}
.login-button:hover:not(:disabled) {
  background: linear-gradient(110deg, #21b7ff 0%, #1683ff 52%, #125ef2 100%);
  box-shadow: 0 0 36px rgba(0, 132, 255, 0.38), inset 0 1px 0 rgba(255, 255, 255, 0.28);
  transform: translateY(-2px);
}
.login-button:focus-visible {
  outline: 3px solid rgba(68, 197, 255, 0.38);
  outline-offset: 3px;
}
.login-button:disabled {
  cursor: not-allowed;
  opacity: 0.48;
  filter: saturate(0.45);
}
.login-footer {
  margin: 0;
  color: #7899c1;
  font-size: 12px;
  letter-spacing: 0.16em;
  text-align: center;
}
.spinner {
  width: 16px;
  height: 16px;
  border: 2px solid rgba(255, 255, 255, 0.35);
  border-top-color: #fff;
  border-radius: 50%;
  animation: spin 0.7s linear infinite;
}
@keyframes spin {
  to {
    transform: rotate(360deg);
  }
}

@media (max-width: 560px) {
  .login-page {
    padding: 20px 14px;
  }
  .login-card {
    padding: 36px 24px 38px;
  }
  .brand-lockup {
    min-height: 64px;
  }
  .eagle-logo {
    width: 140px;
    height: 70px;
  }
  h1 {
    margin: 18px 0 8px;
    font-size: 25px;
  }
  .login-subtitle { margin-bottom: 26px; font-size: 12px; }
  .login-footer { font-size: 10px; letter-spacing: 0.08em; }
}
</style>
