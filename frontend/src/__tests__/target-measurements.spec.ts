import { describe, expect, it } from 'vitest'
import { hasTargetScore, targetScorePending } from '@/services/targetMeasurements'
import type { MonitoringTarget } from '@/types/patrol'

const target = (behavior: string, risk_score = 0): MonitoringTarget => ({
  vehicle_code: 'PV_001', track_id: 'CAM-1', risk_score, risk_level: 'LOW', behavior,
})

describe('camera score validity', () => {
  it('distinguishes model zero from missing score', () => {
    expect(hasTargetScore(target('AI 이상주행 점수'))).toBe(true)
    expect(hasTargetScore(target('AI 점수 미수신 / 센서 분석 대기'))).toBe(false)
    expect(hasTargetScore(target('영상·센서 위치 매칭 / 점수 분석 대기'))).toBe(false)
    expect(hasTargetScore(target('룰 기반 위험도 (AI 점수 미수신)'))).toBe(true)
    expect(hasTargetScore(target('AI 이상주행 점수', NaN))).toBe(false)
    expect(targetScorePending(target('AI 점수 수신 끊김'))).toBe('AI 연결 대기')
  })
})
