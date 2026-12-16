import type { MonitoringTarget } from '@/types/patrol'

// Keep compatibility with the deployed numeric risk_score contract: older
// camera messages use zero as a placeholder, so their source determines validity.
export function hasTargetScore(target: MonitoringTarget): boolean {
  return Number.isFinite(target.risk_score) && (
    !target.track_id.startsWith('CAM-') ||
    target.behavior?.startsWith('룰 기반 위험도') === true ||
    target.behavior?.startsWith('AI 이상주행 점수') === true
  )
}

export function targetScorePending(target: MonitoringTarget): string {
  if (target.behavior?.startsWith('AI 점수 수신 끊김')) return 'AI 연결 대기'
  if (target.behavior?.startsWith('AI 점수 미수신')) return 'AI 점수 대기'
  return '점수 분석 대기'
}
