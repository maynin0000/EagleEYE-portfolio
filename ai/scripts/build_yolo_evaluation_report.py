"""Create the human-readable report and Story 182 development run catalog."""
import argparse
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    base = args.directory.resolve()
    metrics = json.loads((base / "summary_5hz.json").read_text(encoding="utf-8"))
    provenance = json.loads((base / "provenance.json").read_text(encoding="utf-8"))
    normal = [r for r in metrics if r.get("status") == "VALID_DEVELOPMENT_RUN"]
    def number(value):
        return "—" if value is None else f"{value:.3f}"
    table = ["| run (20260918-) | 주행 | 위치 MAE / P95 / 최대 (m) | 속도 MAE / P95 / 최대 (m/s) | 이동방향 MAE / P95 (°) | 유효 상태 비율 | ID 변경 | GT 역행 | 기준 |",
             "|---|---|---:|---:|---:|---:|---:|---:|---|"]
    csv_rows = []
    for r in sorted(metrics, key=lambda r: r["run_id"]):
        def metric(key, stat):
            return (r.get(key) or {}).get(stat)
        pos = " / ".join(number(metric("position", s)) for s in ("mae", "p95", "max"))
        speed = " / ".join(number(metric("speed", s)) for s in ("mae", "p95", "max"))
        heading = " / ".join(number(metric("heading_motion_deg", s)) for s in ("mae", "p95"))
        verdict = "참고용" if r["gt_reversals"] else ("통과" if r.get("passes_baseline_gates") else "미통과")
        if "position" not in r:
            verdict = "객체 대응 검토 필요"
        coverage = f"{100*r['velocity_coverage']:.1f}%" if 'velocity_coverage' in r else '—'
        table.append(f"| {r['run_id'][9:-9]} | {'직선' if r['kind']=='STRAIGHT' else '곡선'} | {pos} | {speed} | {heading} | {coverage} | {r.get('id_switches','—')} | {r['gt_reversals']} | {verdict} |")
        csv_rows.append(dict(run_id=r["run_id"], kind=r["kind"], position_mae_m=metric("position","mae"),
                             position_p95_m=metric("position","p95"), position_max_m=metric("position","max"),
                             speed_mae_mps=metric("speed","mae"), speed_p95_mps=metric("speed","p95"),
                             heading_motion_mae_deg=metric("heading_motion_deg","mae"),
                             mapping_rate=r.get("velocity_coverage"), id_switches=r.get("id_switches"),
                             gt_reversals=r["gt_reversals"], status=verdict,
                             camera_cpu_p95_ms=r["camera_latency_ms"]["p95"], fusion_p95_ms=r["fusion_latency_ms"]["p95"]))
    with (base / "results.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(csv_rows[0]) if csv_rows else [])
        writer.writeheader(); writer.writerows(csv_rows)
    doc = f"""# 2026-09-18 수집 데이터: YOLO + LiDAR 차량 상태 평가

모델: `{provenance['model']}`, SHA256 `{provenance['model_sha256']}`. CPU, 640 입력, confidence 0.35, car 클래스(2), BoT-SORT ReID 사용.
원본 run과 수집기를 수정하지 않았다. 차량 중심·필터·재연결·방향 설정은 기존 v1.0.0을 고정했다.
새 공통 출력은 200ms 간격의 5Hz이며 원본 association 시각은 별도 보존한다.

완료 {len(metrics)}개, 정상 GT 개발 run {len(normal)}개 중 기존 기준 전체 통과 {sum(r['passes_baseline_gates'] for r in normal)}개.
이는 개발·검증 결과이며 최종 독립 테스트 결과가 아니다. `yolo11s.pt`는 이번 전체 baseline 평가 대상이 아니다.

""" + "\n".join(table) + """

## 표를 읽는 기준

- 위치: 출력 시각에서 GT를 보간한 지도 좌표의 2D 거리. 초기화 위치와 유효 예측 위치를 포함한다.
- 속도: GT 속도 벡터 크기와 출력 속력의 절대 차이. GT `sus_vx/vy`는 km/h에서 m/s로 변환한다.
- 이동방향: GT 속도 벡터 방향과 출력 방향의 원형각 오차. GT 속력 0.8m/s 이상, 출력 heading_valid일 때만 평가한다. 차체 yaw 오차도 JSON에 별도로 저장했다.
- 유효 상태 비율: GT와 비교 가능한 **전체 5Hz tick** 중 위치·속도가 있는 대상 출력 비율. 차량을 놓친 tick도 분모에 포함한다. Camera mAP나 차량 검출 recall은 아니다.
- 영상에서 차량이 화면 밖으로 나가는 구간과 화면 안에서 검출되지 않는 구간을 모두 확인했다. 가시성 정답이 없으므로 낮은 비율을 전부 센서 손실 또는 검출 실패로 해석하지 않는다.
- 누락 시 예측은 기존 필터 한계 0.4초까지 허용한다. AI feature 허용값은 0.2초이므로 `fresh_200ms_position_coverage`도 별도로 기록한다.
- 대상은 suspect GT 한 대다. 한 프레임에 위치가 있는 서로 다른 Camera 대상이 나타나면 자동으로 모두 suspect에 대응시키지 않고 검토 대상으로 표시한다. 재연결 과정에서 남은 옛 Fusion ID와 새 ID가 겹칠 때는 최근 관측 ID를 선택하고 중복 상태 수를 별도 기록한다.
- GT가 역행한 5개 run은 시각 정렬 후 참고 오차만 계산한다. 원본의 시간 오류를 고친 것으로 간주하지 않는다.
- Camera/LiDAR는 근접 시각 매칭, GPS/IMU는 기존 오프라인 보간이다. 실시간 end-to-end 인과성·지연 측정은 아니다.

## 기준과 실패 원인

기존 기준: 위치 MAE ≤0.3m / P95 ≤0.6m, 속도 MAE ≤0.5m/s / P95 ≤1m/s,
Fusion ID 변경 ≤2회, 매핑률 ≥80%, **LiDAR 매핑 단계만** 지연 P95 ≤200ms. heading gate는 아직 없다.

`164153` 곡선 run에서는 Camera 박스가 차량을 잡아도 차량 앞 신호등 기둥의 LiDAR 점을 선택하는 장면이 확인됐다.
현재 `lidar_association.py`는 박스 안 군집 중 median depth가 가장 가까운 군집을 선택한다.
이 경우 차량 위치가 아닌 앞쪽 물체 위치가 들어가며, 최대 위치 오차 8.689m 및 Fusion ID 변경 3회가 발생했다.
`20260918-164153-scenario/worst_frames.jpg`에 해당 장면을 저장했다.

최신 직선 3개 run의 원본 LiDAR 중심 상대위치에도 약 +0.43m의 평균 횡방향 편향이 있다.
이 편향은 5Hz 예측 전부터 존재한다. 센서 외부파라미터, 선택한 차량 표면의 비대칭, 중심 변환을 나눠 검증해야 한다.
단순히 YOLO 모델을 키우거나 전체 좌표에 상수를 빼는 보정으로 해결됐다고 판단하지 않는다.

CPU Camera 추적 시간에는 YOLO·BoT-SORT·ReID·시각화가 포함되며 200ms를 넘는 프레임이 많았다.
호스트에는 RTX 4050이 있으나 이번 환경은 CPU PyTorch이다. 이 수치는 GPU 처리 성능의 판정이 아니다.
실시간 5Hz 달성 여부는 실제 GPU 배포 경로에서 다시 측정해야 한다.

## 출력 및 남은 검증

- 각 run: association CSV, 5Hz state CSV, 빈 출력까지 포함한 ticks CSV, GT 오차 CSV, metrics JSON, regression 입력 JSON, 주석 영상.
- 회귀 JSON은 속도까지 유효한 출력만 포함하므로 위치 초기화 행도 포함하는 위 표와 위치 표본 수가 조금 다를 수 있다. 기존 회귀 도구의 결과는 각 run의 `regression` 폴더에 저장한다.
- `provenance.json`: 사용 모델 해시, 패키지 버전, 처리한 run 목록.
- 2D 검출 정답 박스가 없어 YOLO mAP·precision·recall은 산출하지 않았다.
- 여러 차량 각각의 GT, 3초 가림·재등장 복구, 전용 가감속 run, 주야간, 최종 테스트는 이번 결과로 검증되지 않는다.
- 현재 재연결 1초 / retirement 2초 설정은 요구한 3초 복구와 차이가 있다.
- ROS `/perception/tracks` 기본 발행도 5Hz로 분리했다. 그 노드는 아직 별도의 LiDAR/레이더 경로다. ROS 실기 실행·주기 계측은 이번 오프라인 평가에 포함하지 않는다.
"""
    (base / "report.md").write_text(doc, encoding="utf-8")
    manifest = dict(schema_version=1, suite_id="development-yolo11n-20260918",
                    purpose="Development validation only; collect a new final test after tuning",
                    calibration_run_ids=["S15P21A205-47-collect-suspect-01"], minimum_independent_runs=3,
                    required_scenarios=["MAP-STR-01", "MAP-CUR-01", "MAP-ACC-01"], runs=[])
    for r in normal:
        manifest["runs"].append(dict(run_id=r["run_id"], scenario_id="MAP-STR-01" if r["kind"] == "STRAIGHT" else "MAP-CUR-01",
                                     split="validation", input_path=f"{base.name}/{r['run_id']}/scenario_input.json",
                                     calibration_versions=dict(vehicle_center="morai-center-v1.0.0", vehicle_state_filter="morai-state-filter-v1.0.0",
                                                               motion_heading="morai-motion-heading-v1.0.0", track_reassociation="morai-track-reassociation-v1.0.0")))
    manifest["coverage_note"] = "MAP-ACC-01 missing; do not claim Story 182 full suite completion. Use ai/runs/evaluation-20260918 as data-root."
    path = ROOT / "ai/data_catalog/manifests/development-yolo11n-20260918.json"
    path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print(base / "report.md")


if __name__ == "__main__":
    main()
