# 로컬 변경의 Story별 분리 (2026-09-27)

- 비교 기준: `origin/develop` `aa2db99084dcc93874c0a5e06206557b0df4cded`.
- 원본 checkout HEAD: `9551d44350835edb643270f503abf5ea0c3365b3`. 원본 내용 변경 없음.
- 실제 차이가 있던 170개 경로를 해시로 재확인했다. 삭제 상태도 보존했다.
- 원본 작업폴더에서 실행 중인 프로세스와 미커밋 파일은 그대로 두고 별도 작업트리에서 최신 develop에 필요한 변경만 적용했다.
- 원격 push, MR, develop 병합, 배포는 하지 않았다. Jira 신규 Story는 247과 248이며 기존 Story 상태는 변경하지 않았다.

## 브랜치와 검증

| Story | 큰 항목 | 브랜치 | 커밋 | 검증 |
|---|---|---|---|---|
| [S15P21A205-112](https://ssafy.atlassian.net/browse/S15P21A205-112) | 경로 탐색 상한 회귀 테스트 | `fix/S15P21A205-112-bounded-route-search` | `79ef8c1` | 12개 테스트 통과 |
| [S15P21A205-247](https://ssafy.atlassian.net/browse/S15P21A205-247) | 관제 세션과 카메라 차량 상태 | `feat/S15P21A205-247-monitoring-vehicle-state` | `f14729b` | 통신 108개, 판단 219개, 카메라 1개 통과 |
| [S15P21A205-150](https://ssafy.atlassian.net/browse/S15P21A205-150) | 차량별 속도와 점수 표시 | `fix/S15P21A205-150-camera-target-values` | `d886334` | 화면 테스트 7개, 타입 검사 및 빌드 통과 |
| [S15P21A205-75](https://ssafy.atlassian.net/browse/S15P21A205-75) | 현행 TCN 계약 문서 | `docs/S15P21A205-75-active-tcn-contract` | `644c6b7` | TCN 테스트 13개 통과 |
| [S15P21A205-182](https://ssafy.atlassian.net/browse/S15P21A205-182) | 센서 공통 수집 구간 기준 | `docs/S15P21A205-182-collection-duration` | `2a48834` | 문서 두 기준의 15초 일치 확인 |
| [S15P21A205-248](https://ssafy.atlassian.net/browse/S15P21A205-248) | 작업 기록과 분류 | `docs/S15P21A205-248-local-change-audit` | 본 문서 커밋 | 파일별 분류 및 원본 해시 확인 |

모든 브랜치는 위 develop에서 각각 분기했다. 247의 서버 송신 코드와 150의 화면 코드는 함께 통합해야 전체 동작을 기대할 수 있다. 점수는 룰 기반 위험도이며 학습 모델의 검증된 이상주행 확률이 아니다. 실제 MORAI 다중 차량의 속도·위험도 매칭과 운영 화면 E2E는 이 커밋 작업에서 검증하지 않았다.

## 그대로 보존한 변경

- 117개 경로의 로컬 내용은 develop 과거 이력에 존재한다. 오래된 backend 스키마, 화면, 시나리오 코드로 되돌아가는 변경은 재커밋하지 않았다.
- 로컬 LiDAR 연계와 camera_wait 변경에는 기존 개선 제거가 섞여 있다. 210/222 관련 실험으로 분류하고 안전한 재적용 및 재생 검증 전까지 원본에 보존한다.
- publish_clocks 테스트는 최신 develop에 없는 콜백을 전제로 한다. 호환되지 않는 테스트만 추가하지 않았다.
- 생성된 Git LFS hooks, Ultralytics 설정, 임시 실행 스크립트, 빈 파일과 줄바꿈 차이는 기능 커밋에서 제외했다.
- 이미 존재하던 로컬 커밋 d5373fe, 62770f5, e5917df, ab70eed, 4196b1c는 해당 기존 브랜치에 보존했다. 이들 전체 병합은 하지 않았다.
- 원본 미커밋 목록은 이번 분리 뒤에도 남는다. 원본과 분리 브랜치를 혼동하여 전체 staging하지 않는다.

## 원본 경로별 처리

| 경로 | 처리 |
|---|---|
| `ai/README.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/configs/anomaly/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/configs/fusion_mapping/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/configs/fusion_mapping/motion_heading.json` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/configs/fusion_mapping/track_reassociation.json` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/configs/pipelines/README.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/contracts/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/contracts/v1/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/contracts/v1/examples/preprocessed_observations.jsonl` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/contracts/v1/schemas/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/data_catalog/manifests/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/docs/AI_협업_구조_및_ERD_연동_결정.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/docs/MORAI_26R1H3_센서_YOLO_실행_가이드.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/docs/README.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/docs/S04_차량_위치_편향_정합_결과.md` | 문서 끝 빈 줄만 변경: 제외 |
| `ai/docs/S05_3초_가림_재등장_ID_복구_결과.md` | 문서 끝 빈 줄만 변경: 제외 |
| `ai/docs/기법3_TCN_이상주행_데이터셋_구축_가이드_v2.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/docs/기법3_TCN_이상주행_데이터셋_구축_가이드_v3.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/docs/센서_매핑_데이터_수집_계획.md` | Story 182에 해당 변경 적용 (최신 develop 유지) |
| `ai/docs/차량_상태_5Hz_출력.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/feature/FEATURES.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/feature/validation/lidar_sample_data_adapter.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/model_catalog/releases/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/pyproject.toml` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/scripts/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/scripts/evaluate_realtime_fusion.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/scripts/export_scenario_input.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/scripts/validate_lidar_association.py` | 기존/실험 변경 원본 보존, 최신 구현과 호환 검증 필요 |
| `ai/scripts/validate_multi_vehicle_run.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/scripts/validate_vehicle_state.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/anomaly/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/anomaly/__init__.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/contracts/preprocessing.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/evaluation/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/evaluation/__init__.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/fusion_mapping/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/fusion_mapping/__init__.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/fusion_mapping/lidar_association.py` | 기존/실험 변경 원본 보존, 최신 구현과 호환 검증 필요 |
| `ai/src/eagleeye_ai/fusion_mapping/motion_heading.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/fusion_mapping/realtime.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/fusion_mapping/time_sync.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/src/eagleeye_ai/fusion_mapping/track_reassociation.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/contracts/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/anomaly/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/anomaly/test_tcn.py` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ai/tests/unit/contracts/test_preprocessing.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/evaluation/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/evaluation/test_evaluate_realtime_fusion.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/evaluation/test_export_scenario_input.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/evaluation/test_validate_multi_vehicle_run.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/fusion_mapping/test_lidar_association.py` | 기존/실험 변경 원본 보존, 최신 구현과 호환 검증 필요 |
| `ai/tests/unit/fusion_mapping/test_motion_heading.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/fusion_mapping/test_realtime.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/fusion_mapping/test_time_sync.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ai/tests/unit/fusion_mapping/test_track_reassociation.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/db/init/01_schema.sql` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/db/init/02_seed_dev.sql` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/db/production/02_reference.sql` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/prisma/schema.prisma` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/src/routes/patrolRoutes.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/src/routes/patrolSessions.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/src/services/patrolSessions.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/src/services/vehicleCommands.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/tests/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/tests/patrolSessions.test.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/tests/realtime.test.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `backend/tests/run-session-tests.cjs` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `docs/관리페이지-사용법.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `docs/서버2대-시뮬제어-분리.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/UI_UX_README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/package.json` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/__tests__/patrol-history.spec.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/__tests__/patrol-monitoring.spec.ts` | Story 150에 해당 변경 적용 (최신 develop 유지) |
| `frontend/src/__tests__/patrol-setup.spec.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/__tests__/workspace.spec.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/components/AnomalyAlertModal.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/components/AppHeader.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/components/MGeoMapCanvas.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/router/index.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/services/patrol.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/types/patrol.ts` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/views/FeaturePlaceholderView.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/views/LoginView.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/views/PatrolHistoryView.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/views/PatrolMonitoringView.vue` | Story 150에 해당 변경 적용 (최신 develop 유지) |
| `frontend/src/views/PatrolSetupView.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `frontend/src/views/WorkspaceView.vue` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_bringup/launch/perception.launch.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_bringup/scripts/bringup.sh` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_comm/README.md` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/eagleeye_comm/channel.py` | 최신 develop의 재접속 구현 유지, 구버전 패치 제외 |
| `ros2/eagleeye_comm/eagleeye_comm/comm_node.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/test/test_channel.py` | 최신 develop의 재접속 구현 유지, 구버전 패치 제외 |
| `ros2/eagleeye_common/eagleeye_common/dds_env.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_common/eagleeye_common/route.py` | 최신 develop에 탐색 상한 이미 구현됨; Story 112 테스트만 추가 |
| `ros2/eagleeye_common/test/test_route_plan.py` | Story 112에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_decision/config/decision.yaml` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_decision/eagleeye_decision/decision_node.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_decision/eagleeye_decision/target.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_msgs/msg/TrackedObject.msg` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_perception/config/camera_lidar_fusion.json` | 기존/실험 변경 원본 보존, 최신 구현과 호환 검증 필요 |
| `ros2/eagleeye_perception/eagleeye_perception/camera_lidar_fusion_node.py` | 기존/실험 변경 원본 보존, 최신 구현과 호환 검증 필요 |
| `ros2/eagleeye_perception/launch/perception.launch.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_perception/setup.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_scenario/README.md` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/docs/RUN_ARTIFACT.md` | Story 75에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/__init__.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/driver.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/obstacles.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/mgeo/graph.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/mgeo/render.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/mgeo/shapes.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/runtime/app.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/runtime/config.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/runtime/factors.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/runtime/kinds.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/runtime/patrol.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/runtime/recorder.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/runtime/runner.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/suspect_driver_node.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/web/server.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/web/static/app.js` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/web/static/index.html` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/test/test_ad_driver.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/test/test_avoidance.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/test/test_batch.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/test/test_config.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/test/test_lane_run.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/test/test_runtime.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/test/test_shapes.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/reference/morai_standard/morai_standard/autonomous_driving/autonomous_driving.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/reference/morai_standard/morai_standard/autonomous_driving/config/config.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `tools/morai-fusion-tester/morai_fusion_tool.py` | 기존/실험 변경 원본 보존, 최신 구현과 호환 검증 필요 |
| `.githooks/post-checkout` | 로컬 생성/임시 파일: 제외 |
| `.githooks/post-commit` | 로컬 생성/임시 파일: 제외 |
| `.githooks/post-merge` | 로컬 생성/임시 파일: 제외 |
| `.githooks/pre-push` | 로컬 생성/임시 파일: 제외 |
| `=30.3,` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `Ultralytics/settings.json` | 로컬 생성/임시 파일: 제외 |
| `docs/reports/2026-09-26-folder-consolidation.md` | Story 248에 해당 변경 적용 (최신 develop 유지) |
| `docs/reports/2026-09-26-project-status.md` | Story 248에 해당 변경 적용 (최신 develop 유지) |
| `docs/reports/monitoring-camera-target-values.md` | Story 248에 해당 변경 적용 (최신 develop 유지) |
| `frontend/img/logo.png` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/.codex_tmp/s09_live_1car.sh` | 로컬 생성/임시 파일: 제외 |
| `ros2/.codex_tmp/s09_run.sh` | 로컬 생성/임시 파일: 제외 |
| `ros2/.codex_tmp/s09_test.sh` | 로컬 생성/임시 파일: 제외 |
| `ros2/.codex_tmp/s09_verify.sh` | 로컬 생성/임시 파일: 제외 |
| `ros2/eagleeye_comm/eagleeye_comm/camera_targets.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/eagleeye_comm/monitoring_patrol.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/eagleeye_comm/risk_matching.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/test/test_camera_targets.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/test/test_monitoring_node.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/test/test_monitoring_patrol.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_comm/test/test_risk_matching.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_decision/scripts/run_risk_monitor.sh` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_perception/eagleeye_perception/camera_tracks_node.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_perception/scripts/run_camera_tracks.sh` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_perception/test/test_camera_tracks.py` | Story 247에 해당 변경 적용 (최신 develop 유지) |
| `ros2/eagleeye_perception/test/test_publish_clocks.py` | 기존/실험 변경 원본 보존, 최신 구현과 호환 검증 필요 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/adaptive_cruise_control.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/control_input.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/forward_object_detector.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/lattice_planner.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/object_info.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/path_manager.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/pid.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/point.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/pure_pursuit.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
| `ros2/eagleeye_scenario/eagleeye_scenario/ad/vehicle_state.py` | develop 과거 내용: 원본 보존, 재커밋 제외 |
