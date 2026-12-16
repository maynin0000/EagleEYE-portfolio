# 순찰 경로 미리보기 API

`GET /api/v1/patrol-routes`는 기존 `route_id`, `route_code`, `route_name`과 함께 다음 필드를 반환한다.

| 필드 | 의미 |
| --- | --- |
| `estimated_duration_minutes` | 예상 소요 시간(분), 미등록 시 `null` |
| `estimated_distance_meters` | 예상 주행 거리(m), 미등록 시 `null` |
| `patrol_areas` | 주요 순찰 구역 목록, 미등록 시 빈 배열 |
| `preview_map_name` | 미리보기 좌표의 MGeo 지도 이름, 미등록 시 `null` |
| `preview_points` | MGeo 로컬 좌표 `[x, y][]`, 미등록 시 `null` |

기존 운영 DB에는 API 배포 **전에** `db/migrations/20260922_patrol_route_preview.sql`을 수동 적용한다. 이 SQL은 컬럼 추가와 ROUTE_A~E 표시값 입력을 함께 수행하며 재실행 가능하다. 새 개발 DB는 `db/init/01_schema.sql`, `02_seed_dev.sql`, `03_route_preview_demo.sql` 순서로 초기화한다. 새 운영 DB는 `db/init/01_schema.sql`과 `db/production/02_reference.sql`을 사용한다. 운영 자동 배포 스크립트는 SQL 파일 변경 시 배포를 중단하므로 마이그레이션과 배포 절차를 함께 조정해야 한다.

현재 A~E의 수치와 지도 선은 UI 확인을 위해 임시로 구성했다. `preview_points`는 상암 MGeo 지도 도로의 일부 구간이며 ROS 실제 주행 경로가 아니다. 특히 B~E의 지명과 지도 좌표는 일치하지 않는다. 실제 경로가 확정되면 길이·시간·구역과 해당 지도에서 추출한 좌표로 교체해야 한다. 프론트는 `preview_map_name`이 현재 지도와 같을 때만 선을 그린다. 로직 서버의 주행 경로 선택에는 계속 `route_code`를 사용한다.
