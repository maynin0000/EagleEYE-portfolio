# Data catalog

Git에 올리지 않는 `ai/datasets/`의 재현 메타데이터만 관리한다.

- `manifests/`: dataset ID, run ID, checksum, MORAI/map/calibration version, scenario, seed, 수집 commit
- `splits/`: run 단위 train/validation/test 배정

독립 주행 회귀 검증은 `manifests/independent-drive-regression-v1.example.json`을 복사해 로컬 manifest로 만든다. 보정에 사용한 run ID를 `calibration_run_ids`에 기록하고, 각 평가 run은 `validation` 또는 `test` split과 적용한 보정 버전을 반드시 남긴다. 입력 경로는 `ai/datasets/` 기준 상대 경로만 허용한다.

절대 로컬 경로, 원시 센서 파일, 이미지, 영상, rosbag, Feature 배열은 커밋하지 않는다.
