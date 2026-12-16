# EagleEYE Postman 검증

이 폴더는 프론트엔드 없이 관제 백엔드 REST API를 직접 실행하고 확인하기 위한 도구다.

## 준비

1. Docker Desktop을 실행한다.
2. `backend`에서 `docker compose up -d --build`를 실행한다.
3. Postman에서 다음 두 파일을 Import한다.
   - `EagleEYE_Backend.postman_collection.json`
   - `Local.postman_environment.json`
4. 오른쪽 위 Environment에서 `EagleEYE Local`을 선택한다.
5. Environment의 `password` Current value에 로컬 개발 계정 비밀번호를 입력한다.

비밀번호, JWT, 운영 서버 주소, 내부 토큰은 파일에 적어 커밋하지 않는다. JWT는 로그인 요청을 실행하면 Collection 변수에만 자동 저장된다.

## 버튼으로 하나씩 확인

Collection의 폴더를 번호 순서대로 열고 요청의 `Send`를 누른다. 아래쪽 Test Results가 초록색이면 성공이다.

```text
서버·DB 확인
  → 로그인
  → 차량·루트 선택
  → Mock 차량 연결
  → 순찰 시작과 명령 완료
  → 확정 사건 생성·조회·철회
  → 복귀 명령 완료
  → 순찰 종료와 연결 해제
```

로그인이 `401`이면 `password`를 확인한다. Mock API가 `404`이면 `.env`에서 개발 API가 켜졌는지 확인한다. 운영 환경에서는 Mock API가 항상 `404`인 것이 정상이다.

## Collection Runner로 한 번에 확인

1. Collection 이름 옆 `...`를 누른다.
2. `Run collection`을 누른다.
3. `01`부터 `06` 폴더만 선택한다.
4. 실행 순서를 바꾸지 않고 `Run EagleEYE Backend`를 누른다.

`07 내부 API 예시`는 실제 AI·로직 서버 연동 확인용이므로 전체 실행에서 제외한다. 필요한 경우 `internal_token`과 `command_id`를 직접 입력하고 요청 하나만 실행한다.

## 실행할 때 주의

- 같은 차량에 이미 활성 세션이 있으면 순찰 시작이 `409`로 실패한다. 기존 세션을 종료한 뒤 다시 실행한다.
- 중간 요청부터 실행하면 앞 단계에서 저장되는 ID가 없어서 실패할 수 있다.
- Runner가 도중에 실패했다면 `06 순찰 종료` 요청들로 상태를 정리하거나 Docker 개발 DB를 확인한다.
- 이 Collection은 사람이 눈으로 확인하는 보조 도구다. `node tests/run-session-tests.cjs` 자동 통합 테스트도 함께 통과해야 한다.
