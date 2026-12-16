# AI 테스트

기존 루트 test_morai_*.py는 tools의 패킷·경로·CLI 회귀 테스트이므로 유지한다.

- [unit](unit/README.md): 새 모듈별 단위 테스트
- [contracts](contracts/README.md): 생산자·소비자 형식 호환성
- [integration](integration/README.md): 작은 재생 데이터로 단계 연결
- [fixtures](fixtures/README.md): 공유 synthetic 입력

저장소 루트에서 전체 테스트 실행:

```powershell
.\.venv\Scripts\python.exe -m pytest ai/tests
```

모듈 테스트는 해당 `unit/<module>/`에 두고 실제 데이터·네트워크 없이 재현 가능하게 작성한다. 샘플 전체 구간 검증은 `ai/scripts/`의 CLI로 실행하며 생성되는 영상·CSV·JSON은 Git에서 제외되는 `ai/runs/`에 저장한다.
