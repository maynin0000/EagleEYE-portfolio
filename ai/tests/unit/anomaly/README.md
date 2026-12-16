# anomaly 단위 테스트

[anomaly 모듈](../../../src/eagleeye_ai/anomaly/README.md)의 계산과 실패 처리를 검증한다. 실제 MORAI·네트워크·대용량 데이터 없이 작은 입력으로 실행한다.

`test_tcn.py`는 모델 shape/gradient, Encoder causality, 보조 손실,
곡률의 복원 대상 제외, 잘못된 입력, 작은 데이터 학습, run 분할 누출,
결측/시간 단절, checkpoint/scaler 재로딩을 검증한다.

저장소 루트에서:

```powershell
.\.venv\Scripts\python.exe -m pytest -c ai/pyproject.toml ai/tests/unit/anomaly -q
```
