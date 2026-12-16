# detection 단위 테스트

[detection 모듈](../../../src/eagleeye_ai/detection/README.md)의 계산과 실패 처리를 검증한다. 실제 MORAI·네트워크·대용량 데이터 없이 작은 입력으로 실행한다.

정상 입력뿐 아니라 결측·단위·시각 경계 등 해당 모듈의 실제 오류 가능성을 검증한다.

- `test_ultralytics_tracker.py`: YOLO·BoT-SORT 결과의 `DetectionFrame` 변환, 활성 트랙의 smoothed ReID 벡터 전달과 빈 검출 처리를 검증한다.
- `test_frame_buffer.py`: timestamp 순서, 최근접 프레임 선택, 허용 시간 초과 사유, 빈 버퍼와 용량 제한을 검증한다.

```powershell
.\.venv\Scripts\python.exe -m pytest ai/tests/unit/detection
```
