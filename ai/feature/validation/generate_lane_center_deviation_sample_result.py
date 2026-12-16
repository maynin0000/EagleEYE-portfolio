"""개발용 센서 전처리 데이터의 차선 중심 편차를 계산합니다."""

import json
import sys
from pathlib import Path

FEATURE_DIR = Path(__file__).parents[1]
sys.path.insert(0, str(FEATURE_DIR))

from runtime.lane_center_deviation_calculator import LaneCenterDeviationCalculator

INPUT_PATH = FEATURE_DIR / "sample_data" / "preprocessed" / "sensor_observations.jsonl"
MAP_PATH = FEATURE_DIR / "sample_data" / "context" / "mgeo" / "link_set.json"
OUTPUT_PATH = FEATURE_DIR / "output" / "lane_center_deviation_feature" / "sensor_lane_center_deviation.jsonl"


def load_json(path):
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)


def load_jsonl(path):
    with open(path, "r", encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def save_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as file:
        for row in rows:
            file.write(json.dumps(row, ensure_ascii=False) + "\n")


def main():
    calculator = LaneCenterDeviationCalculator(load_json(MAP_PATH))
    results = [calculator.calculate(row) for row in load_jsonl(INPUT_PATH)]
    save_jsonl(OUTPUT_PATH, results)

    valid_count = sum(result["valid"] for result in results)
    print(f"전체 관측값: {len(results)}개")
    print(f"유효 계산값: {valid_count}개")
    print(f"저장: {OUTPUT_PATH}")


if __name__ == "__main__":
    main()
