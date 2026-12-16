"""전처리된 센서 관측값에서 모델 입력용 7피처 샘플을 생성합니다."""

import json
import sys
from pathlib import Path


FEATURE_DIR = Path(__file__).parents[1]
sys.path.insert(0, str(FEATURE_DIR))

from runtime.feature_sample_calculator import FeatureSampleCalculator


INPUT_PATH = FEATURE_DIR / "sample_data" / "preprocessed" / "sensor_observations.jsonl"
MAP_PATH = FEATURE_DIR / "sample_data" / "context" / "mgeo" / "link_set.json"
OUTPUT_PATH = FEATURE_DIR / "output" / "feature_samples" / "feature_samples_10.jsonl"
SAMPLE_COUNT = 10


def load_json(path):
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)


def generate_samples(sample_count=SAMPLE_COUNT):
    calculator = FeatureSampleCalculator(load_json(MAP_PATH))
    samples = []

    with open(INPUT_PATH, "r", encoding="utf-8") as file:
        for line in file:
            observation = json.loads(line)
            sample = calculator.calculate(observation)
            if sample["valid"]:
                samples.append(sample)
            if len(samples) == sample_count:
                break

    if len(samples) < sample_count:
        raise RuntimeError(
            f"유효한 피처 샘플이 부족합니다: {len(samples)}/{sample_count}"
        )
    return samples


def save_jsonl(path, samples):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as file:
        for sample in samples:
            file.write(json.dumps(sample, ensure_ascii=False) + "\n")


def main():
    samples = generate_samples()
    save_jsonl(OUTPUT_PATH, samples)
    print(f"피처 샘플 {len(samples)}개 저장: {OUTPUT_PATH}")


if __name__ == "__main__":
    main()
