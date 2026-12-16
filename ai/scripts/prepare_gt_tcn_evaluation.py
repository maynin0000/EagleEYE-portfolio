"""Convert explicit normal/abnormal MORAI batches to a test-only TCN dataset."""
import argparse
import sys
from pathlib import Path

AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT / "feature"))

from validation.gt_tcn_dataset import PreparationConfig, prepare_evaluation, read_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--batch", required=True, action="append", type=Path,
                        help="Explicit batch directory or batch.json; repeat for each batch")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--include-failed", action="store_true",
                        help="Also convert batch rows marked fail; result remains in manifest/report")
    args = parser.parse_args()
    config = PreparationConfig(**read_json(args.config)) if args.config else PreparationConfig()
    prepare_evaluation(args.batch, args.output, config, args.include_failed)


if __name__ == "__main__":
    main()
