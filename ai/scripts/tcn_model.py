"""Run TCN training/inference from the repository without installing the package."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from eagleeye_ai.anomaly.cli import main

if __name__ == "__main__":
    main()
