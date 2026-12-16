"""Convert preprocessed sensor observations to a grouped 5 Hz TCN dataset."""
import sys
from pathlib import Path

AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT / "feature"))
from validation.sensor_tcn_dataset import main

if __name__ == "__main__":
    main()
