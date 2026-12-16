import json

import numpy as np
import pytest
import torch

from eagleeye_ai.anomaly import FEATURES, ModelConfig, Predictor, Standardizer, TCNAutoencoder, load_manifest, train, training_loss
from eagleeye_ai.anomaly.cli import make_demo
from eagleeye_ai.anomaly.evaluation import aggregate_predictions


@pytest.fixture(autouse=True)
def seed():
    torch.set_num_threads(1)
    torch.manual_seed(12)


def test_shapes_gradients_and_missing_labels():
    model = TCNAutoencoder()
    x = torch.randn(3, 25, 7)
    rec, logits = model(x)
    assert rec.shape == (3, 25, 6) and logits.shape == (3, 5)
    loss, reconstruction = training_loss(rec, logits, x, torch.full((3,), -1))
    assert loss == reconstruction
    loss.backward()
    assert model.encoder[0].layers[0].conv.weight.grad.abs().sum() > 0
    assert torch.isfinite(loss)


def test_encoder_causality():
    model = TCNAutoencoder().eval()
    x = torch.randn(2, 7, 25)
    changed = x.clone()
    changed[:, :, 13:] += 100
    with torch.no_grad():
        torch.testing.assert_close(model.encoder(x)[:, :, :13], model.encoder(changed)[:, :, :13])


def test_auxiliary_head_and_curvature_not_target():
    model = TCNAutoencoder()
    x = torch.randn(2, 25, 7)
    rec, logits = model(x)
    loss, _ = training_loss(rec, logits, x, torch.tensor([0, 4]))
    loss.backward()
    assert model.behavior_head.weight.grad.abs().sum() > 0
    y = x.clone()
    y[:, :, 6] += 100
    _, a = training_loss(rec, logits, x, torch.tensor([-1, -1]))
    _, b = training_loss(rec, logits, y, torch.tensor([-1, -1]))
    assert a == b


@pytest.mark.parametrize("x", [torch.zeros(2, 26, 7), torch.zeros(2, 25, 8),
                               torch.full((2, 25, 7), float('nan')), torch.zeros(0, 25, 7)])
def test_reject_bad_inputs(x):
    with pytest.raises(ValueError):
        TCNAutoencoder()(x)


def test_small_model_learns():
    model = TCNAutoencoder(ModelConfig(dropout=0))
    x = torch.ones(8, 25, 7) * .3
    optimizer = torch.optim.Adam(model.parameters(), lr=.01)
    losses = []
    for _ in range(30):
        optimizer.zero_grad()
        rec, logits = model(x)
        loss, _ = training_loss(rec, logits, x, torch.full((8,), -1))
        loss.backward()
        optimizer.step()
        losses.append(loss.item())
    assert losses[-1] < losses[0] * .2


def test_run_leakage_rejected(tmp_path):
    path = make_demo(tmp_path / "demo")
    manifest = json.loads(path.read_text())
    manifest["runs"][6]["group_id"] = manifest["runs"][0]["group_id"]
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="leaks"):
        load_manifest(path)


def test_gap_invalid_and_feature_adapter(tmp_path):
    path = make_demo(tmp_path / "demo")
    before, _, _ = load_manifest(path)
    raw = path.parent / "demo-0.jsonl"
    rows = [json.loads(line) for line in raw.read_text().splitlines()]
    for row in rows:
        row["feature_names"] = list(FEATURES)
        row["valid_mask"] = [True] * 7
        row["valid"] = True
    rows[40]["valid"] = False
    rows[40]["features"]["d"] = None
    for row in rows[100:]:
        row["timestamp_ns"] += 200_000_000
    raw.write_text("\n".join(json.dumps(row) for row in rows))
    after, _, stats = load_manifest(path)
    assert len(after["train"]["x"]) < len(before["train"]["x"])
    assert stats["demo-0"]["rejected_frames"] == 1
    assert np.isfinite(after["train"]["x"]).all()


def test_train_checkpoint_and_scaler_roundtrip(tmp_path):
    path = make_demo(tmp_path / "demo")
    config = {"model": {}, "epochs": 2, "batch_size": 64, "patience": 2,
              "threads": 1, "seed": 42, "learning_rate": .001, "behavior_weight": .2, "quantile": .99}
    report = train(path, tmp_path / "run", config, "cpu", "unit-test")
    splits, frames, _ = load_manifest(path)
    p = Predictor(tmp_path / "run/model.pt", "cpu")
    np.testing.assert_allclose(p.scaler.mean, Standardizer.fit(frames).mean)
    a = p.predict(splits["test"]["x"][:2], FEATURES)
    b = Predictor(tmp_path / "run/model.pt", "cpu").predict(splits["test"]["x"][:2], FEATURES)
    assert a == b
    assert a["behavior_probabilities"] is None
    assert report["split_windows"]["train"] > 0
    with pytest.raises(ValueError, match="order"):
        p.predict(splits["test"]["x"][:2], FEATURES[::-1])
    with pytest.raises(ValueError, match="already"):
        train(path, tmp_path / "run", config)


def test_duplicate_content_and_abnormal_train_rejected(tmp_path):
    path = make_demo(tmp_path / "demo")
    manifest = json.loads(path.read_text())
    manifest["runs"][6]["path"] = manifest["runs"][0]["path"]
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="leaks"):
        load_manifest(path)
    manifest["runs"][0]["normal"] = False
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="normal-only"):
        load_manifest(path)


def test_mixed_prediction_summary_counts_false_alarms_and_detections(tmp_path):
    manifest_path = make_demo(tmp_path / "demo")
    manifest = json.loads(manifest_path.read_text())
    # Keep two test runs and make their labels explicit normal/abnormal.
    manifest["runs"] = [r for r in manifest["runs"] if r["split"] == "test"][:2]
    manifest["runs"][0]["normal"] = True
    manifest["runs"][1]["normal"] = False
    manifest["runs"][0]["disturbance"] = "NONE"
    manifest["runs"][1]["disturbance"] = "SWERVE"
    manifest_path.write_text(json.dumps(manifest))
    test = load_manifest(manifest_path)[0]["test"]
    count = len(test["x"])
    flags = np.zeros(count, dtype=bool)
    first_abnormal = int(np.flatnonzero(~test["normal"])[0])
    flags[0] = True  # one normal false alarm
    flags[first_abnormal] = True  # one abnormal detection
    predictions = {"model_version": "unit", "source_domain": "gt", "threshold": 1.0,
                   "run_ids": test["run_ids"], "anomaly_score": np.where(flags, .75, .25).tolist(),
                   "raw_error": np.where(flags, 2.0, .5).tolist(),
                   "above_threshold": flags.tolist(),
                   "feature_mse_standardized": np.ones((count, 6)).tolist()}
    predictions_path = tmp_path / "predictions.json"
    predictions_path.write_text(json.dumps(predictions))
    summary, runs, windows = aggregate_predictions(manifest_path, predictions_path)
    assert summary["confusion_matrix"]["false_alarm"] == 1
    assert summary["confusion_matrix"]["detected_abnormal"] == 1
    assert summary["run_metrics"]["abnormal_runs_detected"] == 1
    assert len(windows) == count and len(runs) == 2
