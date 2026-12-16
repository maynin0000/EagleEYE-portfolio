"""Train, calibrate and infer using a self-contained, versioned checkpoint."""
import copy
import hashlib
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import DataLoader, TensorDataset

from .data import Standardizer, load_manifest
from .model import BEHAVIORS, FEATURES, UNITS, ModelConfig, TCNAutoencoder, config_dict, training_loss


def resolve_device(name):
    if name == "auto":
        name = "cuda" if torch.cuda.is_available() else "cpu"
    device = torch.device(name)
    if device.type == "cuda" and not torch.cuda.is_available():
        raise ValueError("CUDA is unavailable in this PyTorch environment; use cpu or install CUDA PyTorch")
    return device


def feature_errors(reconstruction, target):
    return (reconstruction - target[:, :, :6]).square().mean(dim=1)


def infer_batches(model, x, device, batch_size=128):
    model.eval()
    reconstructions, logits = [], []
    with torch.inference_mode():
        for start in range(0, len(x), batch_size):
            rec, cls = model(torch.as_tensor(x[start:start + batch_size], device=device))
            reconstructions.append(rec.cpu())
            logits.append(cls.cpu())
    return torch.cat(reconstructions), torch.cat(logits)


def train(manifest_path, output_dir, config, device_name="auto", version="tcn-reconstruction-experiment"):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    checkpoint_path = output_dir / "model.pt"
    if checkpoint_path.exists():
        raise ValueError("Output already contains model.pt; use a new experiment directory/version")
    required = ("epochs", "batch_size", "patience", "threads")
    if any(type(config[k]) is not int or config[k] < 1 for k in required):
        raise ValueError("epochs, batch_size, patience and threads must be positive integers")
    if not 0 < config["quantile"] < 1 or config["learning_rate"] <= 0 or config["behavior_weight"] < 0:
        raise ValueError("Invalid training hyperparameters")
    if not version.strip():
        raise ValueError("model version must not be empty")
    torch.set_num_threads(config["threads"])
    torch.manual_seed(config["seed"])
    np.random.seed(config["seed"])
    device = resolve_device(device_name)
    splits, frames, data_stats = load_manifest(manifest_path)
    source_domain = json.loads(Path(manifest_path).read_text(encoding="utf-8-sig")).get("source_domain", "unspecified")
    if len(splits["train"]["x"]) == 0 or len(splits["validation"]["x"]) == 0:
        raise ValueError("Need nonempty normal train and validation windows in separate run groups")
    scaler = Standardizer.fit(frames)
    train_x = scaler.transform(splits["train"]["x"])
    val_x = scaler.transform(splits["validation"]["x"])
    labels = splits["train"]["labels"]
    behavior_trained = bool((labels >= 0).any() and config["behavior_weight"] > 0)
    model = TCNAutoencoder(ModelConfig(**config["model"])).to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=config["learning_rate"], weight_decay=1e-4)
    loader = DataLoader(TensorDataset(torch.from_numpy(train_x), torch.from_numpy(labels)),
                        batch_size=config["batch_size"], shuffle=True,
                        generator=torch.Generator().manual_seed(config["seed"]))
    best, best_state, history, stale = float("inf"), None, [], 0
    for epoch in range(config["epochs"]):
        model.train()
        total = 0.0
        for batch, behavior in loader:
            batch, behavior = batch.to(device), behavior.to(device)
            optimizer.zero_grad(set_to_none=True)
            rec, logits = model(batch)
            loss, _ = training_loss(rec, logits, batch, behavior, config["behavior_weight"])
            if not torch.isfinite(loss):
                raise ValueError("Nonfinite training loss")
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            optimizer.step()
            total += loss.item() * len(batch)
        rec, _ = infer_batches(model, val_x, device, config["batch_size"])
        validation = torch.nn.functional.huber_loss(rec, torch.from_numpy(val_x[:, :, :6])).item()
        history.append({"epoch": epoch + 1, "train_loss": total / len(train_x), "validation_reconstruction_loss": validation})
        if epoch == 0 or (epoch + 1) % 10 == 0:
            print(f"epoch {epoch + 1}: train={total / len(train_x):.6f}, validation={validation:.6f}", flush=True)
        if validation < best:
            best, best_state, stale = validation, copy.deepcopy(model.state_dict()), 0
        else:
            stale += 1
        if stale >= config["patience"]:
            break
    model.load_state_dict(best_state)
    rec, _ = infer_batches(model, val_x, device, config["batch_size"])
    errors = feature_errors(rec, torch.from_numpy(val_x)).numpy()
    # Equal standardized-channel weights; score is NOT a probability of intoxication.
    threshold = max(float(np.quantile(errors.mean(1), config["quantile"])), 1e-8)
    artifact = {
        "format_version": 1, "model_version": version, "model_config": config_dict(model),
        "source_domain": source_domain,
        "state_dict": {k: v.detach().cpu() for k, v in model.state_dict().items()},
        "feature_order": list(FEATURES), "units": list(UNITS), "sample_hz": 5,
        "scaler": scaler.to_dict(), "threshold": threshold,
        "behavior_trained": behavior_trained,
        "behavior_classes_seen": sorted(set(int(v) for v in labels if v >= 0)),
        "calibration_quantile": config["quantile"],
    }
    torch.save(artifact, checkpoint_path)
    report = {
        "model_version": version, "device": str(device), "torch_version": str(torch.__version__),
        "source_domain": source_domain,
        "config": config, "parameters": sum(p.numel() for p in model.parameters()),
        "encoder_receptive_field": model.config.receptive_field,
        "split_windows": {k: len(v["x"]) for k, v in splits.items()},
        "data_stats": data_stats, "history": history, "threshold": threshold,
        "calibration_is_in_sample": True,
        "checkpoint_sha256": hashlib.sha256(checkpoint_path.read_bytes()).hexdigest(),
        "manifest_sha256": hashlib.sha256(Path(manifest_path).read_bytes()).hexdigest(),
        "validation_mean_baseline_mse": float(np.square(val_x[:, :, :6]).mean()),
        "validation_model_mse": float(errors.mean()),
    }
    if len(splits["test"]["x"]):
        prediction = Predictor(checkpoint_path, device_name)
        scores = prediction.predict(splits["test"]["x"], FEATURES)["raw_error"]
        truth = ~splits["test"]["normal"]
        detected = np.asarray(scores) > threshold
        tp, fp = int((detected & truth).sum()), int((detected & ~truth).sum())
        fn, tn = int((~detected & truth).sum()), int((~detected & ~truth).sum())
        precision = tp / (tp + fp) if tp + fp else None
        recall = tp / (tp + fn) if tp + fn else None
        report["test_window_metrics"] = {
            "tp": tp, "fp": fp, "fn": fn, "tn": tn, "precision": precision, "recall": recall,
            "f1": 2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else None,
            "normal_false_positive_rate": fp / (fp + tn) if fp + tn else None,
            "note": "Whole-run labels; not event-level metrics or detection delay",
        }
    report_path = output_dir / "metrics.json"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    return report


class Predictor:
    def __init__(self, checkpoint, device_name="auto"):
        self.device = resolve_device(device_name)
        payload = torch.load(checkpoint, map_location="cpu", weights_only=True)
        if payload["format_version"] != 1 or payload["feature_order"] != list(FEATURES) or payload["units"] != list(UNITS) or payload["sample_hz"] != 5:
            raise ValueError("Unsupported checkpoint contract")
        self.threshold = float(payload["threshold"])
        if not np.isfinite(self.threshold) or self.threshold <= 0:
            raise ValueError("Invalid calibration threshold")
        self.scaler = Standardizer(**payload["scaler"])
        self.model = TCNAutoencoder(ModelConfig(**payload["model_config"])).to(self.device)
        self.model.load_state_dict(payload["state_dict"])
        self.model.eval()
        self.version = payload["model_version"]
        self.source_domain = payload.get("source_domain", "unspecified")
        self.behavior_trained = payload["behavior_trained"]
        self.behavior_classes_seen = payload["behavior_classes_seen"]

    def predict(self, windows, feature_order):
        if list(feature_order) != list(FEATURES):
            raise ValueError("Feature order mismatch")
        x = self.scaler.transform(windows)
        rec, logits = infer_batches(self.model, x, self.device)
        errors = feature_errors(rec, torch.from_numpy(x)).numpy()
        raw = errors.mean(1)
        return {
            "model_version": self.version,
            "source_domain": self.source_domain,
            "reconstruction": (rec.numpy() * self.scaler.scale[:6] + self.scaler.mean[:6]).tolist(),
            "reconstruction_features": list(FEATURES[:6]),
            "feature_mse_standardized": errors.tolist(), "raw_error": raw.tolist(),
            "threshold": self.threshold, "above_threshold": (raw > self.threshold).tolist(),
            "anomaly_score": (raw / (raw + self.threshold)).tolist(),
            "score_semantics": "error/(error+threshold); 0.5 is threshold, not a probability",
            "behavior_probabilities": logits.softmax(-1).tolist() if self.behavior_trained else None,
            "behavior_classes": list(BEHAVIORS), "behavior_classes_seen": self.behavior_classes_seen,
        }

    def benchmark(self, windows, feature_order, repeats=30):
        """Includes normalization, transfers, forward, errors and Python output."""
        if repeats < 1:
            raise ValueError("repeats must be positive")
        for _ in range(3):
            self.predict(windows, feature_order)
        durations = []
        for _ in range(repeats):
            start = time.perf_counter()
            self.predict(windows, feature_order)
            durations.append((time.perf_counter() - start) * 1000)
        return {"device": str(self.device), "threads": torch.get_num_threads(), "batch_size": len(windows),
                "repeats": repeats, "median_ms": float(np.median(durations)), "p95_ms": float(np.quantile(durations, .95))}
