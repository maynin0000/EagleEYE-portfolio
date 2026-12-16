"""Normal-only holdout evaluation; never tunes thresholds on test results."""
import json
import csv
from collections import defaultdict, deque
from pathlib import Path

import numpy as np

from .data import load_manifest
from .model import FEATURES
from .runtime import Predictor


def _divide(numerator, denominator):
    return numerator / denominator if denominator else None


def aggregate_predictions(manifest_path, predictions_path):
    """Join frozen inference output to test labels and calculate mixed GT metrics."""
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8-sig"))
    prediction = json.loads(Path(predictions_path).read_text(encoding="utf-8-sig"))
    splits, _, _ = load_manifest(manifest_path)
    test = splits["test"]
    run_ids = list(prediction.get("run_ids", []))
    if run_ids != test["run_ids"]:
        raise ValueError("Prediction run order/count differs from the manifest test windows")
    count = len(run_ids)
    score = np.asarray(prediction.get("anomaly_score", []), dtype=float)
    raw = np.asarray(prediction.get("raw_error", []), dtype=float)
    flags = np.asarray(prediction.get("above_threshold", []), dtype=bool)
    errors = np.asarray(prediction.get("feature_mse_standardized", []), dtype=float)
    if score.shape != (count,) or raw.shape != (count,) or flags.shape != (count,) or errors.shape != (count, 6):
        raise ValueError("Prediction arrays do not match test windows or six reconstructed features")
    if not (np.isfinite(score).all() and np.isfinite(raw).all() and np.isfinite(errors).all()):
        raise ValueError("Prediction contains NaN or infinite values")
    labels = np.asarray(test["normal"], dtype=bool)
    if labels.all() or (~labels).all():
        raise ValueError("Mixed validation requires both normal and abnormal test windows")
    metadata = {r["id"]: r for r in manifest["runs"]}
    if set(run_ids) - set(metadata):
        raise ValueError("Prediction references a run absent from manifest")

    normal, abnormal = labels, ~labels
    tn, fp = int((~flags & normal).sum()), int((flags & normal).sum())
    tp, fn = int((flags & abnormal).sum()), int((~flags & abnormal).sum())
    window_rows = []
    for index, run_id in enumerate(run_ids):
        meta = metadata[run_id]
        row = {"window_index": index, "run_id": run_id,
               "label": "normal" if labels[index] else "abnormal",
               "disturbance": meta.get("disturbance", "NONE" if labels[index] else "unspecified"),
               "batch_result": meta.get("batch_result", "unspecified"),
               "tracking_id": test["track_ids"][index],
               "window_end_ns": test["window_end_ns"][index],
               "anomaly_score": float(score[index]), "raw_error": float(raw[index]),
               "above_threshold": bool(flags[index])}
        row.update({f"mse_{name}": float(errors[index, feature])
                    for feature, name in enumerate(FEATURES[:6])})
        window_rows.append(row)

    grouped = defaultdict(list)
    for index, run_id in enumerate(run_ids):
        grouped[run_id].append(index)
    run_rows = []
    for run_id, indexes in grouped.items():
        indexes = np.asarray(indexes)
        meta = metadata[run_id]
        row = {"run_id": run_id, "label": "normal" if labels[indexes[0]] else "abnormal",
               "disturbance": meta.get("disturbance", "unspecified"),
               "batch_result": meta.get("batch_result", "unspecified"), "windows": len(indexes),
               "above_threshold_windows": int(flags[indexes].sum()),
               "above_threshold_rate": float(flags[indexes].mean()),
               "any_window_detected": bool(flags[indexes].any()),
               "mean_anomaly_score": float(score[indexes].mean()),
               "max_anomaly_score": float(score[indexes].max()),
               "max_raw_error": float(raw[indexes].max())}
        row.update({f"mean_mse_{name}": float(errors[indexes, feature].mean())
                    for feature, name in enumerate(FEATURES[:6])})
        run_rows.append(row)
    run_rows.sort(key=lambda r: (r["label"], r["run_id"]))

    normal_runs = [r for r in run_rows if r["label"] == "normal"]
    abnormal_runs = [r for r in run_rows if r["label"] == "abnormal"]

    def describe(mask):
        values = score[mask]
        return {"windows": int(mask.sum()), "mean": float(values.mean()),
                "p50": float(np.quantile(values, .5)), "p95": float(np.quantile(values, .95)),
                "max": float(values.max()), "above_threshold": int(flags[mask].sum()),
                "above_threshold_rate": float(flags[mask].mean()),
                "mean_feature_mse": dict(zip(FEATURES[:6], errors[mask].mean(0).tolist()))}

    summary = {"model_version": prediction.get("model_version"),
               "source_domain": prediction.get("source_domain"),
               "threshold_raw_error": float(prediction["threshold"]), "score_threshold": 0.5,
               "test_windows": count, "test_runs": len(run_rows),
               "confusion_matrix": {"true_normal": tn, "false_alarm": fp,
                                    "missed_abnormal": fn, "detected_abnormal": tp},
               "window_metrics": {"normal_false_positive_rate": _divide(fp, fp + tn),
                                  "abnormal_detection_rate": _divide(tp, tp + fn),
                                  "precision": _divide(tp, tp + fp),
                                  "accuracy": _divide(tp + tn, count),
                                  "balanced_accuracy": ((_divide(tp, tp + fn) + _divide(tn, tn + fp)) / 2)},
               "score_summary": {"normal": describe(normal), "abnormal": describe(abnormal)},
               "run_metrics": {"normal_runs": len(normal_runs), "abnormal_runs": len(abnormal_runs),
                               "normal_runs_with_any_alarm": sum(r["any_window_detected"] for r in normal_runs),
                               "abnormal_runs_detected": sum(r["any_window_detected"] for r in abnormal_runs),
                               "normal_run_false_positive_rate": _divide(
                                   sum(r["any_window_detected"] for r in normal_runs), len(normal_runs)),
                               "abnormal_run_detection_rate": _divide(
                                   sum(r["any_window_detected"] for r in abnormal_runs), len(abnormal_runs))},
               "limitations": ["Whole-run normal/abnormal labels; not event-time detection delay",
                               "Overlapping windows are correlated, not independent drives"]}
    return summary, run_rows, window_rows


def write_prediction_report(manifest_path, predictions_path, output_dir):
    summary, run_rows, window_rows = aggregate_predictions(manifest_path, predictions_path)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    for name, rows in (("runs.csv", run_rows), ("windows.csv", window_rows)):
        with (output_dir / name).open("w", encoding="utf-8-sig", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    return summary


def persistent_alarm(flags, timestamps, segments, required=3, span=5):
    """Require 3/5 contiguous one-second evaluations; reset at every segment/gap."""
    return persistence_stats(flags, timestamps, segments, required, span)["alarm_evaluations"] > 0


def persistence_stats(flags, timestamps, segments, required=3, span=5):
    """Count eligible evaluations so short segments are not credited as successes."""
    history = deque(maxlen=span)
    previous = None
    eligible = alarms = 0
    for flag, timestamp, segment in zip(flags, timestamps, segments):
        if previous is not None and (segment != previous[1] or timestamp - previous[0] != 1_000_000_000):
            history.clear()
        history.append(bool(flag))
        if len(history) == span:
            eligible += 1
            alarms += int(sum(history) >= required)
        previous = (timestamp, segment)
    return {"eligible_evaluations": eligible, "alarm_evaluations": alarms}


def evaluate_normal(manifest_path, checkpoint, device="cpu"):
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8-sig"))
    kinds = {r["id"]: r.get("scenario_kind", "unspecified") for r in manifest["runs"]}
    splits, _, _ = load_manifest(manifest_path)
    test = splits["test"]
    if not len(test["x"]) or not test["normal"].all():
        raise ValueError("Normal evaluation requires nonempty normal-only test")
    predictor = Predictor(checkpoint, device)
    result = predictor.predict(test["x"], FEATURES)
    scores = np.asarray(result["raw_error"])
    errors = np.asarray(result["feature_mse_standardized"])
    flags = scores > predictor.threshold
    per_run = defaultdict(list)
    for i, run_id in enumerate(test["run_ids"]):
        per_run[run_id].append(i)
    run_results = []
    for run_id, indexes in per_run.items():
        persistence = persistence_stats(flags[indexes], [test["window_end_ns"][i] for i in indexes],
                                        [test["track_ids"][i] for i in indexes])
        run_results.append({"run_id": run_id, "scenario_kind": kinds[run_id], "windows": len(indexes),
                            "false_positive_windows": int(flags[indexes].sum()),
                            "any_window_alarm": bool(flags[indexes].any()),
                            "persistent_3_of_5_alarm": persistence["alarm_evaluations"] > 0,
                            "persistent_eligible_evaluations": persistence["eligible_evaluations"],
                            "max_error_to_threshold": float(scores[indexes].max() / predictor.threshold)})
    by_kind = {}
    for kind in sorted(set(kinds[r] for r in per_run)):
        subset = [r for r in run_results if r["scenario_kind"] == kind]
        window_count = sum(r["windows"] for r in subset)
        eligible_runs = sum(r["persistent_eligible_evaluations"] > 0 for r in subset)
        by_kind[kind] = {"runs": len(subset), "windows": window_count,
                         "window_false_positive_rate": sum(r["false_positive_windows"] for r in subset) / window_count,
                         "any_window_run_false_positive_rate": sum(r["any_window_alarm"] for r in subset) / len(subset),
                         "persistent_eligible_runs": eligible_runs,
                         "persistent_run_false_positive_rate": sum(r["persistent_3_of_5_alarm"] for r in subset) / eligible_runs if eligible_runs else None}
    eligible_runs = sum(r["persistent_eligible_evaluations"] > 0 for r in run_results)
    return {"model_version": predictor.version, "source_domain": predictor.source_domain,
            "label_caveat": manifest.get("normal_label_policy", "normal labels supplied by manifest"),
            "threshold": predictor.threshold, "test_windows": len(scores), "test_runs": len(per_run),
            "window_false_positive_rate": float(flags.mean()),
            "any_window_run_false_positive_rate": float(np.mean([r["any_window_alarm"] for r in run_results])),
            "persistent_eligible_runs": eligible_runs,
            "persistent_run_false_positive_rate": sum(r["persistent_3_of_5_alarm"] for r in run_results) / eligible_runs if eligible_runs else None,
            "score_quantiles": dict(zip(["p50", "p95", "p99"], np.quantile(scores, [.5, .95, .99]).tolist())),
            "mean_standardized_feature_mse": dict(zip(FEATURES[:6], errors.mean(0).tolist())),
            "by_kind": by_kind, "run_results": run_results,
            "benchmark_batch1": predictor.benchmark(test["x"][:1], FEATURES),
            "benchmark_batch5": predictor.benchmark(test["x"][:5], FEATURES),
            "anomaly_recall": None, "detection_delay": None,
            "note": "No abnormal examples: recall/delay cannot be measured; persistence rule is offline diagnostic only"}
