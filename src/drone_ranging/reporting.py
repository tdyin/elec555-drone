"""Availability includes every frame. Error metrics include valid reference pairs only."""
from __future__ import annotations

from collections import Counter, defaultdict
from typing import Iterable

import numpy as np


METRICS = ("mae_m", "rmse_m", "bias_m", "p95_absolute_error_m", "mean_absolute_relative_error_pct")


def _summarize(records: list[dict], tag_id: int) -> dict:
    valid = [r for r in records if r["estimate"]["valid"]]
    referenced = [r for r in valid if r["metadata"]["reference_depth_m"] is not None]
    count = len(records)
    result = {
        "frames": count, "valid_frames": len(valid), "reference_pairs": len(referenced),
        "target_detected_frames": sum(tag_id in r["estimate"]["detected_ids"] for r in records),
        "reasons": dict(sorted(Counter(r["estimate"]["reason"] for r in records).items())),
        "valid_rate": len(valid) / count if count else None,
        "dropped_before_recording": sum(r["metadata"]["dropped_since_previous"] for r in records),
        **dict.fromkeys(METRICS),
    }
    result["target_detection_rate"] = result["target_detected_frames"] / count if count else None
    result["ambiguity_rate"] = result["reasons"].get("ambiguous_pose", 0) / count if count else None
    if referenced:
        reference = np.array([r["metadata"]["reference_depth_m"] for r in referenced])
        errors = np.array([r["estimate"]["depth_m"] for r in referenced]) - reference
        result.update(mae_m=float(np.mean(abs(errors))), rmse_m=float(np.sqrt(np.mean(errors ** 2))),
                      bias_m=float(np.mean(errors)), p95_absolute_error_m=float(np.percentile(abs(errors), 95)),
                      mean_absolute_relative_error_pct=float(100 * np.mean(abs(errors) / reference)))
    return result


def summarize(records: Iterable[dict], tag_id: int) -> dict:
    records = list(records)
    groups: dict[str, list] = defaultdict(list)
    unassigned = []
    for record in records:
        placement = record["metadata"]["placement_id"]
        if placement is None:
            unassigned.append(record)
        else:
            groups[placement].append(record)
    placements = {name: _summarize(rows, tag_id) for name, rows in sorted(groups.items())}
    aggregate = {}
    for metric in METRICS:
        values = [p[metric] for p in placements.values() if p[metric] is not None]
        aggregate[metric] = {"contributing_placements": len(values),
                             "mean": float(np.mean(values)) if values else None,
                             "sample_std": float(np.std(values, ddof=1)) if len(values) >= 2 else None}
    return {"schema_version": 1, "mode": "offline_replay", "hardware_validated": False,
            "pooled_frames": _summarize(records, tag_id), "placements": placements,
            "unassigned_frames": _summarize(unassigned, tag_id),
            "placement_statistics": aggregate,
            "note": "Placement statistics are descriptive, not independent-trial confidence intervals. "
                    "Dropped frames are reported separately because no image was acquired for replay."}
