#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unified candidate-PAIR Precision–Recall evaluation for VCF-LGD and baselines.

Every valid, time-eligible historical pair exported by the ROS nodes is one binary
sample. GT label 1: positive; 0: negative; -1: ignored gray zone. No Top-1
selection, no downsampling, no fixed minimum score. All DISTINCT, FINITE scores
from labeled pairs are used as thresholds in descending order; tied scores are
accepted simultaneously. Larger confidence must mean stronger loop similarity.

The ROC/PR samples are NOT classification decisions made by the online SLAM loop
constraint generator; they assess pairwise descriptor discrimination.
"""
from __future__ import print_function

import argparse
import csv
import math
import os
import sys
from pathlib import Path
import re
import subprocess

try:
    import yaml
except ImportError:
    yaml = None

EPS = 1e-12


def as_float(x, default=None):
    try:
        if x is None or str(x).strip() == "":
            return default
        return float(x)
    except (TypeError, ValueError):
        return default


def as_int(x, default=None):
    try:
        if x is None or str(x).strip() == "":
            return default
        return int(float(x))
    except (TypeError, ValueError, OverflowError):
        return default


def fmt_float(x):
    if x is None:
        return ""
    if not math.isfinite(float(x)):
        return ""
    return "{:.12g}".format(float(x))


def load_config(path):
    if yaml is None:
        raise RuntimeError("PyYAML unavailable; install python3-yaml")
    with open(path, "r") as f:
        obj = yaml.safe_load(f)
    return obj or {}


def ensure_dir(path):
    directory = os.path.dirname(os.path.abspath(path))
    if not os.path.exists(directory):
        os.makedirs(directory)


def resolve_score_column(fieldnames, cfg):
    requested = cfg.get("score_column", None)
    if requested and requested in fieldnames:
        return requested
    for name in ("confidence", "lgd_score", "score", "similarity", "sc_similarity"):
        if name in fieldnames:
            return name
    raise RuntimeError("No usable similarity/confidence column in pair-score CSV")


def read_pairs(path, cfg):
    """Retain only score/label tuples, not large source metadata, to reduce RAM.

    Each ROS node writes only legal historical comparison pairs. This function
    does not choose a top candidate; duplicates of scores remain distinct pairs.
    """
    labeled = []
    ignored = 0
    all_queries = set()
    loop_queries = set()
    with open(path, "r") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise RuntimeError("No CSV header in {}".format(path))
        if "label" not in reader.fieldnames:
            raise RuntimeError("Missing GT label column in {}".format(path))
        score_col = resolve_score_column(reader.fieldnames, cfg)
        for line_no, row in enumerate(reader, 2):
            label = as_int(row.get("label"))
            if label not in (-1, 0, 1):
                raise RuntimeError("Invalid label at line {}: {}".format(line_no, row.get("label")))
            query_id = as_int(row.get("query_id"))
            if query_id is not None:
                all_queries.add(query_id)
                if label == 1:
                    loop_queries.add(query_id)
            if label == -1:
                ignored += 1
                continue
            score = as_float(row.get(score_col))
            if score is None or not math.isfinite(score):
                raise RuntimeError("Invalid score at line {} (column {})".format(line_no, score_col))
            labeled.append((score, label))
    return labeled, ignored, score_col, len(all_queries), len(loop_queries)


def read_descriptor_frame_stats(path):
    stats = {"descriptor_frame_count": 0, "runtime_all_count": 0,
             "runtime_search_count": 0, "average_response_time_all_ms": None,
             "average_response_time_ms": None}
    if not path or not os.path.exists(path):
        return stats
    all_times = []
    search_times = []
    with open(path, "r") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            return stats
        has_runtime = "response_time_ms" in reader.fieldnames
        for row in reader:
            stats["descriptor_frame_count"] += 1
            if not has_runtime:
                continue
            t = as_float(row.get("response_time_ms"))
            if t is None or not math.isfinite(t) or t < 0:
                continue
            all_times.append(t)
            if (as_int(row.get("candidate_count_written"), 0) or 0) > 0:
                search_times.append(t)
    if all_times:
        stats["runtime_all_count"] = len(all_times)
        stats["average_response_time_all_ms"] = sum(all_times) / len(all_times)
    if search_times:
        stats["runtime_search_count"] = len(search_times)
        stats["average_response_time_ms"] = sum(search_times) / len(search_times)
    elif all_times:
        stats["runtime_search_count"] = len(all_times)
        stats["average_response_time_ms"] = sum(all_times) / len(all_times)
    return stats


def pr_values(tp, fp, fn):
    p = float(tp) / (tp + fp) if tp + fp else 1.0  # empty-prediction anchor
    r = float(tp) / (tp + fn) if tp + fn else 0.0
    f1 = 2.0 * p * r / (p + r) if p + r else 0.0
    return p, r, f1


def compute_pair_pr(labeled, ignored_pairs):
    """Unique-score descending PR, O(N log N) sort + O(N) sweep; exact ties.

    Output rows = count of distinct scores from positive/negative pairs. No
    artificial score floor and no query-best filter. If positives exist, the
    last point MUST reach recall 1 because every positive was scored.
    """
    labeled.sort(key=lambda pair: pair[0], reverse=True)
    total_pos = sum(1 for _, label in labeled if label == 1)
    n = len(labeled)
    tp = fp = idx = 0
    result = []
    while idx < n:
        threshold = labeled[idx][0]
        while idx < n and labeled[idx][0] == threshold:
            if labeled[idx][1] == 1:
                tp += 1
            else:
                fp += 1
            idx += 1
        fn = total_pos - tp
        p, r, f1 = pr_values(tp, fp, fn)
        result.append({"threshold": threshold, "precision": p, "recall": r,
                       "f1": f1, "tp": tp, "fp": fp, "fn": fn,
                       "valid_pairs": n, "ignored_pairs": ignored_pairs})
    if total_pos and (not result or result[-1]["recall"] != 1.0):
        raise RuntimeError("Pair PR must reach 100% recall when all positive pairs are scored")
    return result


def write_pair_pr(rows, path):
    ensure_dir(path)
    fields = ["threshold", "precision", "recall", "f1", "tp", "fp", "fn", "valid_pairs", "ignored_pairs"]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def auc_pr_trapezoid(pr_rows):
    """Keep existing AUC convention: maximum precision at each recall,
    trapezoidal integration with an implicit (recall=0, precision=1) anchor.
    """
    if not pr_rows:
        return None
    best_at_recall = {}
    for row in pr_rows:
        recall = float(row["recall"])
        precision = float(row["precision"])
        if recall not in best_at_recall or precision > best_at_recall[recall]:
            best_at_recall[recall] = precision
    pts = sorted(best_at_recall.items())
    if pts and pts[0][0] > EPS:
        pts.insert(0, (0.0, 1.0))
    return sum((pts[i][0] - pts[i-1][0]) * (pts[i-1][1] + pts[i][1]) * 0.5
               for i in range(1, len(pts)))


def best_f1(pr_rows):
    return max(pr_rows, key=lambda row: (row["f1"], row["precision"], row["recall"], row["threshold"])) if pr_rows else None


def best_recall_at_precision(pr_rows, minimum):
    candidates = [row for row in pr_rows if row["precision"] >= minimum - EPS
                  and row["tp"] + row["fp"] > 0]
    return max(candidates, key=lambda row: (row["recall"], row["precision"], row["threshold"])) if candidates else None


def best_precision_at_recall(pr_rows, minimum):
    candidates = [row for row in pr_rows if row["recall"] >= minimum - EPS
                  and row["tp"] + row["fp"] > 0]
    return max(candidates, key=lambda row: (row["precision"], row["recall"], row["threshold"])) if candidates else None


def write_metrics(pr_rows, labeled, ignored, output_path, cfg, score_col,
                  runtime_stats, scores_path, descriptor_path, pr_path,
                  num_queries, num_loop_queries):
    auc = auc_pr_trapezoid(pr_rows)
    f1 = best_f1(pr_rows)
    r100p = best_recall_at_precision(pr_rows, 1.0)
    r95p = best_recall_at_precision(pr_rows, 0.95)
    p100r = best_precision_at_recall(pr_rows, 1.0)
    p95r = best_precision_at_recall(pr_rows, 0.95)
    positives = sum(1 for _, label in labeled if label == 1)
    negatives = len(labeled) - positives
    row = {
        "dataset": cfg.get("dataset_name", ""),
        "sequence": cfg.get("sequence_name", ""),
        "method": cfg.get("method_name", ""),
        "eval_level": "pair_level",
        "score_column": score_col,
        "threshold_mode": "unique_scores",
        "threshold_count": len(pr_rows),
        "auc_pr": auc,
        "max_f1": f1["f1"] if f1 else None,
        "threshold_at_max_f1": f1["threshold"] if f1 else None,
        "recall_at_100_precision": r100p["recall"] if r100p else None,
        "threshold_at_recall_at_100_precision": r100p["threshold"] if r100p else None,
        "recall_at_95_precision": r95p["recall"] if r95p else None,
        "threshold_at_recall_at_95_precision": r95p["threshold"] if r95p else None,
        "precision_at_100_recall": p100r["precision"] if p100r else None,
        "threshold_at_precision_at_100_recall": p100r["threshold"] if p100r else None,
        "precision_at_95_recall": p95r["precision"] if p95r else None,
        "threshold_at_precision_at_95_recall": p95r["threshold"] if p95r else None,
        "average_response_time_ms": runtime_stats["average_response_time_ms"],
        "response_time_samples": runtime_stats["runtime_search_count"],
        "average_response_time_all_ms": runtime_stats["average_response_time_all_ms"],
        "response_time_all_samples": runtime_stats["runtime_all_count"],
        "descriptor_frame_count": runtime_stats["descriptor_frame_count"],
        "num_queries_with_pairs": num_queries,
        "num_loop_queries": num_loop_queries,
        "positive_pairs": positives,
        "negative_pairs": negatives,
        "ignored_pairs": ignored,
        "valid_pairs": len(labeled),
        "pair_scores_csv": scores_path,
        "descriptor_frames_csv": descriptor_path,
        "pair_pr_csv": pr_path,
    }
    ensure_dir(output_path)
    with open(output_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        writer.writeheader()
        writer.writerow({k: fmt_float(v) if isinstance(v, float) or v is None else v for k, v in row.items()})


def main():
    parser = argparse.ArgumentParser(description="Single pair-level PR evaluation, unique score thresholds")
    parser.add_argument("--config", default=None, help="Optional evaluation YAML (default: package config/evaluation.yaml)")
    parser.add_argument("--output-dir", default=None, help="Override the sequence directory used for all CSVs")
    parser.add_argument("--sequence", default="Dynamic01", help="Sequence directory name")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", args.sequence):
        parser.error("Invalid sequence directory name")
    # rosrun may execute a catkin relay in devel/lib; use rospack when available.
    package_dir = Path(__file__).resolve().parent.parent
    try:
        package_dir = Path(subprocess.check_output(["rospack", "find", "vcf_lgd_benchmark"], universal_newlines=True, stderr=subprocess.DEVNULL).strip())
    except (OSError, subprocess.CalledProcessError):
        if not (package_dir / "config" / "evaluation.yaml").is_file():
            raise RuntimeError("Cannot locate benchmark package; source the catkin workspace")
    cfg = load_config(args.config or str(package_dir / "config" / "evaluation.yaml"))
    if cfg.get("pr_threshold_mode", "unique_scores") != "unique_scores":
        raise RuntimeError("Only pr_threshold_mode=unique_scores is supported")
    output = Path(args.output_dir).expanduser().resolve() if args.output_dir else package_dir / "results" / args.sequence
    scores_path, descriptor_path, pr_path, metrics_path = [str(output / name) for name in (
        "lgd_pair_scores.csv", "lgd_descriptor_frames.csv", "lgd_pr_pair_level.csv", "lgd_pr_metrics.csv")]
    cfg["sequence_name"] = args.sequence
    labeled, ignored, score_col, num_queries, num_loop_queries = read_pairs(scores_path, cfg)
    if not labeled:
        raise RuntimeError("No labeled (0/1) valid pairs found in {}".format(scores_path))
    pr_rows = compute_pair_pr(labeled, ignored)
    write_pair_pr(pr_rows, pr_path)
    runtime = read_descriptor_frame_stats(descriptor_path)
    write_metrics(pr_rows, labeled, ignored, metrics_path, cfg, score_col,
                  runtime, scores_path, descriptor_path, pr_path, num_queries, num_loop_queries)
    print("Evaluation protocol: pair_level / unique_scores (one binary sample per labeled historical pair)")
    print("PR thresholds: {} ; valid pairs: {} ; ignored pairs: {}".format(len(pr_rows), len(labeled), ignored))
    print("Wrote PR curve: {}".format(pr_path))
    print("Wrote metrics: {}".format(metrics_path))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print("ERROR: {}".format(exc), file=sys.stderr)
        sys.exit(1)
