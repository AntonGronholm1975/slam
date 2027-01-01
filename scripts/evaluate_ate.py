#!/usr/bin/env python3
"""Absolute trajectory error of a map bundle against TUM ground truth.

Usage: evaluate_ate.py MAP_DIR groundtruth.txt [--fixed-scale]

Keyframe positions are aligned to the ground truth with a rigid transform plus
scale (Umeyama). Use --fixed-scale for metric maps to include scale error.
"""
import argparse
import json
import sys

import numpy as np


def align(source, target, with_scale):
    """Returns `source` mapped onto `target` and the scale that was used."""
    source_mean, target_mean = source.mean(0), target.mean(0)
    s, t = source - source_mean, target - target_mean
    u, d, vt = np.linalg.svd(t.T @ s / len(s))
    sign = np.eye(3)
    sign[2, 2] = np.sign(np.linalg.det(u) * np.linalg.det(vt))
    rotation = u @ sign @ vt
    scale = np.trace(np.diag(d) @ sign) / s.var(0).sum() if with_scale else 1.0
    return scale * s @ rotation.T + target_mean, scale


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("map")
    parser.add_argument("groundtruth")
    parser.add_argument("--fixed-scale", action="store_true")
    parser.add_argument("--max-rmse", type=float, help="fail above this error (metres)")
    args = parser.parse_args()

    if args.max_rmse is not None and not np.isfinite(args.max_rmse):
        parser.error("--max-rmse must be finite")

    with open(f"{args.map}/keyframes.json") as file:
        keyframes = json.load(file)
    truth = np.loadtxt(args.groundtruth)
    estimated, expected = [], []
    for keyframe in keyframes:
        time = keyframe["time_ns"] * 1e-9
        nearest = np.abs(truth[:, 0] - time).argmin()
        if abs(truth[nearest, 0] - time) < 0.02:
            estimated.append(keyframe["position"])
            expected.append(truth[nearest, 1:4])
    if len(estimated) < 3:
        sys.exit("fewer than 3 keyframes match the ground truth")

    estimated, expected = np.array(estimated), np.array(expected)
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        aligned, scale = align(estimated, expected, not args.fixed_scale)
        rmse = float(np.sqrt(((aligned - expected) ** 2).sum(1).mean()))
    if not np.isfinite(rmse):
        sys.exit("non-finite RMSE; check trajectory data and alignment")
    print(f"keyframes={len(estimated)} scale={scale:.4f} rmse_m={rmse:.4f}")
    if args.max_rmse is not None and rmse > args.max_rmse:
        sys.exit(f"error above {args.max_rmse} m")


if __name__ == "__main__":
    main()
