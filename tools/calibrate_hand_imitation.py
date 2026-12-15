#!/usr/bin/env python3
"""Read-only OAK hand-imitation calibration recorder (PR-2444).

Subscribes to ``/detections/hand_tracking_fast`` over rosbridge without ever
commanding any motor. Records empirical 3-joint finger flexion, thumb flexion,
and palm-normalized thumb opposition ratios across canonical gestures and
prints 10th/50th/90th percentiles plus a recommended ``HandImitationConfig``.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from collections import defaultdict
from typing import Any

import websocket
from pib_sdk.features.hand_imitation import (
    FINGER_CHAINS,
    finger_flexion_rad,
    isotropic_hand_landmarks,
    thumb_flexion_rad,
    thumb_opposition_ratio,
)

DEFAULT_POSES = (
    "fully_stretched",
    "relaxed_open",
    "tabletop_mcp",
    "half_curled",
    "tight_fist",
    "thumb_opposed",
)


def percentile(values: list[float], p: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    index = (len(ordered) - 1) * (p / 100.0)
    low = int(math.floor(index))
    high = int(math.ceil(index))
    if low == high:
        return ordered[low]
    weight = index - low
    return ordered[low] * (1.0 - weight) + ordered[high] * weight


def extract_scalar(det: dict[str, Any], name: str, default: float) -> float:
    names = det.get("scalar_names") or []
    values = det.get("scalar_values") or []
    if name in names:
        idx = names.index(name)
        if idx < len(values):
            val = float(values[idx])
            if math.isfinite(val):
                return val
    return default


def record_pose(
    ws: websocket.WebSocket,
    pose_name: str,
    *,
    duration_sec: float,
) -> dict[str, list[float]]:
    metrics: dict[str, list[float]] = defaultdict(list)
    deadline = time.monotonic() + duration_sec
    while time.monotonic() < deadline:
        ws.settimeout(max(0.1, deadline - time.monotonic()))
        try:
            raw = ws.recv()
        except websocket.WebSocketTimeoutException:
            continue
        packet = json.loads(raw)
        if packet.get("topic") != "/detections/hand_tracking_fast":
            continue
        msg = packet.get("msg") or {}
        fw = float(msg.get("frame_width") or 1280.0)
        for det in msg.get("detections") or []:
            kx = det.get("keypoint_x") or []
            ky = det.get("keypoint_y") or []
            kz = det.get("keypoint_z") or []
            if len(kx) < 21 or len(ky) < 21 or len(kz) < 21:
                continue
            roi_raw = extract_scalar(det, "roi_size", 0.0)
            roi_size = roi_raw if roi_raw > 0.0 else None
            pts = isotropic_hand_landmarks(
                kx[:21],
                ky[:21],
                kz[:21],
                frame_width=fw,
                roi_size=roi_size,
            )
            for finger in FINGER_CHAINS:
                metrics[f"{finger}_deg"].append(
                    math.degrees(finger_flexion_rad(pts, finger))
                )
            metrics["thumb_flex_deg"].append(math.degrees(thumb_flexion_rad(pts)))
            metrics["thumb_opp_ratio"].append(thumb_opposition_ratio(pts))
            if roi_size is not None:
                metrics["roi_size"].append(roi_size)
    return dict(metrics)


def summarize(recordings: dict[str, dict[str, list[float]]]) -> dict[str, Any]:
    summary: dict[str, Any] = {"poses": {}, "recommended_config": {}}
    for pose, metrics in recordings.items():
        summary["poses"][pose] = {
            key: {
                "n": len(vals),
                "p10": round(percentile(vals, 10), 3),
                "p50": round(percentile(vals, 50), 3),
                "p90": round(percentile(vals, 90), 3),
            }
            for key, vals in metrics.items()
        }

    open_vals = []
    for finger in FINGER_CHAINS:
        open_vals.extend(recordings.get("relaxed_open", {}).get(f"{finger}_deg", []))
    fist_vals = []
    for finger in FINGER_CHAINS:
        fist_vals.extend(recordings.get("tight_fist", {}).get(f"{finger}_deg", []))

    if open_vals and fist_vals:
        summary["recommended_config"]["finger_open_deg"] = round(
            percentile(open_vals, 90), 1
        )
        summary["recommended_config"]["finger_closed_deg"] = round(
            percentile(fist_vals, 10), 1
        )

    t_open = recordings.get("relaxed_open", {}).get("thumb_flex_deg", [])
    t_closed = recordings.get("tight_fist", {}).get("thumb_flex_deg", [])
    if t_open and t_closed:
        summary["recommended_config"]["thumb_stretch_open_deg"] = round(
            percentile(t_open, 90), 1
        )
        summary["recommended_config"]["thumb_stretch_closed_deg"] = round(
            percentile(t_closed, 10), 1
        )

    o_open = recordings.get("relaxed_open", {}).get("thumb_opp_ratio", [])
    o_closed = recordings.get("thumb_opposed", {}).get("thumb_opp_ratio", [])
    if not o_closed:
        o_closed = recordings.get("tight_fist", {}).get("thumb_opp_ratio", [])
    if o_open and o_closed:
        summary["recommended_config"]["thumb_opposition_open_ratio"] = round(
            percentile(o_open, 10), 3
        )
        summary["recommended_config"]["thumb_opposition_closed_ratio"] = round(
            percentile(o_closed, 90), 3
        )
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="Robot IP or hostname")
    parser.add_argument("--port", type=int, default=9090, help="rosbridge port")
    parser.add_argument(
        "--duration",
        type=float,
        default=3.0,
        help="Seconds to record per pose",
    )
    parser.add_argument(
        "--poses",
        nargs="+",
        default=list(DEFAULT_POSES),
        help="Pose labels to record in sequence",
    )
    parser.add_argument("--output", help="Optional JSON output path")
    args = parser.parse_args()

    ws = websocket.create_connection(f"ws://{args.host}:{args.port}", timeout=10.0)
    ws.send(
        json.dumps(
            {
                "op": "subscribe",
                "topic": "/detections/hand_tracking_fast",
                "type": "datatypes/msg/DetectionArray",
            }
        )
    )
    recordings: dict[str, dict[str, list[float]]] = {}
    try:
        for pose in args.poses:
            input(
                f"Hold pose '{pose}' in front of the OAK camera and press Enter "
                f"({args.duration:.1f}s recording)..."
            )
            recordings[pose] = record_pose(ws, pose, duration_sec=args.duration)
            count = len(next(iter(recordings[pose].values()), []))
            print(f"  recorded {count} hand samples for '{pose}'")
    finally:
        ws.close()

    report = summarize(recordings)
    rendered = json.dumps(report, indent=2)
    print(rendered)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as handle:
            handle.write(rendered + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
