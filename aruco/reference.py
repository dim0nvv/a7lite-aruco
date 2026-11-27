"""PC quality reference for 124x124 ArUco. This is not an RTL arithmetic model."""
from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np

SIZE = 124
DICTIONARY_NAME = "DICT_4X4_50"
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
CONFIG = {
    "adaptiveThreshWinSizeMin": 3,
    "adaptiveThreshWinSizeMax": 23,
    "adaptiveThreshWinSizeStep": 10,
    "adaptiveThreshConstant": 7.0,
    "cornerRefinementMethod": cv2.aruco.CORNER_REFINE_SUBPIX,
    "cornerRefinementWinSize": 3,
    "cornerRefinementMaxIterations": 30,
    "cornerRefinementMinAccuracy": 0.01,
    "errorCorrectionRate": 0.6,
    "markerBorderBits": 1,
}


class Reference:
    def __init__(self):
        params = cv2.aruco.DetectorParameters()
        for key, value in CONFIG.items():
            setattr(params, key, value)
        self.detector = cv2.aruco.ArucoDetector(DICTIONARY, params)

    def detect(self, frame: np.ndarray) -> list[dict]:
        if frame.shape != (SIZE, SIZE) or frame.dtype != np.uint8:
            raise ValueError("Expected uint8 grayscale 124x124; resize/crop explicitly")
        corners, ids, _ = self.detector.detectMarkers(frame)
        if ids is None:
            return []
        result = [{"id": int(i), "corners": c.reshape(4, 2).tolist()}
                  for i, c in zip(ids.flatten(), corners)]
        return sorted(result, key=lambda m: (m["id"], m["corners"][0]))


def read_frame(path: Path) -> np.ndarray:
    if path.suffix.lower() == ".raw":
        data = path.read_bytes()
        if len(data) != SIZE * SIZE:
            raise ValueError("RAW must contain exactly 15376 bytes")
        return np.frombuffer(data, np.uint8).reshape(SIZE, SIZE)
    data = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if data is None or data.shape != (SIZE, SIZE):
        raise ValueError(f"Expected a readable 124x124 image: {path}")
    return data


def save_image(path: Path, frame: np.ndarray):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), frame):
        raise OSError(f"Cannot write {path}")


def quadrilateral(side: float, angle: float = 0, perspective: bool = False,
                  center=(61.5, 61.5)) -> np.ndarray:
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], np.float32) * side / 2
    if perspective:
        corners *= np.array([[0.70, 0.90], [0.85, 0.65], [1.0, 1.0], [0.8, 0.8]])
    rad = np.deg2rad(angle)
    rotation = np.array([[np.cos(rad), -np.sin(rad)], [np.sin(rad), np.cos(rad)]])
    return (corners @ rotation.T + center).astype(np.float32)


def render(markers: list[dict], effect: str, rng) -> np.ndarray:
    # Pixel centers are integers. Ground truth is the outer black boundary.
    # Supersampling avoids giving the detector a special nearest-neighbor raster.
    scale, marker_size = 4, 192
    canvas = np.full((SIZE * scale, SIZE * scale), 255, np.uint8)
    src = np.array([[-0.5, -0.5], [marker_size - 0.5, -0.5],
                    [marker_size - 0.5, marker_size - 0.5],
                    [-0.5, marker_size - 0.5]], np.float32)
    for marker in markers:
        bitmap = cv2.aruco.generateImageMarker(DICTIONARY, marker["id"], marker_size)
        dst = (np.asarray(marker["corners"], np.float32) + 0.5) * scale - 0.5
        transform = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(bitmap, transform, (SIZE * scale, SIZE * scale),
                                     flags=cv2.INTER_NEAREST, borderValue=255)
        canvas = np.minimum(canvas, warped)
    frame = cv2.resize(canvas, (SIZE, SIZE), interpolation=cv2.INTER_AREA)
    if effect == "blur":
        frame = cv2.GaussianBlur(frame, (5, 5), 1.0)
    elif effect == "noise":
        frame = np.clip(frame.astype(float) + rng.normal(0, 18, frame.shape), 0, 255).astype(np.uint8)
    elif effect == "shadow":
        gradient = np.linspace(0.25, 0.85, SIZE)[None, :]
        frame = (frame * gradient + 15).clip(0, 255).astype(np.uint8)
    return frame


def scenes():
    rng = np.random.default_rng(735124)
    for side in (36, 54, 72):
        for marker_id in range(50):
            for rotation in range(4):
                markers = [{"id": marker_id, "corners": quadrilateral(side, rotation * 90).tolist()}]
                name = f"clean_s{side}_id{marker_id:02d}_r{rotation}"
                yield name, "clean", markers, render(markers, "clean", rng)
    for side in (18, 24, 36, 54, 72):
        for effect in ("perspective", "blur", "noise", "shadow"):
            for marker_id in range(0, 50, 5):
                quad = quadrilateral(side, 25, perspective=True)
                markers = [{"id": marker_id, "corners": quad.tolist()}]
                yield f"stress_s{side}_{effect}_id{marker_id:02d}", f"{effect}_{side}", markers, render(markers, effect, rng)
    for case in range(20):
        markers = [
            {"id": case, "corners": quadrilateral(36, (case % 4) * 90, center=(30.5, 36.5)).tolist()},
            {"id": case + 25, "corners": quadrilateral(36, ((case + 1) % 4) * 90, center=(91.5, 86.5)).tolist()},
        ]
        yield f"multiple_{case:02d}", "multiple", markers, render(markers, "clean", rng)
    for case in range(60):
        frame = np.full((SIZE, SIZE), (case % 3) * 127, np.uint8)
        if case < 20:
            frame = rng.integers(0, 256, (SIZE, SIZE), dtype=np.uint8)
        elif case < 40:
            frame.fill(255)
            for _ in range(12):
                x, y = rng.integers(0, 100, 2)
                w, h = rng.integers(3, 24, 2)
                cv2.rectangle(frame, (int(x), int(y)), (int(x+w), int(y+h)), 0, 1)
        yield f"negative_{case:02d}", "negative", [], frame


def annotated(frame, expected, detected):
    canvas = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR), (248, 248), interpolation=cv2.INTER_NEAREST)
    for markers, color in ((expected, (255, 150, 0)), (detected, (0, 220, 0))):
        for marker in markers:
            points = np.rint((np.asarray(marker["corners"]) + 0.5) * 2 - 0.5).astype(np.int32)
            cv2.polylines(canvas, [points], True, color, 1)
            cv2.circle(canvas, tuple(points[0]), 3, color, -1)
            if markers is detected:
                cv2.putText(canvas, str(marker["id"]), tuple(points[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    return canvas


def run_suite(out: Path):
    out.mkdir(parents=True, exist_ok=True)
    ref = Reference()
    # Warm up outside measured detection calls; IO and rendering are not timed.
    for _ in range(5):
        ref.detect(np.full((SIZE, SIZE), 255, np.uint8))
    groups, records, durations, tiles = {}, [], [], []
    selected = {"clean_s36_id07_r0", "clean_s36_id07_r1", "clean_s54_id23_r2",
                "clean_s72_id49_r3", "stress_s18_blur_id00", "stress_s24_noise_id05",
                "stress_s36_perspective_id10", "stress_s54_shadow_id15", "multiple_00"}
    for name, group, expected, frame in scenes():
        start = time.perf_counter_ns()
        detected = ref.detect(frame)
        elapsed = (time.perf_counter_ns() - start) / 1e6
        durations.append(elapsed)
        stats = groups.setdefault(group, {"frames": 0, "expected_markers": 0,
            "matched_markers": 0, "missed_markers": 0, "unexpected_markers": 0, "corner_errors_px": []})
        stats["frames"] += 1
        stats["expected_markers"] += len(expected)
        remaining = list(detected)
        errors = []
        for truth in expected:
            matches = [m for m in remaining if m["id"] == truth["id"]]
            if not matches:
                stats["missed_markers"] += 1
                continue
            match = min(matches, key=lambda m: np.linalg.norm(np.array(m["corners"]) - truth["corners"]))
            remaining.remove(match)
            distances = np.linalg.norm(np.array(match["corners"]) - truth["corners"], axis=1).tolist()
            errors.extend(distances)
            stats["matched_markers"] += 1
        stats["unexpected_markers"] += len(remaining)
        stats["corner_errors_px"].extend(errors)
        filename = f"frames/{name}.png"
        save_image(out / filename, frame)
        records.append({"name": name, "group": group, "image": filename,
                        "raw_sha256": hashlib.sha256(frame.tobytes()).hexdigest(),
                        "expected": expected, "detected": detected, "detection_ms": elapsed,
                        "corner_errors_px": errors})
        if name in selected:
            frame.tofile(out / f"{name}.raw")
            tile = annotated(frame, expected, detected)
            cv2.rectangle(tile, (0, 224), (247, 247), (255, 255, 255), -1)
            cv2.putText(tile, name, (3, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 0, 0), 1)
            tiles.append(tile)
    for stats in groups.values():
        errors = stats.pop("corner_errors_px")
        stats["corner_mean_px"] = float(np.mean(errors)) if errors else None
        stats["corner_max_px"] = max(errors) if errors else None
    summary = {"opencv": cv2.__version__, "numpy": np.__version__, "size": SIZE,
               "dictionary": DICTIONARY_NAME, "config_overrides": CONFIG,
               "seed": 735124, "frames": len(records), "groups": groups,
               "pc_detection_ms": {"mean": float(np.mean(durations)), "p95": float(np.percentile(durations, 95)), "max": max(durations)},
               "timing_scope": "PC OpenCV, one thread, detection only; excludes IO, Ethernet and FPGA",
               "ground_truth": "Geometric outer black boundary; corners in canonical code orientation"}
    summary["clean_pass"] = all(groups[g]["missed_markers"] == 0 and groups[g]["unexpected_markers"] == 0
                                and groups[g]["corner_max_px"] <= 1.5 for g in ("clean", "multiple"))
    summary["negative_pass"] = groups["negative"]["unexpected_markers"] == 0
    (out / "manifest.json").write_text(json.dumps(records, indent=2), encoding="utf-8")
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    save_image(out / "preview.png", np.vstack([np.hstack(tiles[i:i+3]) for i in range(0, 9, 3)]))
    print(json.dumps(summary, indent=2))
    if not (summary["clean_pass"] and summary["negative_pass"]):
        raise SystemExit("Baseline acceptance failed; inspect summary.json")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    suite = sub.add_parser("suite")
    suite.add_argument("--out", type=Path, required=True)
    detect = sub.add_parser("detect")
    detect.add_argument("image", type=Path)
    detect.add_argument("--out", type=Path, required=True, help="Output JSON; annotated PNG uses same stem")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    if args.command == "suite":
        run_suite(args.out)
    else:
        frame = read_frame(args.image)
        markers = Reference().detect(frame)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"dictionary": DICTIONARY_NAME, "markers": markers}, indent=2), encoding="utf-8")
        save_image(args.out.with_suffix(".png"), annotated(frame, [], markers))
        print(json.dumps({"markers": markers}))


if __name__ == "__main__":
    main()
