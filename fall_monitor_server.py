from __future__ import annotations

import argparse
import csv
import json
import sys
import threading
import time
import uuid
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np
from flask import Flask, jsonify, request


def utc_now() -> datetime:
    return datetime.now(timezone.utc)


def local_iso_now() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def utc_iso_now() -> str:
    return utc_now().isoformat(timespec="seconds")


def backend_name(backend: str) -> str:
    mapping = {
        "default": "AUTO",
        "dshow": "DirectShow",
        "msmf": "Media Foundation",
    }
    return mapping.get(backend.lower(), backend)


def safe_int(value: Any) -> Optional[int]:
    if value is None:
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def safe_bool(value: Any) -> Optional[bool]:
    if value is None:
        return None
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        lowered = value.strip().lower()
        if lowered in {"true", "1", "yes", "y", "on"}:
            return True
        if lowered in {"false", "0", "no", "n", "off"}:
            return False
    return None


@dataclass
class EventRecord:
    event_id: str
    event_type: str
    source: str
    received_at_utc: str
    received_at_local: str
    device_id: Optional[str] = None
    esp_timestamp_ms: Optional[int] = None
    duration_ms: Optional[int] = None
    y_angle: Optional[int] = None
    triggered: Optional[bool] = None
    webcam_fall_detected: Optional[bool] = None
    webcam_confidence: Optional[float] = None
    snapshot_path: Optional[str] = None
    note: Optional[str] = None
    payload: Optional[dict[str, Any]] = None


class EventStore:
    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self.csv_path = log_dir / "events.csv"
        self.jsonl_path = log_dir / "events.jsonl"
        self.lock = threading.Lock()
        self._ensure_files()

    def _ensure_files(self) -> None:
        self.log_dir.mkdir(parents=True, exist_ok=True)
        if not self.csv_path.exists():
            with self.csv_path.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=self.csv_header())
                writer.writeheader()

    @staticmethod
    def csv_header() -> list[str]:
        return [
            "event_id",
            "event_type",
            "source",
            "received_at_utc",
            "received_at_local",
            "device_id",
            "esp_timestamp_ms",
            "duration_ms",
            "y_angle",
            "triggered",
            "webcam_fall_detected",
            "webcam_confidence",
            "snapshot_path",
            "note",
        ]

    def append(self, record: EventRecord) -> dict[str, Any]:
        row = asdict(record)
        csv_row = {key: row.get(key) for key in self.csv_header()}
        csv_row["triggered"] = "" if csv_row["triggered"] is None else str(csv_row["triggered"])
        csv_row["webcam_fall_detected"] = "" if csv_row["webcam_fall_detected"] is None else str(csv_row["webcam_fall_detected"])
        csv_row["webcam_confidence"] = "" if csv_row["webcam_confidence"] is None else f"{csv_row['webcam_confidence']:.4f}"

        with self.lock:
            with self.csv_path.open("a", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=self.csv_header())
                writer.writerow(csv_row)

            with self.jsonl_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(row, ensure_ascii=False) + "\n")

        return row


class CameraFallMonitor:
    def __init__(
        self,
        store: EventStore,
        camera_index: int,
        display: bool,
        capture_dir: Path,
        backend: str,
        min_confidence: float,
        aspect_ratio_threshold: float,
        confirm_frames: int,
        cooldown_seconds: float,
        min_person_area_ratio: float,
        nms_threshold: float,
        motion_threshold: float,
        detect_in_grayscale: bool,
        bw_display: bool,
        bw_snapshot: bool,
    ) -> None:
        self.store = store
        self.camera_index = camera_index
        self.display = display
        self.capture_dir = capture_dir
        self.backend = backend
        self.min_confidence = min_confidence
        self.aspect_ratio_threshold = aspect_ratio_threshold
        self.confirm_frames = max(1, confirm_frames)
        self.cooldown_seconds = max(0.0, cooldown_seconds)
        self.min_person_area_ratio = max(0.001, min_person_area_ratio)
        self.nms_threshold = min(max(0.0, nms_threshold), 1.0)
        self.motion_threshold = max(0.1, motion_threshold)
        self.detect_in_grayscale = detect_in_grayscale
        self.bw_display = bw_display
        self.bw_snapshot = bw_snapshot
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.lock = threading.Lock()
        self.running = False
        self.thread: Optional[threading.Thread] = None
        self.latest_status: dict[str, Any] = {
            "running": False,
            "last_frame_at": None,
            "person_count": 0,
            "fall_detected": False,
            "confidence": 0.0,
            "bbox": None,
            "snapshot_path": None,
            "last_event_id": None,
            "message": "idle",
        }
        self._consecutive_fall_frames = 0
        self._last_alert_at = 0.0
        self.capture_dir.mkdir(parents=True, exist_ok=True)

    def start(self) -> None:
        if self.running:
            return
        self.running = True
        self.thread = threading.Thread(target=self._run, name="CameraFallMonitor", daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2.0)

    def get_status(self) -> dict[str, Any]:
        with self.lock:
            return dict(self.latest_status)

    def _open_camera(self) -> cv2.VideoCapture:
        backend_map = {
            "default": None,
            "dshow": cv2.CAP_DSHOW,
            "msmf": cv2.CAP_MSMF,
        }
        backend_flag = backend_map.get(self.backend.lower())
        if backend_flag is None:
            cap = cv2.VideoCapture(self.camera_index)
        else:
            cap = cv2.VideoCapture(self.camera_index, backend_flag)
        return cap

    def _run(self) -> None:
        cap = self._open_camera()
        if not cap.isOpened():
            with self.lock:
                self.latest_status.update({"running": False, "message": "camera open failed"})
            return

        with self.lock:
            self.latest_status.update({"running": True, "message": "camera started"})

        prev_gray: Optional[np.ndarray] = None

        while self.running:
            ok, frame = cap.read()
            if not ok or frame is None:
                with self.lock:
                    self.latest_status.update({"message": "frame read failed"})
                time.sleep(0.1)
                continue

            now = utc_iso_now()
            result = self._detect_fall(frame, prev_gray)
            prev_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            with self.lock:
                self.latest_status.update(
                    {
                        "last_frame_at": now,
                        "person_count": result["person_count"],
                        "fall_detected": result["fall_detected"],
                        "confidence": result["confidence"],
                        "bbox": result["bbox"],
                        "message": result["message"],
                    }
                )

            if result["fall_detected"] and self._can_emit_alert():
                self._last_alert_at = time.time()
                snapshot_path = self._save_snapshot(frame, result)
                event = EventRecord(
                    event_id=str(uuid.uuid4()),
                    event_type="webcam_fall_detected",
                    source="opencv",
                    received_at_utc=utc_iso_now(),
                    received_at_local=local_iso_now(),
                    webcam_fall_detected=True,
                    webcam_confidence=result["confidence"],
                    snapshot_path=str(snapshot_path) if snapshot_path else None,
                    note=result["message"],
                    payload={
                        "bbox": result["bbox"],
                        "person_count": result["person_count"],
                        "confidence": result["confidence"],
                        "snapshot_path": str(snapshot_path) if snapshot_path else None,
                    },
                )
                stored = self.store.append(event)
                with self.lock:
                    self.latest_status["last_event_id"] = stored["event_id"]
                    self.latest_status["snapshot_path"] = str(snapshot_path) if snapshot_path else None

            if self.display:
                if self.bw_display:
                    gray_display = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    annotated = cv2.cvtColor(gray_display, cv2.COLOR_GRAY2BGR)
                else:
                    annotated = frame.copy()
                self._draw_overlay(annotated, result)
                cv2.imshow("Fall Monitor", annotated)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    self.running = False
                    break

        cap.release()
        if self.display:
            cv2.destroyAllWindows()
        with self.lock:
            self.latest_status["running"] = False
            self.latest_status["message"] = "camera stopped"

    def _can_emit_alert(self) -> bool:
        if self.cooldown_seconds <= 0:
            return True
        return (time.time() - self._last_alert_at) >= self.cooldown_seconds

    def _detect_fall(self, frame: np.ndarray, prev_gray: Optional[np.ndarray]) -> dict[str, Any]:
        resized = cv2.resize(frame, (640, 480))
        gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)

        # Improve robustness in darker/noisy scenes before HOG detection.
        denoised = cv2.GaussianBlur(gray, (5, 5), 0)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        enhanced = clahe.apply(denoised)
        detection_input = enhanced if self.detect_in_grayscale else resized

        try:
            rects, weights = self.hog.detectMultiScale(
                detection_input,
                hitThreshold=0.0,
                winStride=(8, 8),
                padding=(8, 8),
                scale=1.05,
            )
        except TypeError:
            # Compatibility fallback for OpenCV builds with older Python binding signatures.
            rects, weights = self.hog.detectMultiScale(detection_input, 0.0, (8, 8), (8, 8), 1.05)

        frame_area = float(resized.shape[0] * resized.shape[1])
        min_person_area = frame_area * self.min_person_area_ratio
        boxes: list[list[int]] = []
        scores: list[float] = []

        for i, (x, y, w, h) in enumerate(rects):
            area = float(w * h)
            if area < min_person_area:
                continue
            score = float(weights[i]) if i < len(weights) else 0.0
            boxes.append([int(x), int(y), int(w), int(h)])
            scores.append(score)

        kept_indices: list[int] = []
        if boxes:
            raw_indices = cv2.dnn.NMSBoxes(boxes, scores, self.min_confidence, self.nms_threshold)
            if raw_indices is not None and len(raw_indices) > 0:
                kept_indices = [int(idx[0]) if isinstance(idx, (list, tuple, np.ndarray)) else int(idx) for idx in raw_indices]

        filtered_rects: list[list[int]] = [boxes[idx] for idx in kept_indices] if kept_indices else []
        filtered_scores: list[float] = [scores[idx] for idx in kept_indices] if kept_indices else []

        person_count = len(filtered_rects)
        best_bbox = None
        best_confidence = 0.0
        best_ratio = 0.0

        for i, (x, y, w, h) in enumerate(filtered_rects):
            weight = float(filtered_scores[i]) if i < len(filtered_scores) else 0.0
            ratio = float(w) / max(float(h), 1.0)
            area_score = min(1.0, (w * h) / max(min_person_area, 1.0))
            combined_score = (weight * 0.7) + (area_score * 0.3)
            if combined_score >= best_confidence:
                best_confidence = weight
                best_bbox = [int(x), int(y), int(w), int(h)]
                best_ratio = ratio

        motion_score = 0.0
        if prev_gray is not None and prev_gray.shape == gray.shape:
            motion_score = float(np.mean(cv2.absdiff(gray, prev_gray)))

        fall_score = 0.0
        if best_bbox is not None:
            if best_ratio >= self.aspect_ratio_threshold:
                fall_score += 0.7
            if best_confidence >= self.min_confidence:
                fall_score += 0.2
            if motion_score >= self.motion_threshold:
                fall_score += 0.1

        if best_bbox is not None and fall_score >= 0.7:
            self._consecutive_fall_frames += 1
        else:
            self._consecutive_fall_frames = 0

        fall_detected = self._consecutive_fall_frames >= self.confirm_frames
        message = "fall candidate" if fall_detected else "normal"
        if best_bbox is None:
            message = "no person detected"

        return {
            "person_count": person_count,
            "fall_detected": fall_detected,
            "confidence": round(min(1.0, fall_score), 4),
            "bbox": best_bbox,
            "message": message,
        }

    def _save_snapshot(self, frame: np.ndarray, result: dict[str, Any]) -> Optional[Path]:
        timestamp = utc_now().strftime("%Y%m%d_%H%M%S")
        confidence = int(round(result["confidence"] * 100))
        filename = f"fall_{timestamp}_{confidence}.jpg"
        path = self.capture_dir / filename
        if self.bw_snapshot:
            gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            annotated = cv2.cvtColor(gray_frame, cv2.COLOR_GRAY2BGR)
        else:
            annotated = frame.copy()
        self._draw_overlay(annotated, result)
        if cv2.imwrite(str(path), annotated):
            return path
        return None

    def _draw_overlay(self, frame: np.ndarray, result: dict[str, Any]) -> None:
        text_lines = [
            f"person_count: {result['person_count']}",
            f"fall_detected: {result['fall_detected']}",
            f"confidence: {result['confidence']:.2f}",
            f"message: {result['message']}",
        ]
        y = 30
        for line in text_lines:
            cv2.putText(frame, line, (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
            y += 28

        bbox = result.get("bbox")
        if bbox:
            x, y, w, h = bbox
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 0, 255), 2)


def discover_cameras(max_index: int, backend: str) -> list[dict[str, Any]]:
    discovered: list[dict[str, Any]] = []
    backend_map = {
        "default": None,
        "dshow": cv2.CAP_DSHOW,
        "msmf": cv2.CAP_MSMF,
    }
    backend_flag = backend_map.get(backend.lower())

    for index in range(max_index + 1):
        if backend_flag is None:
            cap = cv2.VideoCapture(index)
        else:
            cap = cv2.VideoCapture(index, backend_flag)

        if cap is not None and cap.isOpened():
            width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
            height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
            fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
            ok, _ = cap.read()
            discovered.append(
                {
                    "index": index,
                    "opened": True,
                    "frame_width": width,
                    "frame_height": height,
                    "fps": round(fps, 2),
                    "frame_readable": bool(ok),
                    "backend": backend_name(backend),
                }
            )

        cap.release()

    return discovered


def print_camera_menu(cameras: list[dict[str, Any]]) -> None:
    if not cameras:
        print("No camera found.")
        return

    print("Available cameras:")
    for item in cameras:
        preview = f"{item['frame_width']}x{item['frame_height']} @ {item['fps']} fps"
        readable = "yes" if item["frame_readable"] else "no"
        print(f"  [{item['index']}] backend={item['backend']} preview={preview} readable={readable}")


def choose_camera_interactive(cameras: list[dict[str, Any]]) -> Optional[int]:
    if not cameras:
        return None

    print_camera_menu(cameras)
    default_index = cameras[0]["index"]

    if not sys.stdin.isatty():
        print(f"stdin is not interactive, using camera {default_index}.")
        return default_index

    while True:
        raw = input(f"Select camera index [{default_index}]: ").strip()
        if raw == "":
            return default_index
        try:
            chosen = int(raw)
        except ValueError:
            print("Please input a numeric camera index.")
            continue

        for item in cameras:
            if item["index"] == chosen:
                return chosen

        print("That camera is not in the discovered list.")

def create_app(store: EventStore, camera_monitor: Optional[CameraFallMonitor]) -> Flask:
    app = Flask(__name__)

    @app.get("/health")
    def health() -> tuple[dict[str, Any], int]:
        return {"ok": True, "time_utc": utc_iso_now()}, 200

    @app.post("/trigger/fall")
    def receive_fall_trigger() -> tuple[dict[str, Any], int]:
        payload = request.get_json(silent=True) or {}
        event = EventRecord(
            event_id=str(uuid.uuid4()),
            event_type="esp32_fall_trigger",
            source="esp32",
            received_at_utc=utc_iso_now(),
            received_at_local=local_iso_now(),
            device_id=str(payload.get("device_id")) if payload.get("device_id") is not None else None,
            esp_timestamp_ms=safe_int(payload.get("timestamp")),
            duration_ms=safe_int(payload.get("duration_ms")),
            y_angle=safe_int(payload.get("y_angle")),
            triggered=safe_bool(payload.get("triggered")),
            note="Received fall trigger from ESP32",
            payload=payload,
        )

        stored = store.append(event)
        response = {
            "ok": True,
            "event_id": stored["event_id"],
            "received_at_utc": stored["received_at_utc"],
            "camera_status": camera_monitor.get_status() if camera_monitor else None,
        }
        return jsonify(response), 200

    @app.get("/status")
    def status() -> tuple[dict[str, Any], int]:
        return {
            "ok": True,
            "time_utc": utc_iso_now(),
            "camera": camera_monitor.get_status() if camera_monitor else None,
        }, 200

    return app


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="ESP32 fall trigger receiver and OpenCV fall monitor")
    parser.add_argument("--host", default="0.0.0.0", help="Flask bind host")
    parser.add_argument("--port", type=int, default=5000, help="Flask bind port")
    parser.add_argument("--log-dir", default="logs", help="Directory for CSV and JSONL logs")
    parser.add_argument("--capture-dir", default="captures", help="Directory for fall snapshots")
    parser.add_argument("--camera-index", type=int, default=None, help="Webcam index")
    parser.add_argument("--camera-backend", choices=["default", "dshow", "msmf"], default="dshow", help="OpenCV capture backend")
    parser.add_argument("--scan-limit", type=int, default=10, help="Highest camera index to scan")
    parser.add_argument("--list-cameras", action="store_true", help="List available cameras and exit")
    parser.add_argument("--select-camera", action="store_true", help="Prompt with a CLI menu to choose a camera")
    parser.add_argument("--display", action="store_true", help="Show OpenCV preview window")
    parser.add_argument("--bw-display", action="store_true", help="Show grayscale camera preview window")
    parser.add_argument("--bw-snapshot", action="store_true", help="Save grayscale snapshots for detected events")
    parser.add_argument("--color-detect", action="store_true", help="Use color frames for HOG detection (default is grayscale)")
    parser.add_argument("--no-camera", action="store_true", help="Disable webcam monitoring")
    parser.add_argument("--min-confidence", type=float, default=0.4, help="Minimum HOG confidence for a person candidate")
    parser.add_argument("--aspect-ratio-threshold", type=float, default=1.15, help="Width/height threshold used as a fall clue")
    parser.add_argument("--confirm-frames", type=int, default=3, help="Consecutive frames required before logging a fall")
    parser.add_argument("--cooldown-seconds", type=float, default=10.0, help="Delay between webcam fall logs")
    parser.add_argument("--min-person-area-ratio", type=float, default=0.02, help="Minimum bbox area ratio in a frame to treat as person")
    parser.add_argument("--nms-threshold", type=float, default=0.35, help="NMS threshold for removing overlapped person boxes")
    parser.add_argument("--motion-threshold", type=float, default=8.0, help="Motion threshold used as one fall clue")
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    log_dir = Path(args.log_dir)
    capture_dir = Path(args.capture_dir)
    store = EventStore(log_dir)

    camera_monitor: Optional[CameraFallMonitor] = None
    if not args.no_camera:
        discovered_cameras = discover_cameras(args.scan_limit, args.camera_backend)
        if args.list_cameras:
            print_camera_menu(discovered_cameras)
            return

        selected_index = args.camera_index
        if selected_index is None or args.select_camera:
            selected_index = choose_camera_interactive(discovered_cameras)

        if selected_index is None:
            print("No available camera selected; starting HTTP server without webcam monitoring.")
            args.no_camera = True

        if not args.no_camera and selected_index is not None:
            camera_monitor = CameraFallMonitor(
                store=store,
                camera_index=selected_index,
                display=args.display,
                capture_dir=capture_dir,
                backend=args.camera_backend,
                min_confidence=args.min_confidence,
                aspect_ratio_threshold=args.aspect_ratio_threshold,
                confirm_frames=args.confirm_frames,
                cooldown_seconds=args.cooldown_seconds,
                min_person_area_ratio=args.min_person_area_ratio,
                nms_threshold=args.nms_threshold,
                motion_threshold=args.motion_threshold,
                detect_in_grayscale=not args.color_detect,
                bw_display=args.bw_display,
                bw_snapshot=args.bw_snapshot,
            )
            camera_monitor.start()

    app = create_app(store, camera_monitor)
    try:
        app.run(host=args.host, port=args.port, debug=False, use_reloader=False, threaded=True)
    finally:
        if camera_monitor is not None:
            camera_monitor.stop()


if __name__ == "__main__":
    main()