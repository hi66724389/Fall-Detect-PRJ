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
from ultralytics import YOLO


# COCO keypoint index for pose models
KP_LEFT_SHOULDER = 5
KP_RIGHT_SHOULDER = 6
KP_LEFT_HIP = 11
KP_RIGHT_HIP = 12
KP_LEFT_KNEE = 13
KP_RIGHT_KNEE = 14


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


class YoloCameraFallMonitor:
    def __init__(
        self,
        store: EventStore,
        camera_index: int,
        display: bool,
        bw_display: bool,
        bw_snapshot: bool,
        capture_dir: Path,
        backend: str,
        model_path: str,
        yolo_conf: float,
        yolo_iou: float,
        aspect_ratio_threshold: float,
        pose_score_threshold: float,
        confirm_frames: int,
        cooldown_seconds: float,
        device: str,
        dual_window_seconds: float = 5.0,
        status_window: bool = False,
    ) -> None:
        self.store = store
        self.camera_index = camera_index
        self.display = display
        self.bw_display = bw_display
        self.bw_snapshot = bw_snapshot
        self.capture_dir = capture_dir
        self.backend = backend
        self.yolo_conf = yolo_conf
        self.yolo_iou = yolo_iou
        self.aspect_ratio_threshold = aspect_ratio_threshold
        self.pose_score_threshold = pose_score_threshold
        self.confirm_frames = max(1, confirm_frames)
        self.cooldown_seconds = max(0.0, cooldown_seconds)
        self.device = device
        self.dual_window_seconds = float(dual_window_seconds)
        self.status_window = bool(status_window)

        self.model = YOLO(model_path)
        self.model_path = model_path
        self.is_pose_model = "pose" in Path(model_path).name.lower()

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
            "model": model_path,
            "pose_mode": self.is_pose_model,
        }
        # Track ESP32 trigger and dual-confirmation timestamps
        self.latest_status.update({
            "esp32_trigger_at": None,
            "esp32_trigger_received": False,
            "last_dual_confirmed_at": None,
        })
        self._consecutive_fall_frames = 0
        self._last_alert_at = 0.0
        self.capture_dir.mkdir(parents=True, exist_ok=True)

    def start(self) -> None:
        if self.running:
            return
        self.running = True
        self.thread = threading.Thread(target=self._run, name="YoloCameraFallMonitor", daemon=True)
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
            return cv2.VideoCapture(self.camera_index)
        return cv2.VideoCapture(self.camera_index, backend_flag)

    def _run(self) -> None:
        cap = self._open_camera()
        if not cap.isOpened():
            with self.lock:
                self.latest_status.update({"running": False, "message": "camera open failed"})
            return

        with self.lock:
            self.latest_status.update({"running": True, "message": "camera started"})

        while self.running:
            ok, frame = cap.read()
            if not ok or frame is None:
                with self.lock:
                    self.latest_status.update({"message": "frame read failed"})
                time.sleep(0.1)
                continue

            now = utc_iso_now()
            result = self._detect_fall(frame)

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
                    source="yolo",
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
                        "pose_lie_score": result.get("pose_lie_score"),
                        "model": self.model_path,
                    },
                )
                stored = self.store.append(event)
                with self.lock:
                    self.latest_status["last_event_id"] = stored["event_id"]
                    self.latest_status["snapshot_path"] = str(snapshot_path) if snapshot_path else None

                # Attempt dual-confirmation logging using any recent ESP32 payload
                try:
                    with self.lock:
                        esp_payload = self.latest_status.get('esp32_last_payload')
                    if esp_payload:
                        # pass frame and result so method can save snapshot if needed
                        self._try_log_dual_confirmation(esp_payload, now_iso=now, frame=frame, result=result)
                except Exception:
                    pass

            if self.display or self.status_window:
                # Annotated camera view
                if self.display:
                    if self.bw_display:
                        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                        annotated = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                    else:
                        annotated = frame.copy()
                    self._draw_overlay(annotated, result)
                    cv2.imshow("YOLO Fall Monitor", annotated)

                # Separate text-only status window
                if self.status_window:
                    status_lines, _ = self._get_status_lines(result)
                    try:
                        fw = int(frame.shape[1]) if hasattr(frame, 'shape') and frame is not None else 480
                    except Exception:
                        fw = 480
                    line_h = 32
                    h = max(120, 20 + len(status_lines) * line_h + 20)
                    status_img = np.zeros((h, fw, 3), dtype=np.uint8)
                    status_img[:] = (20, 20, 20)
                    y0 = 30
                    fall = result.get('fall_detected', False)
                    text_color = (0, 0, 255) if fall else (0, 255, 0)
                    for line in status_lines:
                        cv2.putText(status_img, line, (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.9, text_color, 2, cv2.LINE_AA)
                        y0 += line_h
                    cv2.imshow("YOLO Status", status_img)

                if cv2.waitKey(1) & 0xFF == ord("q"):
                    self.running = False
                    break

        cap.release()
        if self.display or self.status_window:
            cv2.destroyAllWindows()
        with self.lock:
            self.latest_status["running"] = False
            self.latest_status["message"] = "camera stopped"

    def _can_emit_alert(self) -> bool:
        if self.cooldown_seconds <= 0:
            return True
        return (time.time() - self._last_alert_at) >= self.cooldown_seconds

    def _detect_fall(self, frame: np.ndarray) -> dict[str, Any]:
        # YOLO runs on BGR numpy frames directly.
        results = self.model.predict(
            source=frame,
            conf=self.yolo_conf,
            iou=self.yolo_iou,
            classes=[0],  # person
            device=self.device,
            verbose=False,
        )
        if not results:
            return {
                "person_count": 0,
                "fall_detected": False,
                "confidence": 0.0,
                "bbox": None,
                "pose_lie_score": 0.0,
                "message": "no result",
            }

        result = results[0]
        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            self._consecutive_fall_frames = 0
            return {
                "person_count": 0,
                "fall_detected": False,
                "confidence": 0.0,
                "bbox": None,
                "pose_lie_score": 0.0,
                "message": "no person detected",
            }

        xyxy = boxes.xyxy.detach().cpu().numpy()
        confs = boxes.conf.detach().cpu().numpy()

        # Pick highest confidence person bbox
        best_idx = int(np.argmax(confs))
        x1, y1, x2, y2 = [int(v) for v in xyxy[best_idx]]
        w = max(1, x2 - x1)
        h = max(1, y2 - y1)
        ratio = float(w) / float(h)

        bbox_fall_score = 1.0 if ratio >= self.aspect_ratio_threshold else 0.0
        pose_lie_score = self._pose_lie_score(result, best_idx)
        pose_pass = 1.0 if pose_lie_score >= self.pose_score_threshold else 0.0

        # Weighted fusion of bbox shape + pose clue + detector confidence
        detect_conf = float(confs[best_idx])
        fused_score = (bbox_fall_score * 0.45) + (pose_pass * 0.4) + (detect_conf * 0.15)

        if fused_score >= 0.6:
            self._consecutive_fall_frames += 1
        else:
            self._consecutive_fall_frames = 0

        fall_detected = self._consecutive_fall_frames >= self.confirm_frames

        return {
            "person_count": int(len(confs)),
            "fall_detected": fall_detected,
            "confidence": round(float(min(1.0, fused_score)), 4),
            "bbox": [x1, y1, w, h],
            "pose_lie_score": round(float(pose_lie_score), 4),
            "message": "fall candidate" if fall_detected else "normal",
        }

    def _pose_lie_score(self, result: Any, person_index: int) -> float:
        if not self.is_pose_model:
            return 0.0

        if result.keypoints is None or result.keypoints.xy is None:
            return 0.0

        kxy = result.keypoints.xy.detach().cpu().numpy()
        if person_index >= len(kxy):
            return 0.0

        pts = kxy[person_index]
        needed = [
            KP_LEFT_SHOULDER,
            KP_RIGHT_SHOULDER,
            KP_LEFT_HIP,
            KP_RIGHT_HIP,
            KP_LEFT_KNEE,
            KP_RIGHT_KNEE,
        ]
        if any(idx >= len(pts) for idx in needed):
            return 0.0

        ls = pts[KP_LEFT_SHOULDER]
        rs = pts[KP_RIGHT_SHOULDER]
        lh = pts[KP_LEFT_HIP]
        rh = pts[KP_RIGHT_HIP]
        lk = pts[KP_LEFT_KNEE]
        rk = pts[KP_RIGHT_KNEE]

        shoulder_mid = (ls + rs) / 2.0
        hip_mid = (lh + rh) / 2.0
        knee_mid = (lk + rk) / 2.0

        torso_vec = hip_mid - shoulder_mid
        leg_vec = knee_mid - hip_mid

        # Lying tends to show smaller vertical span compared to horizontal spread.
        torso_horizontalness = abs(torso_vec[0]) / max(1.0, abs(torso_vec[1]))
        leg_horizontalness = abs(leg_vec[0]) / max(1.0, abs(leg_vec[1]))

        torso_score = min(1.0, torso_horizontalness / 2.2)
        leg_score = min(1.0, leg_horizontalness / 2.2)
        return float((torso_score * 0.6) + (leg_score * 0.4))

    def _save_snapshot(self, frame: np.ndarray, result: dict[str, Any]) -> Optional[Path]:
        timestamp = utc_now().strftime("%Y%m%d_%H%M%S")
        confidence = int(round(result["confidence"] * 100))
        filename = f"yolo_fall_{timestamp}_{confidence}.jpg"
        path = self.capture_dir / filename

        if self.bw_snapshot:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            annotated = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        else:
            annotated = frame.copy()

        self._draw_overlay(annotated, result)
        if cv2.imwrite(str(path), annotated):
            return path
        return None

    def _get_status_lines(self, result: dict[str, Any]) -> tuple[list[str], tuple[int,int,int]]:
        # Build status lines and primary color for the status (fall vs normal)
        status_lines: list[str] = []
        fall = result.get('fall_detected', False)
        fall_str = 'FALL' if fall else 'normal'
        fall_color = (0,0,255) if fall else (0,200,0)
        status_lines.append(f"Status: {fall_str}")
        status_lines.append(f"Person count: {result.get('person_count',0)}")
        status_lines.append(f"Confidence: {result.get('confidence',0.0):.2f}")
        if 'pose_lie_score' in result:
            status_lines.append(f"Pose score: {result['pose_lie_score']:.2f}")
        if 'message' in result:
            status_lines.append(f"Message: {result['message']}")

        if hasattr(self, 'latest_status'):
            last_event = self.latest_status.get('last_event_id')
            last_time = self.latest_status.get('last_frame_at')
            esp_ts = self.latest_status.get('esp32_trigger_at')
            esp_flag = bool(self.latest_status.get('esp32_trigger_received'))
            last_dual = self.latest_status.get('last_dual_confirmed_at')

            if esp_ts:
                try:
                    esp_dt = datetime.fromisoformat(esp_ts)
                    delta = utc_now() - esp_dt
                    secs = int(delta.total_seconds())
                    ago = f"{secs}s ago"
                except Exception:
                    ago = ""
                status_lines.append(f"ESP32 trigger: {'YES' if esp_flag else 'YES'} {esp_ts} ({ago})")
            else:
                status_lines.append("ESP32 trigger: NO")

            if last_dual:
                status_lines.append(f"Last dual-confirmed: {last_dual}")
            else:
                status_lines.append("Last dual-confirmed: None")

            if last_event:
                status_lines.append(f"Last event: {last_event}")
            if last_time:
                status_lines.append(f"Last frame: {last_time[-8:]}")

        return status_lines, fall_color

    def _try_log_dual_confirmation(self, esp_stored: Optional[dict], now_iso: Optional[str] = None, frame: Optional[np.ndarray] = None, result: Optional[dict] = None) -> Optional[dict]:
        """Attempt to log a dual-confirmed event when camera and ESP32 timestamps are within the configured window.

        Returns stored event dict if logged, else None.
        """
        try:
            with self.lock:
                fall_detected = bool(self.latest_status.get('fall_detected', False))
                last_frame_at = self.latest_status.get('last_frame_at')
                last_dual = self.latest_status.get('last_dual_confirmed_at')
                existing_snapshot = self.latest_status.get('snapshot_path')

            if not fall_detected or not last_frame_at:
                return None

            # avoid duplicate dual logging if recently logged
            if last_dual:
                try:
                    last_dual_dt = datetime.fromisoformat(last_dual)
                    if now_iso:
                        now_dt = datetime.fromisoformat(now_iso)
                    else:
                        now_dt = utc_now()
                    if abs((now_dt - last_dual_dt).total_seconds()) <= float(self.dual_window_seconds):
                        return None
                except Exception:
                    pass

            # determine esp datetime
            esp_dt = None
            if esp_stored:
                esp_ms = safe_int(esp_stored.get('esp_timestamp_ms'))
                if esp_ms:
                    try:
                        esp_dt = datetime.fromtimestamp(esp_ms / 1000.0, tz=timezone.utc)
                    except Exception:
                        esp_dt = None
                else:
                    # fallback to stored received time
                    try:
                        esp_dt = datetime.fromisoformat(esp_stored.get('received_at_utc'))
                    except Exception:
                        esp_dt = None

            # fallback: use camera's stored esp timestamp string (if any)
            if not esp_dt:
                try:
                    with self.lock:
                        esp_ts = self.latest_status.get('esp32_trigger_at')
                    if esp_ts:
                        esp_dt = datetime.fromisoformat(esp_ts)
                except Exception:
                    esp_dt = None

            if not esp_dt:
                return None

            try:
                last_frame_dt = datetime.fromisoformat(last_frame_at)
            except Exception:
                return None

            if abs((last_frame_dt - esp_dt).total_seconds()) > float(self.dual_window_seconds):
                return None

            # Prepare snapshot - prefer existing saved snapshot, else save now if frame provided
            snapshot_path = existing_snapshot
            if not snapshot_path and frame is not None and result is not None:
                sp = self._save_snapshot(frame, result)
                snapshot_path = str(sp) if sp else None

            # prepare event record
            payload = {
                'camera': result if result is not None else {
                    'person_count': self.latest_status.get('person_count'),
                    'confidence': self.latest_status.get('confidence'),
                    'bbox': self.latest_status.get('bbox'),
                },
                'esp': esp_stored,
            }

            event = EventRecord(
                event_id=str(uuid.uuid4()),
                event_type='dual_fall_confirmed',
                source='dual',
                received_at_utc=utc_iso_now(),
                received_at_local=local_iso_now(),
                device_id=str(esp_stored.get('device_id')) if esp_stored and esp_stored.get('device_id') else None,
                esp_timestamp_ms=safe_int(esp_stored.get('esp_timestamp_ms')) if esp_stored else None,
                webcam_fall_detected=True,
                webcam_confidence=float(payload['camera'].get('confidence') if payload['camera'] else 0.0),
                snapshot_path=str(snapshot_path) if snapshot_path else None,
                note='Dual confirmation: camera + ESP32',
                payload=payload,
            )

            stored = self.store.append(event)

            with self.lock:
                self.latest_status['last_dual_confirmed_at'] = stored.get('received_at_utc')
                self.latest_status['last_event_id'] = stored.get('event_id')

            return stored
        except Exception:
            return None

    def _try_log_dual_confirmation(self, esp_stored: Optional[dict], now_iso: Optional[str] = None, frame: Optional[np.ndarray] = None, result: Optional[dict] = None) -> Optional[dict]:
        """Attempt to log a dual-confirmed event when camera and ESP32 timestamps are within the configured window.

        Returns stored event dict if logged, else None.
        """
        try:
            with self.lock:
                fall_detected = bool(self.latest_status.get('fall_detected', False))
                last_frame_at = self.latest_status.get('last_frame_at')
                last_dual = self.latest_status.get('last_dual_confirmed_at')
                existing_snapshot = self.latest_status.get('snapshot_path')

            if not fall_detected or not last_frame_at:
                return None

            # avoid duplicate dual logging if recently logged
            if last_dual:
                try:
                    last_dual_dt = datetime.fromisoformat(last_dual)
                    if now_iso:
                        now_dt = datetime.fromisoformat(now_iso)
                    else:
                        now_dt = utc_now()
                    if abs((now_dt - last_dual_dt).total_seconds()) <= float(self.dual_window_seconds):
                        return None
                except Exception:
                    pass

            # determine esp datetime
            esp_dt = None
            if esp_stored:
                esp_ms = safe_int(esp_stored.get('esp_timestamp_ms'))
                if esp_ms:
                    try:
                        esp_dt = datetime.fromtimestamp(esp_ms / 1000.0, tz=timezone.utc)
                    except Exception:
                        esp_dt = None
                else:
                    # fallback to stored received time
                    try:
                        esp_dt = datetime.fromisoformat(esp_stored.get('received_at_utc'))
                    except Exception:
                        esp_dt = None

            # fallback: use camera's stored esp timestamp string (if any)
            if not esp_dt:
                try:
                    with self.lock:
                        esp_ts = self.latest_status.get('esp32_trigger_at')
                    if esp_ts:
                        esp_dt = datetime.fromisoformat(esp_ts)
                except Exception:
                    esp_dt = None

            if not esp_dt:
                return None

            try:
                last_frame_dt = datetime.fromisoformat(last_frame_at)
            except Exception:
                return None

            if abs((last_frame_dt - esp_dt).total_seconds()) > float(self.dual_window_seconds):
                return None

            # Prepare snapshot - prefer existing saved snapshot, else save now if frame provided
            snapshot_path = existing_snapshot
            if not snapshot_path and frame is not None and result is not None:
                sp = self._save_snapshot(frame, result)
                snapshot_path = str(sp) if sp else None

            # prepare event record
            payload = {
                'camera': result if result is not None else {
                    'person_count': self.latest_status.get('person_count'),
                    'confidence': self.latest_status.get('confidence'),
                    'bbox': self.latest_status.get('bbox'),
                },
                'esp': esp_stored,
            }

            event = EventRecord(
                event_id=str(uuid.uuid4()),
                event_type='dual_fall_confirmed',
                source='dual',
                received_at_utc=utc_iso_now(),
                received_at_local=local_iso_now(),
                device_id=str(esp_stored.get('device_id')) if esp_stored and esp_stored.get('device_id') else None,
                esp_timestamp_ms=safe_int(esp_stored.get('esp_timestamp_ms')) if esp_stored else None,
                webcam_fall_detected=True,
                webcam_confidence=float(payload['camera'].get('confidence') if payload['camera'] else 0.0),
                snapshot_path=str(snapshot_path) if snapshot_path else None,
                note='Dual confirmation: camera + ESP32',
                payload=payload,
            )

            stored = self.store.append(event)

            with self.lock:
                self.latest_status['last_dual_confirmed_at'] = stored.get('received_at_utc')
                self.latest_status['last_event_id'] = stored.get('event_id')

            return stored
        except Exception:
            return None

    def _draw_overlay(self, frame: np.ndarray, result: dict[str, Any]) -> None:
        # Draw overlay text on annotated frame
        status_lines, _ = self._get_status_lines(result)
        fall = result.get('fall_detected', False)
        text_color = (0, 0, 255) if fall else (0, 255, 0)
        yy = 30
        for line in status_lines:
            cv2.putText(frame, line, (20, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.7, text_color, 2, cv2.LINE_AA)
            yy += 28
        bbox = result.get("bbox")
        if bbox:
            x, by, w, h = bbox
            cv2.rectangle(frame, (x, by), (x + w, by + h), (0, 0, 255), 2)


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


def create_app(store: EventStore, camera_monitor: Optional[YoloCameraFallMonitor]) -> Flask:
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

        # Update camera monitor status with ESP32 trigger timestamp (prefer device timestamp if provided)
        if camera_monitor:
            try:
                # compute esp iso time using device timestamp if available
                esp_iso = stored.get("received_at_utc")
                try:
                    esp_ms = safe_int(stored.get("esp_timestamp_ms"))
                    if esp_ms:
                        esp_iso = datetime.fromtimestamp(esp_ms / 1000.0, tz=timezone.utc).isoformat(timespec="seconds")
                except Exception:
                    pass

                with camera_monitor.lock:
                    camera_monitor.latest_status["esp32_trigger_at"] = esp_iso
                    camera_monitor.latest_status["esp32_trigger_received"] = True
                    camera_monitor.latest_status["esp32_last_payload"] = stored

                # try dual-confirm logging (camera side will also attempt later if needed)
                try:
                    camera_monitor._try_log_dual_confirmation(stored, now_iso=esp_iso, frame=None, result=None)
                except Exception:
                    pass
            except Exception:
                pass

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
    parser = argparse.ArgumentParser(description="YOLO fork for ESP32 fall trigger receiver and webcam monitoring")
    parser.add_argument("--host", default="0.0.0.0", help="Flask bind host")
    parser.add_argument("--port", type=int, default=5001, help="Flask bind port")
    parser.add_argument("--log-dir", default="logs_yolo", help="Directory for CSV and JSONL logs")
    parser.add_argument("--capture-dir", default="captures_yolo", help="Directory for fall snapshots")

    parser.add_argument("--camera-index", type=int, default=None, help="Webcam index")
    parser.add_argument("--camera-backend", choices=["default", "dshow", "msmf"], default="msmf", help="OpenCV capture backend")
    parser.add_argument("--scan-limit", type=int, default=10, help="Highest camera index to scan")
    parser.add_argument("--list-cameras", action="store_true", help="List available cameras and exit")
    parser.add_argument("--preview-only", action="store_true", help="只開啟觀景窗預覽，不做偵測與記錄")
    parser.add_argument("--status-window", action="store_true", help="Show separate status window (text-only)")
    parser.add_argument("--dual-window-seconds", type=float, default=5.0, help="Seconds window to consider ESP32+camera as same event")
    parser.add_argument("--select-camera", action="store_true", help="Prompt with a CLI menu to choose camera")
    parser.add_argument("--display", action="store_true", help="Show camera preview window")
    parser.add_argument("--bw-display", action="store_true", help="Show grayscale preview")
    parser.add_argument("--bw-snapshot", action="store_true", help="Save grayscale snapshots")
    parser.add_argument("--no-camera", action="store_true", help="Disable webcam monitoring")

    parser.add_argument("--yolo-model", default="models/yolov8n-pose.pt", help="Path to YOLO model weight file")
    parser.add_argument("--yolo-conf", type=float, default=0.4, help="YOLO confidence threshold")
    parser.add_argument("--yolo-iou", type=float, default=0.5, help="YOLO NMS IoU threshold")
    parser.add_argument("--yolo-device", default="cpu", help="YOLO device, e.g. cpu or 0")

    parser.add_argument("--aspect-ratio-threshold", type=float, default=1.2, help="BBox width/height ratio threshold for lying clue")
    parser.add_argument("--pose-score-threshold", type=float, default=0.55, help="Pose lie score threshold")
    parser.add_argument("--confirm-frames", type=int, default=4, help="Consecutive frames required before logging a fall")
    parser.add_argument("--cooldown-seconds", type=float, default=10.0, help="Delay between webcam fall logs")

    return parser.parse_args()


def main() -> None:
    args = parse_args()


    if args.preview_only:
        # 只開啟觀景窗預覽，不做偵測與記錄
        cam_idx = args.camera_index if args.camera_index is not None else 0
        backend = args.camera_backend
        import cv2
        cap = cv2.VideoCapture(cam_idx, cv2.CAP_DSHOW if backend=="dshow" else cv2.CAP_MSMF if backend=="msmf" else 0)
        if not cap.isOpened():
            print(f"[錯誤] 無法開啟鏡頭 {cam_idx} (backend={backend})")
            return
        print(f"[預覽模式] Camera {cam_idx} (backend={backend})，按 q 離開。")
        while True:
            ret, frame = cap.read()
            if not ret:
                print("[錯誤] 無法讀取影像")
                break
            cv2.imshow("Camera Preview", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        cap.release()
        cv2.destroyAllWindows()
        return

    store = EventStore(Path(args.log_dir))

    camera_monitor: Optional[YoloCameraFallMonitor] = None
    if not args.no_camera:
        discovered = discover_cameras(args.scan_limit, args.camera_backend)
        if args.list_cameras:
            print_camera_menu(discovered)
            return

        selected_index = args.camera_index
        if selected_index is None or args.select_camera:
            selected_index = choose_camera_interactive(discovered)

        if selected_index is None:
            print("No available camera selected; starting HTTP server without webcam monitoring.")
            args.no_camera = True

        if not args.no_camera and selected_index is not None:
            camera_monitor = YoloCameraFallMonitor(
                store=store,
                camera_index=selected_index,
                display=args.display,
                bw_display=args.bw_display,
                bw_snapshot=args.bw_snapshot,
                capture_dir=Path(args.capture_dir),
                backend=args.camera_backend,
                model_path=args.yolo_model,
                yolo_conf=args.yolo_conf,
                yolo_iou=args.yolo_iou,
                aspect_ratio_threshold=args.aspect_ratio_threshold,
                pose_score_threshold=args.pose_score_threshold,
                confirm_frames=args.confirm_frames,
                cooldown_seconds=args.cooldown_seconds,
                device=args.yolo_device,
                dual_window_seconds=args.dual_window_seconds,
                status_window=args.status_window,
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
