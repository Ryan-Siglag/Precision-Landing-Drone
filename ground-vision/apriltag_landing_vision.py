#!/usr/bin/env python3
"""
AprilTag ground vision for the Precision Landing Drone.

Pulls frames from the ESP32-S3-CAM MJPEG stream (or a webcam / video file),
detects tag36h11, estimates camera-relative pose, and sends:

    TAG <id> <x> <y> <z> <yawDeg> <visible>

to the drone telnet command link (port 23).

Coordinate frame (camera / body-aligned, downward camera):
  x  meters, right
  y  meters, forward
  z  meters, range (distance to tag)
  yawDeg  tag yaw relative to camera, degrees

Examples:
  python apriltag_landing_vision.py --host 192.168.1.20
  python apriltag_landing_vision.py --source webcam --host 192.168.1.20 --land
  python apriltag_landing_vision.py --source path/to/video.mp4 --host 192.168.1.20
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np

try:
    from pupil_apriltags import Detector
except ImportError:  # pragma: no cover
    print("Install dependencies: pip install -r requirements.txt", file=sys.stderr)
    raise


def load_intrinsics(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    required = ("fx", "fy", "cx", "cy", "tag_size_m")
    for key in required:
        if key not in data:
            raise KeyError(f"Missing '{key}' in {path}")
    return data


def open_capture(source: str, host: str, stream_port: int) -> cv2.VideoCapture:
    if source == "stream":
        url = f"http://{host}:{stream_port}/stream"
        print(f"Opening MJPEG stream {url}")
        cap = cv2.VideoCapture(url)
    elif source == "webcam":
        print("Opening webcam 0")
        cap = cv2.VideoCapture(0)
    else:
        print(f"Opening video file {source}")
        cap = cv2.VideoCapture(source)

    if not cap.isOpened():
        raise RuntimeError(f"Could not open video source '{source}'")
    return cap


class DroneLink:
    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self.sock: Optional[socket.socket] = None

    def connect(self) -> None:
        self.close()
        sock = socket.create_connection((self.host, self.port), timeout=5.0)
        sock.settimeout(0.05)
        self.sock = sock
        print(f"Connected to command link {self.host}:{self.port}")
        try:
            banner = sock.recv(256)
            if banner:
                print(banner.decode("utf-8", errors="replace").strip())
        except socket.timeout:
            pass

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def send_line(self, line: str) -> None:
        if self.sock is None:
            self.connect()
        assert self.sock is not None
        payload = (line.strip() + "\n").encode("utf-8")
        try:
            self.sock.sendall(payload)
        except OSError:
            print("Link lost — reconnecting…")
            self.connect()
            assert self.sock is not None
            self.sock.sendall(payload)


def rotation_yaw_deg(rvec: np.ndarray) -> float:
    """Extract yaw (about camera Z / down) from OpenCV rvec, degrees."""
    rot, _ = cv2.Rodrigues(rvec)
    # Camera looks down: treat yaw as rotation about optical axis approx.
    yaw = math.atan2(rot[1, 0], rot[0, 0])
    return math.degrees(yaw)


def pose_from_detection(
    det,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    tag_size_m: float,
) -> Tuple[float, float, float, float]:
    """
    Return (x, y, z, yawDeg) in meters / degrees.

    pupil-apriltags pose_R / pose_t are available when estimate_tag_pose=True.
    Fallback: solvePnP on corners.
    """
    if getattr(det, "pose_t", None) is not None and getattr(det, "pose_R", None) is not None:
        t = np.asarray(det.pose_t, dtype=np.float64).reshape(3)
        r = np.asarray(det.pose_R, dtype=np.float64).reshape(3, 3)
        # Convert camera-optical (+Z forward) downward-mount into body-style:
        # optical Z -> range, optical X -> right, optical Y -> down.
        # For a nadir camera with X-right Y-down, map Y_down to -forward if
        # the camera +Y points toward the aircraft nose when mounted inverted.
        x = float(t[0])
        y = float(-t[1])  # image-down -> body-forward when camera faces down, top=nose
        z = float(t[2])
        yaw = math.degrees(math.atan2(r[1, 0], r[0, 0]))
        return x, y, z, yaw

    half = tag_size_m / 2.0
    obj_pts = np.array(
        [
            [-half, -half, 0.0],
            [half, -half, 0.0],
            [half, half, 0.0],
            [-half, half, 0.0],
        ],
        dtype=np.float64,
    )
    img_pts = np.asarray(det.corners, dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(
        obj_pts, img_pts, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    if not ok:
        raise RuntimeError("solvePnP failed")
    t = tvec.reshape(3)
    x = float(t[0])
    y = float(-t[1])
    z = float(t[2])
    yaw = rotation_yaw_deg(rvec)
    return x, y, z, yaw


def pick_best_detection(detections):
    if not detections:
        return None
    return max(detections, key=lambda d: d.decision_margin)


def parse_args() -> argparse.Namespace:
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", required=True, help="Drone IP address")
    parser.add_argument("--port", type=int, default=23, help="Command telnet port")
    parser.add_argument("--stream-port", type=int, default=81, help="MJPEG stream port")
    parser.add_argument(
        "--source",
        default="stream",
        help="'stream' (default), 'webcam', or path to a video file",
    )
    parser.add_argument(
        "--intrinsics",
        type=Path,
        default=here / "camera_intrinsics.json",
        help="Camera intrinsics JSON",
    )
    parser.add_argument("--family", default="tag36h11", help="AprilTag family")
    parser.add_argument("--rate-hz", type=float, default=15.0, help="Max TAG send rate")
    parser.add_argument("--land", action="store_true", help="Send LAND after connect")
    parser.add_argument("--show", action="store_true", help="Show annotated preview window")
    parser.add_argument("--tag-id", type=int, default=-1, help="Only use this tag id (-1 = any)")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    intr = load_intrinsics(args.intrinsics)
    camera_matrix = np.array(
        [[intr["fx"], 0.0, intr["cx"]], [0.0, intr["fy"], intr["cy"]], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    dist_coeffs = np.zeros(5)
    tag_size = float(intr["tag_size_m"])

    detector = Detector(
        families=args.family,
        nthreads=2,
        quad_decimate=2.0,
        quad_sigma=0.0,
        refine_edges=1,
        decode_sharpening=0.25,
    )

    cap = open_capture(args.source, args.host, args.stream_port)
    link = DroneLink(args.host, args.port)
    link.connect()
    if args.land:
        link.send_line("LAND")

    min_period = 1.0 / max(args.rate_hz, 1.0)
    last_send = 0.0
    lost_streak = 0

    print("Running — Ctrl+C to stop")
    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                lost_streak += 1
                if lost_streak > 30:
                    print("No frames — retrying capture…")
                    cap.release()
                    time.sleep(0.5)
                    cap = open_capture(args.source, args.host, args.stream_port)
                    lost_streak = 0
                continue
            lost_streak = 0

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            detections = detector.detect(
                gray,
                estimate_tag_pose=True,
                camera_params=(intr["fx"], intr["fy"], intr["cx"], intr["cy"]),
                tag_size=tag_size,
            )

            if args.tag_id >= 0:
                detections = [d for d in detections if int(d.tag_id) == args.tag_id]

            best = pick_best_detection(detections)
            now = time.time()
            if now - last_send >= min_period:
                if best is None:
                    link.send_line("TAG 0 0 0 0 0 0")
                else:
                    try:
                        x, y, z, yaw = pose_from_detection(
                            best, camera_matrix, dist_coeffs, tag_size
                        )
                        line = f"TAG {int(best.tag_id)} {x:.4f} {y:.4f} {z:.4f} {yaw:.2f} 1"
                        link.send_line(line)
                        print(line)
                    except Exception as exc:  # noqa: BLE001
                        print(f"Pose failed: {exc}")
                        link.send_line("TAG 0 0 0 0 0 0")
                last_send = now

            if args.show:
                draw = frame.copy()
                for det in detections:
                    pts = det.corners.astype(int)
                    cv2.polylines(draw, [pts], True, (0, 255, 0), 2)
                    c = det.center.astype(int)
                    cv2.putText(
                        draw,
                        f"id={det.tag_id}",
                        (c[0] + 6, c[1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        1,
                        cv2.LINE_AA,
                    )
                cv2.imshow("apriltag_landing_vision", draw)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        link.send_line("TAG 0 0 0 0 0 0")
        link.close()
        cap.release()
        if args.show:
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
