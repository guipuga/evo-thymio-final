import math
import threading
import time
import cv2
import numpy as np


class LatestFrameStream:
    """Lê a câmara numa thread separada para eliminar atraso (lag) do buffer."""

    def __init__(self, url: str):
        self.cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.ok = False
        self.frame = None
        self.stopped = False
        self.thread = threading.Thread(target=self._reader, daemon=True)
        if self.cap.isOpened():
            self.thread.start()

    def isOpened(self) -> bool:
        return self.cap.isOpened()

    def _reader(self) -> None:
        while not self.stopped:
            ok, frame = self.cap.read()
            if ok:
                with self.lock:
                    self.ok = True
                    self.frame = frame
            else:
                time.sleep(0.01)

    def read(self):
        with self.lock:
            if not self.ok or self.frame is None:
                return False, None
            return True, self.frame.copy()

    def release(self) -> None:
        self.stopped = True
        if self.thread.is_alive():
            self.thread.join(timeout=1.0)
        self.cap.release()


class ArenaTracker:
    def __init__(
        self,
        arena_width_m: float = 1.2,
        arena_height_m: float = 1.2,
        aruco_id: int = 0,
        corner_ids: tuple[int, int, int, int] = (1, 2, 3, 4),  # TL, TR, BR, BL
        aruco_dict: int = cv2.aruco.DICT_4X4_50,
    ):
        self.arena_width_m = arena_width_m
        self.arena_height_m = arena_height_m
        self.aruco_id = aruco_id
        self.corner_ids = corner_ids

        self.dictionary = cv2.aruco.getPredefinedDictionary(aruco_dict)
        params = cv2.aruco.DetectorParameters()
        params.adaptiveThreshWinSizeMin = 9
        params.adaptiveThreshWinSizeMax = 27
        params.adaptiveThreshWinSizeStep = 9
        params.minMarkerPerimeterRate = 0.015
        params.polygonalApproxAccuracyRate = 0.08
        params.errorCorrectionRate = 0.8
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params)
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

        self.H: np.ndarray | None = None
        self.arena_corners_px: np.ndarray | None = None
        self.last_seen_corners: dict[int, tuple[float, float]] = {}
        self._corner_jump_count: int = 0

    def _update_homography(self, pts_px: np.ndarray) -> None:
        dst = np.array(
            [
                [0.0, 0.0],
                [self.arena_width_m, 0.0],
                [self.arena_width_m, self.arena_height_m],
                [0.0, self.arena_height_m],
            ],
            dtype=np.float32,
        )
        H, _ = cv2.findHomography(pts_px, dst)
        if H is not None:
            self.H = H
            self.arena_corners_px = pts_px.copy()

    def px_to_world(self, pt_px: tuple[float, float]) -> tuple[float, float]:
        vec = np.array([pt_px[0], pt_px[1], 1.0], dtype=np.float64)
        proj = self.H @ vec
        return float(proj[0] / proj[2]), float(proj[1] / proj[2])

    def detect_robot_pose(self, frame_bgr: np.ndarray) -> dict | None:
        gray = self.clahe.apply(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY))
        corners, ids, _ = self.detector.detectMarkers(gray)
        self.last_seen_corners = {}
        if ids is None:
            return None

        robot_corners = None
        for i, raw_id in enumerate(ids.flatten()):
            mid = int(raw_id)
            c = corners[i][0]
            cx, cy = float(c[:, 0].mean()), float(c[:, 1].mean())
            if mid in self.corner_ids:
                self.last_seen_corners[mid] = (cx, cy)
            elif mid == self.aruco_id:
                robot_corners = c

        if len(self.last_seen_corners) == 4:
            new_pts = np.array([self.last_seen_corners[cid] for cid in self.corner_ids], dtype=np.float32)
            if self.arena_corners_px is None:
                self._update_homography(new_pts)
                self._corner_jump_count = 0
            else:
                max_shift = float(np.max(np.linalg.norm(new_pts - self.arena_corners_px, axis=1)))
                if max_shift <= 12.0:
                    smoothed = 0.90 * self.arena_corners_px + 0.10 * new_pts
                    self._update_homography(smoothed)
                    self._corner_jump_count = 0
                else:
                    # Ignora glitches de 1-2 frames nos cantos; so aceita se a camara mexeu mesmo
                    self._corner_jump_count += 1
                    if self._corner_jump_count >= 3:
                        self._update_homography(new_pts)
                        self._corner_jump_count = 0

        if robot_corners is None or self.H is None:
            return None

        center_px = (float(robot_corners[:, 0].mean()), float(robot_corners[:, 1].mean()))
        front_mid_px = (
            float(0.5 * (robot_corners[0, 0] + robot_corners[1, 0])),
            float(0.5 * (robot_corners[0, 1] + robot_corners[1, 1])),
        )
        x_m, y_m = self.px_to_world(center_px)
        fx_m, fy_m = self.px_to_world(front_mid_px)
        theta_rad = math.atan2(fy_m - y_m, fx_m - x_m)

        return {
            "x_m": x_m,
            "y_m": y_m,
            "theta_rad": theta_rad,
            "center_px": center_px,
            "front_mid_px": front_mid_px,
            "corners_px": robot_corners.tolist(),
        }

    def draw_arena_overlay(self, vis: np.ndarray, robot_pose: dict | None = None) -> np.ndarray:
        for cid, (cx, cy) in self.last_seen_corners.items():
            cv2.circle(vis, (int(cx), int(cy)), 7, (0, 255, 0), -1)
            cv2.putText(vis, f"ID{cid}", (int(cx) + 10, int(cy) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        if self.arena_corners_px is not None:
            poly = self.arena_corners_px.astype(np.int32)
            col = (0, 255, 0) if len(self.last_seen_corners) == 4 else (0, 200, 255)
            cv2.polylines(vis, [poly], True, col, 2)

        if robot_pose is not None:
            cx, cy = int(robot_pose["center_px"][0]), int(robot_pose["center_px"][1])
            fx, fy = int(robot_pose["front_mid_px"][0]), int(robot_pose["front_mid_px"][1])
            cv2.circle(vis, (cx, cy), 7, (0, 255, 255), -1)
            cv2.arrowedLine(vis, (cx, cy), (fx, fy), (0, 255, 255), 2, tipLength=0.35)

        return vis


if __name__ == "__main__":
    CAMERA_URL = "http://192.168.1.92:8080/video"
    tracker = ArenaTracker(arena_width_m=1.2, arena_height_m=1.2, aruco_id=0, corner_ids=(1, 2, 3, 4))
    cap = LatestFrameStream(CAMERA_URL)
    print("Teste 4 ArUcos (IDs 1..4) + Thymio (ID 0). Carrega 'q' para sair.")

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.02)
                continue
            pose = tracker.detect_robot_pose(frame)
            vis = tracker.draw_arena_overlay(frame.copy(), pose)
            if tracker.H is not None:
                status = f"ARENA OK ({len(tracker.last_seen_corners)}/4 cantos visiveis)"
                col = (0, 255, 0)
            else:
                missing = [c for c in tracker.corner_ids if c not in tracker.last_seen_corners]
                status = f"Faltam cantos ArUco: {missing}"
                col = (0, 0, 255)
            cv2.putText(vis, status, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
            if pose is not None:
                txt = f"Thymio ID0: ({pose['x_m']:.2f}m, {pose['y_m']:.2f}m, {pose['theta_rad']:.2f}rad)"
                cv2.putText(vis, txt, (12, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

            cv2.imshow("Teste Arena 4 ArUcos", vis)
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()