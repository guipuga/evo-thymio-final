import math
import time
import cv2
import numpy as np


COLOR_SPEC = {
    "orange": ("O", (0, 140, 255), [((0, 88, 95),   (13, 255, 255))]),
    "yellow": ("Y", (0, 230, 255), [((21, 95, 80),  (42, 255, 255))]),
    "green":  ("G", (0, 220, 0),   [((45, 70, 55),  (88, 255, 255))]),
    "blue":   ("B", (255, 140, 0), [((95, 85, 55),  (132, 255, 255))]),
}


class OverheadColorDetector:
    def __init__(self, min_area_px: int = 450, fov_angle_offset_rad: float = 0.0):
        self.min_area_px = min_area_px
        self.fov_angle_offset_rad = fov_angle_offset_rad
        self._kernel = np.ones((5, 5), np.uint8)
        self._small_kernel = np.ones((3, 3), np.uint8)

    def detect_colors(self, frame_bgr: np.ndarray, robot_pose: dict | None = None) -> list[dict]:
        blurred = cv2.GaussianBlur(frame_bgr, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        # Mascara o proprio Thymio para ignorar os LEDs dele
        valid_mask = np.full(frame_bgr.shape[:2], 255, dtype=np.uint8)
        if robot_pose is not None:
            cx, cy = int(robot_pose["center_px"][0]), int(robot_pose["center_px"][1])
            corners = np.array(robot_pose["corners_px"], dtype=np.float32)
            marker_size = float(np.linalg.norm(corners[0] - corners[1]))
            robot_radius_px = int(max(18, marker_size * 1.15))
            cv2.circle(valid_mask, (cx, cy), robot_radius_px, 0, -1)

        detections = []
        for color_name, (letter, bgr_draw, ranges) in COLOR_SPEC.items():
            mask = np.zeros(frame_bgr.shape[:2], dtype=np.uint8)
            for lo, hi in ranges:
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, np.array(lo), np.array(hi)))
            mask = cv2.bitwise_and(mask, valid_mask)
            kernel = self._small_kernel if color_name == "orange" else self._kernel
            min_area = max(45, self.min_area_px // 2) if color_name == "orange" else self.min_area_px
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < min_area:
                    continue
                x, y, w, h = cv2.boundingRect(cnt)
                cx = int(x + w * 0.5)
                cy = int(y + h * 0.5)
                detections.append({
                    "color": color_name,
                    "letter": letter,
                    "draw_bgr": bgr_draw,
                    "center_px": (cx, cy),
                    "bbox": (x, y, w, h),
                    "area_px": float(area),
                })

        detections.sort(key=lambda d: d["area_px"], reverse=True)
        return detections

    def get_frontal_fov_polygon_px(self, robot_pose: dict | None, H: np.ndarray | None) -> np.ndarray | None:
        if robot_pose is None or H is None:
            return None
        try:
            H_inv = np.linalg.inv(H)
        except np.linalg.LinAlgError:
            return None

        x, y = robot_pose["x_m"], robot_pose["y_m"]
        th = robot_pose["theta_rad"] + self.fov_angle_offset_rad
        fx, fy = math.cos(th), math.sin(th)
        lx, ly = -fy, fx

        world_pts = [
            (x + 0.02 * fx + 0.12 * lx, y + 0.02 * fy + 0.12 * ly),
            (x + 0.28 * fx + 0.14 * lx, y + 0.28 * fy + 0.14 * ly),
            (x + 0.28 * fx - 0.14 * lx, y + 0.28 * fy - 0.14 * ly),
            (x + 0.02 * fx - 0.12 * lx, y + 0.02 * fy - 0.12 * ly),
        ]
        px_pts = []
        for wx, wy in world_pts:
            p = H_inv @ np.array([wx, wy, 1.0], dtype=np.float64)
            if abs(p[2]) < 1e-9:
                return None
            px_pts.append([int(p[0] / p[2]), int(p[1] / p[2])])
        return np.array(px_pts, dtype=np.int32)

    def get_color_in_robot_fov(
        self, detections: list[dict], robot_pose: dict | None, H: np.ndarray | None
    ) -> tuple[dict | None, np.ndarray | None]:
        fov_poly = self.get_frontal_fov_polygon_px(robot_pose, H)
        if fov_poly is None:
            return None, None

        # Margem de 10 px para compensar paralaxe da altura de copos/caixas na camara obliqua
        in_fov = [d for d in detections if cv2.pointPolygonTest(fov_poly, d["center_px"], True) >= -10.0]
        if not in_fov:
            return None, fov_poly
        # Escolhe o objeto mais proximo do centro do FOV (evita que uma caixa grande ao fundo ganhe a um copo pequeno a frente)
        fov_cx = float(np.mean(fov_poly[:, 0]))
        fov_cy = float(np.mean(fov_poly[:, 1]))
        in_fov.sort(key=lambda d: math.hypot(d["center_px"][0] - fov_cx, d["center_px"][1] - fov_cy))
        return in_fov[0], fov_poly

    def draw_overlay(
        self,
        vis: np.ndarray,
        detections: list[dict],
        fov_poly: np.ndarray | None = None,
        fov_hit: dict | None = None,
    ) -> np.ndarray:
        if fov_poly is not None:
            fov_col = (0, 255, 0) if fov_hit is not None else (255, 255, 0)
            cv2.polylines(vis, [fov_poly], True, fov_col, 2)

        for d in detections:
            x, y, w, h = d["bbox"]
            cx, cy = d["center_px"]
            bgr = d["draw_bgr"]
            cv2.rectangle(vis, (x, y), (x + w, y + h), bgr, 2)
            cv2.putText(vis, d["letter"], (cx - 12, cy + 10), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 0), 5)
            cv2.putText(vis, d["letter"], (cx - 12, cy + 10), cv2.FONT_HERSHEY_SIMPLEX, 1.1, bgr, 2)
        return vis


if __name__ == "__main__":
    from arena_tracker import LatestFrameStream

    CAMERA_URL = "http://192.168.1.92:8080/video"
    det = OverheadColorDetector(min_area_px=450)
    cap = LatestFrameStream(CAMERA_URL)
    print("Teste de cores (G, R, B, Y, O). Carrega 'q' para sair.")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.02)
                continue
            objs = det.detect_colors(frame)
            vis = det.draw_overlay(frame.copy(), objs)
            cv2.imshow("Teste Cores M3", vis)
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()