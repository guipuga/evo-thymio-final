import math
import time
import cv2
import numpy as np


def _ir_raw_to_dist_m(raw: int) -> float:
    return max(0.02, min(0.14, 0.135 - (raw / 4500.0) * 0.115))


class VirtualIRMap:
    """Mapa virtual 2D em pontos do que o Thymio esta a detetar pelos sensores IR."""

    SENSOR_ANGLES_RAD = [0.70, 0.35, 0.0, -0.35, -0.70]  # esquerda -> direita no referencial do robot
    ROBOT_RADIUS_M = 0.054
    IR_HIT_THRESH = 900
    IR_MAX_RANGE_M = 0.14

    def __init__(
        self,
        arena_w_m: float = 1.0,
        arena_h_m: float = 1.0,
        border_margin_m: float = 0.14,
        fov_angle_offset_rad: float = 0.0,
        cell_m: float = 0.006,
    ):
        self.arena_w_m = arena_w_m
        self.arena_h_m = arena_h_m
        self.border_margin_m = border_margin_m
        self.fov_angle_offset_rad = fov_angle_offset_rad
        self.cell_m = cell_m

        self.map_points: dict[tuple[int, int], tuple[float, float]] = {}
        self.scan_points: dict[tuple[int, int], tuple[float, float]] = {}
        self.robot_trail: list[tuple[float, float]] = []
        self.labels: list[dict] = []

        self.last_pose: dict | None = None
        self.last_pose_t: float = 0.0
        self.last_ir: list[int] | None = None
        self._in_scan = False

        self._bg_cache_key: tuple[int, int] | None = None
        self._bg_cache: np.ndarray | None = None
        self._geom: tuple[int, int, float, int, int] = (0, 0, 1.0, 0, 0)

    def clear(self) -> None:
        self.map_points.clear()
        self.scan_points.clear()
        self.robot_trail.clear()
        self.labels.clear()
        self._in_scan = False

    def _cell_key(self, x_m: float, y_m: float) -> tuple[int, int]:
        return (int(math.floor(x_m / self.cell_m)), int(math.floor(y_m / self.cell_m)))

    def _in_bounds(self, x_m: float, y_m: float, tol: float = 0.08) -> bool:
        return (-tol <= x_m <= self.arena_w_m + tol) and (-tol <= y_m <= self.arena_h_m + tol)

    def update(
        self,
        cam_pose: dict | None,
        ir: list[int] | None,
        state: str = "",
        scan_phase: str = "",
    ) -> None:
        if state == "INSPECT_SCAN" and not self._in_scan:
            self.scan_points.clear()
            self._in_scan = True
        elif state != "INSPECT_SCAN":
            self._in_scan = False

        if cam_pose is not None:
            now = time.monotonic()
            x_m, y_m = cam_pose["x_m"], cam_pose["y_m"]
            # Ignora saltos impossiveis de 1 frame do ArUco (> 14 cm em < 0.6s) para nao criar pontos fantasma
            if (
                self.last_pose is not None
                and (now - self.last_pose_t) < 0.6
                and math.hypot(x_m - self.last_pose["x_m"], y_m - self.last_pose["y_m"]) > 0.14
            ):
                cam_pose = None
            else:
                self.last_pose = cam_pose
                self.last_pose_t = now
                if self._in_bounds(x_m, y_m):
                    if not self.robot_trail or math.hypot(
                        x_m - self.robot_trail[-1][0], y_m - self.robot_trail[-1][1]
                    ) >= 0.015:
                        self.robot_trail.append((x_m, y_m))
                        if len(self.robot_trail) > 800:
                            self.robot_trail.pop(0)

        if ir is not None:
            self.last_ir = list(ir)

        if cam_pose is None or ir is None or len(ir) < 5:
            return

        rx, ry = cam_pose["x_m"], cam_pose["y_m"]
        th = cam_pose["theta_rad"] + self.fov_angle_offset_rad

        for idx in range(5):
            raw = ir[idx]
            if raw < self.IR_HIT_THRESH:
                continue
            dist_m = self.ROBOT_RADIUS_M + _ir_raw_to_dist_m(raw)
            # No referencial da camara (+Y para baixo), +angulo roda para a direita;
            # os sensores IR 0..4 vao da esquerda (+0.70) para a direita (-0.70), logo subtraimos.
            ang = th - self.SENSOR_ANGLES_RAD[idx]
            px = rx + dist_m * math.cos(ang)
            py = ry + dist_m * math.sin(ang)
            if not self._in_bounds(px, py):
                continue
            key = self._cell_key(px, py)
            self.map_points[key] = (px, py)
            if state == "INSPECT_SCAN" and scan_phase in ("CENTER", "SAMPLE", ""):
                self.scan_points[key] = (px, py)

    def add_inspection_label(
        self,
        shape: str,
        status: str,
        color: str | None = None,
        matched: bool = False,
        obj_id: int | None = None,
    ) -> None:
        if not self.scan_points:
            return
        pts = list(self.scan_points.values())
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        prefix = f"#{obj_id} " if obj_id is not None else ""
        tag = shape if shape != "desconhecido" else "?"
        if color:
            tag = f"{prefix}{tag} ({color[0].upper()})"
        else:
            tag = f"{prefix}{tag}"
        entry = {
            "obj_id": obj_id,
            "x_m": cx,
            "y_m": cy,
            "text": tag,
            "matched": matched,
            "confirmed": status == "CONFIRMED",
        }
        if obj_id is not None:
            for i, lbl in enumerate(self.labels):
                if lbl.get("obj_id") == obj_id:
                    self.labels[i] = entry
                    return
        self.labels.append(entry)

    def _ensure_background(self, target_h: int) -> np.ndarray:
        header_h = 34
        footer_h = 30
        pad = 18
        avail_h = max(140, target_h - header_h - footer_h - 2 * pad)
        aspect = self.arena_w_m / max(1e-6, self.arena_h_m)
        panel_w = max(360, int(round(avail_h * aspect)) + 2 * pad)

        cache_key = (target_h, panel_w)
        if self._bg_cache_key == cache_key and self._bg_cache is not None:
            return self._bg_cache

        bg = np.full((target_h, panel_w, 3), (26, 21, 17), dtype=np.uint8)
        px_per_m = min((panel_w - 2 * pad) / self.arena_w_m, avail_h / self.arena_h_m)
        arena_px_w = int(round(self.arena_w_m * px_per_m))
        arena_px_h = int(round(self.arena_h_m * px_per_m))
        ox = (panel_w - arena_px_w) // 2
        oy = header_h + pad + (avail_h - arena_px_h) // 2

        self._geom = (ox, oy, px_per_m, panel_w, target_h)

        # Fundo da arena
        cv2.rectangle(bg, (ox, oy), (ox + arena_px_w, oy + arena_px_h), (38, 31, 25), -1)

        # Grelha de 20 cm
        step_m = 0.2
        x = step_m
        while x < self.arena_w_m - 1e-6:
            gx = int(round(ox + x * px_per_m))
            cv2.line(bg, (gx, oy), (gx, oy + arena_px_h), (58, 49, 41), 1)
            x += step_m
        y = step_m
        while y < self.arena_h_m - 1e-6:
            gy = int(round(oy + y * px_per_m))
            cv2.line(bg, (ox, gy), (ox + arena_px_w, gy), (58, 49, 41), 1)
            y += step_m

        # Parede virtual (geofence)
        m_px = int(round(self.border_margin_m * px_per_m))
        if m_px > 0 and (ox + m_px) < (ox + arena_px_w - m_px):
            cv2.rectangle(
                bg,
                (ox + m_px, oy + m_px),
                (ox + arena_px_w - m_px, oy + arena_px_h - m_px),
                (55, 55, 165),
                1,
            )

        # Contorno da arena
        cv2.rectangle(bg, (ox, oy), (ox + arena_px_w, oy + arena_px_h), (60, 170, 75), 2)

        # Separador esquerdo entre camara e mapa
        cv2.line(bg, (0, 0), (0, target_h - 1), (75, 82, 96), 2)

        self._bg_cache_key = cache_key
        self._bg_cache = bg
        return bg

    def _w2p(self, x_m: float, y_m: float) -> tuple[int, int]:
        ox, oy, px_per_m, _, _ = self._geom
        return int(round(ox + x_m * px_per_m)), int(round(oy + y_m * px_per_m))

    def render(
        self,
        target_h: int,
        state: str = "",
        last_ir_result: dict | None = None,
        calibrating: bool = False,
        known_count: int = 0,
        expected_objects: int = 0,
    ) -> np.ndarray:
        canvas = self._ensure_background(target_h).copy()
        ox, oy, px_per_m, panel_w, panel_h = self._geom

        # Cabecalho
        obj_txt = f" | OBJ:{known_count}/{expected_objects}" if expected_objects > 0 else ""
        header = f"MAPA IR | PTS:{len(self.map_points)}{obj_txt}"
        cv2.putText(canvas, header, (12, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 235, 245), 1, cv2.LINE_AA)
        if state:
            (tw, _), _ = cv2.getTextSize(state, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            cv2.putText(canvas, state, (panel_w - tw - 12, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (140, 220, 255), 1, cv2.LINE_AA)

        if calibrating:
            msg = "A aguardar calibracao..."
            cv2.putText(
                canvas,
                msg,
                (ox + 20, panel_h // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (140, 160, 190),
                1,
                cv2.LINE_AA,
            )
            return canvas

        # 1) Rasto do robot
        if len(self.robot_trail) >= 2:
            trail_pts = np.array([self._w2p(x, y) for x, y in self.robot_trail], dtype=np.int32)
            cv2.polylines(canvas, [trail_pts], False, (95, 115, 140), 1, cv2.LINE_AA)

        # 2) Pontos IR acumulados no mapa (o que o Thymio ja "viu")
        for px, py in self.map_points.values():
            cv2.circle(canvas, self._w2p(px, py), 2, (255, 220, 80), -1)

        # 3) Pontos da inspecao atual em destaque durante INSPECT_SCAN
        if state == "INSPECT_SCAN" and self.scan_points:
            for px, py in self.scan_points.values():
                cv2.circle(canvas, self._w2p(px, py), 3, (90, 255, 140), -1)

        # 4) Etiquetas de objetos ja inspecionados
        for lbl in self.labels:
            lx, ly = self._w2p(lbl["x_m"], lbl["y_m"])
            (lw, _), _ = cv2.getTextSize(lbl["text"], cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            tx = min(panel_w - lw - 10, max(10, lx + 16))
            ty = max(48, ly - 14)
            col = (80, 255, 120) if lbl["matched"] else (225, 232, 245)
            cv2.putText(canvas, lbl["text"], (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, lbl["text"], (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)

        # 5) Raios IR em tempo real + Thymio
        if self.last_pose is not None:
            rx, ry = self.last_pose["x_m"], self.last_pose["y_m"]
            th = self.last_pose["theta_rad"] + self.fov_angle_offset_rad
            rc = self._w2p(rx, ry)

            ir = self.last_ir
            for idx in range(5):
                ang = th - self.SENSOR_ANGLES_RAD[idx]
                raw = ir[idx] if (ir is not None and len(ir) >= 5) else 0
                if raw >= self.IR_HIT_THRESH:
                    dist_m = self.ROBOT_RADIUS_M + _ir_raw_to_dist_m(raw)
                    end = self._w2p(rx + dist_m * math.cos(ang), ry + dist_m * math.sin(ang))
                    cv2.line(canvas, rc, end, (0, 175, 255), 2, cv2.LINE_AA)
                    cv2.circle(canvas, end, 4, (0, 90, 255), -1)
                else:
                    dist_m = self.ROBOT_RADIUS_M + self.IR_MAX_RANGE_M
                    end = self._w2p(rx + dist_m * math.cos(ang), ry + dist_m * math.sin(ang))
                    cv2.line(canvas, rc, end, (58, 66, 82), 1, cv2.LINE_AA)

            r_px = max(6, int(round(self.ROBOT_RADIUS_M * px_per_m)))
            cv2.circle(canvas, rc, r_px, (0, 215, 255), 2, cv2.LINE_AA)
            nose = self._w2p(rx + (self.ROBOT_RADIUS_M * 1.45) * math.cos(th), ry + (self.ROBOT_RADIUS_M * 1.45) * math.sin(th))
            cv2.arrowedLine(canvas, rc, nose, (0, 255, 255), 2, tipLength=0.35)

        # Rodape / legenda
        fy = panel_h - 10
        cv2.circle(canvas, (18, fy - 4), 3, (255, 220, 80), -1)
        cv2.putText(canvas, "Mapa", (26, fy), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 210, 225), 1, cv2.LINE_AA)

        cv2.circle(canvas, (80, fy - 4), 3, (90, 255, 140), -1)
        cv2.putText(canvas, "Scan", (88, fy), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 210, 225), 1, cv2.LINE_AA)

        cv2.circle(canvas, (138, fy - 4), 3, (0, 90, 255), -1)
        cv2.putText(canvas, "IR", (146, fy), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 210, 225), 1, cv2.LINE_AA)

        hint = "[C] limpar"
        if last_ir_result is not None and last_ir_result.get("shape") != "desconhecido":
            hint = f"{last_ir_result['shape']} | [C] limpar"
        (hw, _), _ = cv2.getTextSize(hint, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
        cv2.putText(canvas, hint, (panel_w - hw - 12, fy), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (165, 175, 195), 1, cv2.LINE_AA)

        return canvas
