import asyncio
import json
import math
import random
import time
from pathlib import Path
import cv2
import numpy as np
from tdmclient import ClientAsync, aw
from tdmclient.clientasync import NodeLockError

from arena_tracker import ArenaTracker, LatestFrameStream
from m2_geometry import classify_constant_ir_views
from m3_color_detector import OverheadColorDetector
from virtual_ir_map import VirtualIRMap


# ================= CONFIGURACAO DA MISSAO =================
CAMERA_URL = "http://192.168.1.92:8080/video"
ARENA_W_M = 1.0
ARENA_H_M = 1.0
BORDER_MARGIN_M = 0.11      # Parede virtual a 11 cm da linha verde (evita que o corpo saia, dando mais area util)
DURATION_S = 150.0

MODE = "FUSION"             # "M2_IR" | "M3_VISION" | "FUSION"
TARGET_SHAPE = "circulo"    # "circulo" (lata) | "quadrado" (caixa) | "triangulo"
TARGET_COLOR = "orange"     # "orange" (lata) | "yellow" (caixa) | "green" | "blue" | None

EXPECTED_OBJECTS = 2        # Numero de objetos na arena (sem revelar forma, cor nem posicao)
SAME_OBJECT_RADIUS_M = 0.18 # Raio na odometria propria do Thymio para reconhecer objeto ja visitado
SD_SOUND_ID = 0             # MicroSD no Thymio: sound.play(0) -> ficheiro p0.wav (8kHz mono 8-bit PCM)

FOV_ANGLE_OFFSET_RAD = 0.0
# ==========================================================


def _to_int(val, default: int = 0) -> int:
    if isinstance(val, (list, tuple)):
        return int(val[0]) if val else default
    return int(val)


def ir_raw_to_dist_m(raw: int) -> float:
    return max(0.02, min(0.14, 0.135 - (raw / 4500.0) * 0.115))


def draw_virtual_fence(vis: np.ndarray, H: np.ndarray | None, w_m: float, h_m: float, margin_m: float) -> None:
    """Desenha o retangulo vermelho da parede virtual dentro da arena."""
    if H is None:
        return
    try:
        H_inv = np.linalg.inv(H)
    except np.linalg.LinAlgError:
        return

    world_pts = [
        (margin_m, margin_m),
        (w_m - margin_m, margin_m),
        (w_m - margin_m, h_m - margin_m),
        (margin_m, h_m - margin_m),
    ]
    px_pts = []
    for wx, wy in world_pts:
        p = H_inv @ np.array([wx, wy, 1.0], dtype=np.float64)
        if abs(p[2]) < 1e-9:
            return
        px_pts.append([int(p[0] / p[2]), int(p[1] / p[2])])
    cv2.polylines(vis, [np.array(px_pts, dtype=np.int32)], True, (0, 0, 255), 1)


class ThymioM2M3Mission:
    SENSOR_ANGLES_RAD = [0.70, 0.35, 0.0, -0.35, -0.70]
    ROBOT_RADIUS_M = 0.054

    def __init__(
        self,
        arena_w_m: float,
        arena_h_m: float,
        border_margin_m: float,
        expected_objects: int = 2,
        same_object_radius_m: float = 0.24,
    ):
        self.arena_w_m = arena_w_m
        self.arena_h_m = arena_h_m
        self.border_margin_m = border_margin_m
        self.expected_objects = expected_objects
        self.same_object_radius_m = same_object_radius_m

        self.client = None
        self.node = None
        self.state = "EXPLORE"
        self.state_t0 = time.monotonic()
        self.skip_until = 0.0
        self.quadrant_visits = [0, 0, 0, 0]  # TL, TR, BR, BL (onde o robot ja passou)
        self.border_target_xy = (arena_w_m * 0.5, arena_h_m * 0.5)
        self.skip_turn_dir = 1
        self.all_objects_sound_played = False
        self._fence_hits = 0

        self.odom_pose = {"x": 0.0, "y": 0.0, "th": 0.0}
        self.local_pose = {"x": 0.0, "y": 0.0, "th": 0.0}
        self._last_t = None
        self.last_sensor_t = 0.0
        self.last_pose_t = 0.0

        self.ir_points: list[tuple[float, float]] = []
        self.scan_views: list[tuple[float, float, float, int]] = []
        self.flat_face_frames = 0
        self.centered_frames = 0
        self.scan_odom_points: list[tuple[float, float]] = []
        self.color_votes: list[str] = []
        self.known_objects: list[dict] = []
        self.scan_caution_note: str | None = None
        self.last_ir_result: dict | None = None
        self.last_color_seen: str | None = None
        self.inspections_log: list[dict] = []
        self.mission_done = False

    async def connect(self) -> None:
        print("  -> [1/4] A ligar ao TDM e procurar Thymio...")
        self.client = ClientAsync()
        self.client.process_waiting_messages()
        self.node = aw(self.client.wait_for_node())

        print("  -> [2/4] A aguardar Thymio ficar disponivel e fazer lock...")
        deadline = time.monotonic() + 6.0
        while True:
            self.client.process_waiting_messages()
            try:
                aw(self.node.lock())
                break
            except NodeLockError as exc:
                if time.monotonic() > deadline:
                    raise RuntimeError(
                        f"Thymio nao ficou disponivel ({exc}). "
                        "Reinicia o Thymio e o Thymio Suite (e fecha o Aseba Studio)."
                    ) from exc
                await asyncio.sleep(0.25)

        print("  -> [3/4] A parar programa interno...")
        aw(self.node.stop())
        print("  -> [4/4] A aguardar sensores IR e encoders dos motores...")
        aw(self.node.wait_for_variables({"prox.horizontal", "motor.left.speed", "motor.right.speed"}))

    async def set_motors(self, left: int, right: int, force: bool = False) -> None:
        if self.node is None:
            return
        left = int(max(-260, min(260, left)))
        right = int(max(-260, min(260, right)))
        now = time.monotonic()
        last_sent = getattr(self, "_last_sent_cmd", None)
        last_t = getattr(self, "_last_cmd_t", 0.0)
        self._last_cmd = (left, right)
        if not force and last_sent == (left, right) and (now - last_t) < 0.4:
            return
        self._last_sent_cmd = (left, right)
        self._last_cmd_t = now
        aw(self.node.set_variables({"motor.left.target": [left], "motor.right.target": [right]}))

    async def stop(self) -> None:
        await self.set_motors(0, 0, force=True)

    async def close(self) -> None:
        if self.node is not None:
            try:
                await self.stop()
            finally:
                try:
                    aw(self.node.unlock())
                except Exception:
                    pass

    async def play_sd_sound(self, sound_id: int = SD_SOUND_ID, green_leds: bool = True) -> None:
        """Toca p<sound_id>.wav da raiz do microSD do Thymio (ex.: sound.play(0) -> p0.wav)."""
        if self.node is None:
            return
        try:
            lines = []
            if green_leds:
                lines.extend([
                    "call leds.top(0,32,0)",
                    "call leds.bottom.left(0,32,0)",
                    "call leds.bottom.right(0,32,0)",
                ])
            lines.append(f"call sound.play({int(sound_id)})")
            aseba = "\n".join(lines) + "\n"
            aw(self.node.compile(aseba))
            aw(self.node.run())
        except Exception as exc:
            print(f"[SOM] Falha ao tocar microSD sound.play({sound_id}): {exc}")

    async def celebrate(self) -> None:
        await self.stop()
        await self.play_sd_sound(SD_SOUND_ID, green_leds=True)
        await asyncio.sleep(0.3)
        await self.set_motors(140, -140)
        await asyncio.sleep(1.2)
        await self.set_motors(-140, 140)
        await asyncio.sleep(1.2)
        await self.stop()

    async def read_sensors(self) -> tuple[list[int], tuple[int, int]] | None:
        if self.node is None:
            return None
        self.client.process_waiting_messages()
        try:
            ir = [int(v) for v in list(self.node.v.prox.horizontal)[:7]]
        except (KeyError, AttributeError):
            return None
        if len(ir) < 7:
            return None

        last_l, last_r = getattr(self, "_last_cmd", (0, 0))
        try:
            sp_l = _to_int(self.node.v.motor.left.speed, last_l)
            sp_r = _to_int(self.node.v.motor.right.speed, last_r)
        except (KeyError, AttributeError):
            sp_l, sp_r = last_l, last_r

        self.last_sensor_t = time.monotonic()
        return ir, (sp_l, sp_r)

    def _is_outside_fence(self, pose: dict, extra_margin: float = 0.0) -> bool:
        m = self.border_margin_m + extra_margin
        x, y = pose["x_m"], pose["y_m"]
        return x < m or x > (self.arena_w_m - m) or y < m or y > (self.arena_h_m - m)

    def _quadrant_index(self, pose: dict) -> int:
        right = pose["x_m"] >= (self.arena_w_m * 0.5)
        bottom = pose["y_m"] >= (self.arena_h_m * 0.5)
        if not right and not bottom:
            return 0  # TL
        if right and not bottom:
            return 1  # TR
        if right and bottom:
            return 2  # BR
        return 3      # BL

    def _pick_least_visited_target(self, pose: dict) -> tuple[float, float]:
        centers = [
            (self.arena_w_m * 0.28, self.arena_h_m * 0.28),  # TL
            (self.arena_w_m * 0.72, self.arena_h_m * 0.28),  # TR
            (self.arena_w_m * 0.72, self.arena_h_m * 0.72),  # BR
            (self.arena_w_m * 0.28, self.arena_h_m * 0.72),  # BL
        ]
        cur_q = self._quadrant_index(pose)
        candidates = [q for q in range(4) if q != cur_q]
        min_v = min(self.quadrant_visits[q] for q in candidates)
        best_qs = [q for q in candidates if self.quadrant_visits[q] == min_v]
        q = random.choice(best_qs)
        cx, cy = centers[q]
        tx = min(self.arena_w_m * 0.76, max(self.arena_w_m * 0.24, cx + random.uniform(-0.07, 0.07)))
        ty = min(self.arena_h_m * 0.76, max(self.arena_h_m * 0.24, cy + random.uniform(-0.07, 0.07)))
        return tx, ty

    def _angle_error_to_point(self, pose: dict, tx: float, ty: float) -> float:
        target_th = math.atan2(ty - pose["y_m"], tx - pose["x_m"])
        th = pose["theta_rad"] + FOV_ANGLE_OFFSET_RAD
        return math.atan2(math.sin(target_th - th), math.cos(target_th - th))

    def _integrate_pose(self, pose: dict, sp_l: int, sp_r: int, dt: float) -> None:
        # Constantes calibradas nos logs reais deste Thymio (v_k=0.00029, w_k=0.00283)
        v = 0.5 * (sp_l + sp_r) * 0.00029
        w = (sp_r - sp_l) * 0.00283
        th = pose["th"]
        pose["x"] += v * math.cos(th) * dt
        pose["y"] += v * math.sin(th) * dt
        pose["th"] = math.atan2(math.sin(th + w * dt), math.cos(th + w * dt))

    def _estimate_front_obstacle_odom(self, ir: list[int]) -> tuple[float, float] | None:
        """Posicao estimada do obstaculo a frente usando apenas odometria + IR do Thymio."""
        x, y, th = self.odom_pose["x"], self.odom_pose["y"], self.odom_pose["th"]
        pts = []
        for idx in range(5):
            if ir[idx] >= 750:
                d = self.ROBOT_RADIUS_M + ir_raw_to_dist_m(ir[idx])
                ang = th + self.SENSOR_ANGLES_RAD[idx]
                pts.append((x + d * math.cos(ang), y + d * math.sin(ang)))
        if not pts:
            return None
        return (
            sum(p[0] for p in pts) / len(pts),
            sum(p[1] for p in pts) / len(pts),
        )

    def _record_ir_surface_points(self, ir: list[int]) -> None:
        lx, ly, lth = self.local_pose["x"], self.local_pose["y"], self.local_pose["th"]
        ox, oy, oth = self.odom_pose["x"], self.odom_pose["y"], self.odom_pose["th"]
        for idx in range(5):
            if 900 <= ir[idx] <= 3400:
                d = self.ROBOT_RADIUS_M + ir_raw_to_dist_m(ir[idx])
                lang = lth + self.SENSOR_ANGLES_RAD[idx]
                self.ir_points.append((lx + d * math.cos(lang), ly + d * math.sin(lang)))
                oang = oth + self.SENSOR_ANGLES_RAD[idx]
                self.scan_odom_points.append((ox + d * math.cos(oang), oy + d * math.sin(oang)))

    def _check_known_before_scan(
        self, ir: list[int], fov_color_hit: dict | None
    ) -> tuple[str, dict | None, float | None]:
        """Verifica (so com odometria propria + cor FOV) se o obstaculo ja foi inspecionado."""
        if not self.known_objects:
            return "INSPECT", None, None

        obs = self._estimate_front_obstacle_odom(ir)
        cur_color = fov_color_hit["color"] if fov_color_hit else None
        all_found = len(self.known_objects) >= self.expected_objects

        best_obj = None
        best_dist = float("inf")
        if obs is not None:
            for obj in self.known_objects:
                d = math.hypot(obs[0] - obj["odom_x"], obs[1] - obj["odom_y"])
                if d < best_dist:
                    best_dist = d
                    best_obj = obj

        if best_obj is not None:
            same_spot = best_dist <= self.same_object_radius_m
            fresh_odom = (time.monotonic() - best_obj.get("last_seen_t", 0.0)) < 55.0

            if same_spot and fresh_odom:
                already_done = best_obj["rejected_firm"] or (best_obj.get("matched", False) and best_obj["shape"] != "desconhecido")
                if MODE in ("FUSION", "M3_VISION"):
                    # Salta se o objeto ja foi resolvido (rejeitado ou alvo ja identificado enquanto procura o 2.o)
                    if cur_color is not None and best_obj["color"] == cur_color and already_done:
                        return "SKIP_KNOWN", best_obj, best_dist
                else:
                    if already_done or not all_found:
                        return "SKIP_KNOWN", best_obj, best_dist
                    return "REINSPECT_UNCERTAIN", best_obj, best_dist

        # Aviso de cautela se a cor atual coincidir com um objeto ja conhecido mais longe (possivel drift)
        if cur_color is not None:
            for obj in self.known_objects:
                obj_done = obj["rejected_firm"] or (obj.get("matched", False) and obj["shape"] != "desconhecido")
                if obj["color"] == cur_color and obj_done:
                    d = math.hypot(obs[0] - obj["odom_x"], obs[1] - obj["odom_y"]) if obs else None
                    return "CAUTION_SIMILAR", obj, d

        return "INSPECT", None, None

    def _register_known_object(
        self, ir_res: dict, maj_color: str | None, matched: bool
    ) -> tuple[int, bool, str | None, tuple[float, float] | None]:
        """Regista/atualiza objeto na memoria propria do Thymio (100% odometria interna)."""
        if self.scan_odom_points:
            cx = sum(p[0] for p in self.scan_odom_points) / len(self.scan_odom_points)
            cy = sum(p[1] for p in self.scan_odom_points) / len(self.scan_odom_points)
        else:
            cx, cy = self.odom_pose["x"], self.odom_pose["y"]

        if MODE == "M3_VISION":
            rejected_firm = (maj_color is not None and maj_color != TARGET_COLOR)
        elif MODE == "M2_IR":
            rejected_firm = (ir_res["status"] == "CONFIRMED" and ir_res["shape"] != TARGET_SHAPE)
        else:
            wrong_color = (TARGET_COLOR is not None and maj_color is not None and maj_color != TARGET_COLOR)
            wrong_shape = (ir_res["status"] == "CONFIRMED" and ir_res["shape"] != TARGET_SHAPE)
            rejected_firm = wrong_color or wrong_shape

        near_obj = None
        near_dist = float("inf")
        sim_obj = None
        sim_dist = float("inf")

        for obj in self.known_objects:
            d = math.hypot(cx - obj["odom_x"], cy - obj["odom_y"])
            same_color = (maj_color is not None and obj["color"] == maj_color)
            same_shape = (ir_res["shape"] != "desconhecido" and obj["shape"] == ir_res["shape"])

            if d <= self.same_object_radius_m or (MODE in ("FUSION", "M3_VISION") and same_color and d <= 0.35):
                if d < near_dist:
                    near_dist = d
                    near_obj = obj
            if (same_color and same_shape) or (MODE in ("FUSION", "M3_VISION") and same_color) or (MODE == "M2_IR" and same_shape):
                if d < sim_dist:
                    sim_dist = d
                    sim_obj = obj

        caution = self.scan_caution_note

        if near_obj is not None:
            near_obj["odom_x"] = round(0.6 * near_obj["odom_x"] + 0.4 * cx, 4)
            near_obj["odom_y"] = round(0.6 * near_obj["odom_y"] + 0.4 * cy, 4)
            near_obj["visits"] += 1
            near_obj["last_seen_t"] = time.monotonic()
            if ir_res["shape"] != "desconhecido" and (
                near_obj["shape"] == "desconhecido" or ir_res["confidence"] >= near_obj["confidence"]
            ):
                near_obj["shape"] = ir_res["shape"]
                near_obj["status"] = ir_res["status"]
                near_obj["confidence"] = ir_res["confidence"]
            if maj_color is not None:
                near_obj["color"] = maj_color
            near_obj["matched"] = near_obj.get("matched", False) or matched
            near_obj["rejected_firm"] = near_obj["rejected_firm"] or (not matched and rejected_firm)
            caution = f"REVISITA_OBJ#{near_obj['id']}(dist_odom={near_dist:.2f}m)"
            return near_obj["id"], True, caution, (round(cx, 4), round(cy, 4))

        # Se ja atingiu o numero esperado de objetos na arena e o resultado e parecido a um anterior,
        # trata com cautela como provavel revisita com drift de odometria em vez de criar um 3.o objeto.
        if len(self.known_objects) >= self.expected_objects and sim_obj is not None:
            sim_obj["odom_x"] = round(cx, 4)
            sim_obj["odom_y"] = round(cy, 4)
            sim_obj["visits"] += 1
            sim_obj["last_seen_t"] = time.monotonic()
            if ir_res["shape"] != "desconhecido" and (
                sim_obj["shape"] == "desconhecido" or ir_res["confidence"] >= sim_obj["confidence"]
            ):
                sim_obj["shape"] = ir_res["shape"]
                sim_obj["status"] = ir_res["status"]
                sim_obj["confidence"] = ir_res["confidence"]
            sim_obj["matched"] = sim_obj.get("matched", False) or matched
            sim_obj["rejected_firm"] = sim_obj["rejected_firm"] or (not matched and rejected_firm)
            caution = f"PROVAVEL_MESMO_OBJ#{sim_obj['id']}_COM_DRIFT(dist_odom={sim_dist:.2f}m)"
            return sim_obj["id"], True, caution, (round(cx, 4), round(cy, 4))

        new_id = len(self.known_objects) + 1
        if sim_obj is not None:
            caution = f"CUIDADO_PARECIDO_COM_OBJ#{sim_obj['id']}(dist_odom={sim_dist:.2f}m)"
        self.known_objects.append({
            "id": new_id,
            "odom_x": round(cx, 4),
            "odom_y": round(cy, 4),
            "shape": ir_res["shape"],
            "status": ir_res["status"],
            "confidence": ir_res["confidence"],
            "color": maj_color,
            "matched": matched,
            "rejected_firm": (not matched and rejected_firm),
            "visits": 1,
            "skips": 0,
            "last_seen_t": time.monotonic(),
        })
        return new_id, False, caution, (round(cx, 4), round(cy, 4))

    def _evaluate_fusion(self) -> tuple[bool, str, dict]:
        ir_res = classify_constant_ir_views(
            self.scan_views,
            flat_face_frames=self.flat_face_frames,
            centered_frames=self.centered_frames,
        )
        self.last_ir_result = ir_res

        maj_color = max(set(self.color_votes), key=self.color_votes.count) if self.color_votes else None
        self.last_color_seen = maj_color

        shape_ok = ir_res["shape"] == TARGET_SHAPE and ir_res["status"] in ("CONFIRMED", "HYPOTHESIS")
        color_ok = (TARGET_COLOR is None) or (maj_color == TARGET_COLOR)

        if MODE == "M2_IR":
            matched = shape_ok
            reason = "M2_SHAPE_CONFIRMED" if matched else f"M2_REJECT_{ir_res['status']}"
        elif MODE == "M3_VISION":
            matched = maj_color == TARGET_COLOR
            reason = "M3_COLOR_MATCH" if matched else f"M3_COLOR_MISMATCH({maj_color})"
        else:
            if shape_ok and color_ok:
                matched, reason = True, "FUSION_AGREEMENT_CONFIRMED"
            elif shape_ok and not color_ok:
                matched, reason = False, f"DISAGREEMENT_WRONG_COLOR({maj_color})"
            elif not shape_ok and color_ok and maj_color is not None:
                matched, reason = False, f"DISAGREEMENT_IR_SHAPE({ir_res['shape']}/{ir_res['status']})"
            else:
                matched, reason = False, f"NO_MATCH({ir_res['shape']},{maj_color})"

        obj_id, is_revisit, caution, odom_centroid = self._register_known_object(ir_res, maj_color, matched)

        record = {
            "t_mono": time.monotonic(),
            "mode": MODE,
            "target": {"shape": TARGET_SHAPE, "color": TARGET_COLOR},
            "object_id": obj_id,
            "is_revisit": is_revisit,
            "known_objects_count": len(self.known_objects),
            "expected_objects": self.expected_objects,
            "odom_centroid": odom_centroid,
            "caution": caution,
            "scan_views": [[round(x, 4), round(y, 4), round(th, 4), int(v)] for x, y, th, v in self.scan_views],
            "ir_result": ir_res,
            "color_seen": maj_color,
            "color_votes": len(self.color_votes),
            "matched": matched,
            "reason": reason,
        }
        self.inspections_log.append(record)
        return matched, reason, record

    async def step(self, fov_color_hit: dict | None, cam_pose: dict | None) -> dict | None:
        now = time.monotonic()
        res = await self.read_sensors()
        if res is None:
            if self.last_sensor_t > 0 and (now - self.last_sensor_t) > 1.5:
                await self.stop()
                return {"state": "WATCHDOG_STOP", "cmd": (0, 0)}
            return None

        ir, (sp_l, sp_r) = res
        dt = 0.05 if self._last_t is None else max(0.01, min(0.5, now - self._last_t))
        self._last_t = now
        # Odometria continua 100% independente do Thymio (usada na memoria de objetos)
        self._integrate_pose(self.odom_pose, sp_l, sp_r, dt)

        # Seguranca 1: se perder o ArUco do Thymio > 0.8s, para para nao sair da arena as cegas
        if cam_pose is not None:
            self.last_pose_t = now
            self.quadrant_visits[self._quadrant_index(cam_pose)] += 1
        elif self.last_pose_t > 0 and (now - self.last_pose_t) > 0.8:
            await self.stop()
            return {"state": "SAFETY_NO_POSE", "ir": ir, "cmd": (0, 0)}

        # Seguranca 2: parede virtual (geofence) - exige 2 frames seguidos fora para ignorar glitches de 1 frame
        fence_extra = -0.05 if self.state == "INSPECT_SCAN" else 0.0
        if cam_pose is not None and self.state != "BORDER_TURN" and self._is_outside_fence(cam_pose, extra_margin=fence_extra):
            self._fence_hits += 1
            if self._fence_hits >= 2:
                self.state = "BORDER_TURN"
                self.state_t0 = now
                self.border_target_xy = self._pick_least_visited_target(cam_pose)
                self._fence_hits = 0
        else:
            self._fence_hits = 0

        elapsed = now - self.state_t0
        max_front = max(ir[:5])
        cmd_l, cmd_r = 0, 0

        if self.state == "BORDER_TURN":
            if cam_pose is None:
                cmd_l, cmd_r = 0, 0
            else:
                ang_err = self._angle_error_to_point(cam_pose, *self.border_target_xy)
                # 1) Roda no sitio ate apontar para o quadrante menos visitado da arena
                if abs(ang_err) > 0.25:
                    if ang_err > 0:
                        cmd_l, cmd_r = 145, -145
                    else:
                        cmd_l, cmd_r = -145, 145
                # 2) Ja virado para dentro: avanca ate entrar 6 cm alem da linha vermelha
                elif self._is_outside_fence(cam_pose, extra_margin=0.06) and elapsed < 5.5:
                    if max_front >= 2300:
                        # Obstaculo mesmo no caminho de retorno: desvia ligeiramente
                        cmd_l, cmd_r = (-100, 100) if (ir[0] + ir[1]) < (ir[3] + ir[4]) else (100, -100)
                    else:
                        cmd_l, cmd_r = 155, 155
                else:
                    self.state = "EXPLORE"
                    self.state_t0 = now
                    self.skip_until = now + 0.25

        elif self.state == "EXPLORE":
            target_already_found = any(obj.get("matched", False) for obj in self.known_objects)
            target_color_in_fov = (
                not target_already_found
                and MODE in ("FUSION", "M3_VISION")
                and TARGET_COLOR is not None
                and fov_color_hit is not None
                and fov_color_hit["color"] == TARGET_COLOR
            )
            if max_front >= 1550 and (now >= self.skip_until or target_color_in_fov):
                action, known_obj, known_dist = self._check_known_before_scan(ir, fov_color_hit)
                if action == "SKIP_KNOWN" and known_obj is not None:
                    known_obj["skips"] += 1
                    print(
                        f"[MEMORIA] Obstaculo a {known_dist:.2f}m (odometria) de OBJ#{known_obj['id']} "
                        f"ja visto ({known_obj['shape']}, cor={known_obj['color']}) | "
                        f"objetos {len(self.known_objects)}/{self.expected_objects} -> SKIP rapido"
                    )
                    self.state = "SKIP"
                    self.state_t0 = now
                    self.skip_turn_dir = random.choice((-1, 1))
                    cmd_l, cmd_r = -95, -95
                else:
                    self.scan_caution_note = None
                    if action == "CAUTION_SIMILAR" and known_obj is not None:
                        d_str = f"{known_dist:.2f}m" if known_dist is not None else "?"
                        self.scan_caution_note = f"CUIDADO_PARECIDO_COM_OBJ#{known_obj['id']}(dist_odom={d_str})"
                        print(
                            f"[AVISO] Obstaculo parecido a OBJ#{known_obj['id']} "
                            f"(cor={known_obj['color']}, dist_odom={d_str}) — pode ser o mesmo objeto; a verificar com cuidado."
                        )
                    elif action == "REINSPECT_UNCERTAIN" and known_obj is not None:
                        print(
                            f"[MEMORIA] Todos os {self.expected_objects} objetos ja visitados; "
                            f"a re-inspecionar OBJ#{known_obj['id']} ({known_obj['shape']})..."
                        )
                    self.state = "INSPECT_SCAN"
                    self.state_t0 = now
                    self.local_pose = {"x": 0.0, "y": 0.0, "th": 0.0}
                    self.ir_points = []
                    self.scan_views = []
                    self.flat_face_frames = 0
                    self.centered_frames = 0
                    self.scan_odom_points = []
                    self.color_votes = [fov_color_hit["color"]] if fov_color_hit is not None else []
                    self.scan_phase = "CENTER"
                    self.phase_t0 = now
                    cmd_l, cmd_r = 0, 0
            elif max_front >= 1900:
                if (ir[0] + ir[1]) < (ir[3] + ir[4]):
                    cmd_l, cmd_r = -100, 100
                else:
                    cmd_l, cmd_r = 100, -100
            else:
                steer = int(((ir[3] + ir[4]) - (ir[0] + ir[1])) * 0.025)
                cmd_l, cmd_r = 165 - steer, 165 + steer

        elif self.state == "INSPECT_SCAN":
            self._integrate_pose(self.local_pose, sp_l, sp_r, dt)
            # So vota cor e mede largura IR nos 3 sensores frontais quando o robot esta a olhar para o objeto (CENTER/SAMPLE)
            if self.scan_phase in ("CENTER", "SAMPLE"):
                if fov_color_hit is not None:
                    self.color_votes.append(fov_color_hit["color"])
                if ir[2] >= 1800:
                    self.centered_frames += 1
                    if ir[1] >= 750 and ir[3] >= 750:
                        self.flat_face_frames += 1

            dt_p = now - self.phase_t0
            finish_scan = False

            if self.scan_phase == "CENTER":
                # Centra o nariz (ir[2]) e ajusta a distancia para intensidade IR constante (~2350), sem WIGGLE
                left_ir, right_ir = ir[0] + ir[1], ir[3] + ir[4]
                if max_front > 2900 and dt_p < 1.0:
                    cmd_l, cmd_r = -105, -105
                elif ir[2] < 1000 and max_front >= 600 and dt_p < 2.0:
                    cmd_l, cmd_r = (-105, 105) if left_ir >= right_ir else (105, -105)
                elif ir[2] > 2650 and dt_p < 1.5:
                    cmd_l, cmd_r = -105, -105
                elif ir[2] < 2100 and max_front >= 600 and dt_p < 2.2:
                    if left_ir > right_ir + 240:
                        cmd_l, cmd_r = 50, 125
                    elif right_ir > left_ir + 240:
                        cmd_l, cmd_r = 125, 50
                    else:
                        cmd_l, cmd_r = 105, 105
                elif left_ir > right_ir + 200 and dt_p < 2.4:
                    cmd_l, cmd_r = -105, 105
                elif right_ir > left_ir + 200 and dt_p < 2.4:
                    cmd_l, cmd_r = 105, -105
                else:
                    self.scan_phase = "SAMPLE"
                    self.phase_t0 = now
                    cmd_l, cmd_r = 0, 0

            elif self.scan_phase == "SAMPLE":
                # Pequena paragem (~0.15 s) para leitura limpa e estacionaria no ponto de contorno iso-IR
                cmd_l, cmd_r = 0, 0
                if dt_p >= 0.15:
                    if ir[2] >= 1200:
                        self.scan_views.append((
                            self.local_pose["x"],
                            self.local_pose["y"],
                            self.local_pose["th"],
                            int(ir[2]),
                        ))
                        self._record_ir_surface_points(ir)
                    # Apos a 1.a vista centrada, se a cor confirmada bater com um objeto ja resolvido perto, aborta cedo
                    if (
                        len(self.scan_views) == 1
                        and MODE in ("FUSION", "M3_VISION")
                        and self.color_votes
                        and len(self.known_objects) < self.expected_objects
                    ):
                        v1_color = max(set(self.color_votes), key=self.color_votes.count)
                        obs_now = self._estimate_front_obstacle_odom(ir)
                        if obs_now is not None:
                            for obj in self.known_objects:
                                obj_done = obj["rejected_firm"] or (obj.get("matched", False) and obj["shape"] != "desconhecido")
                                d_obj = math.hypot(obs_now[0] - obj["odom_x"], obs_now[1] - obj["odom_y"])
                                if obj_done and obj["color"] == v1_color and d_obj <= (self.same_object_radius_m + 0.08):
                                    obj["skips"] += 1
                                    obj["last_seen_t"] = now
                                    print(
                                        f"[MEMORIA] Confirmado na 1.a vista ser OBJ#{obj['id']} "
                                        f"(cor={v1_color}, dist_odom={d_obj:.2f}m) -> SKIP rapido"
                                    )
                                    self.state = "SKIP"
                                    self.state_t0 = now
                                    self.skip_turn_dir = random.choice((-1, 1))
                                    cmd_l, cmd_r = -95, -95
                                    break
                    if self.state != "INSPECT_SCAN":
                        pass
                    elif len(self.scan_views) >= 7:
                        finish_scan = True
                    else:
                        self.scan_phase = "STEP_OUT"
                        self.phase_t0 = now
                        cmd_l, cmd_r = 155, -155

            elif self.scan_phase == "STEP_OUT":
                # Roda ~75 deg a direita para contornar caixas largas (~12 cm) ou copos sem lhes tocar
                cmd_l, cmd_r = 155, -155
                if dt_p >= 1.20:
                    self.scan_phase = "STEP_ARC"
                    self.phase_t0 = now

            elif self.scan_phase == "STEP_ARC":
                # Arco compacto a esquerda (~25-30 deg por passo; ignora ir[4] lateral-direito para nao abortar por outro objeto ao lado)
                if (max(ir[:4]) > 2200 and dt_p >= 0.45) or dt_p >= 1.55:
                    self.scan_phase = "STEP_LOCK"
                    self.phase_t0 = now
                    cmd_l, cmd_r = -150, 150
                else:
                    cmd_l, cmd_r = 115, 220

            elif self.scan_phase == "STEP_LOCK":
                # Roda a esquerda ate o sensor central ir[2] apontar de novo ao objeto
                if ir[2] >= 1000:
                    self.scan_phase = "CENTER"
                    self.phase_t0 = now
                    cmd_l, cmd_r = 0, 0
                elif dt_p >= 2.6:
                    finish_scan = True
                else:
                    cmd_l, cmd_r = -150, 150

            if finish_scan:
                await self.stop()
                matched, reason, rec = self._evaluate_fusion()
                caution_txt = f" | {rec['caution']}" if rec.get("caution") else ""
                print(
                    f"[INSPECAO OBJ#{rec['object_id']} ({rec['known_objects_count']}/{self.expected_objects})] "
                    f"{reason} | IR={self.last_ir_result['shape']} ({self.last_ir_result['status']}) | "
                    f"COR={self.last_color_seen}{caution_txt} | metrics={self.last_ir_result['metrics']}"
                )
                all_identified = (
                    len(self.known_objects) >= self.expected_objects
                    and all(obj["shape"] != "desconhecido" for obj in self.known_objects[: self.expected_objects])
                )
                if all_identified:
                    self.all_objects_sound_played = True
                    resumo = ", ".join(
                        f"OBJ#{o['id']}={o['shape']}({o['color']})"
                        for o in self.known_objects[: self.expected_objects]
                    )
                    print(
                        f"[FIM] Todos os {self.expected_objects} objetos identificados ({resumo})! "
                        f"A celebrar e tocar microSD sound.play({SD_SOUND_ID})..."
                    )
                    self.state = "CELEBRATE"
                    self.state_t0 = now
                    await self.celebrate()
                    self.mission_done = True
                    return {"state": "CELEBRATE", "reason": reason, "cmd": (0, 0)}
                else:
                    if matched:
                        print(
                            f"[ALVO] OBJ#{rec['object_id']} identificado ({self.last_ir_result['shape']}, {self.last_color_seen}) — "
                            f"a procurar os restantes objetos ({len(self.known_objects)}/{self.expected_objects}) antes de celebrar..."
                        )
                    self.state = "SKIP"
                    self.state_t0 = now
                    self.skip_turn_dir = random.choice((-1, 1))

        elif self.state == "SKIP":
            if elapsed < 0.7:
                cmd_l, cmd_r = -95, -95
            elif elapsed < 2.0:
                cmd_l, cmd_r = 110 * self.skip_turn_dir, -110 * self.skip_turn_dir
            else:
                self.state = "EXPLORE"
                self.state_t0 = now
                self.skip_until = now + 2.5

        await self.set_motors(cmd_l, cmd_r)
        return {
            "t_mono": now,
            "state": self.state,
            "ir": ir,
            "sp": (sp_l, sp_r),
            "cmd": (cmd_l, cmd_r),
            "local_pose": {k: round(v, 4) for k, v in self.local_pose.items()},
            "n_ir_pts": len(self.scan_views),
            "fov_color": fov_color_hit["color"] if fov_color_hit else None,
        }


async def main():
    tracker = ArenaTracker(arena_width_m=ARENA_W_M, arena_height_m=ARENA_H_M, aruco_id=0, corner_ids=(1, 2, 3, 4))
    color_det = OverheadColorDetector(min_area_px=120, fov_angle_offset_rad=FOV_ANGLE_OFFSET_RAD)
    cap = LatestFrameStream(CAMERA_URL)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(f"Nao foi possivel abrir a camara: {CAMERA_URL}")

    mission = ThymioM2M3Mission(
        ARENA_W_M,
        ARENA_H_M,
        BORDER_MARGIN_M,
        expected_objects=EXPECTED_OBJECTS,
        same_object_radius_m=SAME_OBJECT_RADIUS_M,
    )
    ir_map = VirtualIRMap(
        arena_w_m=ARENA_W_M,
        arena_h_m=ARENA_H_M,
        border_margin_m=BORDER_MARGIN_M,
        fov_angle_offset_rad=FOV_ANGLE_OFFSET_RAD,
    )
    seen_inspections = 0
    logs = []

    try:
        print("A aguardar os 4 ArUcos dos cantos (IDs 1, 2, 3, 4)...")
        while tracker.H is None:
            ok, frame = cap.read()
            if ok and frame.shape[1] > 800:
                frame = cv2.resize(frame, (800, int(frame.shape[0] * 800 / frame.shape[1])))
            if ok:
                pose = tracker.detect_robot_pose(frame)
                vis = tracker.draw_arena_overlay(frame.copy(), pose)
                missing = [c for c in tracker.corner_ids if c not in tracker.last_seen_corners]
                cv2.putText(vis, f"A calibrar arena... faltam IDs: {missing}", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
                map_panel = ir_map.render(vis.shape[0], calibrating=True)
                cv2.imshow("Evo-Thymio M2+M3 (Q para sair)", np.hstack([vis, map_panel]))
                if (cv2.waitKey(1) & 0xFF) == ord("q"):
                    return
            await asyncio.sleep(0.03)

        print("Arena calibrada! A ligar ao Thymio...")
        await mission.connect()
        print("Missao iniciada!")
        t_start = time.monotonic()

        while (
            ((time.monotonic() - t_start) < DURATION_S or mission.state == "INSPECT_SCAN")
            and (time.monotonic() - t_start) < (DURATION_S + 45.0)
            and not mission.mission_done
        ):
            ok, frame = cap.read()
            if ok and frame.shape[1] > 800:
                frame = cv2.resize(frame, (800, int(frame.shape[0] * 800 / frame.shape[1])))
            cam_pose = tracker.detect_robot_pose(frame) if ok else None
            detections = color_det.detect_colors(frame, cam_pose) if ok else []
            fov_hit, fov_poly = color_det.get_color_in_robot_fov(detections, cam_pose, tracker.H)

            step_info = await mission.step(fov_hit, cam_pose)
            if step_info is not None:
                logs.append({**step_info, "cam_ground_truth_pose": cam_pose})

            cur_ir = step_info.get("ir") if step_info is not None else None
            ir_map.update(cam_pose, cur_ir, mission.state, getattr(mission, "scan_phase", ""))
            while seen_inspections < len(mission.inspections_log):
                rec = mission.inspections_log[seen_inspections]
                ir_map.add_inspection_label(
                    shape=rec["ir_result"]["shape"],
                    status=rec["ir_result"]["status"],
                    color=rec["color_seen"],
                    matched=rec["matched"],
                    obj_id=rec.get("object_id"),
                )
                seen_inspections += 1

            if ok:
                vis = frame.copy()
                tracker.draw_arena_overlay(vis, cam_pose)
                draw_virtual_fence(vis, tracker.H, ARENA_W_M, ARENA_H_M, BORDER_MARGIN_M)
                color_det.draw_overlay(vis, detections, fov_poly, fov_hit)

                ir_txt = f"{mission.last_ir_result['shape']}({mission.last_ir_result['status']})" if mission.last_ir_result else "-"
                hud1 = f"MODE:{MODE} | TARGET:{TARGET_SHAPE}+{TARGET_COLOR} | STATE:{mission.state}"
                hud2 = f"LAST IR:{ir_txt} | FOV:{fov_hit['letter'] if fov_hit else '-'} | OBJ:{len(mission.known_objects)}/{EXPECTED_OBJECTS}"
                cv2.putText(vis, hud1, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 255), 2)
                cv2.putText(vis, hud2, (12, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2)

                map_panel = ir_map.render(
                    vis.shape[0],
                    state=mission.state,
                    last_ir_result=mission.last_ir_result,
                    known_count=len(mission.known_objects),
                    expected_objects=EXPECTED_OBJECTS,
                )
                cv2.imshow("Evo-Thymio M2+M3 (Q para sair)", np.hstack([vis, map_panel]))
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                elif key == ord("c"):
                    ir_map.clear()

            await asyncio.sleep(0.05)
    finally:
        await mission.close()
        cap.release()
        cv2.destroyAllWindows()

    out_dir = Path("m2_m3_runs")
    out_dir.mkdir(exist_ok=True)
    out_file = out_dir / f"run_{MODE.lower()}_{int(time.time())}.json"
    out_file.write_text(
        json.dumps(
            {
                "mode": MODE,
                "target": {"shape": TARGET_SHAPE, "color": TARGET_COLOR},
                "expected_objects": EXPECTED_OBJECTS,
                "mission_done": mission.mission_done,
                "known_objects": mission.known_objects,
                "inspections": mission.inspections_log,
                "logs": logs,
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    print(f"Log guardado em: {out_file.resolve()}")


if __name__ == "__main__":
    asyncio.run(main())