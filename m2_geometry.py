import math
import numpy as np


def _dedupe_points(points: list[tuple[float, float]], cell_m: float = 0.005) -> np.ndarray:
    """Agrupa pontos a menos de 5 mm para evitar bias quando o robot esta parado."""
    if not points:
        return np.empty((0, 2), dtype=np.float64)
    buckets: dict[tuple[int, int], list[tuple[float, float]]] = {}
    for x, y in points:
        key = (int(math.floor(x / cell_m)), int(math.floor(y / cell_m)))
        buckets.setdefault(key, []).append((x, y))
    deduped = [
        (sum(p[0] for p in vals) / len(vals), sum(p[1] for p in vals) / len(vals))
        for vals in buckets.values()
    ]
    return np.array(deduped, dtype=np.float64)


def _fit_circle(pts: np.ndarray) -> tuple[float, float, float, float, float]:
    """Ajuste circular (Kasa) -> (cx, cy, r, rms_m, arc_span_deg)."""
    x, y = pts[:, 0], pts[:, 1]
    A = np.column_stack([2.0 * x, 2.0 * y, np.ones_like(x)])
    b = x * x + y * y
    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy, c = float(sol[0]), float(sol[1]), float(sol[2])
    r = math.sqrt(max(1e-9, cx * cx + cy * cy + c))
    dists = np.hypot(x - cx, y - cy)
    rms = float(np.sqrt(np.mean((dists - r) ** 2)))

    angs = np.sort(np.arctan2(y - cy, x - cx))
    gaps = np.diff(angs)
    wrap_gap = (2.0 * math.pi) - (angs[-1] - angs[0])
    max_gap = float(max(wrap_gap, float(np.max(gaps)) if len(gaps) else wrap_gap))
    arc_deg = math.degrees(max(0.0, (2.0 * math.pi) - max_gap))
    return cx, cy, r, rms, arc_deg


def _single_line_pca(pts: np.ndarray) -> tuple[float, float]:
    """Erro RMS a 1 reta unica + aspect ratio via PCA."""
    centered = pts - np.mean(pts, axis=0)
    cov = (centered.T @ centered) / max(1, len(pts))
    vals = np.linalg.eigvalsh(cov)
    lam_min = max(0.0, float(vals[0]))
    lam_max = max(1e-9, float(vals[1]))
    rms = math.sqrt(lam_min)
    aspect = math.sqrt(lam_max / max(lam_min, 1e-9))
    return rms, aspect


def _extract_lines_ransac(
    pts: np.ndarray,
    inlier_thresh_m: float = 0.009,
    min_inliers: int = 4,
    max_lines: int = 4,
) -> tuple[list[dict], float]:
    """Extrai segmentos de reta com tolerancia apertada (9 mm)."""
    rng = np.random.default_rng(42)
    remaining = pts.copy()
    lines: list[dict] = []
    total_inliers = 0

    for _ in range(max_lines):
        n = len(remaining)
        if n < min_inliers:
            break

        best_mask = None
        best_count = 0

        if n <= 25:
            pairs = [(i, j) for i in range(n) for j in range(i + 1, n)]
        else:
            pairs = [(int(rng.integers(0, n)), int(rng.integers(0, n))) for _ in range(220)]

        for i, j in pairs:
            if i == j:
                continue
            v = remaining[j] - remaining[i]
            norm = float(np.hypot(v[0], v[1]))
            if norm < 0.015:
                continue
            normal = np.array([-v[1] / norm, v[0] / norm])
            dists = np.abs((remaining - remaining[i]) @ normal)
            mask = dists <= inlier_thresh_m
            cnt = int(np.sum(mask))
            if cnt > best_count:
                best_count = cnt
                best_mask = mask

        if best_mask is None or best_count < min_inliers:
            break

        inliers = remaining[best_mask]
        mean = np.mean(inliers, axis=0)
        centered = inliers - mean
        cov = (centered.T @ centered) / len(inliers)
        vals, vecs = np.linalg.eigh(cov)
        direction = vecs[:, 1]
        normal = vecs[:, 0]

        proj = centered @ direction
        length_m = float(np.max(proj) - np.min(proj))
        if length_m < 0.022:
            remaining = remaining[~best_mask]
            continue

        line_rms = float(math.sqrt(max(0.0, float(vals[0]))))
        lines.append({
            "mean": mean,
            "dir": direction,
            "normal": normal,
            "length_m": length_m,
            "n_inliers": best_count,
            "rms_m": line_rms,
        })
        total_inliers += best_count
        remaining = remaining[~best_mask]

    coverage = total_inliers / max(1, len(pts))
    return lines, coverage


def classify_ir_points(points: list[tuple[float, float]]) -> dict:
    pts = _dedupe_points(points, cell_m=0.005)
    if len(pts) < 7:
        return {
            "shape": "desconhecido",
            "status": "UNOBSERVABLE",
            "confidence": 0.0,
            "reason": "TOO_FEW_UNIQUE_POINTS",
            "metrics": {"n_points_raw": len(points), "n_points": int(len(pts))},
        }

    _, _, circle_r, circle_rms, circle_arc_deg = _fit_circle(pts)
    single_line_rms, aspect_ratio = _single_line_pca(pts)
    lines, inlier_coverage = _extract_lines_ransac(pts)

    line_angles: list[float] = []
    for i in range(len(lines)):
        for j in range(i + 1, len(lines)):
            dot = abs(float(np.dot(lines[i]["dir"], lines[j]["dir"])))
            ang = math.degrees(math.acos(min(1.0, dot)))
            line_angles.append(round(ang, 1))

    if lines:
        all_dists = np.stack([np.abs((pts - ln["mean"]) @ ln["normal"]) for ln in lines], axis=1)
        min_dists = np.sort(np.min(all_dists, axis=1))
        keep_n = max(4, int(round(len(min_dists) * 0.90)))
        multi_line_rms = float(np.sqrt(np.mean(min_dists[:keep_n] ** 2)))
    else:
        multi_line_rms = single_line_rms

    metrics = {
        "n_points_raw": len(points),
        "n_points": int(len(pts)),
        "circle_radius_m": round(circle_r, 4),
        "circle_rms_m": round(circle_rms, 4),
        "circle_arc_deg": round(circle_arc_deg, 1),
        "single_line_rms_m": round(single_line_rms, 4),
        "multi_line_rms_m": round(multi_line_rms, 4),
        "aspect_ratio": round(aspect_ratio, 3),
        "num_lines": len(lines),
        "line_angles_deg": line_angles,
        "line_inlier_coverage": round(inlier_coverage, 3),
    }

    has_right_angle = any(70.0 <= a <= 90.0 for a in line_angles)
    has_corner_angle = any(35.0 <= a <= 90.0 for a in line_angles)

    # 1) Canto reto (caixa/quadrado): 2+ faces perpendiculares que explicam os pontos claramente melhor que um circulo
    if has_right_angle and len(lines) >= 2 and inlier_coverage >= 0.80 and multi_line_rms <= min(0.011, circle_rms * 0.85):
        lengths = sorted([ln["length_m"] for ln in lines[:2]], reverse=True)
        seg_ratio = lengths[0] / max(0.015, lengths[1])
        shape = "quadrado" if seg_ratio < 1.85 else "retangulo"
        status = "CONFIRMED" if (len(lines) >= 3 or circle_arc_deg >= 75.0) else "HYPOTHESIS"
        conf = min(0.94, 0.60 + 0.30 * inlier_coverage)
        return {"shape": shape, "status": status, "confidence": round(conf, 3), "reason": "ORTHOGONAL_FACES_FIT", "metrics": metrics}

    # 2) Arco curvo (lata/circulo): erro circular baixo (<= 9 mm e <= 19% do raio) + arco real (nao e 1 parede plana)
    is_flat_wall = (single_line_rms <= 0.0065 and circle_rms >= single_line_rms * 0.85)
    if (
        0.020 <= circle_r <= 0.16
        and circle_rms <= 0.0090
        and circle_rms <= circle_r * 0.19
        and circle_arc_deg >= 42.0
        and not is_flat_wall
    ):
        status = "CONFIRMED" if circle_arc_deg >= 68.0 else "HYPOTHESIS"
        conf = min(0.95, 0.58 + 0.37 * (1.0 - circle_rms / 0.012))
        return {"shape": "circulo", "status": status, "confidence": round(conf, 3), "reason": "CIRCLE_ARC_FIT", "metrics": metrics}

    # 3) Faces planas com angulo claro (sem triangulo na arena -> caixa/quadrado)
    if has_corner_angle and len(lines) >= 2 and inlier_coverage >= 0.85 and multi_line_rms <= 0.0065 and multi_line_rms < circle_rms * 0.65:
        lengths = sorted([ln["length_m"] for ln in lines[:2]], reverse=True)
        seg_ratio = lengths[0] / max(0.015, lengths[1])
        shape = "quadrado" if seg_ratio < 1.85 else "retangulo"
        conf = min(0.85, 0.55 + 0.25 * inlier_coverage)
        return {"shape": shape, "status": "HYPOTHESIS", "confidence": round(conf, 3), "reason": "POLYGONAL_FACES_FIT", "metrics": metrics}

    return {
        "shape": "desconhecido",
        "status": "AMBIGUOUS",
        "confidence": 0.25,
        "reason": "INSUFFICIENT_OR_MIXED_GEOMETRY",
        "metrics": metrics,
    }


def classify_constant_ir_views(
    views: list[tuple[float, float, float, int]],
    flat_face_frames: int = 0,
    centered_frames: int = 0,
) -> dict:
    """
    Classifica vistas obtidas a intensidade IR constante (sem WIGGLE):
    views = lista de (x_m, y_m, theta_rad, ir2_raw) da odometria local do Thymio.
    flat_face_frames = numero de frames centrados (CENTER/SAMPLE) onde ir[1], ir[2] e ir[3]
                       detetam face plana larga em simultaneo (ir[1]>=750, ir[2]>=1800, ir[3]>=750).
    Combina curvatura local (array de 3 sensores IR frontais) + geometria orbital a IR constante,
    100% independente da camara.
    """
    if len(views) < 5:
        return {
            "shape": "desconhecido",
            "status": "UNOBSERVABLE",
            "confidence": 0.0,
            "reason": "TOO_FEW_VIEWS",
            "metrics": {
                "n_views": len(views),
                "flat_face_frames": int(flat_face_frames),
                "centered_frames": int(centered_frames),
            },
        }

    ir_mean = float(np.mean([v[3] for v in views]))
    iso_pts = []
    for ox, oy, oth, ir2 in views:
        # Pequena compensacao linear em torno de ir_mean (~0.022 mm por unidade raw)
        delta = (ir_mean - ir2) * 0.000022
        iso_pts.append((ox + delta * math.cos(oth), oy + delta * math.sin(oth)))

    pts = np.array(iso_pts, dtype=np.float64)
    cx, cy, R_rob, rob_rms, arc_deg = _fit_circle(pts)
    phis = np.arctan2(pts[:, 1] - cy, pts[:, 0] - cx)
    rs = np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)

    # Modelo Circulo puro (sem termo t para nao fazer overfitting com 6-7 vistas)
    rms_circle = float(np.sqrt(np.mean((rs - np.mean(rs)) ** 2)))

    # Modelo Quadrado (Circulo + harmonico de 4 cantos cos(4*phi), sin(4*phi))
    Ms = np.column_stack([np.ones_like(phis), np.cos(4.0 * phis), np.sin(4.0 * phis)])
    sol_s, _, _, _ = np.linalg.lstsq(Ms, rs, rcond=None)
    A4 = float(math.hypot(sol_s[1], sol_s[2]))
    rms_square = float(np.sqrt(np.mean((rs - Ms @ sol_s) ** 2)))

    r2_4 = max(0.0, 1.0 - (rms_square / max(1e-6, rms_circle)) ** 2)
    flat_ratio = flat_face_frames / max(1, centered_frames) if centered_frames > 0 else 0.0

    metrics = {
        "n_views": len(views),
        "arc_deg": round(arc_deg, 1),
        "R_rob_m": round(R_rob, 4),
        "rob_rms_mm": round(rob_rms * 1000.0, 2),
        "rms_circle_mm": round(rms_circle * 1000.0, 2),
        "rms_square_mm": round(rms_square * 1000.0, 2),
        "A4_mm": round(A4 * 1000.0, 2),
        "r2_4": round(r2_4, 3),
        "flat_face_frames": int(flat_face_frames),
        "centered_frames": int(centered_frames),
        "flat_ratio": round(flat_ratio, 3),
    }

    # 1) Face plana larga confirmada pelos 3 sensores frontais (ir[1], ir[2], ir[3] em simultaneo)
    #    Num copo cilindrico de 7 cm e fisicamente 0/578 frames; numa caixa ~12 cm dispara >20 frames.
    if flat_face_frames >= 4 and arc_deg >= 55.0 and R_rob <= 0.30:
        status = "CONFIRMED" if (flat_face_frames >= 8 or rms_circle >= 0.0050) else "HYPOTHESIS"
        conf = min(0.96, 0.72 + 0.24 * min(1.0, flat_face_frames / 15.0))
        return {
            "shape": "quadrado",
            "status": status,
            "confidence": round(conf, 3),
            "reason": "WIDE_FLAT_FACE_IR3",
            "metrics": metrics,
        }

    if arc_deg < 78.0 or R_rob > 0.27:
        return {
            "shape": "desconhecido",
            "status": "UNOBSERVABLE",
            "confidence": 0.1,
            "reason": "INSUFFICIENT_ARC",
            "metrics": metrics,
        }

    # 2) Quadrado/Cubo pequeno por nao-circularidade orbital + harmonico de 4 cantos (rms >= 5.2 mm, A4 >= 5.0 mm)
    if arc_deg >= 90.0 and rms_circle >= 0.0052 and A4 >= 0.0050 and r2_4 >= 0.50:
        status = "CONFIRMED" if (A4 >= 0.0055 and r2_4 >= 0.55 and arc_deg >= 120.0) else "HYPOTHESIS"
        conf = min(0.95, 0.58 + 0.35 * r2_4)
        return {
            "shape": "quadrado",
            "status": status,
            "confidence": round(conf, 3),
            "reason": "FOUR_CORNER_HARMONIC",
            "metrics": metrics,
        }

    # 3) Circulo/Cilindro: superficie curva estreita (zero face plana nos 3 sensores) + orbita suave de raio constante
    if flat_face_frames <= 1 and rms_circle <= 0.0049:
        status = "CONFIRMED" if (arc_deg >= 84.0 and rms_circle <= 0.0042) else "HYPOTHESIS"
        conf = min(0.95, 0.62 + 0.33 * max(0.0, 1.0 - rms_circle / 0.0060))
        return {
            "shape": "circulo",
            "status": status,
            "confidence": round(conf, 3),
            "reason": "SMOOTH_CURVED_ORBIT",
            "metrics": metrics,
        }

    return {
        "shape": "desconhecido",
        "status": "AMBIGUOUS",
        "confidence": 0.25,
        "reason": "AMBIGUOUS_RADIAL_PROFILE",
        "metrics": metrics,
    }
