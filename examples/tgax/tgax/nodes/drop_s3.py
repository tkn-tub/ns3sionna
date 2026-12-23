"""S3 node dropping (Stage 8): APs at hex centres + [0980] strongest-AP association.

[0980] '3 - Indoor Small BSSs Scenario', STAs location (reuse 1, X=100/Y=0/Z=0):
  "STAs are placed randomly (uniform distribution) within the 19 cell area. STA
  identifies AP from which it receives the highest power (based on distance-based
  pathloss and shadowing). STA associates to corresponding AP if the AP does not
  yet have N1 STAs associated to it; if AP already has N1 STAs associated to it
  then this STA is removed from the simulation. This process is repeated, with
  iid dropping of STAs within the 19 cell area, until each of the 19 APs has
  exactly N1 STAs associated to it."

Implementation notes (rule 1: no guessing; rule 2: every number sourced):
  * "uniform within the cell area" = uniform over the UNION of the hexagons
    (rejection sampling: uniform in the bounding box, kept if inside any hex of
    radius R around a cell centre). The hexagon orientation is not fixed by
    [0980] (Figures 6/7 are images, not in the text extract) -> pointy-top with
    vertices at 30 deg + k*60 deg; the union area and the uniform marginals do
    not depend on the orientation choice, only the boundary shape does.
  * "highest power (based on distance-based pathloss and shadowing)": power =
    min(AP tx power, STA tx power) - PL(d) - shadowing; all APs share the same
    tx power, so the strongest AP = argmin(PL(d) + shadowing). PL(d) is the
    [0980] S3 formula, evaluated from the config string by the restricted
    evaluator below (rule 8: no magic numbers in code). Shadowing: log-normal
    5 dB std (cfg propagation.shadowing_std_db), iid per (STA, AP) link, drawn
    from the same seeded rng as the positions (rule 8).
  * Reuse 3 is NOT implemented yet: [0980] loads only "the 19 co-channel APs
    shown in Figure 7" of the 61-cell area, and Figure 7 (the channel-to-cell
    assignment) is an image not contained in the text extract -> OPEN_QUESTIONS
    entry 2026-12-19. Raises NotImplementedError instead of guessing.

All randomness comes from a single explicit numpy.random.default_rng(seed)
(rule 8); same seed -> identical positions/associations.
"""

from __future__ import annotations

import ast
import math

import numpy as np

from tgax.nodes.drop import Node  # same dataclass as S1 (pos, role, apartment)

# ---------------------------------------------------------------------------
# restricted evaluator for the [0980] S3 pathloss formula string
# (cfg propagation.pathloss_formula). Supports exactly what the formula needs:
# arithmetic (+ - * / **), unary minus, comparisons (>, <, >=, <=), boolean
# and/or/not, calls to log10/min/max/abs/sqrt, and the variables d, fc.
# Anything else raises ValueError (no eval of arbitrary code).
# ---------------------------------------------------------------------------
_ALLOWED_FUNCS = {
    "log10": np.log10, "min": min, "max": max, "abs": abs, "sqrt": np.sqrt,
}
# d, fc: [0980] S3/S2 base formula variables. W (office walls traversed, the
# [0980] S2 '+ 7*W' penetration term) and F (floors traversed, the [0980] S1
# '18.3*F^((F+2)/(F+1)-0.46)' floor term) are optional: formulas that do not
# mention them are unaffected by them, so S3/S4 keep working unchanged
# (backwards compatible; W added for S2, F for S4a — docs/DECISIONS.md
# D-stage8-4).
_ALLOWED_VARS = {"d", "fc", "W", "F"}


def _eval_formula(node: ast.AST, env: dict) -> float:
    if isinstance(node, ast.Expression):
        return _eval_formula(node.body, env)
    if isinstance(node, ast.BinOp):
        l, r = _eval_formula(node.left, env), _eval_formula(node.right, env)
        if isinstance(node.op, ast.Add):
            return l + r
        if isinstance(node.op, ast.Sub):
            return l - r
        if isinstance(node.op, ast.Mult):
            return l * r
        if isinstance(node.op, ast.Div):
            return l / r
        if isinstance(node.op, ast.Pow):
            return l ** r
        raise ValueError(f"unsupported binary operator {type(node.op).__name__}")
    if isinstance(node, ast.UnaryOp):
        v = _eval_formula(node.operand, env)
        if isinstance(node.op, ast.USub):
            return -v
        if isinstance(node.op, ast.UAdd):
            return v
        if isinstance(node.op, ast.Not):
            return not v
        raise ValueError(f"unsupported unary operator {type(node.op).__name__}")
    if isinstance(node, ast.BoolOp):
        vals = [_eval_formula(v, env) for v in node.values]
        if isinstance(node.op, ast.And):
            out = vals[0]
            for v in vals[1:]:
                out = out and v
            return out
        out = vals[0]
        for v in vals[1:]:
            out = out or v
        return out
    if isinstance(node, ast.Compare):
        left = _eval_formula(node.left, env)
        result = True
        for op, comparator in zip(node.ops, node.comparators):
            right = _eval_formula(comparator, env)
            if isinstance(op, ast.Gt):
                ok = left > right
            elif isinstance(op, ast.Lt):
                ok = left < right
            elif isinstance(op, ast.GtE):
                ok = left >= right
            elif isinstance(op, ast.LtE):
                ok = left <= right
            else:
                raise ValueError(f"unsupported comparison {type(op).__name__}")
            result = result and ok
            left = right
        return result
    if isinstance(node, ast.Call):
        if not isinstance(node.func, ast.Name) or node.func.id not in _ALLOWED_FUNCS:
            raise ValueError("only log10/min/max/abs/sqrt calls are allowed")
        if node.keywords:
            raise ValueError("keyword arguments are not allowed")
        args = [_eval_formula(a, env) for a in node.args]
        return float(_ALLOWED_FUNCS[node.func.id](*args))
    if isinstance(node, ast.Name):
        if node.id not in _ALLOWED_VARS:
            raise ValueError(f"unknown variable {node.id!r}")
        return float(env[node.id])
    if isinstance(node, ast.Constant):
        if isinstance(node.value, (int, float)) and not isinstance(node.value, bool):
            return float(node.value)
        raise ValueError(f"unsupported constant {node.value!r}")
    raise ValueError(f"unsupported expression node {type(node).__name__}")


def pathloss_db(formula: str, d_m: float, fc_ghz: float, w_walls: float = 0.0,
                floors: float = 0.0) -> float:
    """Evaluate a [0980] S3/S2/S1 distance-based pathloss formula string at
    (d, fc, W, F).

    d_m is the 3D distance in metres (the caller applies the [0980]
    "d = max(3D-distance, 1)" convention), fc_ghz the carrier frequency in GHz.
    w_walls is the number of office walls traversed (the [0980] S2 "+ 7*W"
    penetration term); floors is the number of floors traversed (the [0980] S1
    "18.3*F^((F+2)/(F+1)-0.46)" floor term). Formulas that do not mention W or
    F ignore them, so the S3/S4 calls (which pass neither) are unaffected --
    backwards compatible (W added for S2, F for S4a).
    """
    tree = ast.parse(formula, mode="eval")
    return float(_eval_formula(tree, {"d": float(d_m), "fc": float(fc_ghz),
                                      "W": float(w_walls), "F": float(floors)}))


# ---------------------------------------------------------------------------
# hexagon membership (pointy-top: vertices at 30 deg + k*60 deg, radius R)
# ---------------------------------------------------------------------------
def point_in_hex(x: float, y: float, cx: float, cy: float, radius: float) -> bool:
    """Point-in-hexagon test, pointy-top hexagon of circumradius `radius`.

    Derived (rule 1: no guessing): the six edges of a pointy-top hexagon give
    the constraints |dx| <= R*sqrt(3)/2 (vertical sides) and
    |dx +/- sqrt(3)*dy| <= sqrt(3)*R (the four diagonal edges); verified at the
    vertices (R*sqrt(3)/2, R/2) and (0, R) in tests/stage8.

    Public since the Stage-8 S4 batch (drop_s4 reuses it for the same
    pointy-top convention; docs/DECISIONS.md D-stage8-3).
    """
    dx, dy = x - cx, y - cy
    if abs(dx) > radius * math.sqrt(3.0) / 2.0:
        return False
    diag = math.sqrt(3.0) * radius
    return (abs(dx + math.sqrt(3.0) * dy) <= diag
            and abs(dx - math.sqrt(3.0) * dy) <= diag)


def _sample_stas_in_area(rng: np.random.Generator, centres: np.ndarray, radius: float,
                         n_stas: int, max_tries_per_sta: int = 10000) -> np.ndarray:
    """Uniform samples over the union of hexagons (rejection sampling)."""
    lo = centres.min(axis=0) - radius
    hi = centres.max(axis=0) + radius
    pts = []
    while len(pts) < n_stas:
        batch = rng.uniform(lo, hi, size=(max_tries_per_sta, 2))
        for x, y in batch:
            if any(point_in_hex(float(x), float(y), cx, cy, radius)
                   for cx, cy in centres):
                pts.append((float(x), float(y)))
                if len(pts) == n_stas:
                    break
    return np.array(pts, dtype=float)


def drop(cfg: dict, geo: dict, seed: int) -> list[Node]:
    """Drop APs + associated STAs for the S3 scenario. Deterministic in `seed`.

    Reuse 1 only (see module docstring for the reuse-3 gap). `geo` is the dict
    returned by tgax.geometry.indoor_small_bss.build.
    """
    if geo.get("reuse") != 1:
        raise NotImplementedError(
            "S3 reuse-3 dropping needs the Figure-7 co-channel assignment "
            "(docs/OPEN_QUESTIONS.md 2026-12-19); reuse 1 is implemented")

    rng = np.random.default_rng(seed)
    nodes: list[Node] = []

    centres = np.array(geo["cell_centres"], dtype=float)
    n_aps = centres.shape[0]
    ap_h = float(cfg["nodes"]["ap_height_m"]["value"])
    sta_h = float(cfg["nodes"]["sta_height_m"]["value"])
    radius = float(geo["cell_radius_m"])
    n1 = int(cfg["nodes"]["stas_per_ap"]["value"])

    # APs: one per cell centre, [0980]: "AP is placed at the center of the
    # hexagon, with 3m antenna height".
    for i, (cx, cy) in enumerate(centres):
        nodes.append(Node(pos=(float(cx), float(cy), ap_h), role="AP", apartment=i))

    # STAs: [0980] iid-drop-until-full procedure with strongest-AP association.
    formula = cfg["propagation"]["pathloss_formula"]["value"]
    shadow_std = float(cfg["propagation"]["shadowing_std_db"]["value"])
    fc_ghz = float(cfg["phy"]["carrier_ghz"]["value"])
    # NB: all APs share the same tx power ([0980] Common Parameters), so the
    # strongest-AP decision reduces to argmin(PL + shadowing); no tx power term.

    counts = np.zeros(n_aps, dtype=int)
    sta_xy: list[tuple[float, float]] = []
    sta_ap: list[int] = []  # the AP each STA associated with (PL+shadowing argmin)
    while np.any(counts < n1):
        cand = _sample_stas_in_area(rng, centres, radius, n1 * 4)
        for x, y in cand:
            if np.all(counts >= n1):
                break
            d = np.maximum(np.linalg.norm(centres - np.array([x, y]), axis=1), 1.0)
            pl = np.array([pathloss_db(formula, di, fc_ghz) for di in d])
            shadow = rng.normal(0.0, shadow_std, size=n_aps)
            # strongest AP = highest received power = min(PL + shadowing)
            # (equal tx powers); shadow drawn iid per candidate link.
            best = int(np.argmin(pl + shadow))
            if counts[best] < n1:
                counts[best] += 1
                sta_xy.append((float(x), float(y)))
                sta_ap.append(best)

    for (x, y), ap in zip(sta_xy, sta_ap):
        nodes.append(Node(pos=(x, y, sta_h), role="STA", apartment=ap))

    if not np.all(counts == n1):
        raise RuntimeError(f"S3 drop failed to fill all APs: {counts.tolist()}")
    return nodes
