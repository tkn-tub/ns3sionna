"""Scenario configuration loading and validation (Stage 1).

Contract (tests/stage1/):
    load(path) -> dict          parse + validate a config/tgax/*.yaml scenario file
    floor_loss_db(cfg, floor)   TGax floor-penetration loss [dB]; formula is cfg-driven

Schema (AGENTS.md rule 2): every parameter mapping carries value/unit/source/status;
status must be one of VERIFIED_STATUSES; value must not be null; source must be
non-empty. A *parameter mapping* is any dict containing at least one of these keys
(dicts without them are recursed into; lists are recursed element-wise).

The floor-loss formula is evaluated from the config string with a restricted AST
interpreter (arithmetic + one variable), so no physics constant lives in code.
Reference implementation for tests: tests/common/physics.py::tgax_floor_loss_db.
"""

from __future__ import annotations

import ast
from pathlib import Path

import yaml

VERIFIED_STATUSES = ("verified", "unverified", "assumption")
_PARAM_KEYS = ("value", "unit", "source", "status")


class ConfigError(ValueError):
    """Raised when a scenario config violates the Stage-1 schema."""


def _is_param_mapping(node) -> bool:
    return isinstance(node, dict) and any(k in node for k in _PARAM_KEYS)


def _walk(node, path=""):
    """Yield (path, mapping) for every parameter mapping in the config tree."""
    if _is_param_mapping(node):
        yield path, node
        return
    if isinstance(node, dict):
        for k, v in node.items():
            yield from _walk(v, f"{path}/{k}")
    elif isinstance(node, list):
        for i, v in enumerate(node):
            yield from _walk(v, f"{path}[{i}]")


def validate(cfg, origin="<config>"):
    """Validate the Stage-1 parameter schema in-place; raise ConfigError on any violation."""
    if not isinstance(cfg, dict):
        raise ConfigError(f"{origin}: top level must be a mapping, got {type(cfg).__name__}")
    if not str(cfg.get("scenario", "")).strip():
        raise ConfigError(f"{origin}: missing/empty 'scenario' name")
    n_params = 0
    for path, p in _walk(cfg):
        n_params += 1
        for key in _PARAM_KEYS:
            if key not in p:
                raise ConfigError(f"{origin}{path}: parameter missing '{key}'")
        if p["status"] not in VERIFIED_STATUSES:
            raise ConfigError(
                f"{origin}{path}: status {p['status']!r} not allowed "
                f"(expected one of {VERIFIED_STATUSES})"
            )
        if p["value"] is None:
            raise ConfigError(f"{origin}{path}: value is null")
        if not str(p["source"]).strip():
            raise ConfigError(f"{origin}{path}: empty source")
    if n_params == 0:
        raise ConfigError(f"{origin}: no parameters found")
    return cfg


def load(path):
    """Load and validate a scenario YAML. Returns the parsed dict."""
    p = Path(path)
    cfg = yaml.safe_load(p.read_text())
    return validate(cfg, origin=str(p))


# ---------------------------------------------------------------------------
# floor penetration loss (formula from config, safe evaluation)
# ---------------------------------------------------------------------------

_BINOPS = {
    ast.Add: lambda a, b: a + b,
    ast.Sub: lambda a, b: a - b,
    ast.Mult: lambda a, b: a * b,
    ast.Div: lambda a, b: a / b,
    ast.Pow: lambda a, b: a**b,
}


def _eval_formula(expr: str, var: str, value: float) -> float:
    """Evaluate an arithmetic expression in a single variable; nothing else is allowed."""

    def ev(node):
        if isinstance(node, ast.Expression):
            return ev(node.body)
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
            return float(node.value)
        if isinstance(node, ast.Name):
            if node.id != var:
                raise ConfigError(f"formula {expr!r}: unknown variable {node.id!r} (expected {var!r})")
            return float(value)
        if isinstance(node, ast.BinOp) and type(node.op) in _BINOPS:
            return _BINOPS[type(node.op)](ev(node.left), ev(node.right))
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.UAdd, ast.USub)):
            a = ev(node.operand)
            return a if isinstance(node.op, ast.UAdd) else -a
        raise ConfigError(f"formula {expr!r}: disallowed syntax {ast.dump(node)}")

    try:
        tree = ast.parse(expr, mode="eval")
    except SyntaxError as e:
        raise ConfigError(f"formula {expr!r}: syntax error: {e}") from e
    return float(ev(tree))


def floor_loss_db(cfg: dict, floor: int) -> float:
    """TGax floor-penetration loss [dB] for `floor` traversed floors (F).

    Formula string comes from cfg["propagation"]["floor_loss_formula"]["value"]
    (source: 11-14/0980r16 "1 - Residential Scenario", pathloss model term
    18.3*F**((F+2)/(F+1)-0.46); cf. 11-14/0882).
    """
    try:
        formula = cfg["propagation"]["floor_loss_formula"]["value"]
    except (KeyError, TypeError) as e:
        raise ConfigError(
            "cfg is missing propagation.floor_loss_formula.value"
        ) from e
    if not isinstance(formula, str) or not formula.strip():
        raise ConfigError(f"propagation.floor_loss_formula.value must be a non-empty string, got {formula!r}")
    if int(floor) != floor or floor < 1:
        raise ConfigError(f"floor must be an integer >= 1, got {floor!r}")
    return _eval_formula(formula, "F", float(floor))