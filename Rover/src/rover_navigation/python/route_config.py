"""Strict loading of a test geometry fixture; no ROS imports or fallback values."""

from dataclasses import dataclass
from pathlib import Path

import yaml

from .route import ConstructionLimits, RouteError, RouteParameters


@dataclass(frozen=True)
class RouteConfig:
    parameters: RouteParameters
    limits: ConstructionLimits


def load_route_config(path):
    try:
        values = yaml.safe_load(Path(path).read_text())
        if not isinstance(values, dict) or set(values) != {'geometry', 'construction_limits'}:
            raise RouteError("route config requires only geometry and construction_limits mappings")
        if not all(isinstance(v, dict) for v in values.values()):
            raise RouteError("route config sections must be mappings")
        return RouteConfig(RouteParameters(**values['geometry']),
                           ConstructionLimits(**values['construction_limits']))
    except (TypeError, yaml.YAMLError) as exc:
        raise RouteError("invalid, missing or unexpected route configuration key") from exc
