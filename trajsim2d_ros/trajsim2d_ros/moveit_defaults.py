"""Load TrajSim2D's packaged and per-domain MoveIt planner settings."""

from copy import deepcopy
import math
from pathlib import Path
import re

import yaml


_ADHESION_SAFE = "adhesion_safe"
_GENE_SETTING = re.compile(r"mempbga_[a-zA-Z][a-zA-Z0-9_]*_(?:min|max|bits)")


def _read_yaml(path):
    try:
        with path.open(encoding="utf-8") as stream:
            return yaml.safe_load(stream)
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        raise ValueError(f"{path}: {exc}") from exc


def _require_settings(config, defaults, path, prefix=""):
    """Check the settings supplied by TrajSim2D, leaving optional plugin keys alone."""
    if not isinstance(config, dict) or any(not isinstance(key, str) for key in config):
        raise ValueError(f"{path}: {prefix or 'planner configuration'} must be a mapping with string keys")
    for key, default in defaults.items():
        setting = f"{prefix}.{key}" if prefix else key
        if _GENE_SETTING.fullmatch(key):
            continue
        if key not in config:
            raise ValueError(f"{path}: {setting} is required")
        value = config[key]
        if isinstance(default, dict):
            _require_settings(value, default, path, setting)
        elif type(value) is not type(default):
            raise ValueError(f"{path}: {setting} must be {type(default).__name__}")
        elif isinstance(value, float) and not math.isfinite(value):
            raise ValueError(f"{path}: {setting} must be finite")


def _validate_gene_bounds(bounds, planner_configs, path):
    if not isinstance(bounds, dict):
        raise ValueError(f"{path}: expected a mapping from MemPBGA planner IDs to gene bounds")
    for planner_id, settings in bounds.items():
        if planner_id not in planner_configs or not planner_id.endswith("_MEMPBGA"):
            raise ValueError(f"{path}: unknown MemPBGA planner ID {planner_id!r}")
        if not isinstance(settings, dict):
            raise ValueError(f"{path}: expected a parameter mapping for {planner_id}")
        for key, value in settings.items():
            location = f"{path}: {planner_id}.{key}"
            if not isinstance(key, str) or not _GENE_SETTING.fullmatch(key):
                raise ValueError(f"{location}: invalid gene setting")
            if type(value) not in (int, float) or (type(value) is float and not math.isfinite(value)):
                raise ValueError(f"{location}: expected a finite numeric value")
            if key.endswith("_bits") and (type(value) is not int or not 1 <= value <= 16):
                raise ValueError(f"{location}: expected an integer bit width between 1 and 16")
        for gene in {key.rsplit("_", 1)[0] for key in settings}:
            lower = settings.get(f"{gene}_min")
            upper = settings.get(f"{gene}_max")
            if lower is None or upper is None or not 0 <= lower <= upper:
                raise ValueError(f"{path}: {planner_id}.{gene}: expected both bounds with 0 <= min <= max")


def _validate_config(config, defaults, path):
    _require_settings(config, defaults, path)
    for pipeline, settings in config.items():
        if pipeline not in defaults:
            raise ValueError(f"{path}: unknown planner pipeline {pipeline!r}")
        generated_keys = {"manipulator"}
        if pipeline == _ADHESION_SAFE:
            generated_keys.update(("gravity", "urdf_path", "save_planner_diagnostics"))
        for key in generated_keys.intersection(settings):
            raise ValueError(f"{path}: {pipeline}.{key} is managed by TrajSim2D")
        for planner_id in settings["planner_configs"]:
            if planner_id not in defaults[pipeline]["planner_configs"]:
                raise ValueError(f"{path}: unknown planner ID {pipeline}.{planner_id}")

    adhesion_safe = config[_ADHESION_SAFE]
    location = f"{path}: {_ADHESION_SAFE}"
    if not -1 <= adhesion_safe["rrt_seed"] <= 0xFFFFFFFF:
        raise ValueError(f"{location}.rrt_seed: expected -1 or an unsigned 32-bit integer")
    if adhesion_safe["apf_retiming_budget_s"] <= 0:
        raise ValueError(f"{location}.apf_retiming_budget_s: expected a positive number")

    planner_configs = adhesion_safe["planner_configs"]
    gene_bounds = {}
    for planner_id, settings in planner_configs.items():
        if "seed" in settings and (
            type(settings["seed"]) is not int or not 0 <= settings["seed"] <= 0xFFFFFFFF
        ):
            raise ValueError(f"{location}.planner_configs.{planner_id}.seed: expected an unsigned 32-bit integer")
        genes = {key: value for key, value in settings.items() if _GENE_SETTING.fullmatch(key)}
        if genes:
            gene_bounds[planner_id] = genes
    _validate_gene_bounds(gene_bounds, planner_configs, location)


def _packaged_config_path():
    # Also support offline callers importing the module from a source checkout.
    source_path = Path(__file__).resolve().parents[1] / "config" / "motion_planners.yaml"
    if source_path.is_file():
        return source_path
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("trajsim2d_ros")) / "config" / "motion_planners.yaml"


def load_planner_config(filename=""):
    """Return the resolved file and validated settings for one MoveIt node."""
    default_path = _packaged_config_path().resolve()
    path = Path(filename).expanduser().resolve() if filename else default_path
    defaults = _read_yaml(default_path)
    if not isinstance(defaults, dict):
        raise ValueError(f"{default_path}: expected a mapping of MoveIt pipelines")
    config = defaults if path == default_path else _read_yaml(path)
    _validate_config(config, defaults, path)

    # YAML aliases may refer to the same planner mapping. Runtime overrides
    # must affect only the target planner.
    for settings in config.values():
        settings["planner_configs"] = {
            planner_id: deepcopy(params) for planner_id, params in settings["planner_configs"].items()
        }
    return path, config


def replace_mempbga_gene_bounds(planner_configs, filename):
    """Apply the legacy gene file, with 'none' disabling the packaged bounds."""
    if not filename:
        return
    if filename == "none":
        bounds = {}
        path = filename
    else:
        path = Path(filename).expanduser()
        bounds = _read_yaml(path)
        if bounds is None:
            bounds = {}
    _validate_gene_bounds(bounds, planner_configs, path)

    for planner_id, settings in planner_configs.items():
        for key in list(settings):
            if _GENE_SETTING.fullmatch(key):
                del settings[key]
        settings.update(bounds.get(planner_id, {}))


def default_apf_settings():
    """Return the default TrajSim2D AS_APF settings for offline analysis."""
    _, pipelines = load_planner_config()
    adhesion_safe = pipelines[_ADHESION_SAFE]
    shared = {
        key: value for key, value in adhesion_safe.items()
        if key not in (
            "planning_plugin", "request_adapters", "planner_configs", "rrt_seed",
            "retime_validated_apf_path", "apf_retiming_budget_s",
        )
    }
    return {**shared, **adhesion_safe["planner_configs"]["AS_APF"]}
