from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import pytest

yaml = pytest.importorskip("yaml")

# A sourced ROS workspace may already have a different copy of this module.
module_path = Path(__file__).resolve().parents[1] / "trajsim2d_ros/trajsim2d_ros/moveit_defaults.py"
spec = spec_from_file_location("moveit_defaults", module_path)
moveit_defaults = module_from_spec(spec)
spec.loader.exec_module(moveit_defaults)
load_planner_config = moveit_defaults.load_planner_config
replace_mempbga_gene_bounds = moveit_defaults.replace_mempbga_gene_bounds


def test_packaged_moveit_defaults_cover_all_planners():
    path, pipelines = load_planner_config()
    assert path.name == "motion_planners.yaml"
    assert {pipeline: len(settings["planner_configs"]) for pipeline, settings in pipelines.items()} == {
        "ompl": 23,
        "pilz_industrial_motion_planner": 3,
        "chomp": 1,
        "stomp": 1,
        "trajopt": 1,
        "moveit_plugin_template": 2,
        "adhesion_safe": 66,
    }
    adhesion_safe = pipelines["adhesion_safe"]
    assert adhesion_safe["rrt_seed"] == -1
    assert adhesion_safe["retime_validated_apf_path"] is True
    assert adhesion_safe["apf_retiming_budget_s"] == 2.5
    assert adhesion_safe["planner_configs"]["AS_APF"]["step_size"] == 0.0914
    assert adhesion_safe["planner_configs"]["AS_APF_MEMPBGA"]["mempbga_step_size_min"] == 0.001


def test_custom_moveit_config_is_complete_and_can_omit_gene_bounds(tmp_path):
    _, config = load_planner_config()
    config["ompl"]["planner_configs"]["RRTConnectkConfigDefault"]["range"] = 0.3
    apf = config["adhesion_safe"]["planner_configs"]["AS_APF_MEMPBGA"]
    del apf["mempbga_step_size_min"], apf["mempbga_step_size_max"]
    path = tmp_path / "tuned.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")

    selected_path, selected = load_planner_config(path)
    assert selected_path == path
    assert selected == config
    assert "mempbga_step_size_min" not in selected["adhesion_safe"]["planner_configs"]["AS_APF_MEMPBGA"]


@pytest.mark.parametrize("field", ["pipeline", "planner", "gain"])
def test_custom_moveit_config_reports_missing_required_settings(tmp_path, field):
    _, config = load_planner_config()
    if field == "pipeline":
        del config["ompl"]
        setting = "ompl"
    elif field == "planner":
        del config["adhesion_safe"]["planner_configs"]["AS_APF"]
        setting = "adhesion_safe.planner_configs.AS_APF"
    else:
        del config["adhesion_safe"]["planner_configs"]["AS_APF"]["attractive_gain"]
        setting = "adhesion_safe.planner_configs.AS_APF.attractive_gain"
    path = tmp_path / "incomplete.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError) as error:
        load_planner_config(path)
    assert str(error.value) == f"{path}: {setting} is required"


def test_legacy_gene_file_replaces_defaults_without_mutating_aliased_planners(tmp_path):
    _, config = load_planner_config()
    planners = config["adhesion_safe"]["planner_configs"]
    gene_file = tmp_path / "legacy.yaml"
    gene_file.write_text(
        "AS_RRT_CONNECT_BESTP_MEMPBGA:\n"
        "  mempbga_step_size_min: 0.05\n"
        "  mempbga_step_size_max: 0.12\n",
        encoding="utf-8",
    )

    replace_mempbga_gene_bounds(planners, gene_file)
    assert planners["AS_RRT_CONNECT_BESTP_MEMPBGA"]["mempbga_step_size_min"] == 0.05
    assert "mempbga_step_size_min" not in planners["AS_RRT_CONNECT_BESTP_LAZY_MEMPBGA"]
    assert "mempbga_step_size_min" not in planners["AS_APF_MEMPBGA"]
    assert planners["AS_APF_MEMPBGA"]["mempbga_population_size"] == 8

    replace_mempbga_gene_bounds(planners, "none")
    assert "mempbga_step_size_min" not in planners["AS_RRT_CONNECT_BESTP_MEMPBGA"]


def test_invalid_planner_file_includes_path(tmp_path):
    path = tmp_path / "malformed.yaml"
    with pytest.raises(ValueError, match="malformed.yaml"):
        load_planner_config(path)

    path.write_text("ompl: [\n", encoding="utf-8")
    with pytest.raises(ValueError, match="malformed.yaml"):
        load_planner_config(path)
