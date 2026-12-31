from pathlib import Path

import pytest

from standalone_examples.calculate_ee_properties import calculate_ee_properties
from trajsim2d_core.twodmanip import PlanarManipulator


def test_tipping_torque_uses_attachment_origin_and_link_transforms(tmp_path):
    urdf = tmp_path / "lever.urdf"
    urdf.write_text(
        """<robot name="lever">
          <link name="base"><inertial><mass value="2"/></inertial></link>
          <link name="arm">
            <inertial><origin xyz="0.5 0 0"/><mass value="3"/></inertial>
          </link>
          <joint name="joint" type="revolute">
            <parent link="base"/><child link="arm"/>
            <origin xyz="0 1.5 0" rpy="0 0 1.5707963267948966"/>
            <axis xyz="0 0 1"/>
            <limit lower="-1" upper="1" effort="10" velocity="1"/>
          </joint>
          <end_effector name="magnet" type="magnetic">
            <link>base</link><offset><origin xyz="0 0.5 0"/></offset>
          </end_effector>
        </robot>""",
        encoding="utf-8",
    )

    # Relative to the attachment, the base lever is -0.5 m and the arm lever is 1.5 m.
    assert calculate_ee_properties(urdf) == pytest.approx((49.05, 34.335, 1.4))
    assert calculate_ee_properties(urdf, (0, -2, 0)) == pytest.approx((49.05, 0.0, 0.0))


def test_world_5_legacy_metadata_and_generated_inertials_agree(tmp_path):
    bundled = Path(__file__).resolve().parents[1] / "example_environments/5/world.urdf"
    generated = tmp_path / "generated.urdf"
    PlanarManipulator.load_from_urdf(bundled).save_to_urdf(generated)

    legacy_result = calculate_ee_properties(bundled)
    assert legacy_result == pytest.approx((152.541045, 24.118625, 2.965312))
    assert calculate_ee_properties(generated) == pytest.approx(legacy_result)


@pytest.mark.parametrize("cosine", [-0.6, 0.6])
def test_mount_angle_changes_tipping_torque_and_normal_force(tmp_path, cosine):
    urdf = tmp_path / "tilted_mount.urdf"
    urdf.write_text(
        f"""<robot name="tilted_mount">
          <trajsim2d>
            <base_transform>{cosine} 0.8 4 -0.8 {cosine} 3 0 0 1</base_transform>
          </trajsim2d>
          <link name="base_link">
            <inertial><origin xyz="0 1 0"/><mass value="2"/></inertial>
          </link>
          <end_effector name="magnet" type="magnetic">
            <link>base_link</link><adhesion>20</adhesion>
          </end_effector>
        </robot>""",
        encoding="utf-8",
    )

    weight = 2 * 9.81
    torque = 0.8 * weight
    assert calculate_ee_properties(urdf) == pytest.approx(
        (weight, torque, 2 * torque / (20 + cosine * weight))
    )
    assert calculate_ee_properties(urdf, (-1, 0, 0)) == pytest.approx(
        (weight, weight, 2 * weight / 20)
    )


def test_width_is_infeasible_when_gravity_exceeds_adhesion(tmp_path):
    urdf = tmp_path / "ceiling_mount.urdf"
    urdf.write_text(
        """<robot name="ceiling_mount">
          <trajsim2d><base_transform>-1 0 0 0 -1 0 0 0 1</base_transform></trajsim2d>
          <link name="base_link"><inertial><mass value="2"/></inertial></link>
          <end_effector name="magnet" type="magnetic">
            <link>base_link</link><adhesion>19</adhesion>
          </end_effector>
        </robot>""",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="no positive normal force"):
        calculate_ee_properties(urdf)


@pytest.mark.parametrize("mass", ["invalid", "-1", "0", "nan"])
def test_invalid_or_zero_total_mass_is_rejected(tmp_path, mass):
    urdf = tmp_path / "invalid.urdf"
    urdf.write_text(
        f'<robot name="invalid"><link name="base"><inertial><mass value="{mass}"/></inertial></link></robot>',
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="mass|Mass|weight"):
        calculate_ee_properties(urdf)
