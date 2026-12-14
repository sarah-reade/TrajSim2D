from unittest.mock import Mock, patch

import numpy as np

from trajsim2d_core.calculations import Trajectory
from trajsim2d_core.visualisation import update_trajectory_visualisation


def test_quintic_playback_reconstructs_the_supplied_motion():
    times = np.array([0.2, 0.6, 1.3])
    trajectory = Trajectory(
        times, (times**5)[:, None], np.eye(3), 1,
        waypoint_velocities=(5 * times**4)[:, None],
        waypoint_accelerations=(20 * times**3)[:, None],
    )
    for time in (0.2, 0.3, 0.6, 0.95, 1.3):
        position, velocity = trajectory.sample(time)
        np.testing.assert_allclose(position, [time**5])
        np.testing.assert_allclose(velocity, [5 * time**4])
    np.testing.assert_allclose(trajectory.sample(0), ([times[0]**5], [0]))
    np.testing.assert_allclose(trajectory.sample(2), ([times[-1]**5], [0]))


def test_playback_uses_only_derivatives_available_at_both_ends():
    trajectory = Trajectory(
        np.array([0., 1., 2.]), np.array([[0.], [1.], [3.]]), np.eye(3), 1,
        waypoint_velocities=[np.array([0.]), np.array([0.]), None],
        waypoint_accelerations=[np.array([2.]), None, None],
    )
    np.testing.assert_allclose(trajectory.sample(0.25), ([0.15625], [1.125]))
    np.testing.assert_allclose(trajectory.sample(1.25), ([1.5], [2.]))


def test_renderer_draws_distinct_poses_between_input_samples_and_draws_the_goal():
    trajectory = Trajectory(
        np.array([0., 0.05]), np.array([[0.], [1.]]), np.eye(3), 1,
        waypoint_velocities=np.zeros((2, 1)), waypoint_accelerations=np.zeros((2, 1)),
    )
    canvas = Mock()
    with patch("trajsim2d_core.visualisation.visualise_arm", return_value=([1], None)) as draw:
        for time in (0.0125, 0.025, 0.0375):
            _, done, index = update_trajectory_visualisation(time, canvas, None, trajectory, [])
            assert not done and index == 1
        _, done, index = update_trajectory_visualisation(0.051, canvas, None, trajectory, [1])
        assert done and index == 1
    np.testing.assert_allclose([call.kwargs["joint_config"][0] for call in draw.call_args_list],
                               [0.103515625, 0.5, 0.896484375, 1.0])
    canvas.remove_shape.assert_called_once_with(1)


def test_single_waypoint_is_a_stationary_playback():
    trajectory = Trajectory(np.array([0.]), np.array([[0.5]]), np.eye(3), 1)
    np.testing.assert_allclose(trajectory.sample(0), ([0.5], [0.]))
    np.testing.assert_allclose(trajectory.sample(1), ([0.5], [0.]))
