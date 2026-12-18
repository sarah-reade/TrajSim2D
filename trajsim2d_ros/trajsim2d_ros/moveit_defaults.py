"""Default adhesion-safe MoveIt settings shared with offline analysis."""

ADHESION_SAFE_SHARED_CONFIG = {
    "dynamic_step_size": 0.05,
    "maximum_edge_duration": 5.0,
    "initial_horizon": 8,
    "position_tolerance": 0.0001,
    "minimum_clearance": 0.0,
    "minimum_adhesion": 0.1,
    "obstacle_influence": 0.119,
    "joint_limit_influence": 0.24,
    "adhesion_influence": 5.624,
    "repulsive_gain": 0.844,
    "goal_power": 2.0255,
    "potential_cap": 10.25,
    "default_acceleration": 1.0,
    "jerk_limit": 8.0,
    "use_mpc_steering": True
}

ADHESION_SAFE_APF_CONFIG = {
    "max_iterations": 100000,
    "step_size": 0.0914,
    "attractive_gain": 0.9286,
}


def default_apf_settings():
    """Return the default TrajSim2D AS_APF parameter mapping."""
    return {**ADHESION_SAFE_SHARED_CONFIG, **ADHESION_SAFE_APF_CONFIG}
