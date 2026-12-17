###############################################################################
## @file calculations.py
## @brief 
##
## This file is part of the TrajSim2D project, a 2D planar manipulator simulator
## for trajectory planning, collision testing, and environment visualization.
## 
## Module responsibilities:
## - <List main purpose of this file, e.g., "Forward kinematics and Jacobian calculations">
## - <Optional: physics, dynamics, or utility functions>
##
## Author: Sarah Reade
## Email: 28378329@students.lincoln.ac.uk
## Date: 2025-10-23
## Version: 0.0.1
##
## License: MIT
##
## Usage:
## >>> from trajsim2d_core.manip import PlanarManipulator
## >>> arm = PlanarManipulator(num_joints=3, link_lengths=[1.0, 1.0, 0.5])
## >>> q = [0.0, 1.0, 0.5]
## >>> pos = arm.forward_kinematics(q)
###############################################################################

# Imports
from dataclasses import dataclass
import threading
import time
from trajsim2d_core.utils import calc_array_diff_array, get_array_midpoints
from trajsim2d_core.twodmanip import PlanarManipulator
import numpy as np

class Path:
    """
    ## @brief Data structure to hold path information
    ##
    ## This class encapsulates the path data for a manipulator, including
    ## joint positions and base transformation matrices at discrete waypoints.
    ##
    ## @param trajectories List[Trajectory]: List of Trajectory objects.
    ## @param base_tfs np.ndarray: Base transformation matrices at each time point.
    ## @param attachment_end bool: Whether the end effector is attached to the base.
    """
    def __init__(self, trajectories, base_tfs, attachment_end):
        self.trajectories = []                  # list of N trajectories
        for trajectory in trajectories:  
            self.trajectories.append(trajectory)
            
        self.base_tfs = base_tfs                # np.ndarray of shape (N, 3, 3)
        self.attachment_end = attachment_end    # np.ndarray of shape (N,)
    


@dataclass(frozen=True)
class AdhesionEvaluation:
    """Adhesion-safe planner model results at the trajectory waypoints."""

    base_wrench: np.ndarray
    contact_margins: np.ndarray
    margin: np.ndarray
    minimum_margin: float


class Trajectory:
    """
    ## @brief Data structure to hold trajectory information
    ##
    ## This class encapsulates the trajectory data for a manipulator, including
    ## joint positions, velocities, accelerations, torques, and base wrench forces
    ## at discrete time points.
    ##
    ## @param time np.ndarray: Array of time points.
    ## @param q np.ndarray: Joint positions at each time point.
    ## @param qdot np.ndarray: Joint velocities at each time point.
    ## @param qdotdot np.ndarray: Joint accelerations at each time point.
    ## @param tau np.ndarray: Joint torques at each time point.
    ## @param base_wrench np.ndarray: Base wrench forces at each time point.
    ## @param base_tf np.ndarray: Base transformation matrix.
    ## @param in_collision np.ndarray: Collision status at each time point.
    """
    def __init__(self, time, q, base_tf, attachment_end, *, waypoint_velocities=None, waypoint_accelerations=None):
        self.time = time                  # np.ndarray of shape (N,)
        self.q = q                        # np.ndarray of shape (N, n)
        self.base_tf = base_tf            # np.ndarray of shape (3, 3)
        # Supplied knot derivatives are used for playback and take priority for wrench evaluation.
        self.waypoint_velocities = waypoint_velocities
        self.waypoint_accelerations = waypoint_accelerations
        self.adhesion_evaluation = None
        
        N, n = self.q.shape

        # Initialize dependent quantities as arrays of the correct shape
        self.qdot = np.zeros((N-1, n), dtype=np.float64)      # shape (N-1, n)
        self.qdotdot = np.zeros((max(N-2, 0), n), dtype=np.float64)
        self.qdotdot_exceeded = np.zeros((N,), dtype=bool)  # shape (N,)
        self.tau = np.zeros((N, n), dtype=np.float64)         # shape (N, n)
        self.tau_exceeded = np.zeros((N,), dtype=bool)  # shape (N,)
        self.base_wrench = np.zeros((N, 3), dtype=np.float64) # shape (N, 3)
        self.adhesion_exceeded = np.zeros((N,), dtype=bool)  # shape (N,)
        self.in_collision = np.zeros((N,), dtype=bool)  # shape (N,)
        self.attachment_end: int = attachment_end

    def sample(self, time):
        """Return the position and velocity at a playback time.

        Interpolate each interval with quintic Hermite when both endpoint velocities
        and accelerations are available, cubic Hermite with velocities alone, and
        linear interpolation with positions alone. Missing knot data can be None.
        """
        if time < self.time[0]:
            return self.q[0].copy(), np.zeros_like(self.q[0])
        if time > self.time[-1]:
            return self.q[-1].copy(), np.zeros_like(self.q[-1])

        velocities = self.waypoint_velocities
        if len(self.time) == 1:
            velocity = velocities[0] if velocities is not None else None
            return self.q[0].copy(), velocity.copy() if velocity is not None else np.zeros_like(self.q[0])

        right = min(np.searchsorted(self.time, time, side="right"), len(self.time) - 1)
        left = right - 1
        dt = self.time[right] - self.time[left]
        fraction = (time - self.time[left]) / dt
        start = self.q[left]
        displacement = self.q[right] - start
        if velocities is None or velocities[left] is None or velocities[right] is None:
            return start + fraction * displacement, displacement / dt

        # Coefficients are in normalized time, with position relative to the first knot.
        c1 = dt * velocities[left]
        end_velocity = dt * velocities[right]
        accelerations = self.waypoint_accelerations
        if accelerations is None or accelerations[left] is None or accelerations[right] is None:
            c2 = 3 * displacement - 2 * c1 - end_velocity
            c3 = -2 * displacement + c1 + end_velocity
            position = start + fraction * (c1 + fraction * (c2 + fraction * c3))
            velocity = (c1 + fraction * (2 * c2 + fraction * 3 * c3)) / dt
            return position, velocity

        c2 = 0.5 * dt**2 * accelerations[left]
        remaining_position = displacement - c1 - c2
        remaining_velocity = end_velocity - c1 - 2 * c2
        remaining_acceleration = dt**2 * accelerations[right] - 2 * c2
        c3 = 10 * remaining_position - 4 * remaining_velocity + 0.5 * remaining_acceleration
        c4 = -15 * remaining_position + 7 * remaining_velocity - remaining_acceleration
        c5 = 6 * remaining_position - 3 * remaining_velocity + 0.5 * remaining_acceleration
        position = start + fraction * (c1 + fraction * (c2 + fraction * (c3 + fraction * (c4 + fraction * c5))))
        velocity = (c1 + fraction * (2 * c2 + fraction * (3 * c3 + fraction * (4 * c4 + fraction * 5 * c5)))) / dt
        return position, velocity
        
    def info(self) -> str:
        """Return a readable summary of the trajectory."""
        return (
            "Trajectory(\n"
            f"  time shape: {self.time.shape},\n"
            f"  duration: {self.time[-1] - self.time[0]:.3f} s,\n"
            f"  q shape: {self.q.shape},\n"
            f"  qdot shape: {self.qdot.shape},\n"
            f"  qdotdot shape: {self.qdotdot.shape},\n"
            f"  tau shape: {self.tau.shape},\n"
            f"  base_wrench shape: {self.base_wrench.shape},\n"
            f"  collision points: {np.count_nonzero(self.in_collision)},\n"
            f"  attachment_end: {self.attachment_end}\n"
            ")"
        )

    def __str__(self) -> str:
        return self.info()
        
def evaluate_path(path: Path, manip: PlanarManipulator):
    pass


def _wrench_waypoint_derivatives(traj: Trajectory, dt):
    """Align finite differences with the waypoints, then apply supplied derivatives."""
    velocities = np.zeros_like(traj.q, dtype=float)
    accelerations = np.zeros_like(velocities)
    if dt.size:
        velocities[0] = traj.qdot[0]
        velocities[-1] = traj.qdot[-1]
    if dt.size > 1:
        previous_dt = dt[:-1, np.newaxis]
        next_dt = dt[1:, np.newaxis]
        # Interpolate the interval-midpoint velocities at each interior waypoint.
        velocities[1:-1] = (
            next_dt * traj.qdot[:-1] + previous_dt * traj.qdot[1:]
        ) / (previous_dt + next_dt)
        accelerations[1:-1] = traj.qdotdot
        accelerations[0] = traj.qdotdot[0]
        accelerations[-1] = traj.qdotdot[-1]
        velocities[0] -= 0.5 * dt[0] * accelerations[0]
        velocities[-1] += 0.5 * dt[-1] * accelerations[-1]

    for estimated, supplied in (
        (velocities, traj.waypoint_velocities),
        (accelerations, traj.waypoint_accelerations),
    ):
        if supplied is not None:
            for index, derivative in enumerate(supplied):
                if derivative is not None:
                    # Keep malformed rows from broadcasting into every joint.
                    if np.shape(derivative) != (traj.q.shape[1],):
                        raise ValueError("Waypoint derivatives must contain one value per joint.")
                    estimated[index] = derivative

    return velocities, accelerations



# calculate outputs based on trajectory
def evaluate_trajectory(traj: Trajectory, manip: PlanarManipulator, obj=None):
    """
    ## @brief Evaluates the trajectory to compute velocities, accelerations, torques, base wrench forces, and collision status.
    ## 
    ## This function computes the joint velocities, accelerations, torques, base wrench forces, and collision status
    ## for each time point in the given trajectory of a planar manipulator.
    ## 
    ## @param traj Trajectory: The trajectory to evaluate.
    ## @param manip PlanarManipulator: The manipulator for which the trajectory is defined. 
    """

    # calculate dt
    dt = calc_array_diff_array(traj.time)
    
    # calculate qdot
    dq = calc_array_diff_array(traj.q)
    
    traj.qdot = dq / dt[:, np.newaxis]

    # calculate qdotdot
    dqdot = calc_array_diff_array(traj.qdot)
    dqdt = get_array_midpoints(dt)
    traj.qdotdot = dqdot / dqdt[:, np.newaxis]
    adhesion = traj.adhesion_evaluation
    if adhesion is None:
        velocities, accelerations = _wrench_waypoint_derivatives(traj, dt)
    else:
        traj.base_wrench[:] = adhesion.base_wrench
        traj.adhesion_exceeded[:] = adhesion.margin > adhesion.minimum_margin
    
    ## for all timepoints
    for i in range(len(traj.time)):
        
        # calculate torque # static for now
        traj.tau[i] = calculate_torque(manip, traj.base_tf, traj.q[i])

        if adhesion is None:
            traj.base_wrench[i] = calculate_base_wrench_force(
                manip, traj.base_tf, traj.q[i],
                qdot=velocities[i], qdotdot=accelerations[i], tau=traj.tau[i],
            )
            traj.adhesion_exceeded[i] = adhesion_exceeded(traj.base_wrench[i], manip.end_effector)
    
        # check if in collision
        traj.in_collision[i] = manip.in_collision(traj.q[i], objs=obj,base_transform=traj.base_tf)
         
    # check limits exceeded
    # qdotdot is defined at the interior time points because it is computed
    # from the midpoint velocities.  Keep the flags aligned with traj.time.
    traj.qdotdot_exceeded[:] = False
    traj.qdotdot_exceeded[1:-1] = np.any(
        np.abs(traj.qdotdot) > manip.joint_limits.velocity,
        axis=1,
    )
    traj.tau_exceeded[:] = False
    traj.tau_exceeded = np.any(
        np.abs(traj.tau) > manip.joint_limits.torque,
        axis=1,
    )
    
    return 

def calculate_robot_state(manip:PlanarManipulator,traj:Trajectory,index):
    dt = traj.time[index]-traj.time[index-1]
    
    q = traj.q[index]
    qdot = (traj.q[index] - traj.q[index-1])/dt
    tau = calculate_torque(manip,manip.base_tf,q)
    return q,qdot,tau

def adhesion_margins(base_wrench, ee):
    """Return independent pull-off, sliding, and tipping margins in N, N, and N·m."""
    fx, fy, mz = base_wrench
    pull_off = ee.adhesion - fy
    sliding = ee.adhesion * ee.friction - abs(fx)
    tipping = ee.adhesion * (ee.width / 2) - abs(mz)
    return pull_off, sliding, tipping


def adhesion_exceeded(base_wrench, ee):
    """Return True when the wrench is within the existing adhesion limits."""
    return not any(margin < 0 for margin in adhesion_margins(base_wrench, ee))

def evaluate_trajectory_threaded(traj, arm, concave_objs):
    def worker():
        start_time = time.time()
        evaluate_trajectory(traj, arm, concave_objs)
        function_time = time.time() - start_time
        print(
            f"Trajectory evaluation took {function_time:.4f} seconds "
            f"for {len(traj.time)} time points."
        )

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    return thread


# calculate torque
def calculate_torque(manip: PlanarManipulator, base_tf, q, qdot = None, qdotdot = None):
    """
    ## @brief Computes the torque for each joint of the manipulator
    ##
    ## This function calculates the torque required at each joint of the manipulator, based on the
    ## the parameters of the manipulator and the joint positions, velocities, and accelerations.
    ##
    ## @param manip 2dManip: Manipulator object (supplying: gravity in base frame, pose 
    ## of each link, mass of each link, Jacobian, and torque).
    ## @param q List[float]: Joint angles [q1, q2, ..., qn] in radians.
    ## @param qdot List[float] or None: Joint velocities [q1_dot, q2_dot, ..., qn_dot] in radians/sec.
    ## @param qdotdot List[float] or None: Joint accelerations [q1_dotdot, q2_dotdot, ..., qn_dotdot] in radians/sec^2.
    """
    if base_tf.shape != (3, 3):
        raise ValueError("base_tf must be a 3x3 transformation matrix.")

    if len(q) != manip.n:
        raise ValueError(f"Length of q ({len(q)}) must match number of joints ({manip.num_joints}).")
    
    if qdot is None and qdotdot is None:
        return calculate_static_torque(manip,base_tf, q)
    else:
        raise NotImplementedError("Dynamic torque calculation not implemented yet.")    

def calculate_static_torque(manip: PlanarManipulator, base_tf, q):
    """
    ## @brief Computes the static torque for each joint of the manipulator
    ##
    ## This function calculates the static torque required at each joint of the manipulator, based on the
    ## the parameters of the manipulator and the joint positions.
    ##
    ## @param manip 2dManip: Manipulator object (supplying: gravity in base frame, pose 
    ## of each link, mass of each link, Jacobian, and torque).
    ## @param q List[float]: Joint angles [q1, q2, ..., qn] in radians.
    """
    if base_tf.shape != (3, 3):
        raise ValueError("base_tf must be a 3x3 transformation matrix.")
    
    if len(q) != manip.n:
        raise ValueError(f"Length of q ({len(q)}) must match number of joints ({manip.n}).")
    
    # Tau array
    tau = np.zeros(manip.n)
    
    # gravity constant
    g = -9.81
    
    # Get joint to joint transforms
    joint_tfs = manip.forward_kinematics(base_tf, q)
    
    
    # For each joint (starting from the first joint)
    for i in range(0, manip.n):
        
        tau_ij = 0.0
        
        # For each joint to the end effector after this joint
        for j in range(i+1, manip.n+1):
            
            # Calculate Gravity force of link j in frame i
            tau_ij = calculate_torque_effect(manip.link_masses[j],joint_tfs[i][0:2,2],joint_tfs[j][0:2,2],g)
            
            tau[i] += tau_ij
                
        
    return tau

def calculate_torque_effect(m_j, pos_i, pos_j, g= -9.81):
    
    F = np.array([0.0, m_j * g])     # gravity force
    r = pos_j - pos_i               # moment arm
    return r[0]*F[1] - r[1]*F[0]     # 2D cross product

    G = np.array([0, m_j * g]) 
    V = pos_j - pos_i
    
    # Step 1: compute rotation angle
    alpha = np.arctan2(V[1], V[0])

    # Step 2: rotation matrix
    R = np.array([
        [np.cos(alpha), -np.sin(alpha)],
        [np.sin(alpha),  np.cos(alpha)]
    ])

    # Step 3: rotate G into V-frame
    G_rotated = R @ G  # @ is matrix multiplication in numpy
    
    # Step 4: compute torque contribution
    d = np.linalg.norm(V)
    
    return G_rotated[1]  * d

# calculate base wrench force
def calculate_base_wrench_force(manip: PlanarManipulator, base_tf, q, qdot=None, qdotdot=None, tau = None, tfs = None):
    """Return the load (Fx, Fy, Mz) at the origin of the fixed base frame.

    The legacy gravity wrench includes static joint torque. The motion-induced
    wrench uses the same point masses, with each moving mass at its distal joint
    or at the tip. Omitted joint velocities or accelerations are treated as zero.
    """
    
    assert len(q) == manip.n, f"Expected {manip.n} joint angles, got {len(q)}"
    assert len(manip.link_masses) == manip.n + 1, "Link masses length mismatch"

    if tau is None:
        tau = calculate_torque(manip, base_tf, q)
    else:
        assert len(tau) == manip.n, f"Expected {manip.n} joint torques, got {len(tau)}"

    if tfs is None:
        tfs = manip.forward_kinematics(base_tf, q)
    else:
        assert len(tfs) == manip.n + 1, (
            f"Expected {manip.n + 1} forward kinematics transforms, got {len(tfs)}"
        )
    
    g = np.array([0, -9.81])
        
    # Wrench 
    W = np.zeros(3)
    
    world_to_base = base_tf[:2, :2].T
    
    # for each joint
    for i in range(0, manip.n+1):
        ## Calculate the force at each joint
        f_i =  manip.link_masses[i] * g
        
        ## Rotate force into base frame
        f_i = world_to_base @ f_i
        
        ## Calculate torque at base due to this force
        base_tau = calculate_torque_effect(manip.link_masses[i],base_tf[0:2,2],tfs[i][0:2,2],g[1])
        tau_i = tau[i] if i<manip.n else 0.0
        base_tau = tau_i + base_tau
        
        ## Form 2D wrench vector
        W[0] += f_i[0]
        W[1] += f_i[1]
        W[2] += base_tau
        
    if qdot is None and qdotdot is None:
        return W

    joint_velocities = np.zeros(manip.n) if qdot is None else np.asarray(qdot, dtype=float)
    joint_accelerations = np.zeros(manip.n) if qdotdot is None else np.asarray(qdotdot, dtype=float)
    for name, derivative in (("qdot", joint_velocities), ("qdotdot", joint_accelerations)):
        if derivative.shape != (manip.n,) or not np.isfinite(derivative).all():
            raise ValueError(f"{name} must contain {manip.n} finite joint values.")

    # Forward kinematics rotates by -q, so the physical angular rates have opposite signs.
    angular_velocities = -np.cumsum(joint_velocities)
    angular_accelerations = -np.cumsum(joint_accelerations)
    point_acceleration = np.zeros(2)
    base_origin = base_tf[:2, 2]
    for index, (omega, alpha) in enumerate(zip(angular_velocities, angular_accelerations)):
        point = tfs[index + 1][:2, 2]
        segment = point - tfs[index][:2, 2]
        tangent = np.array([-segment[1], segment[0]])
        point_acceleration += alpha * tangent - omega**2 * segment
        force = -manip.link_masses[index + 1] * point_acceleration
        moment_arm = point - base_origin
        W[:2] += world_to_base @ force
        W[2] += moment_arm[0] * force[1] - moment_arm[1] * force[0]

    return W

