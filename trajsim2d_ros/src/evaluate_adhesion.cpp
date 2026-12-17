#include <adhesion_safe_motion_planning/optimisation/socp.hpp>
#include <adhesion_safe_motion_planning/utils/dynamics.hpp>
#include <adhesion_safe_motion_planning/utils/jointstate.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace core = adhesion_safe_motion_planning;

int main(int argc, char** argv)
{
  try
  {
    if (argc != 2)
      throw std::invalid_argument("Expected a robot URDF path");
    std::ifstream file(argv[1]);
    if (!file)
      throw std::invalid_argument("Unable to open the robot URDF");
    const std::string urdf{std::istreambuf_iterator<char>(file), {}};

    std::size_t joints = 0, waypoints = 0;
    if (!(std::cin >> joints >> waypoints) || joints == 0 || waypoints == 0)
      throw std::invalid_argument("Expected nonempty joint and waypoint counts");
    core::DynamicsOptions dynamics_options;
    dynamics_options.joint_names.resize(joints);
    for (auto& name : dynamics_options.joint_names)
      std::cin >> name;
    auto& gravity = dynamics_options.gravity;
    std::cin >> gravity.x() >> gravity.y() >> gravity.z();

    core::ContactWrenchProblem problem;
    auto& contact = problem.contacts.emplace_back();
    double diameter;
    Eigen::Vector3d xyz, rpy;
    if (!(std::cin >> contact.link_name >> contact.available_adhesion_force >> diameter >> contact.friction_coefficient
          >> xyz.x() >> xyz.y() >> xyz.z() >> rpy.x() >> rpy.y() >> rpy.z()))
      throw std::invalid_argument("Expected magnetic contact properties and origin");
    const double radius = diameter / 2.0;
    contact.effective_radius = contact.contact_radius_x = contact.contact_radius_y = radius;
    contact.transform.topRightCorner<3, 1>() = xyz;
    contact.transform.topLeftCorner<3, 3>() =
        (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();

    core::Dynamics dynamics(urdf, dynamics_options);
    core::JointKinematicState state;
    state.q.resize(joints);
    state.velocity.resize(joints);
    state.acceleration.resize(joints);
    core::ContactSocpResult result;
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (std::size_t i = 0; i < waypoints; ++i)
    {
      for (auto* values : {&state.q, &state.velocity, &state.acceleration})
        for (Eigen::Index joint = 0; joint < values->size(); ++joint)
          if (!(std::cin >> (*values)[joint]))
            throw std::invalid_argument("Incomplete joint kinematics at waypoint " + std::to_string(i));

      problem.applied_wrench = dynamics.computeBodyWrench(state);
      contact.wrench_transform = dynamics.computeWrenchTransform(state, contact.link_name, "", contact.transform);
      result = core::solveAdhesionMargin(problem, result);
      if (!result.margin || !std::isfinite(*result.margin))
        throw std::runtime_error("Adhesion solver returned no finite margin at waypoint " + std::to_string(i));

      const auto& wrench = result.contact_wrenches.front();
      const double normal = contact.available_adhesion_force + wrench[2];
      const double shear = std::hypot(wrench[0], wrench[1], wrench[5] / radius);
      const double sliding = contact.friction_coefficient * normal - shear;
      const double tipping = radius / 2.0 * normal - std::hypot(wrench[3], wrench[4]);
      // The simulator reports the load on the base, opposite to the required support wrench.
      const auto& support = problem.applied_wrench;
      std::cout << -support[0] << ' ' << -support[1] << ' ' << -support[5] << ' '
                << normal << ' ' << sliding << ' ' << tipping << ' ' << *result.margin << '\n';
    }
  }
  catch (const std::exception& error)
  {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
