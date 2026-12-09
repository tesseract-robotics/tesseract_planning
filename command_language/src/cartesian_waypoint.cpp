#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <iostream>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/utils.h>
#include <tesseract/command_language/cartesian_waypoint.h>

namespace tesseract::command_language
{
CartesianWaypoint::CartesianWaypoint(const Eigen::Isometry3d& transform)  // NOLINT(modernize-pass-by-value)
  : transform_(transform)
{
}

CartesianWaypoint::CartesianWaypoint(const Eigen::Isometry3d& transform,            // NOLINT(modernize-pass-by-value)
                                     const Eigen::Matrix<double, 6, 1>& lower_tol,  // NOLINT(modernize-pass-by-value)
                                     const Eigen::Matrix<double, 6, 1>& upper_tol)  // NOLINT(modernize-pass-by-value)
  : transform_(transform), lower_tolerance_(lower_tol), upper_tolerance_(upper_tol)
{
}

// Waypoint
void CartesianWaypoint::setName(const std::string& name) { name_ = name; }
const std::string& CartesianWaypoint::getName() const { return name_; }
void CartesianWaypoint::print(const std::string& prefix) const
{
  const Eigen::Quaterniond q(transform_.rotation());
  std::cout << prefix << "Cart WP: xyz=" << transform_.translation().x() << ", " << transform_.translation().y()
            << ", "                                                                  // NOLINT
            << transform_.translation().z()                                          // NOLINT
            << " xyzw=" << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w()  // NOLINT
            << std::endl;                                                            // NOLINT
}

std::unique_ptr<CartesianWaypointInterface> CartesianWaypoint::clone() const
{
  return std::make_unique<CartesianWaypoint>(*this);
}

// Cartesian Waypoint
void CartesianWaypoint::setTransform(const Eigen::Isometry3d& transform) { transform_ = transform; }
Eigen::Isometry3d& CartesianWaypoint::getTransform() { return transform_; }
const Eigen::Isometry3d& CartesianWaypoint::getTransform() const { return transform_; }

void CartesianWaypoint::setUpperTolerance(const Eigen::Matrix<double, 6, 1>& upper_tol)
{
  upper_tolerance_ = upper_tol;
}
Eigen::Matrix<double, 6, 1>& CartesianWaypoint::getUpperTolerance() { return upper_tolerance_; }
const Eigen::Matrix<double, 6, 1>& CartesianWaypoint::getUpperTolerance() const { return upper_tolerance_; }

void CartesianWaypoint::setLowerTolerance(const Eigen::Matrix<double, 6, 1>& lower_tol)
{
  lower_tolerance_ = lower_tol;
}
Eigen::Matrix<double, 6, 1>& CartesianWaypoint::getLowerTolerance() { return lower_tolerance_; }
const Eigen::Matrix<double, 6, 1>& CartesianWaypoint::getLowerTolerance() const { return lower_tolerance_; }

void CartesianWaypoint::setSeed(const tesseract::common::JointState& seed) { seed_ = seed; }
tesseract::common::JointState& CartesianWaypoint::getSeed() { return seed_; }
const tesseract::common::JointState& CartesianWaypoint::getSeed() const { return seed_; }

bool CartesianWaypoint::equals(const CartesianWaypointInterface& other) const
{
  const auto* rhs = dynamic_cast<const CartesianWaypoint*>(&other);
  if (rhs == nullptr)
    return false;

  static auto max_diff = static_cast<double>(std::numeric_limits<float>::epsilon());

  bool equal = true;
  equal &= (name_ == rhs->name_);
  equal &= transform_.isApprox(rhs->transform_);
  equal &= tesseract::common::almostEqualRelativeAndAbs(lower_tolerance_, rhs->lower_tolerance_, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(upper_tolerance_, rhs->upper_tolerance_, max_diff);
  equal &= (seed_ == rhs->seed_);
  return equal;
}

}  // namespace tesseract::command_language
