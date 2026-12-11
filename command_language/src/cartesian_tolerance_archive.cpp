#include <tesseract/command_language/cartesian_tolerance_archive.h>
#include <tesseract/command_language/invalid_cartesian_tolerance_size_error.h>

namespace tesseract::command_language
{
Eigen::Matrix<double, 6, 1> cartesianToleranceFromArchive(const Eigen::VectorXd& tolerance, const std::string& name)
{
  if (tolerance.size() == 0)
    return Eigen::Matrix<double, 6, 1>::Zero();

  // Before the tolerance was fixed-size, the TrajOpt planners broadcast a single value to all six components
  if (tolerance.size() == 1)
    return Eigen::Matrix<double, 6, 1>::Constant(tolerance(0));

  if (tolerance.size() != 6)
    throw InvalidCartesianToleranceSizeError(name, tolerance.size());

  return tolerance;
}
}  // namespace tesseract::command_language
