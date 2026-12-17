/**
 * @file cartesian_tolerance.h
 * @brief The [x, y, z, rx, ry, rz] tolerance of a Cartesian waypoint
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef TESSERACT_COMMAND_LANGUAGE_CARTESIAN_TOLERANCE_H
#define TESSERACT_COMMAND_LANGUAGE_CARTESIAN_TOLERANCE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <type_traits>
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::command_language
{
/**
 * @brief A Cartesian waypoint tolerance, [x, y, z, rx, ry, rz]: translation followed by angle-axis rotation
 * (axis * angle)
 * @details It is an Eigen::Matrix<double, 6, 1> that only converts from fixed-size six-element double vector
 * expressions: Eigen::Matrix<double, 6, 1>, Eigen::Array<double, 6, 1>, Map or Ref of those, v.head<6>(),
 * v.segment<6>(i), Eigen::Matrix<double, 6, 1>::Constant(x). A dynamically sized expression (Eigen::VectorXd,
 * Eigen::ArrayXd, Map or Ref of those, v.head(6)) would bind to Eigen's own converting constructor and be size-checked
 * only by a debug assertion, so it is rejected at compile time instead. Functions take it as their single parameter
 * type, so their address can be taken without naming the overload. Assignment follows the same rule: the implicit copy
 * assignment hides Eigen's assignment operators, so `tolerance = v` converts v through the constructor above and
 * compiles only for the same expressions. Waypoint getters return it by reference so assigning through them is
 * checked too. Eigen's compound assignments (`+=`, `-=`) and access through an `Eigen::Matrix<double, 6, 1>&` are
 * not restricted.
 */
class CartesianTolerance : public Eigen::Matrix<double, 6, 1>
{
public:
  using Base = Eigen::Matrix<double, 6, 1>;

  /** @brief True for fixed-size six-element double vector expressions, the only ones a tolerance converts from */
  template <typename Derived>
  static constexpr bool is_convertible_from = Derived::IsVectorAtCompileTime && Derived::SizeAtCompileTime == 6 &&
                                              std::is_same_v<typename Derived::Scalar, double>;

  /** @brief All zeros: not toleranced */
  CartesianTolerance() : Base(Base::Zero()) {}

  /**
   * @brief Implicit, so that fixed-size expressions pass straight to a function taking a CartesianTolerance
   * @param tolerance A fixed-size six-element double vector expression
   */
  template <typename Derived, std::enable_if_t<is_convertible_from<Derived>, int> = 0>
  CartesianTolerance(const Eigen::DenseBase<Derived>& tolerance) : Base(tolerance.derived())
  {
  }
};
}  // namespace tesseract::command_language

#endif  // TESSERACT_COMMAND_LANGUAGE_CARTESIAN_TOLERANCE_H
