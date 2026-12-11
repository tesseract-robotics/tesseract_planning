/**
 * @file cartesian_waypoint_poly_unit.hpp
 * @brief Collection of unit tests for CartesianWaypointPoly
 *
 * @author Levi Armstrong
 * @date June 12, 2023
 *
 * @copyright Copyright (c) 2023, Levi Armstrong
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
#ifndef TESSERACT_COMMAND_LANGUAGE_CARTESIAN_WAYPOINT_POLY_UNIT_HPP
#define TESSERACT_COMMAND_LANGUAGE_CARTESIAN_WAYPOINT_POLY_UNIT_HPP

#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/test_suite/waypoint_poly_unit.hpp>
#include <tesseract/common/joint_state.h>

namespace tesseract::command_language::test_suite
{
/** @brief Detects whether T::setUpperTolerance accepts an argument of type V */
template <typename T, typename V, typename = void>
struct AcceptsUpperTolerance : std::false_type
{
};
template <typename T, typename V>
struct AcceptsUpperTolerance<T, V, std::void_t<decltype(std::declval<T&>().setUpperTolerance(std::declval<V>()))>>
  : std::true_type
{
};

/** @brief Detects whether T::setLowerTolerance accepts an argument of type V */
template <typename T, typename V, typename = void>
struct AcceptsLowerTolerance : std::false_type
{
};
template <typename T, typename V>
struct AcceptsLowerTolerance<T, V, std::void_t<decltype(std::declval<T&>().setLowerTolerance(std::declval<V>()))>>
  : std::true_type
{
};

/**
 * @brief Detects whether &T::setUpperTolerance and &T::setLowerTolerance name a single member function, so that
 * bindings (e.g. nanobind) can take their address without naming the parameter type
 */
template <typename T, typename = void>
struct HasAddressableToleranceSetters : std::false_type
{
};
template <typename T>
struct HasAddressableToleranceSetters<T, std::void_t<decltype(&T::setUpperTolerance), decltype(&T::setLowerTolerance)>>
  : std::bool_constant<std::is_member_function_pointer_v<decltype(&T::setUpperTolerance)> &&
                       std::is_member_function_pointer_v<decltype(&T::setLowerTolerance)>>
{
};

/** @brief Checks that T's tolerance setters accept V (an expression type) for both upper and lower */
template <typename T, typename V>
constexpr bool acceptsTolerance()
{
  return AcceptsUpperTolerance<T, V>::value && AcceptsLowerTolerance<T, V>::value;
}

/** @brief Checks that T's tolerance setters reject V (an expression type) for both upper and lower */
template <typename T, typename V>
constexpr bool rejectsTolerance()
{
  return !AcceptsUpperTolerance<T, V>::value && !AcceptsLowerTolerance<T, V>::value;
}

/**
 * @brief Checks that V (an expression type) can be assigned through both of T's mutable tolerance getters, e.g.
 * wp.getUpperTolerance() = v
 */
template <typename T, typename V>
constexpr bool assignsTolerance()
{
  return std::is_assignable_v<decltype(std::declval<T&>().getUpperTolerance()), V> &&
         std::is_assignable_v<decltype(std::declval<T&>().getLowerTolerance()), V>;
}

/**
 * @brief Compile-time checks that a Cartesian waypoint type stores [x, y, z, rx, ry, rz] tolerances as a fixed-size
 * 6-vector and rejects dynamically sized vectors, whose size could only be checked at run time
 */
template <typename T>
constexpr void checkCartesianToleranceTypes()
{
  using Tolerance = Eigen::Matrix<double, 6, 1>;
  static_assert(std::is_same_v<decltype(std::declval<T&>().getUpperTolerance()), CartesianTolerance&>);
  static_assert(std::is_same_v<decltype(std::declval<const T&>().getUpperTolerance()), const CartesianTolerance&>);
  static_assert(std::is_same_v<decltype(std::declval<T&>().getLowerTolerance()), CartesianTolerance&>);
  static_assert(std::is_same_v<decltype(std::declval<const T&>().getLowerTolerance()), const CartesianTolerance&>);

  // Assigning through the mutable getters is checked at compile time like the setters
  static_assert(assignsTolerance<T, const Tolerance&>());
  static_assert(assignsTolerance<T, decltype(Tolerance::Constant(0.1))>());
  static_assert(assignsTolerance<T, Eigen::Array<double, 6, 1>>());
  static_assert(assignsTolerance<T, decltype(std::declval<Eigen::VectorXd&>().head<6>())>());
  static_assert(!assignsTolerance<T, Eigen::VectorXd>());
  static_assert(!assignsTolerance<T, decltype(Eigen::VectorXd::Constant(6, 0.1))>());
  static_assert(!assignsTolerance<T, Eigen::ArrayXd>());
  static_assert(!assignsTolerance<T, decltype(std::declval<Eigen::VectorXd&>().head(6))>());
  static_assert(!assignsTolerance<T, Eigen::Vector3d>());

  static_assert(AcceptsUpperTolerance<T, const Tolerance&>::value);
  static_assert(AcceptsLowerTolerance<T, const Tolerance&>::value);
  static_assert(AcceptsUpperTolerance<T, decltype(Tolerance::Constant(0.1))>::value);
  static_assert(AcceptsLowerTolerance<T, decltype(Tolerance::Constant(-0.1))>::value);

  static_assert(!AcceptsUpperTolerance<T, const Eigen::VectorXd&>::value);
  static_assert(!AcceptsLowerTolerance<T, const Eigen::VectorXd&>::value);
  static_assert(!AcceptsUpperTolerance<T, decltype(Eigen::VectorXd::Constant(6, 0.1))>::value);
  static_assert(!AcceptsLowerTolerance<T, decltype(Eigen::VectorXd::Constant(6, -0.1))>::value);

  // Fixed-size six-element expressions are accepted
  static_assert(acceptsTolerance<T, Eigen::Map<Tolerance>>());
  static_assert(acceptsTolerance<T, Eigen::Map<const Tolerance>>());
  static_assert(acceptsTolerance<T, Eigen::Ref<const Tolerance>>());
  static_assert(acceptsTolerance<T, decltype(std::declval<Eigen::VectorXd&>().head<6>())>());
  static_assert(acceptsTolerance<T, decltype(std::declval<Eigen::VectorXd&>().segment<6>(0))>());
  static_assert(acceptsTolerance<T, decltype(-std::declval<const Tolerance&>())>());
  static_assert(acceptsTolerance<T, Eigen::Array<double, 6, 1>>());
  static_assert(acceptsTolerance<T, Eigen::Matrix<double, 1, 6>>());

  // Every dynamically sized expression is rejected, arrays included, as is any other fixed size or scalar type
  static_assert(rejectsTolerance<T, Eigen::ArrayXd>());
  static_assert(rejectsTolerance<T, decltype(Eigen::ArrayXd::Constant(6, 0.1))>());
  static_assert(rejectsTolerance<T, Eigen::RowVectorXd>());
  static_assert(rejectsTolerance<T, Eigen::Map<Eigen::VectorXd>>());
  static_assert(rejectsTolerance<T, Eigen::Ref<Eigen::VectorXd>>());
  static_assert(rejectsTolerance<T, Eigen::Ref<const Eigen::VectorXd>>());
  static_assert(rejectsTolerance<T, decltype(std::declval<Eigen::VectorXd&>().head(6))>());
  static_assert(rejectsTolerance<T, Eigen::Vector3d>());
  static_assert(rejectsTolerance<T, Eigen::Matrix<double, 2, 3>>());
  static_assert(rejectsTolerance<T, Eigen::Matrix<float, 6, 1>>());

  static_assert(HasAddressableToleranceSetters<T>::value);
}

template <typename T>
void runCartesianWaypointTest()
{
  using Tolerance = Eigen::Matrix<double, 6, 1>;
  checkCartesianToleranceTypes<T>();
  checkCartesianToleranceTypes<CartesianWaypointPoly>();
  static_assert(std::is_constructible_v<T, Eigen::Isometry3d, Tolerance, Tolerance>);
  static_assert(!std::is_constructible_v<T, Eigen::Isometry3d, Eigen::VectorXd, Eigen::VectorXd>);
  static_assert(!std::is_constructible_v<T, Eigen::Isometry3d, Tolerance, Eigen::VectorXd>);
  static_assert(!std::is_constructible_v<T, Eigen::Isometry3d, Eigen::VectorXd, Tolerance>);
  static_assert(!std::is_constructible_v<T, Eigen::Isometry3d, Eigen::ArrayXd, Eigen::ArrayXd>);
  static_assert(!std::is_constructible_v<T, Eigen::Isometry3d, Eigen::Vector3d, Eigen::Vector3d>);
  static_assert(std::is_constructible_v<T, Eigen::Isometry3d, Eigen::Array<double, 6, 1>, Eigen::Array<double, 6, 1>>);

  runWaypointInterfaceTest(CartesianWaypointPoly(T()));

  {  // Cartesian WaypointPoly Interface Test
    const std::string name{ "tesseract_planning::test_suite::WaypointPoly" };
    CartesianWaypointPoly wp{ T() };
    EXPECT_FALSE(wp.isNull());
    EXPECT_NE(name, wp.getName());
    wp.setName(name);
    EXPECT_EQ(name, wp.getName());
    EXPECT_NO_THROW(wp.print());                                // NOLINT
    EXPECT_NO_THROW(wp.print("test_"));                         // NOLINT
    EXPECT_NO_THROW(wp.getCartesianWaypoint());                 // NOLINT
    EXPECT_NO_THROW(std::as_const(wp).getCartesianWaypoint());  // NOLINT
    EXPECT_TRUE(wp.getType() == std::type_index(typeid(T)));

    WaypointPoly base = wp;
    EXPECT_TRUE(base.isCartesianWaypoint());
    EXPECT_FALSE(base.isJointWaypoint());
    EXPECT_FALSE(base.isStateWaypoint());
  }

  {  // Test default construction
    CartesianWaypointPoly wp{ T() };
    EXPECT_TRUE(wp.getTransform().isApprox(Eigen::Isometry3d::Identity()));
    EXPECT_TRUE(std::as_const(wp).getTransform().isApprox(Eigen::Isometry3d::Identity()));
    // An untoleranced waypoint has all-zero tolerances
    EXPECT_TRUE(wp.getUpperTolerance().isZero(0));
    EXPECT_TRUE(std::as_const(wp).getUpperTolerance().isZero(0));
    EXPECT_TRUE(wp.getLowerTolerance().isZero(0));
    EXPECT_TRUE(std::as_const(wp).getLowerTolerance().isZero(0));
    EXPECT_FALSE(wp.hasSeed());
    EXPECT_FALSE(wp.isToleranced());
  }

  {  // Test assignment
    CartesianWaypointPoly wp{ T() };
    CartesianWaypointPoly wp2;
    wp2 = wp;
    EXPECT_EQ(wp, wp2);
  }

  {    // Set/Get Transform
    {  // Test construction providing pose
      Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
      pose.translation() = Eigen::Vector3d(1, 2, 3);
      CartesianWaypointPoly wp{ T(pose) };
      EXPECT_TRUE(wp.getTransform().isApprox(pose));
      EXPECT_TRUE(std::as_const(wp).getTransform().isApprox(pose));
      EXPECT_FALSE(wp.isToleranced());
    }

    {  // Test construction providing pose
      Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
      pose.translation() = Eigen::Vector3d(1, 2, 3);
      Tolerance lower_tol;
      lower_tol << -1, -2, -3, -4, -5, -6;
      Tolerance upper_tol;
      upper_tol << 6, 5, 4, 3, 2, 1;
      CartesianWaypointPoly wp{ T(pose, lower_tol, upper_tol) };
      EXPECT_TRUE(wp.getTransform().isApprox(pose));
      EXPECT_TRUE(wp.getLowerTolerance().isApprox(lower_tol));
      EXPECT_TRUE(wp.getUpperTolerance().isApprox(upper_tol));
      EXPECT_TRUE(std::as_const(wp).getTransform().isApprox(pose));
      EXPECT_TRUE(std::as_const(wp).getLowerTolerance().isApprox(lower_tol));
      EXPECT_TRUE(std::as_const(wp).getUpperTolerance().isApprox(upper_tol));
      EXPECT_TRUE(wp.isToleranced());
    }

    {  // Test set pose
      Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
      pose.translation() = Eigen::Vector3d(1, 2, 3);
      CartesianWaypointPoly wp{ T() };
      wp.setTransform(pose);
      EXPECT_TRUE(wp.getTransform().isApprox(pose));
      EXPECT_TRUE(std::as_const(wp).getTransform().isApprox(pose));
      EXPECT_FALSE(wp.isToleranced());
    }

    {  // Test assigning pose
      Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
      pose.translation() = Eigen::Vector3d(1, 2, 3);
      CartesianWaypointPoly wp{ T() };
      wp.getTransform() = pose;
      EXPECT_TRUE(std::as_const(wp).getTransform().isApprox(pose));
      EXPECT_FALSE(wp.isToleranced());
    }
  }  // namespace tesseract::command_language::test_suite

  {  // Test Set Tolerances
    CartesianWaypointPoly wp{ T() };
    EXPECT_FALSE(wp.isToleranced());

    wp.setUpperTolerance(Tolerance::Constant(5));
    wp.setLowerTolerance(Tolerance::Constant(-5));
    EXPECT_TRUE(wp.isToleranced());
    EXPECT_TRUE(std::as_const(wp).getUpperTolerance().isApprox(Tolerance::Constant(5)));
    EXPECT_TRUE(std::as_const(wp).getLowerTolerance().isApprox(Tolerance::Constant(-5)));

    wp.setUpperTolerance(Tolerance::Constant(-5));
    wp.setLowerTolerance(Tolerance::Constant(-5));
    EXPECT_ANY_THROW(wp.isToleranced());  // NOLINT

    wp.setUpperTolerance(Tolerance::Constant(5));
    wp.setLowerTolerance(Tolerance::Constant(5));
    EXPECT_ANY_THROW(wp.isToleranced());  // NOLINT

    wp.setUpperTolerance(Tolerance::Zero());
    wp.setLowerTolerance(Tolerance::Zero());
    EXPECT_FALSE(wp.isToleranced());
  }

  {  // A single nonzero component, on either side, makes the waypoint toleranced
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      CartesianWaypointPoly upper_only{ T() };
      upper_only.getUpperTolerance()(i) = 0.1;
      EXPECT_TRUE(upper_only.isToleranced()) << "upper component " << i;

      CartesianWaypointPoly lower_only{ T() };
      lower_only.getLowerTolerance()(i) = -0.1;
      EXPECT_TRUE(lower_only.isToleranced()) << "lower component " << i;
    }
  }

  {  // A single component with the wrong sign is rejected
    CartesianWaypointPoly wp{ T() };
    wp.getUpperTolerance()(4) = -0.1;
    EXPECT_ANY_THROW(wp.isToleranced());  // NOLINT

    CartesianWaypointPoly wp2{ T() };
    wp2.getLowerTolerance()(2) = 0.1;
    EXPECT_ANY_THROW(wp2.isToleranced());  // NOLINT
  }

  {  // Test Equality and Serialization
    {
      CartesianWaypointPoly wp1{ T(Eigen::Isometry3d::Identity()) };
      CartesianWaypointPoly wp2(wp1);  // NOLINT
      EXPECT_TRUE(wp1 == wp2);
      EXPECT_TRUE(wp2 == wp1);
      EXPECT_FALSE(wp2 != wp1);
      runWaypointSerializationTest(wp1);
    }
    {
      CartesianWaypointPoly wp1{ T(Eigen::Isometry3d::Identity()) };
      wp1.getTransform().translate(Eigen::Vector3d(1e6, 0, 0));
      CartesianWaypointPoly wp2(wp1);
      EXPECT_TRUE(wp1 == wp2);
      EXPECT_TRUE(wp2 == wp1);
      EXPECT_FALSE(wp2 != wp1);
      runWaypointSerializationTest(wp1);
    }
    {
      CartesianWaypointPoly wp1{ T(Eigen::Isometry3d::Identity()) };
      wp1.getUpperTolerance() << 1, 2, 3, 4, 5, 6;
      wp1.getLowerTolerance() << -6, -5, -4, -3, -2, -1;
      CartesianWaypointPoly wp2(wp1);
      EXPECT_TRUE(wp1 == wp2);
      EXPECT_TRUE(wp2 == wp1);
      EXPECT_FALSE(wp2 != wp1);
      runWaypointSerializationTest(wp1);
    }
    // Not equal
    {
      CartesianWaypointPoly wp1{ T(Eigen::Isometry3d::Identity()) };
      CartesianWaypointPoly wp2{ T(Eigen::Isometry3d::Identity()) };
      wp2.getTransform().rotate(Eigen::AngleAxisd(M_PI, Eigen::Vector3d(0, 0, 1)));
      EXPECT_FALSE(wp1 == wp2);
      EXPECT_FALSE(wp2 == wp1);
      EXPECT_TRUE(wp2 != wp1);
      runWaypointSerializationTest(wp2);
    }
    {
      CartesianWaypointPoly wp1{ T(Eigen::Isometry3d::Identity()) };
      CartesianWaypointPoly wp2{ T(Eigen::Isometry3d::Identity()) };
      wp2.getTransform().translate(Eigen::Vector3d(1e6, 0, 0));
      EXPECT_FALSE(wp1 == wp2);
      EXPECT_FALSE(wp2 == wp1);
      EXPECT_TRUE(wp2 != wp1);
      runWaypointSerializationTest(wp2);
    }
    {
      CartesianWaypointPoly wp1{ T(Eigen::Isometry3d::Identity()) };
      CartesianWaypointPoly wp2(wp1);
      wp2.getUpperTolerance() << 1, 2, 3, 4, 5, 6;
      wp2.getLowerTolerance() << -6, -5, -4, -3, -2, -1;
      EXPECT_FALSE(wp1 == wp2);
      EXPECT_FALSE(wp2 == wp1);
      EXPECT_TRUE(wp2 != wp1);
      runWaypointSerializationTest(wp2);
    }
  }

  {  // Set/Get Seed
    tesseract::common::JointState seed_state;
    seed_state.joint_ids = { "joint_1", "joint_2", "joint_3" };
    seed_state.position.resize(3);
    seed_state.position << .01, .02, .03;
    seed_state.velocity.resize(3);
    seed_state.velocity << .1, .2, .3;
    seed_state.acceleration.resize(3);
    seed_state.acceleration << 1, 2, 3;

    {  // Test default construction pose
      CartesianWaypointPoly wp{ T() };
      EXPECT_FALSE(wp.hasSeed());
      EXPECT_FALSE(std::as_const(wp).getSeed() == seed_state);
    }

    {  // Test assigning pose
      CartesianWaypointPoly wp{ T() };
      EXPECT_FALSE(wp.hasSeed());
      wp.setSeed(seed_state);
      EXPECT_TRUE(wp.hasSeed());
      EXPECT_TRUE(std::as_const(wp).getSeed() == seed_state);
    }

    {  // Test assigning pose
      CartesianWaypointPoly wp{ T() };
      EXPECT_FALSE(wp.hasSeed());
      wp.getSeed() = seed_state;
      EXPECT_TRUE(wp.hasSeed());
      EXPECT_TRUE(std::as_const(wp).getSeed() == seed_state);
    }

    {  // Test clear seed
      CartesianWaypointPoly wp{ T() };
      EXPECT_FALSE(wp.hasSeed());
      wp.getSeed() = seed_state;
      EXPECT_TRUE(wp.hasSeed());
      wp.clearSeed();
      EXPECT_FALSE(wp.hasSeed());
    }
  }
}
}  // namespace tesseract::command_language::test_suite
#endif  // TESSERACT_COMMAND_LANGUAGE_CARTESIAN_WAYPOINT_POLY_UNIT_HPP
