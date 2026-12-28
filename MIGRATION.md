# Migration Guide: tesseract_planning Consolidation

This guide helps downstream users migrate from the old multi-package `tesseract_planning` layout to the new unified single-package layout.

## Task Composer Factory Validation

Task Composer node and executor factories now validate YAML configurations against their `PropertyTree` schemas before
constructing an object. Custom factories must override the protected `createImpl()` method rather than the public
`create()` method. `createImpl()` receives a validated `PropertyTree`; the public `create()` signatures used by callers
are unchanged.

Invalid configurations now throw `tesseract::common::PropertyTreeValidationError`. Its `errors()` member contains all
schema diagnostics instead of only the first failure. Structural requirements belong in `schema()`; implementation
code should retain only runtime-dependent checks such as plugin lookup, graph topology, UUID resolution, and data flow.
Code that previously constructed configurable nodes directly from YAML should use the corresponding factory so schema
validation is not bypassed.

## Descartes Collision Edge Evaluator Contact Managers

`DescartesCollisionEdgeEvaluator` gets its per-thread contact managers from `tesseract::collision::PerThreadContactManager`.
Its protected members `discrete_contact_manager_`, `continuous_contact_manager_` and `mutex_` are removed, and
`discrete_contact_managers_` / `continuous_contact_managers_` are now
`std::unique_ptr<tesseract::collision::PerThread{Discrete,Continuous}ContactManager>`. Only the one that
`collision_check_config_.type` checks with is set; the other is null. A subclass gets the calling thread's manager with
`discrete_contact_managers_->get()`. The evaluator can no longer be copied or moved.

## Descartes Collision Objects Shared Per Solve

`DescartesMoveProfile::createWaypointSampler` and `createEdgeEvaluator` take a fourth argument,
`DescartesCollisionCache<FloatType>& collision_cache`. The planner creates one cache per solve. Get the vertex collision
object from `collision_cache.getCollision(...)` and the collision edge evaluator from
`collision_cache.getEdgeEvaluator(...)` rather than constructing them, so every waypoint and edge that checks the same
manipulator with the same configuration shares one object. A profile that builds its own objects still works, but it
holds one collision world per waypoint again. The planner owns the cache for the whole solve: keep the objects it
returns, never a reference to the cache (a Python profile must not store it on `self`).

`DescartesCollision` checks on a per-thread clone of its contact manager, so one instance can be shared by samplers
that run on different threads. Its copy constructor and `clone()` now share those managers instead of cloning them.

## Descartes Vertex Evaluator Replaced by a State Evaluator

`DescartesVertexEvaluator` and `DescartesJointLimitsVertexEvaluator` are removed, with their header
`descartes_vertex_evaluator.h`. Filter states with a `descartes_light::StateEvaluator<FloatType>` instead: the ladder
graph solver applies it to every sample of a waypoint and prunes the rejected ones before it builds the edges. The joint
limit check is now `DescartesJointLimitsStateEvaluator<FloatType>` in `descartes_joint_limits_state_evaluator.h`.

`DescartesRobotSampler` loses its `is_valid` argument and keeps every IK solution that passes its collision check.
Drop the argument from the constructor call. `DescartesDefaultMoveProfile::createVertexEvaluator` is removed;
`createStateEvaluator` now returns a `DescartesJointLimitsStateEvaluator` for a Cartesian waypoint, and an evaluator that
accepts every state for a joint waypoint, as before. A profile that overrode `createVertexEvaluator` overrides
`createStateEvaluator` instead. Mark the old override `override`: the compiler then rejects it. Without the keyword, an
old override that you change only enough to compile (for example to return your own evaluator type) is a new virtual
function that the profile never calls, and your filter silently stops being applied.

An override of `createStateEvaluator`, in C++ or Python, replaces the default evaluator: the default profile's joint
limit check is gone unless the override keeps it. To add a check, call the base method and combine its result with
yours:

```cpp
class MyStateEvaluator : public descartes_light::StateEvaluatorD
{
public:
  explicit MyStateEvaluator(std::unique_ptr<descartes_light::StateEvaluatorD> base) : base_(std::move(base)) {}

  std::pair<bool, double> evaluate(const descartes_light::State<double>& state) const override
  {
    const auto [valid, cost] = base_->evaluate(state);  // joint limits
    if (!valid)
      return { false, 0.0 };
    const auto [my_valid, my_cost] = myCheck(state);  // must not throw: the solver calls this in an OpenMP loop
    return { my_valid, cost + my_cost };
  }

private:
  std::unique_ptr<descartes_light::StateEvaluatorD> base_;
};

std::unique_ptr<descartes_light::StateEvaluatorD>
MyMoveProfile::createStateEvaluator(const MoveInstructionPoly& move_instruction,
                                    const ManipulatorInfo& composite_manip_info,
                                    const std::shared_ptr<const Environment>& env) const
{
  return std::make_unique<MyStateEvaluator>(
      DescartesDefaultMoveProfileD::createStateEvaluator(move_instruction, composite_manip_info, env));
}
```

A state evaluator must not throw: the solver evaluates states inside an OpenMP loop, so an exception terminates the
process instead of failing the request. `DescartesJointLimitsStateEvaluator::evaluate` is `noexcept`; a subclass that
overrides it must be `noexcept` too. It rejects a state with the wrong number of joints instead of throwing.

`DescartesMotionPlanner` fails the request before it builds the graph when `createStateEvaluator` returns a
`DescartesJointLimitsStateEvaluator` whose `numJoints()` differs from the manipulator's. The check sees only the
returned object itself: a wrapper around a `DescartesJointLimitsStateEvaluator`, like `MyStateEvaluator` above, is not
checked. If the wrapped limits have the wrong joint count, the wrapper rejects every state, and the failure shows up as
failed edges in the build error instead of a joint-count message.

## Simple Planner Joint Limits

`SimpleMotionPlanner` now fails on joint states outside the joint limits instead of clamping them into the limits.
Every move instruction's joint waypoint, state waypoint and Cartesian waypoint seed is checked with
`tesseract::common::satisfiesLimits` (default tolerance 1e-6), not only the start and goal. A state within that
tolerance is clamped exactly onto the limit; a state beyond it fails the request with `successful == false` and a
message naming the joint, its value and its limits. The errors are declared in
`tesseract/motion_planners/simple/joint_state_outside_limits_error.h`:

- `JointStateOutsideLimitsError`: an input state is outside the limits.
- `PlannedStateOutsideLimitsError`: a planned state is outside the limits although every input was inside them (a
  defective move profile).
- `JointNotInManipulatorError`: an input or planned joint state names a joint that is not part of the program's
  manipulator, e.g. a move instruction whose `ManipulatorInfo` names another group, so it cannot be checked against
  the program's limits.

A waypoint that is neither a joint, state nor Cartesian waypoint now returns a failed response ("Unsupported waypoint
type.") instead of throwing from `solve()`.

The default pipelines in `task_composer_plugins.yaml` contain no `FixStateBoundsTask`, so this reaches them directly:

- The 8 raster pipelines (`RasterFt`, `RasterCt`, `RasterFtOnly`, `RasterCtOnly` and their `Global` variants) start
  with `SimpleMotionPlannerTask` over the whole program.
- The other pipelines start with `MinLengthTask`, which calls the simple planner only for programs with fewer move
  instructions than `MinLengthProfile::min_length` (default 10). A 2-waypoint freespace move whose start (e.g. the
  robot's current state) lies more than 1e-6 past a limit now fails there instead of being clamped.

To keep the old behaviour, move such states into the limits before planning, e.g. with `FixStateBoundsTask`.

## Summary of Changes

- All `tesseract_*` subdirectories renamed (dropping the prefix)
- Include paths changed from `tesseract_X/` to `tesseract/X/`
- Core headers moved up one level (e.g., `tesseract/motion_planners/core/*.h` → `tesseract/motion_planners/*.h`)
- All sub-packages consolidated into a single CMake project (`tesseract_planning`)
- CMake targets renamed with `tesseract::` ALIAS targets
- Single `package.xml` for the entire project

## Directory Mapping

| Old                              | New                      |
|----------------------------------|--------------------------|
| `tesseract_command_language/`    | `command_language/`      |
| `tesseract_examples/`           | `examples/`              |
| `tesseract_motion_planners/`    | `motion_planners/`       |
| `tesseract_task_composer/`      | `task_composer/`         |
| `tesseract_time_parameterization/` | `time_parameterization/` |

## Include Path Mapping

| Old                                              | New                                           |
|--------------------------------------------------|-----------------------------------------------|
| `tesseract_command_language/*.h`                 | `tesseract/command_language/*.h`              |
| `tesseract_command_language/poly/*.h`            | `tesseract/command_language/poly/*.h`         |
| `tesseract_examples/*.h`                         | `tesseract/examples/*.h`                      |
| `tesseract_motion_planners/core/*.h`             | `tesseract/motion_planners/*.h`               |
| `tesseract_motion_planners/simple/*.h`           | `tesseract/motion_planners/simple/*.h`        |
| `tesseract_motion_planners/ompl/*.h`             | `tesseract/motion_planners/ompl/*.h`          |
| `tesseract_motion_planners/descartes/*.h`        | `tesseract/motion_planners/descartes/*.h`     |
| `tesseract_motion_planners/trajopt/*.h`          | `tesseract/motion_planners/trajopt/*.h`       |
| `tesseract_motion_planners/trajopt_ifopt/*.h`    | `tesseract/motion_planners/trajopt_ifopt/*.h` |
| `tesseract_task_composer/core/*.h`               | `tesseract/task_composer/*.h`                 |
| `tesseract_task_composer/core/nodes/*.h`         | `tesseract/task_composer/nodes/*.h`           |
| `tesseract_task_composer/core/test_suite/*.h`    | `tesseract/task_composer/test_suite/*.h`      |
| `tesseract_task_composer/planning/*.h`           | `tesseract/task_composer/planning/*.h`        |
| `tesseract_task_composer/taskflow/*.h`           | `tesseract/task_composer/taskflow/*.h`        |
| `tesseract_time_parameterization/core/*.h`       | `tesseract/time_parameterization/*.h`         |
| `tesseract_time_parameterization/isp/*.h`        | `tesseract/time_parameterization/isp/*.h`     |
| `tesseract_time_parameterization/kdl/*.h`        | `tesseract/time_parameterization/kdl/*.h`     |
| `tesseract_time_parameterization/totg/*.h`       | `tesseract/time_parameterization/totg/*.h`    |
| `tesseract_time_parameterization/ruckig/*.h`     | `tesseract/time_parameterization/ruckig/*.h`  |

## CMake Target Mapping

| Old Target                                            | New Target                                   |
|-------------------------------------------------------|----------------------------------------------|
| `tesseract::tesseract_command_language`               | `tesseract::command_language`                |
| `tesseract::tesseract_motion_planners_core`           | `tesseract::motion_planners`                 |
| `tesseract::tesseract_motion_planners`                | `tesseract::motion_planners`                 |
| `tesseract::tesseract_motion_planners_simple`         | `tesseract::motion_planners_simple`          |
| `tesseract::tesseract_motion_planners_ompl`           | `tesseract::motion_planners_ompl`            |
| `tesseract::tesseract_motion_planners_descartes`      | `tesseract::motion_planners_descartes`       |
| `tesseract::tesseract_motion_planners_trajopt`        | `tesseract::motion_planners_trajopt`         |
| `tesseract::tesseract_motion_planners_trajopt_ifopt`  | `tesseract::motion_planners_trajopt_ifopt`   |
| `tesseract::tesseract_task_composer`                  | `tesseract::task_composer`                   |
| `tesseract::tesseract_task_composer_nodes`            | `tesseract::task_composer_nodes`             |
| `tesseract::tesseract_task_composer_planning_nodes`   | `tesseract::task_composer_planning_nodes`    |
| `tesseract::tesseract_task_composer_taskflow`         | `tesseract::task_composer_taskflow`          |
| `tesseract::tesseract_time_parameterization_core`     | `tesseract::time_parameterization`           |
| `tesseract::tesseract_time_parameterization`          | `tesseract::time_parameterization`           |
| `tesseract::tesseract_time_parameterization_isp`      | `tesseract::time_parameterization_isp`       |
| `tesseract::tesseract_time_parameterization_kdl`      | `tesseract::time_parameterization_kdl`       |
| `tesseract::tesseract_time_parameterization_totg`     | `tesseract::time_parameterization_totg`      |
| `tesseract::tesseract_time_parameterization_ruckig`   | `tesseract::time_parameterization_ruckig`    |
| `tesseract::tesseract_examples`                       | `tesseract::examples`                        |

## find_package Mapping

| Old                                                                                   | New                                                                                                  |
|---------------------------------------------------------------------------------------|------------------------------------------------------------------------------------------------------|
| `find_package(tesseract_command_language REQUIRED)`                                   | `find_package(tesseract_planning REQUIRED COMPONENTS command_language)`                              |
| `find_package(tesseract_motion_planners REQUIRED COMPONENTS core simple)`             | `find_package(tesseract_planning REQUIRED COMPONENTS motion_planners motion_planners_simple)`   |
| `find_package(tesseract_motion_planners REQUIRED COMPONENTS core OPTIONAL_COMPONENTS ompl)` | `find_package(tesseract_planning REQUIRED COMPONENTS motion_planners OPTIONAL_COMPONENTS motion_planners_ompl)` |
| `find_package(tesseract_task_composer REQUIRED)`                                      | `find_package(tesseract_planning REQUIRED COMPONENTS task_composer)`                            |
| `find_package(tesseract_task_composer REQUIRED COMPONENTS core planning taskflow)`    | `find_package(tesseract_planning REQUIRED COMPONENTS task_composer task_composer_planning task_composer_taskflow)` |
| `find_package(tesseract_time_parameterization REQUIRED COMPONENTS core isp totg)`     | `find_package(tesseract_planning REQUIRED COMPONENTS time_parameterization time_parameterization_isp time_parameterization_totg)` |
| `find_package(tesseract_examples REQUIRED)`                                           | `find_package(tesseract_planning REQUIRED COMPONENTS examples)`                                     |

## Migration Script

Run this script from the root of your downstream project to update all references:

```bash
#!/bin/bash
set -euo pipefail

echo "=== Migrating includes ==="
find . -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.cpp' \) -exec sed -i \
  -e 's|#include <tesseract_command_language/|#include <tesseract/command_language/|g' \
  -e 's|#include <tesseract_motion_planners/core/|#include <tesseract/motion_planners/|g' \
  -e 's|#include <tesseract_motion_planners/|#include <tesseract/motion_planners/|g' \
  -e 's|#include <tesseract_task_composer/core/|#include <tesseract/task_composer/|g' \
  -e 's|#include <tesseract_task_composer/|#include <tesseract/task_composer/|g' \
  -e 's|#include <tesseract_time_parameterization/core/|#include <tesseract/time_parameterization/|g' \
  -e 's|#include <tesseract_time_parameterization/|#include <tesseract/time_parameterization/|g' \
  -e 's|#include <tesseract_examples/|#include <tesseract/examples/|g' \
  {} +

echo "=== Migrating CMake targets ==="
find . -name 'CMakeLists.txt' -exec sed -i \
  -e 's|tesseract::tesseract_command_language|tesseract::command_language|g' \
  -e 's|tesseract::tesseract_motion_planners_core|tesseract::motion_planners|g' \
  -e 's|tesseract::tesseract_motion_planners_trajopt_ifopt|tesseract::motion_planners_trajopt_ifopt|g' \
  -e 's|tesseract::tesseract_motion_planners_trajopt|tesseract::motion_planners_trajopt|g' \
  -e 's|tesseract::tesseract_motion_planners_simple|tesseract::motion_planners_simple|g' \
  -e 's|tesseract::tesseract_motion_planners_ompl|tesseract::motion_planners_ompl|g' \
  -e 's|tesseract::tesseract_motion_planners_descartes|tesseract::motion_planners_descartes|g' \
  -e 's|tesseract::tesseract_motion_planners|tesseract::motion_planners|g' \
  -e 's|tesseract::tesseract_task_composer_planning_nodes|tesseract::task_composer_planning_nodes|g' \
  -e 's|tesseract::tesseract_task_composer_taskflow|tesseract::task_composer_taskflow|g' \
  -e 's|tesseract::tesseract_task_composer_nodes|tesseract::task_composer_nodes|g' \
  -e 's|tesseract::tesseract_task_composer|tesseract::task_composer|g' \
  -e 's|tesseract::tesseract_time_parameterization_core|tesseract::time_parameterization|g' \
  -e 's|tesseract::tesseract_time_parameterization_isp|tesseract::time_parameterization_isp|g' \
  -e 's|tesseract::tesseract_time_parameterization_kdl|tesseract::time_parameterization_kdl|g' \
  -e 's|tesseract::tesseract_time_parameterization_totg|tesseract::time_parameterization_totg|g' \
  -e 's|tesseract::tesseract_time_parameterization_ruckig|tesseract::time_parameterization_ruckig|g' \
  -e 's|tesseract::tesseract_time_parameterization|tesseract::time_parameterization|g' \
  -e 's|tesseract::tesseract_examples|tesseract::examples|g' \
  {} +

echo "=== Migrating find_package calls ==="
# Note: find_package updates require manual review since component names changed.
# The following handles common patterns:
find . -name 'CMakeLists.txt' -exec sed -i \
  -e 's|find_package(tesseract_command_language REQUIRED)|find_package(tesseract_planning REQUIRED COMPONENTS command_language)|g' \
  -e 's|find_package(tesseract_examples REQUIRED)|find_package(tesseract_planning REQUIRED COMPONENTS examples)|g' \
  {} +

echo "=== Done. Review find_package calls for tesseract_motion_planners, tesseract_task_composer, and tesseract_time_parameterization manually. ==="
echo "These had component-based find_package calls that need component name updates (e.g., core -> motion_planners)."
```

> **Note:** The `find_package` migration for component-based packages (`tesseract_motion_planners`, `tesseract_task_composer`, `tesseract_time_parameterization`) requires manual attention since component names now include the package prefix (e.g., `core` → `motion_planners`).
