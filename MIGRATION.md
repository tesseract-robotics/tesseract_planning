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

## contactCheckProgram Delegates to checkTrajectory

`tesseract::motion_planners::contactCheckProgram` flattens the program's move instructions into joint ids plus a
`TrajArray` and calls `tesseract::environment::checkTrajectory` (StateSolver overload). Both signatures are unchanged.
Results now follow `checkTrajectory`'s documented indexing, which differs from the previous implementation in these
places:

- **Discrete LVS, final state.** The program's final state is its own entry and step. For an N-waypoint program
  checked with `ALL` or `ALL_EXCEPT_START`, `contacts.size()` is N (was N-1), and a contact at the final state is
  recorded at step N-1 with substep 0 of 1, in `contacts[N-1]` (was folded into the last segment: step N-2, substep
  index = last sub-state, in `contacts[N-2]`). For a two-waypoint program whose segment is not subdivided, the start
  and end states are separate entries (was one entry, end state at step 0 substep 1 of 2); with `ALL_EXCEPT_START`
  an empty entry is pushed for the skipped start. A non-subdivided step records the checked state as both the step's
  `state0` and `state1` (was the segment's start and end).
- **LVS substep count.** `ContactTrajectoryStepResults::total_substeps` (and the size of `substeps`) for a subdivided
  segment is the number of sub-states the walk visits, `end_idx` (was the number of interpolated sub-states,
  `subtraj.rows()`, one more; on the last discrete segment the old walk also visited the final sub-state). This
  applies to discrete and continuous LVS; for continuous LVS on the last segment with `ALL_EXCEPT_END` or
  `INTERMEDIATE_ONLY` it is one less again.

The contacts themselves (pairs, distances, `cc_type`/`cc_time`) are unchanged for programs whose waypoints all name the
same joints in the same order. Every waypoint must now name the same set of joints as the first: a waypoint naming a
different set throws `tesseract::motion_planners::InconsistentJointIdsError`, one naming a joint twice throws
`DuplicateJointIdsError`, and one whose position does not have one value per joint id throws `JointPositionSizeError`
(all in `tesseract/motion_planners/contact_check_program_errors.h`, derived from `std::runtime_error`). A waypoint
naming the same joints in another order is reordered to the first waypoint's order.

What a waypoint naming a different set of joints did before depends on the evaluator:

- **Plain `DISCRETE` and `CONTINUOUS`** (not LVS) accepted it: each state was computed from that waypoint's own joint
  ids, so a program could switch joint sets mid-trajectory. It now throws `InconsistentJointIdsError`. The check is one
  `TrajArray`, which has one column per joint and so one joint set, and a continuous sweep between two states that
  name different joints has no defined interpolation. Split such a program into one call per joint set.
- **`LVS_DISCRETE` and `LVS_CONTINUOUS`** paired the first waypoint's ids with every waypoint's values, so a different
  set (or the same set in another order) was checked silently with the wrong joint values. It now throws (or, for a
  reordering, is reordered).

`START_ONLY` and `END_ONLY` read only the first or last waypoint respectively, as before: the other waypoints need not
be seeded or name the same joints. `END_ONLY` now takes its joint ids from the last waypoint (was the first
waypoint's ids paired with the last waypoint's values, which also required the first waypoint to be readable).
The debug-level "collision detected at step" reports are now logged after the check, one per colliding substep, rather
than as each contact is found.

## Descartes Collision Edge Evaluator Contact Managers

`DescartesCollisionEdgeEvaluator` gets its per-thread contact managers from `tesseract::collision::PerThreadContactManager`.
Its protected members `discrete_contact_manager_`, `continuous_contact_manager_` and `mutex_` are removed, and
`discrete_contact_managers_` / `continuous_contact_managers_` are now
`std::unique_ptr<tesseract::collision::PerThread{Discrete,Continuous}ContactManager>` (null when the environment has no
manager of that type). A subclass gets the calling thread's manager with `discrete_contact_managers_->get()`. The
evaluator can no longer be copied or moved.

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
