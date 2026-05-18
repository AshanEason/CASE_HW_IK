# HW3 IK Handoff Notes

Last updated: 2026-05-18, Asia/Taipei.

## Current Assignment Status

- Assignment: CASE HW3, Inverse Kinematics, Jacobian + Cyclic Coordinate Descent.
- Non-bonus implementation is done in `src/simulation/kinematics.cpp`.
- FABRIK bonus is intentionally not implemented yet.
- `report.pdf` is not created yet. A Chinese draft is available in `report_draft.md`.
- This directory is currently not a git repository on the Mac side. There is no `.git/` directory yet.
- Deadline from `HW3_IK.pdf`: 5/18 23:59, 10% penalty per late day.

## What Was Implemented

Only `src/simulation/kinematics.cpp` was modified for the non-bonus solver.

Implemented required TODOs:

- `IKConverged`
  - Checks every target against the corresponding chain end effector, `jointChains[i][0]`.
  - Uses `kConvergeEpsilon = 1e-3`.

- `clampBoneRotation`
  - Disabled rotational DOFs are forced to 0.
  - Enabled rotational DOFs are clamped to ASF joint limits.
  - Root is left unclamped if encountered.

- `pseudoInverseLinearSolver`
  - Uses Eigen `JacobiSVD`.
  - Solves `Jx ~= target` with a singular-value threshold based on `kTiny`.

- `JacobianChainSolver`
  - Position-only IK.
  - Uses `axis x (Te - Ti)` from `acclaim_FK_IKnote.pdf`, Eq. 43.
  - Builds a `4 x (3 * boneNum)` Jacobian.
  - Applies `kJacobianIKStepSize = 0.3`, converts radians to degrees, clamps, then runs FK.

- `CCDChainSolver`
  - Position-only CCD.
  - Computes global rotation from current effector vector to target vector.
  - Converts through the bone local frame, extracts ZYX Euler angles, clamps, then runs FK.
  - Uses the actual clamped rotation by re-running FK after each bone update.

Helper functions added inside the anonymous namespace only:

- `getParentToBoneFrame`
- `toDegree`
- `rotationMatrixToDegreeZYX`
- `hasRotationDOF`
- `applyFKAndFixBase`

## Local Verification Already Done

Commands run on Mac:

```bash
cmake -S . -B build
cmake --build build --config Release --parallel 8
```

Result:

```text
[100%] Built target InverseKinematics
```

Mac build notes:

- Eigen and GLFW emit deprecation warnings from third-party/template code.
- macOS linker warns that `extern/FK_Helper/Mac/libFK_Helper.a` is `x86_64` while this Mac build is `arm64`.
- The executable still builds successfully at `bin/InverseKinematics`.

## Known Mac Runtime Issue

On Mac Retina/HiDPI, mouse dragging may fail because `glfwGetCursorPos` returns window coordinates, but `screenToWorldRay` uses `glfwGetFramebufferSize`.

Likely fix, if needed:

```cpp
glfwGetWindowSize(window, &screenWidth, &screenHeight);
```

instead of:

```cpp
glfwGetFramebufferSize(window, &screenWidth, &screenHeight);
```

inside `InverseKinematics/main.cpp::screenToWorldRay`.

This was not applied because the original non-bonus implementation scope was to change only `kinematics.cpp`. If this fix is made later, mention it in the report Miscellaneous section and include `main.cpp` in the submitted zip.

## Windows Continuation Plan

Recommended Windows workflow:

1. Push this project to your own GitHub repository.
2. Clone/open it on Windows.
3. Open `Kinematics.sln` in Visual Studio.
4. Use `Release | x64`.
5. Build the solution.
6. Run the executable from `bin/`.
7. Test both `Jacobian IK` and `CCD IK`.
8. Drag all four yellow target balls:
   - right hand/fingers target
   - left hand/fingers target
   - right foot target
   - left foot target
9. Test with `Enable IKConverged test` enabled.
10. Try small, medium, and unreachable target positions.
11. Record observations for the report, especially step-size behavior and Jacobian vs CCD differences.

If Visual Studio shows red IntelliSense errors but build succeeds, prioritize actual Build output. The project file already sets C++17:

```xml
<LanguageStandard>stdcpp17</LanguageStandard>
```

## Report Status

`report_draft.md` contains a Chinese report draft with all required sections:

- Question: local/global coordinates
- Implementation
- Discussion
- Bonus
- Miscellaneous

Before final submission:

1. Run visual tests on Windows.
2. Fill the `TODO(Windows)` parts in `report_draft.md`.
3. Export/convert to `report.pdf`.

Suggested final submission package:

```text
HW3_<student_id>.zip
  kinematics.cpp
  report.pdf
  any other modified files, if applicable
```

If only `kinematics.cpp` and the report are final, do not include build output, `build/`, or `bin/`.

## Important Current Caveats

- Visual correctness is not fully verified yet because Mac mouse dragging may be affected by HiDPI picking.
- Step-size comparison is not measured yet. The code currently keeps:
  - `kJacobianIKStepSize = 0.3`
  - `kCCDIKStepSize = 0.3`
- FABRIK bonus was deferred.

