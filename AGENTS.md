# Project handoff

Start with [the README](README.md), especially [Structure](README.md#structure), [Validation](README.md#validation) and [Limits and next steps](README.md#limits-and-next-steps). It contains the current model, commands, regression seeds and remaining work. Check the actual branch and files before relying on historical results.

## Next implementation

Build the [Solver Inspector](README.md#solver-inspector) before material calibration. The diagnostic trace used for seed 309141831 was temporary. No tracing API is installed.

Restore a scratch trial with `Recording::seek` at the tick before the selected impact. Replay one tick with the recorded settings and collect per-contact passes from `Solver::solve` in `src/physics.cpp`. Distinguish multiple solver calls within a tick. Keep tracing opt-in and avoid storing iteration histories during normal playback or batch runs. Verify that traced and untraced steps produce identical states and impact reports, and that inspection preserves the live trial and timeline.

## Git workflow

- Follow [Working together](README.md#working-together). When access is blocked, ask the owner promptly for the specific local step.
- Keep `main` as the tested baseline. Start each change from current `main` on a separate `feature/`, `fix/`, or `perf/` branch. Reuse an existing task branch when continuing that work.
- Check the branch and working tree before editing. Preserve unrelated work and stage only the intended changes.
- Run the relevant tests before committing. For physics changes, include convergence and seeded replay checks. Merge into `main` only after verification and user approval.
- Keep build products, downloaded dependencies, local backups and routine run exports out of commits. Preserve the tracked reference experiments.
- The owner normally pushes manually. Do not push, publish or configure automatic pushes unless explicitly requested.
- In the Windows Codex sandbox, Git reads can work while `.git` writes are restricted. Use the normal command approval mechanism for Git writes if needed. Leave Windows permissions and Git trust settings alone. If still blocked, give the owner the exact PowerShell command.

## Engineering constraints

- Prioritize physical accuracy, performance and readability. Keep the C++23 physics library independent of GLFW, OpenGL, input, randomness and wall time. Use double precision, SI units, fixed steps and allocation-free stepping. Keep the GUI and headless batch on the same simulation code.
- Never force a result, align a die, damp velocities globally or add energy to stabilize contact. Result observers only report motion. A supported tilt can be genuine. A ten-second batch timeout can still settle within the thirty-second interactive recording.
- The split rolling solver and finite-patch twist model are already implemented. Retain the conservative point-contact reference (`--corner-mpa 0`). Check both models when changing contacts. The 10 MPa default is uncalibrated. See [the spinning-die regression](README.md#rolling-energy-regression) and [the three-die run](README.md#three-die-reference-run).
- Preserve seeded launches, checkpoint seeking and compatibility with earlier statistics files. New simulation parameters need GUI and batch support, CSV round trips, legacy defaults and tests. Seed-only replay can change across physics or standard library revisions.

## Local checks

Use the real checkout. Ignored build folders can contain stale validation copies. On the owner's Windows machine, CLion has its own build trees. The separate CLI trees are `cmake-build-local-release`, `cmake-build-local-debug` and `cmake-build-local-headless`. See [Command line](README.md#command-line) to configure them if missing.

```powershell
cmake --build cmake-build-local-release --parallel 6
ctest --test-dir cmake-build-local-release --output-on-failure -j 4
.\cmake-build-local-release\dice_sim.exe --smoke-test --dice 8
.\cmake-build-local-release\dice_sim.exe --smoke-test --stats-csv .\docs\throws-2885315038.csv
```

For solver changes, also run both Release stress suites from the README and compare identical starting states at several rates. For performance claims use the same seeds and settings in Release. For GUI or CSV changes exercise the real OpenGL smoke test and both new and legacy exports.
