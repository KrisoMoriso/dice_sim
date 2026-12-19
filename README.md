# Dice simulator

A C++23 simulator for one to eight interacting, uniform six-sided dice in a rectangular tray. The double-precision physics library has no graphics, input, timing or random-number dependencies. The interactive program uses GLFW and compatibility OpenGL.

**Current state.** Both the interactive simulator and the parallel batch runner use rounded rigid bodies, continuous collision checks and a fixed timestep. The rolling contact solver addresses the earlier energy gain on a spinning corner. The separate twist model lets the corner lose energy through friction. Press the **C key** to compare the two contact settings on the same throw. [The three-die reference run](#three-die-reference-run) gives a reproducible check of the current defaults at high speed. Open the [Solver Inspector](#solver-inspector) in Stats to find and replay the throw that needed the most solver iterations.

![Close-up of the default 1.5 mm edge and corner radius in the OpenGL renderer](docs/rounded.png)

## Launch in CLion on Windows 11

1. Open the directory containing `CMakeLists.txt` as a CMake project. If the original Hello World project is already open, use **Tools > CMake > Reload CMake Project**.
2. Select a C++23 toolchain with CMake 3.31 or newer. The standard CLion MinGW and Ninja setup is suitable. In **Settings > Build, Execution, Deployment > CMake**, use **Debug** for stepping through code or **Release** for timing. Add a Release profile with build type Release if needed.
3. Choose the **dice_sim** executable and Run. The interactive default is three dice at **10,000 Hz** (100 microseconds per physics step). Press **1** through **8** to select a count, then **Space** to throw. Click **−** or **+** beside the rate to change it. For a custom starting configuration, set **Program arguments** to e.g. `--dice 6 --hz 20000`. Accepted rates are integers from 500 through 20000 Hz.

Both programs default to a **1.5 mm radius**. Set `--radius-mm 0` for the sharp-cube baseline or try `--radius-mm 2.5` for more rounding. The range is 0 through 4 mm, leaving at least half the face width flat. The outer width and mass stay fixed. Changing the radius changes collision timing and can change the result of a seeded throw.

CMake FetchContent uses GLFW 3.4 and GLM 1.0.1. A clean checkout needs internet access on first configure. This workspace has ignored offline source copies in `.deps/glfw` and `.deps/glm`, each with its own CMakeLists.txt. Explicit `FETCHCONTENT_SOURCE_DIR_GLFW` and `FETCHCONTENT_SOURCE_DIR_GLM` cache paths take priority. GLM's older CMake policy declarations can cause harmless deprecation warnings on CMake 4.

### Compare a spinning die

Use CLion program arguments `--dice 8 --hz 20000 --speed 2.7 --seed 2885315842`. Select the third die, press **F** to follow and **G** for graphs. Watch the blue die spin, tip and settle. **C** or **Compare** replaces the recording with the same launch under the other corner model. Press it again to switch back. The button shows the **current** setting. **B** replays the current model.

Both programs accept `--corner-mpa` in whole megapascals. The default **10 MPa** is an illustrative soft contact. Higher values up to 100000 represent stiffer contact and less resistance to twist. **0** selects ideal point contact. The setting affects sustained rolling on a single rounded floor corner. Sharp dice ignore it. In the graphs, **TWIST** shows the selected die's signed torque about +Y from the patch alone, averaged over the last physics tick in N m.

### Try a recorded collision

Launch `dice_sim` with **Program arguments** `--seed 5600 --dice 3 --hz 2000`. It throws immediately and holds the first complete result. Press **G** for graphs, **V** for paths and **J** to jump back to an impact. Press **Left** and **Right** to compare the states just before and after the impulse. Press **T** to close the panel or **G** to return to numerical values. Press **B** to play again from the same initial conditions.

![Five dice paused at a wall impact with trajectories, speed, spin and energy graphs](docs/replay.png)

### Command line

These PowerShell commands use the MSYS2 UCRT64 compiler and MinGW Makefiles. They use separate build trees from CLion.

```powershell
$env:Path = "C:\msys64\ucrt64\bin;$env:Path"
cmake -S . -B cmake-build-local-release -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build cmake-build-local-release --parallel 6
ctest --test-dir cmake-build-local-release --output-on-failure
.\cmake-build-local-release\dice_sim.exe --hz 2000

cmake -S . -B cmake-build-local-debug -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-local-debug --parallel 6
ctest --test-dir cmake-build-local-debug --output-on-failure
```

For the headless batch program, physics and tests, add `-DDICE_BUILD_APP=OFF` when configuring a separate build directory. This skips GLFW and OpenGL entirely. Set `-DBUILD_TESTING=OFF` to omit the tests.

### Run statistics in the GUI

1. Select the dice count, physics rate and launch speed on the main screen. Use Release for large batches.
2. Click **M Stats** or press **M**. Choose 100, 1000, 10000 or 100000 throws. Press **Enter** or click **Run**. Each run gets a new starting seed and uses the next throw settings shown at the top, including any pending rate.
3. Follow the live progress and distributions. Hover over a sum bar to see its count and percentage. Face counts pool all dice in complete throws. Gold lines mark the one-in-six reference. Mean sum and mean simulated settlement time also use complete throws only. The elapsed seconds and throws per second above the progress bar measure wall time.
4. Click **Save CSV** after completion. On Windows, choose a folder and filename in **Save As**. The suggested name is `throws-<first-seed>.csv`. Existing files are protected. If saving fails, the results stay available so you can retry. A new run replaces the previous results in memory.

The panel temporarily holds interactive playback. **M** or **Esc** returns to the tray while the workers continue. Reopen Stats to see the run. **Cancel Run** stops the workers and keeps finished trials. A cancelled sample can favor quick results and contain gaps in the seed sequence. Each trial has a ten-second simulated limit. Tilted throws and timeouts are reported separately.

![Statistics for 1000 throws of three dice at 10000 Hz](docs/statistics.png)

### Replay tilted throws and timeouts

After a batch finishes or is cancelled, the Stats footer lists any unresolved throws. Choose **Tilted** or **Timeout** with the buttons or the up and down arrows. Use **− / +** or left and right to browse seeds. Click **B Replay** or press **B** to replace the current interactive recording and restore the batch settings. The camera follows the first tilted die (or first unresolved die for a timeout) with telemetry open.

Playback pauses at the batch cutoff of 10 simulated seconds. **S** toggles slow motion, **P** resumes, **Tab** changes the tracked die and **F** toggles follow. Press **M** to return to the same entry. At the cutoff, a tilted die has stayed supported and quiet outside the flatness tolerance for at least 0.5 seconds. A timeout has no tilted dice and at least one die without a result.

Open an existing simulator export from the project directory with the following command, substituting your file path.

```powershell
.\cmake-build-local-release\dice_sim.exe --stats-csv .\docs\throws-2885315038.csv
```

In CLion, use `--stats-csv` followed by the absolute path or a path relative to the run configuration's working directory. The loader restores settings from the file and rebuilds charts without running the batch. Exports with `radius_mm` and `launch_speed` but no `corner_mpa` automatically select point contact. New exports store the modulus, including zero. The original elapsed time and worker count are unavailable. Only the selected throw is simulated again, using its explicit seed. Reproduction depends on the physics build and random number implementation. Starting a new batch replaces the loaded view and leaves the CSV untouched.

The [example CSV](docs/throws-656021209.csv) contains all 1000 trials from the screenshot. In this run 993 throws completed, seven ended tilted and none timed out. The mean sum across complete throws was 10.525.

### Parallel experiments

The `dice_batch` target uses the same fixed-step simulation, initial conditions and result observer as the interactive program. Run it from CLion with program arguments or from PowerShell.

```powershell
.\cmake-build-local-release\dice_batch.exe --rolls 1000 --dice 3 --seed 5600 --threads 12 --csv throws.csv
.\cmake-build-local-release\dice_sim.exe --dice 3 --hz 2000 --seed 6121
```

The first command prints a face histogram, sum counts, mean time to a complete result, unresolved counts and throughput. It writes one row per trial in seed order. Omit `--csv` for console output only. CSV creation refuses to overwrite an existing file. The second command plays one trial from that sequence. Match the build, count, rate, seed, `radius_mm`, `launch_speed` and `corner_mpa` columns. Both programs accept `--speed 1` through `--speed 10` for the horizontal launch multiplier. For older sharp-cube CSVs use `--radius-mm 0`. The launch uses standard library distributions, so seeds alone do not guarantee identical results across compilers, standard libraries or changes to the simulator.

- Defaults are 100 throws, 3 dice, 2000 Hz, seed 5600 and the detected hardware thread count capped at 32. The limits are 1 to 1000000 throws and 1 to 64 workers. Workers use a shared index and write independent rows. The seed of row i is the unsigned 32-bit starting seed plus i, starting at zero and wrapping on overflow.
- Each trial stops at the first valid group total or 10 simulated seconds. The summary histograms and mean time include complete throws only. Tilted and timed-out groups remain in the CSV. An X marks a tilted die, an empty face marks an unresolved one, and an empty total means incomplete. Excluding such throws can bias statistics.
- `impact_steps` counts steps with at least one loaded contact closing faster than the restitution threshold. `pair_contact_steps` counts steps with any die-to-die normal impulse, including persistent support. Neither is a count of distinct collisions. `peak_normal_impulse_Ns` is the largest individual qualifying normal impulse in newton-seconds.
- In a local Release run using MSYS2 GCC 14.2 with ten workers, 993 of the 1000 rounded throws above completed, seven ended tilted and none timed out. Throughput depends strongly on contact density and machine load.

## Controls

| Input | Action |
| --- | --- |
| 1 through 8 | Set the number of dice and return to ready |
| Space | Launch a fresh randomized throw and resume |
| − / + beside Hz, keyboard − / = or numpad − / + | Select 500, 1000, 2000, 4000, 5000, 8000, 10000, 12000, 16000 or 20000 Hz. During a recording, NEXT marks the rate for the next throw. Replay and single-step retain the current rate |
| Speed slider | Set horizontal launch speed for the next throw from 1x to 10x. Lift, initial spin and recorded throws stay unchanged. Continuous collision detection runs at every speed. Higher rates improve the resolution of sustained contacts |
| P | Pause or resume |
| N or Right | Advance one physics step and remain paused. Hold to repeat |
| Left | Rewind one physics step and pause. Hold to repeat |
| B | Replay the current throw from its initial state |
| C or Compare | Switch between the configured corner patch and point contact. With a recording, start again with the same seed, launch speed and rate. Pending speed and rate stay queued. In Ready, toggle the model for the next throw or batch |
| Drag timeline | Seek within the recorded portion and pause |
| J / K or [ / ] | Jump to previous / next recorded impact, or the corresponding endpoint |
| I / X in the tray | Inspect the current tick / highest single-call iteration count in the recording |
| V or Path | Toggle center trajectories |
| F or Follow | Track and zoom toward the selected die |
| G or Graphs / Values | Switch between the graphs and numerical telemetry |
| S | Toggle 0.1x time, keeping the same physics step |
| R | Return to the centered ready position |
| T or Telemetry button | Toggle the live state panel |
| Tab or colored square in the top strip | Cycle through dice or select one directly and open telemetry |
| Left drag | Orbit the tray |
| Mouse wheel | Zoom |
| Home | Reset the camera |
| M or Stats | Open or hide batch statistics |
| Enter in Stats | Start the selected number of throws |
| I / R / T in Stats | Inspect the batch maximum, recording maximum or current tick |
| D / W in the inspector | Switch between convergence checks and contact details / select the largest correction on this pass |
| B in the inspector | Replay from launch and pause at the inspected tick |
| Esc in the inspector | Return to the tray or Stats, wherever you opened it |
| Esc | Close Stats or quit from the tray |

Each die has its own color and matching result square. A dash means no result yet. **X** means a supported die has been quiet for half a second at an angle. It may still tip. The display shows a sum only when every die has a valid face. Space throws again without changing the count.

**Telemetry** shows the last completed physics state, which can lead the interpolated graphics by one step. Press P and then N to inspect a collision step by step. All vectors use world XYZ axes. Position is the center of mass. Angular momentum is measured about that center. Rotation shows GLM Euler angles in degrees for readability. They can wrap or become singular, so the unit quaternion is also displayed, with W separate from XYZ. Both momenta use scientific notation in SI units.

**Timeline.** The app holds playback at the first complete result without changing any momentum. P can continue beyond that point. Interactive recordings allow up to 30 simulated seconds for slow tipping at high rates. The batch cutoff remains 10 seconds, so a replay can continue beyond a batch timeout. Reset or a new throw replaces the current recording. Red ticks mark die impacts and gold ticks mark tray impacts. When several contacts occur within a step, only the one with the largest normal impulse above the approach-speed cutoff is shown. At an impact, the readout gives the involved bodies, normal approach speed in m/s and point impulse in N s. While paused, a gold dot and line indicate the contact point and normal toward the first listed die. The marker is at the impact location even if the die has moved by the end of the step.

**Graphs.** The first two curves show linear speed and angular speed of the selected die. The third shows total mechanical energy, using zero potential at the center height of a flat resting die. For each die, `E = |p|^2/(2m) + |L|^2/(2I) + mg(y - a/2)`. The numerical panel shows individual energy when space permits. Chart axes start at zero and scale separately to recorded peaks. Curves use the maximum checkpoint sample per display column and can miss sub-checkpoint transients. The vertical line tracks the current step. Readouts use the current exact step.

The top strip shows the configured rate, status, settled face, rendered frames per second, actual updates per wall-clock second and mean microseconds per physics step. The last three readings refresh every half second. Timing covers the physics step, impact reporting and result observers, including clock overhead. Recording, manual seeks and rendering are excluded. Ready and paused states perform no automatic steps. At 10000 Hz, real-time playback allows 100 microseconds per update including overhead. Slow motion requests 1000 updates per real second at that setting. Paused frames continue to render.

## Working together

The project owner can run commands in CLion's PowerShell terminal and handle steps that require local access. If permissions or tooling block a routine step, **ask the owner for help promptly**. Explain what failed, give the shortest safe command or action, say where to run it and describe what success looks like. Avoid elaborate workarounds. Continue independent work and verify the result once the owner has completed the step.

Keep `main` as the tested baseline. Check `git status` before editing, then create or reuse a separate `feature/`, `fix/` or `perf/` branch for the task. Preserve unrelated work, run the relevant tests and merge into `main` only with the owner's approval.

The owner normally runs `git push` manually. Keep routine CSV exports local. The tracked experiments are historical references. See [AGENTS.md](AGENTS.md) for the development workflow and verification commands.

## Structure

| File | Responsibility |
| --- | --- |
| `include/dice/physics.hpp` | Physical parameters, pose, momenta, face definitions and result observer |
| `src/physics.cpp` | Shared time integration, continuous collision detection, tray constraints, contact solver and interpolation |
| `src/collision.cpp` | Oriented box separation, face clipping and edge contacts |
| `include/dice/throw.hpp` | Random initial conditions from a caller-owned generator |
| `include/dice/trial.hpp`, `src/trial.cpp` | Seeded launches, complete simulation state, checkpoint recording and event navigation |
| `include/dice/batch.hpp`, `src/statistics.cpp` | Shared parallel trials, live statistics, cancellation and ordered CSV export |
| `src/batch.cpp` | Command-line options and console summary |
| `main.cpp` | GLFW, input, clock, fixed-step loop and performance counters |
| `include/dice/renderer.hpp`, `src/renderer.cpp` | Perspective camera, tray, pip geometry, shadow and telemetry |
| `tests/` | Headless numerical checks, interactions, replay and batch reproducibility |

One interacting group runs on a single CPU thread. The batch executable parallelizes independent groups. The group overload of `advance` takes a span of states and returns support flags plus a die-to-die contact flag. Both overloads use the same solver with fixed-size stack storage and no per-step heap allocations. Each independent run needs only its own state, settings, observer and launch generator. The renderer consumes read-only poses and selected state. It shares the body's face table with the result observer.

The application accumulates scaled elapsed time from a monotonic clock and advances in whole steps of `dt = 1 / hz`. It caps elapsed time at 100 ms per frame. After about 16 ms of physics work in one frame it discards excess wall-clock backlog and returns to input and rendering. Under load playback slows while every simulated tick still runs at the selected timestep. Rendering uses the remaining fraction for linear position interpolation and quaternion SLERP between the previous and current poses. This costs up to one step of visual latency. Pausing and stepping synchronize both displayed poses. The recorder preallocates space for checkpoint states about every 4 ms and for one impact marker per step. A seek restores the latest preceding checkpoint, including the quiet and tilt timers, then reintegrates to the requested tick. Nothing is integrated backward.

## Model and equations

World coordinates are right-handed with +Y up, the floor at y = 0 and the tray centered at the origin. Units are metres, kilograms, seconds and radians. Parameters are editable in `Cube` and `Tray`.

| Parameter | Default |
| --- | ---: |
| Die edge a | 0.016 m |
| Edge and corner radius r | 0.0015 m |
| Mass m | 0.0042 kg |
| Tray interior | 0.30 by 0.20 m |
| Gravity g | 9.80665 m/s^2 |
| Restitution e | 0.42 |
| Coulomb coefficient mu | 0.38 |
| Minimum approach speed for rebound | 0.04 m/s |
| Effective modulus E* for corner spin | 10 MPa (uncalibrated) |

The die is the Minkowski sum of a cube of half-width `b = a/2 - r` and a sphere of radius r. Its six flat faces meet through twelve quarter cylinders and eight spherical octants. The renderer tessellates this surface, while physics uses its analytic geometry. At the default radius the volume is 4.008 cm³ and the implied uniform density is about 1048 kg/m³. Pips have no mass or depth. The material coefficients and radius are illustrative and have not been calibrated to a specific die or tray.

The state stores center x, unit body-to-world quaternion q, world linear momentum p and world angular momentum L about the center. Cubic symmetry keeps the inertia tensor isotropic. The code integrates squared distance from the center over four regions. Each row gives the total volume V and the mean squared distance D for one region.

| Region | V | D |
| --- | --- | --- |
| Inner cube | 8b³ | b² |
| Face slabs | 24b²r | 5b²/3 + br + r²/3 |
| Edge cylinders | 6πbr² | 7b²/3 + 16br/(3π) + r²/2 |
| Corner octants | 4πr³/3 | 3b² + 9br/4 + 3r²/5 |

Each principal moment is `I = (2m/3) sum(V D) / sum(V)`, or 1.74707e-7 kg m² by default. This reduces to `m a²/6` for sharp cubes. Free flight over time h uses

```text
v = p / m                            w = inverse(I) L
b = (0, -g, 0)
x' = x + h v + (h^2 / 2) b           p' = p + m h b
q' = normalize(axisAngle(w / |w|, h |w|) * q)
L' = L
```

At zero spin the rotation increment is identity. Left multiplication applies world-space rotation. These flows are exact up to roundoff for this inertia and constant gravity. An asymmetric body would require a different rotational integrator.

### Contacts

1. Against a tray plane with inward normal n, use each inner cube vertex shifted by `-r n`. For pairs, reject distant centers using circumscribed spheres. Test the two inner cubes along six face normals and up to nine nondegenerate edge cross products. For disjoint cores, also project vertices onto the opposite box and check that the connecting line supports both cores. This captures corner-to-edge and corner-to-corner normals beyond the box axes. Subtract two radii from the resulting signed core distance. Positive means apart.
2. Resolve incoming contacts at the start of the step. Sweep separated dice against the tray and each other, advance all bodies to the earliest potential impact, solve the contacts together and repeat for the remaining time. A collision can occur even if both endpoints are clear.
3. Project residual overlap along the constraint normals, sharing pair displacement equally between the two masses. Iterate up to 64 times to account for neighboring bodies and the tray. This changes neither orientation nor momentum directly. A 2 micrometre tolerance activates contacts. A manifold includes points within `max(2e-6 m, g dt^2)` to allow for supported motion at coarse timesteps.
4. For a face contact, clip the incident face against the four side planes of the reference face. This retains up to eight contact points. For crossing edges use the midpoint of the closest points on the two supporting segments. Equal radii cancel at the midpoint. Parallel cylinders can supply two endpoints of a contact segment. If both adjacent faces lie within the manifold tolerance of their respective support planes, use their clipped overlap when it supplies multiple points. This keeps nearly flat stacks from rocking between individual edges while preserving the original separating axis and gap.
5. Solve all active constraints together using projected sequential impulses. Stop when every impulse change corresponds to less than 1e-9 m/s of center speed, or at 64 sweeps for the tray alone and 480 for coupled contacts. The higher limit reduces drift in stacks.

For a pair, n points from B toward A. The arms rA and rB extend from the respective centers to the same contact point. The static tray has zero velocity and inverse mass and inertia.

```text
u = (vA + wA cross rA) - (vB + wB cross rB)
k_n = sum over bodies of [1/m + (r cross n) dot inverse(I) (r cross n)]
target = -e (u_before dot n) for impacts faster than the threshold, else 0
lambda_new = max(0, lambda_old + (target - u dot n) / k_n)
pA += J                  LA += rA cross J
pB -= J                  LB -= rB cross J
```

Here J is the incremental impulse. Its normal part is `(lambda_new - lambda_old) n`. Recompute relative slip after applying it. Subtract slip divided by the sum of `1/m + |r|^2 / I_scalar` over dynamic bodies from the accumulated friction impulse. Project onto the disk `|J_t| <= mu lambda_new` and apply only its change. Small impacts use zero restitution to model dissipative contact near rest.

### Rolling on one corner

A die can spin on one corner with essentially zero slip. Advancing it in free fall and lifting it back to the floor each tick can add more potential energy than the contact solver removes. For an isolated corner already touching the floor with point speed below 1e-7 m/s, the engine instead splits the support impulse between the start and end of the interval.

1. Apply half the gravity impulse and solve for a first contact impulse at the starting arm. During the drift require `v_mid + w_mid cross r_mean = 0`. The mean arm is the rotating core vertex averaged over its arc, minus the rounding radius along the floor normal. This integrates the rolling constraint over the interval. Iterate because the impulse changes the arc.
2. Advance the pose with those midpoint velocities. Apply the remaining gravity and solve for zero point velocity at the new arm.
3. Accept the step only when both normal impulses are compressive and both tangential impulses lie inside their Coulomb disks. The ordinary solver handles sliding, separation, possible changes of corner, nearby walls or dice, rotations above 0.25 rad per interval and failed convergence. Conservative travel bounds keep the alternative trajectory clear of other objects.

### Resistance to twisting on a rounded corner

An ideal sticking point can spin about its normal without slipping. A real contact has area, so points away from its center move even during pure spin. The model estimates a circular patch using [Hertz contact pressure](https://srb2.sites.stanford.edu/sites/g/files/sbiybj22311/files/media/file/srb2018_ppt1_kerimov.pdf#page=27). For each half-step of duration h/2 use the normal impulse Jn to estimate the contact load F. For a spherical corner of radius r on a plane,

```text
F = 2 Jn / h
a = (3 F r / (4 E*))^(1/3)
p(s) = 3 F / (2 pi a^2) sqrt(1 - (s/a)^2)        0 <= s <= a
M_max = 2 pi mu integral[0,a] s^2 p(s) ds = (3 pi / 16) mu F a
```

Here s is distance from the patch center. This gives the [four-thirds power dependence of spin torque on load](https://www.mdpi.com/1996-1944/15/7/2518). Under the default die's weight, the unclipped radius is about 167 micrometres and the pure spin torque is 1.54 micronewton metres. Near an edge the radius is capped at r times the smallest absolute component of the floor normal in body coordinates to keep the patch on the spherical octant.

The two support impulses each include a twist opposing the current normal spin. The corresponding change in shear preserves zero point velocity. A conservative shared budget requires `|J_t| + |J_twist| / (3 pi a / 16) <= mu Jn`, including the extra shear needed to oppose twist. The solver limits the angular impulse to the amount needed to reach zero normal spin. It applies no drag in flight and never chooses a target orientation.

With the patch enabled, a nearby wall or die can pass a tighter isolation check when bounding spheres overlap. The separating gap must exceed the contact tolerance plus the possible surface travel of both objects. Each neighbor could follow either the rolling trajectory or free flight, so the test uses the larger displacement bound. Point mode retains the earlier conservative sphere check for replay compatibility. Near other bodies the comparison can therefore reflect both the torque and a different choice of contact solver.

### Continuous collision detection

In free flight the relative center path of two dice is a straight line because gravity cancels. Reject a pair if the closest point on that segment stays outside the sum of their bounding radii plus tolerance. For remaining pairs, choose a separating axis at the current time. Project the final poses onto that same oriented axis, preserving the sign even when the dice exchange sides. For tray contacts the plane normal is fixed.

Let `g0` and `g1` be the two projected gaps over duration `T`. At fraction `u` of the interval, a lower bound on the gap is

```text
(1 - u) g0 + u g1 - A T² u (1 - u) / 2
```

Each corner's rotational acceleration is at most `R |ω|²` for bounding radius R. Sum these bounds for A. Floor gravity curves the vertical path above its chord. The bound holds for every corner pair, so it remains valid when the supporting feature changes. Advance to the first zero of the bound, recompute the separating axis and repeat until the gap is at most 1e-10 m or the interval is clear. After 32 refinements, advance by the safe portion and restart the search.

### Launch and result

Initial orientations come from normalized four-dimensional Gaussian samples. A single die starts at 45 to 75 mm. Groups start near 60 mm in separated lanes with randomized velocities aimed inward to encourage collisions. Spins are sampled independently. No outcome is assigned.

The result observer requires 0.2 simulated seconds of support, vertical extent within 1% of a flat die, speed below 1 mm/s and spin below 0.05 rad/s. Support can come from proximity to the floor or an upward normal impulse from another die. It reads the face with the largest world +Y normal component. A new impact can invalidate a result. The observer never sleeps the body, aligns it or changes velocities.

## Validation

Run `ctest` as above, or use these additional checks from the project directory.

```powershell
.\cmake-build-local-release\physics_tests.exe --stress
.\cmake-build-local-release\interaction_tests.exe --stress
.\cmake-build-local-release\dice_sim.exe --smoke-test
```

The regular suite checks analytic free fall, linear and angular momentum in flight, quaternion rotation and normalization, bounce speed and timing, elastic corner energy and angular momentum about the contact, diagonal sliding friction, simultaneous wall and floor impacts, five seconds at rest, face mapping, leaning detection, convergence and 32 seeded throws at each of six rates. The stress option raises that to 1000 per rate and checks containment throughout. The graphics smoke test needs a working desktop OpenGL driver. It exercises controls and checks the depth buffer in a hidden window.

The replay suite checks energy in flight, exact state reconstruction across impacts and the first settled tick, history reuse and fresh launches at 500, 1777, 2000, 4000, 10000 and 20000 Hz. The batch test compares CSV hashes with one and four workers. The graphics smoke test also covers frequency controls, the frame budget, seeking, impact navigation, paths, follow mode and graph rendering.

The interaction suite tests rotated face clipping, edge contacts, restitution, momentum and spin transfer, simultaneous three-body impacts and a three-die stack. Sweep tests include two dice approaching at 60 m/s relative speed with disjoint endpoints, grazing hits and misses, a rotating edge striking the floor or another die, and six elastic wall bounces in one step. The fast face impact is checked against analytic timing at 500, 1000, 2000 and 4000 Hz.

The stack regression checks a pair of slightly tilted, overlapping faces at 20000 Hz for 5000 steps. To replay the original eight-die example, use `--dice 8 --hz 20000 --seed 3079983539 --radius-mm 0`. On the GCC 14.2 Release build, die 8 rests on die 7 and the group settles at 0.6669 s. With the default rounding the same seed settles at 0.69665 s.

The rounded suite checks volume and inertia, face, edge and corner contacts, high-speed grazing hits and misses, elastic energy, torque, stack stability and convergence. For a 20 ms tip at the default radius, the angular errors against an 80000 Hz reference were 0.004325, 0.001060, 0.000190 and 0.000082 radians at 500, 2000, 10000 and 20000 Hz respectively.

All 700 group launches in the Release stress run registered die-to-die impulses, stayed inside the tray, kept pair overlap below 1 micrometre at step boundaries and stayed within the sweep budget. Of 100 eight-die throws at 2000 Hz and normal launch speed, 88 rounded groups and 90 sharp groups settled flat within two simulated seconds. At 500 Hz and 10x launch speed, 91 rounded groups and 95 sharp groups settled within that time. A tilted die or a longer roll leaves the group unresolved at the cutoff.

### Rolling energy regression

Run `dice_sim.exe --dice 8 --hz 20000 --speed 2.7 --seed 2885315842 --corner-mpa 0` and select die 3. In the point-contact Release replay its mechanical energy varied by 6.20e-11 J peak to peak from 0.5 to 30 s. The original solver gained approximately 2.42e-5 J in that interval.

`replay_tests` also isolates the original 10 s state and tracks peak absolute energy error for five seconds. This keeps the starting conditions identical across rates, even if early collisions change. At 5000, 10000 and 20000 Hz the errors were 1.09e-10, 2.72e-11 and 6.79e-12 J. The test checks continued support, slip, convergence, frictionless motion and lift-off.

With the 10 MPa patch, the same isolated state lost 0.2072 mJ during the first second. The energy decreased at every step. Absolute errors against an 80000 Hz reference were 7.25e-9, 1.77e-9 and 4.26e-10 J at 5000, 10000 and 20000 Hz. The rounded suite also checks the analytic torque on a vertical body diagonal, both directions, near-zero spin, different loads and stiffnesses, and neighboring contacts.

The nine timeout seeds from [the saved eight-die experiment](docs/throws-2885315038.csv) still timed out in point mode. At 10 MPa, seven settled by the same ten-second cutoff, including seed 2885315842 at 3.99575 s. The two remaining throws, 2885322983 and 2885317951, settled at 11.87530 and 13.06000 s when continued. These selected cases are useful for regression checks. They do not measure an overall timeout rate or establish a real material stiffness.

### Three-die reference run

The local export `docs/throws-3969314573.csv` covers 10,000 consecutive seeds starting at 3969314573. It is intentionally ignored by Git. To reproduce it from a clean checkout, run this from the project root using a fresh output filename.

```powershell
.\cmake-build-local-release\dice_batch.exe --rolls 10000 --dice 3 --hz 20000 --speed 3 --radius-mm 1.5 --corner-mpa 10 --seed 3969314573 --csv throws-check.csv
.\cmake-build-local-release\dice_sim.exe --stats-csv throws-check.csv
```

The saved run had **9,960 complete, 37 tilted and 3 timed out**. Among complete throws the mean sum was 10.4503 and the mean settlement time was 0.83697 s. Counts for faces 1 through 6 were 5027, 5031, 5017, 4978, 4929 and 4898. These results exclude incomplete throws and do not establish fairness.

An independent Release batch with ten workers matched all 10,000 statuses, faces and sums. Comparing CSV fields showed small differences in 23 rows. Peak normal impulses differed by at most 9.37e-16 N s. Settlement took 15 fewer ticks for seed 3969316918 and 26 fewer for 3969319047 (0.75 and 1.30 ms). The cause is unconfirmed. Compare outcomes and numerical errors separately when checking a different build. The same-build worker-count test still requires byte-identical exports.

All three timeouts still had a spinning die under load at ten seconds. The Release replay produced the following results when continued beyond the batch cutoff. In Stats, select **Timeout**, browse with the arrow keys, press **B** and then **P** at the cutoff. The later results do not change the saved statistics.

| Seed | Die | Spin at 10 s (rad/s) | Group settled (s) | Final sum |
| ---: | ---: | ---: | ---: | ---: |
| 3969317463 | 2 | 201.3 | 11.32435 | 8 |
| 3969321334 | 1 | 172.8 | 10.70665 | 7 |
| 3969322312 | 3 | 222.3 | 25.79835 | 15 |

### Performance checks

The solver uses the floor's fixed +Y normal to compute the normal speed and the two components of slip separately. Floor, wall and pair contacts share the same normal load and Coulomb friction updates. A regression test rotates face and corner impacts onto a wall and checks the resulting impulse, velocity and spin. Each tick computes inertia once. Continuous collision detection passes its predicted tray gaps to contact resolution, which refreshes them after shortened steps or position corrections. When all gaps exceed the contact tolerance, the solver has no constraints to process.

To compare builds, run the same seeds and settings in Release, repeat the timing and compare the CSV hashes using `Get-FileHash`. Use a fresh filename for each export. Throughput excludes CSV writing.

```powershell
.\cmake-build-local-release\dice_batch.exe --rolls 768 --dice 1 --threads 12 --hz 20000 --speed 6.3 --seed 3557216457 --csv timing.csv
```

Historical results before the rolling contact change show median throws per second over three runs on the Ryzen 5 5600, GCC 14.2 Release, using the settings above with the listed dice and throw counts. All 1,056 rows matched byte for byte between the original and optimized builds.

| Dice | Throws | Before | After | Speedup |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 768 | 452.56 | 673.30 | 1.49x |
| 4 | 192 | 77.29 | 124.30 | 1.61x |
| 8 | 96 | 6.78 | 12.19 | 1.80x |

These are workload-specific measurements. The eight-die set includes two tilted throws that reach the full ten-second cutoff. Seed `3557216493` alone registers die-to-die contact on 189,899 of 200,000 steps. A single slow trial can keep the batch running after the other workers finish.

### Single-die convergence

The table below is the original sharp-cube baseline measured on the Windows Release build with GCC 14.2. The convergence check compares orientation after 20 ms of tipping about a supported edge against an 80000 Hz numerical reference. This tests the contact integration before the next impact. The last column covers 1000 throws per rate with seed 5600.

| Hz | Absolute tipping error (rad) | Longest time to result (s) |
| ---: | ---: | ---: |
| 500 | 0.004814 | 0.970 |
| 1000 | 0.002390 | 0.959 |
| 2000 | 0.001179 | 5.321 |
| 4000 | 0.000574 | 6.9085 |
| 10000 | 0.000212 | 12.604 |
| 20000 | 0.000091 | 22.4784 |

At each of 10000 and 20000 Hz, 999 of 1000 throws settled within ten seconds. The same wall-braced throw needed longer at both rates and settled on face 2 within the 30-second interactive limit. All 4000 lower-rate trials settled within ten seconds. Smaller steps reduced the tipping error in this test, but very slow motion at a wall remains sensitive to numerical contact drift. Individual outcomes are sensitive to timestep and floating-point details. These checks do not establish statistical fairness or real-world calibration.

## Limits and next steps

- The collision planes extend indefinitely upward. The visible 12 mm rim marks their base. A high throw can rebound above it. The shadow is a rendering approximation.
- A common radius, rigid geometry, a shared friction coefficient for sticking and sliding, and the low-speed restitution cutoff approximate real contacts. The patch estimates torsion only during isolated sticking on a rounded floor corner. Impacts, sliding, walls, edges and die-to-die contacts still use point impulses. There is no elastic deformation of the geometry, rolling hysteresis or air resistance.
- Sweeps start outside the 2 micrometre contact tolerance. Already touching shapes use the contact solver, with extra subdivisions for fast motion when the sweep bound allows renewed contact. Very short separations and recontacts inside that tolerance can merge. After 64 substeps, the engine integrates any remaining time discretely and sets `StepReport::sweepLimitReached`. This fallback can miss impacts at extreme speeds.
- Geometric projection can perturb potential energy, and finite iterations or contact order can affect simultaneous impacts. Use 2000 Hz or higher for normal throws.
- The current limit is eight identical cubes sharing one material model. Pair checks scale quadratically. Tall stacks and dense contact networks can reach the iteration limit, especially in Debug.

### Solver Inspector

**Single throw.** Press **Space** to throw. The tray footer shows **I Inspect** and **X Max**. Press **X** or click the displayed maximum to inspect the most iterations used by one solver call in this recording. To inspect a particular impact, use **J** or **K** to jump to it and press **I**. A tick in free flight can have no passes. Inspection holds playback and **Esc** restores the previous running or paused state.

**Stats.** Press **M** and use the **Solver Inspector** controls along the bottom.

- **I Batch Max** opens the highest pass count for any single solver call among finished throws, including tilted throws and timeouts. Ties use the first seed in launch order, then the earliest tick and call. The selection stays fixed while workers finish other throws.
- **R Recording Max** opens the highest count across the whole recorded timeline, including ticks after the playback cursor. Sustained contacts count even without a marked impact.
- **T Tick** inspects the exact playback tick. For a particular collision, pause at its marker with **J** or **K**, then press **M** and **T**. Free flight can have no solver passes.

![Convergence checks on pass 480 for seed 3719865978 at tick 6801, with contact 22 selected](docs/solver-inspector.png)

The inspector selects the longest call, its final pass and the contact with the largest correction on that pass. **Up / Down** switch calls, **[ / ]** switch contacts, and **Left / Right** step through passes without advancing time. Click the graph to choose a pass or press **Home / End** for the first or last pass. Changing passes keeps the same contact selected. Press **W Worst** to jump to the largest correction on the displayed pass. **Esc** returns to the screen that opened the inspector. **B Replay to Tick** plays the throw from launch and pauses at the selected tick. Replaying a batch throw replaces the tray recording and restores the batch settings.

The close-up shows the selected contact at the solve pose. Gold indicates the normal toward the first body, blue the friction cone and red the accumulated impulse on that body. Arrow length uses the largest normal impulse for that contact across the call as one die edge. Impulses are in mN·s. Friction usage is the shear magnitude divided by the Coulomb limit, shown as zero when unloaded. Speeds are sampled after each full pass. Normal speed error is actual minus target, which can be positive for separating bodies.

The graph shows the largest impulse correction divided by mass in mint and the selected contact's correction in blue. The logarithmic scale has a floor of 1e-11 m/s. The gold line marks the stopping threshold of 1e-9 m/s. Tray-only solves allow 64 passes and coupled solves allow 480. The stop reason applies to the whole call. The count at or above tolerance applies to the displayed pass.

**D Checks** compares the selected contact with the maximum for each diagnostic. This view opens automatically when the inspected call ran out of passes. Click a row to select the contact responsible for a nonzero maximum. Ties use the first contact in solver order. **D Contact** returns to the impulse and speed details.

| Check | Interpretation |
| --- | --- |
| Correction (m/s) | Magnitude of the normal and shear impulse changes combined, divided by die mass. Only this row controls stopping. |
| Closing (m/s) | Positive shortfall of normal speed below its target, including any restitution target. Unloaded separation is allowed. |
| Complementarity (J) | Normal impulse times the absolute normal speed error. This catches a loaded contact separating faster than its target. |
| Cone excess (N s) | Amount by which shear magnitude exceeds friction coefficient times normal impulse. Tiny positive values can come from rounding. |
| Friction error (m/s) | Magnitude of the change from one more projected shear update at the end-of-pass slip and fixed normal load, divided by mass. This check uses a copy. Sliding can satisfy the friction law even at 100% usage. |

Kinetic change includes translation and spin of all dice, in joules. The two values cover the selected pass and the interval from call entry through that pass. A positive pass can undo an earlier correction. Use the cumulative value to check whether the solve has added energy. Free flight, position projection and the split rolling model are outside this calculation.

Normal runs retain only a maximum and tick per throw. New CSVs store `max_iterations` and `max_iterations_tick`. Earlier exports still load and offer failure replay, but their original batch maximum is unavailable. Inspection rebuilds a selected batch seed up to its saved tick, or uses the existing recording. It seeks a scratch trial to the preceding tick and traces just one step. A different build can give a different maximum at the saved tick.

Try `--seed 309141831 --dice 8 --hz 20000 --speed 1 --radius-mm 1.5 --corner-mpa 10`. On the Windows GCC Release build, tick 3682 (0.18410 s) has one D2/D1 contact. The impact solve converges in 16 passes with a normal impulse of 1.215354 mN·s. A separate one-pass solve applies zero impulse as the dice separate.

For a capped solve, run `dice_sim.exe --seed 3719865978 --dice 8 --hz 10000 --speed 3.2 --radius-mm 1.5 --corner-mpa 10` and press **X** after the throw settles. On Windows GCC at tick 6801, eight of 31 contacts still meet or exceed the threshold after 480 passes. C22 (D6 against the tray) has the largest correction at 3.215e-8 m/s. C3 has the largest closing error at 6.831e-8 m/s. The solve loses 5.528e-8 J overall.

### Later milestones

- **Material calibration** follows the inspector. Measure edge radius, bounce heights, slide distances and spin decay on a real die and tray. Use these measurements to fit the contact parameters and assess whether rolling resistance is needed.
- After that, introduce a full body-frame inertia tensor. For version-independent archives, serialize the exact initial states and model parameters together with build metadata and the solver version.
