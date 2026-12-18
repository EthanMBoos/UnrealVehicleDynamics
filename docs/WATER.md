# Water and seakeeping reference

The Otter demonstration defaults to a flat water reference and a calm-water
maneuvering model. Optional [Gerstner coupling](#minimal-gerstner-coupling-current)
uses Unreal's generated waves to set local heave, roll and pitch restoring
references in the core-owned solver. The following sections discuss two broader
approaches to water effects:

1. Unreal Water, pontoon buoyancy, and Chaos for a visual/game-physics boat.
2. A project-owned 6x6 solver for engineering seakeeping calculations.

They answer different questions and use separate state owners.

## Unreal water and buoyancy

The stock Unreal path uses one displacement boat in a gentle regular deep-water
wave. Unreal Water supplies the rendered surface and CPU height query, pontoon
buoyancy supplies forces, and one Chaos body advances all six motion axes and
handles contact.

For wave height `H` and period `T`, the initial regular-wave setup is:

```text
amplitude  = H / 2
wavelength = 9.8 T^2 / (2 pi)
phase      = 0
```

```text
wave settings
  -> Unreal Water Waves Asset
       -> rendered water
       -> CPU height queries
            -> buoyancy pontoons
                 -> Chaos body
```

Use the boat's mass, center of mass, and inertia. Pontoon volume and placement
set flat-water draft and upright balance. Empirical damping requires a saved
decay test; foam, reflections, and normal-map ripples remain visual settings.

The first checks are mechanical:

- surface markers remain on the rendered wave through crest and trough;
- height, period, and direction changes affect render and query together;
- pause, reset, and replay reproduce the same sampled height;
- flat-water displacement and draft match the configured hull;
- heave and roll decay are repeatable; and
- a low-speed dock collision remains stable.

Unreal's asynchronous buoyancy can reuse one rendered wave time across several
physics steps. Compare at several render and physics rates. If the samples
separate from the render, evaluate the asset's wave list once per physics step
and feed those heights to the pontoons.

The stock components are documented in Unreal's
[Water Waves Asset](https://dev.epicgames.com/documentation/en-us/unreal-engine/simulating-waves-using-the-water-waves-asset-in-unreal-engine?application_version=5.6)
and
[Buoyancy Component](https://dev.epicgames.com/documentation/en-us/unreal-engine/water-buoyancy-component-in-unreal-engine?application_version=5.6)
guides. [asv_wave_sim](https://github.com/srmainwaring/asv_wave_sim/tree/ca8629df4e191235753dfae92ef725d30b923364)
shows wave queries and hull clipping.

Pontoon buoyancy does not calculate added mass, radiation, diffraction, or a
measured hull response. Those terms require a separate solver.

## Linear seakeeping model

The initial engineering case is one stationary displacement hull, zero current,
zero forward speed, small motion, and a first-order regular wave. Propulsion,
contact, planing, and nonlinear hydrostatics are excluded.

Let `xi = [x,y,z,roll,pitch,yaw]` use fixed equilibrium-frame axes:

```text
(M_RB + A_inf) xi_ddot
  + integral_0^t K_r(t-tau) xi_dot(tau) dtau
  + K_hs xi
  = tau_exc(t) + tau_external(t)
```

`A_inf` is infinite-frequency added mass, `K_r` is the radiation-memory
kernel, `K_hs` is hydrostatic stiffness, and `tau_exc` is wave excitation. The
base model has no nonlinear Coriolis or viscous term.

A first validation case uses one frequency and heading present in the
hydrodynamic data. The time-domain motion amplitude and phase are compared with
the corresponding frequency-domain solution:

```text
[-omega^2 (M_RB + A(omega)) + i omega B(omega) + K_hs] xi_hat
  = F_exc(omega,beta) a_hat
```

This case exposes frame, unit, sign, coupling, integration, and sample-time
errors before irregular waves are introduced.

## State ownership

Chaos supports one translational mass and one rotational inertia about principal
axes. It cannot apply a general marine 6x6 mass matrix with different surge,
sway, and heave mass or translation/rotation coupling.

The seakeeping solver therefore advances the double-precision 6x6 state. Unreal
renders its committed pose through a kinematic actor. Contact is disabled
because a Chaos impulse would use a different inverse mass. Dynamic contact
would require the marine inverse mass inside the contact solve.

## Hydrodynamic data

The runtime convention is SI with NED position and FRD body axes. Generalized
forces use `[X,Y,Z,K,M,N]` for surge, sway, heave, roll, pitch, and yaw.

Capytaine, WAMIT, and WEC-Sim commonly use X forward, Y port, Z up. Convert that
data once during import:

```text
Q = diag(+1,-1,-1, +1,-1,-1)

nu_core   = Q nu_bem
tau_core  = Q tau_bem
A_core    = Q A_bem Q^T
B_core    = Q B_bem Q^T
K_core    = Q K_bem Q^T
Fexc_core = Q Fexc_bem
```

The imported artifact records:

- source mesh, scale, origin, axes, and solver version;
- displaced volume, waterline, density, gravity, and depth;
- frequencies, headings, and phasor convention;
- `A(omega)`, `B(omega)`, `A_inf`, `K_hs`, and excitation force; and
- mesh and coefficient checks.

Check mesh refinement, displacement, hydrostatics, matrix symmetry,
nonnegative radiation damping, positive `M_RB + A_inf`, free modes, frequency
coverage, impulse-response decay, and irregular-frequency spikes. A change of
reference point requires the full matrix transform.

[Capytaine](https://capytaine.org/) can generate a fixed coefficient set.
[WEC-Sim](https://wec-sim.github.io/WEC-Sim/main/theory/theory.html) and
[HydroChrono](https://github.com/Project-SEA-Stack/HydroChrono/tree/0648a2f880ae4237760b745b2f9ff4696559b76b)
provide independent formulations and comparison cases.

## Radiation memory

Using the WEC-Sim Cummins convention:

```text
K_r(t) = 2/pi integral_0^inf B(omega) cos(omega t) domega
F_rad  = -A_inf xi_ddot - integral K_r(t-tau) xi_dot(tau) dtau
```

For `exp(i omega t)`:

```text
Khat_r(i omega) = B(omega) + i omega [A(omega) - A_inf]
```

A direct finite-history convolution is the reference implementation. A fitted
state-space form can replace it after comparison:

```text
z_dot      = A_r z + B_r xi_dot
tau_memory = -(C_r z + D_r xi_dot)
```

Record frequency range, windowing, extrapolation, fit error, and state order.
The fitted poles must be stable. Frequency-grid and time-history energy checks
support, but do not prove, passivity. Checkpoints include the radiation state;
zero state represents a vessel that was motionless before the run.

## Wave representation

`core/include/uvd/waves.hpp` defines the realized component representation.
`core/src/waves.cpp::wave_height_up_m()` evaluates raw upward-positive elevation
in meters at a North/East position and time in seconds. The opt-in Gerstner
coupling below uses it for Otter physics. The legacy independent sine mode
remains available and unchanged.

An opt-in Unreal diagnostic now compares this evaluator with CPU water queries;
it does not feed the boat model or change the rendered waves.

### Minimal Gerstner coupling (current)

```powershell
python run.py otter-open-loop --gerstner-wave-physics
```

The same flag works with the `otter` ArduRover profile. It enables the existing
visual waves and one-second diagnostics automatically. Calm water remains the
default; `--wave-physics` retains its separate 0.10 m, 3 s sine disturbance.
The two physics flags are mutually exclusive. The direct Unreal flag is
`-UvdGerstnerWavePhysics`.

At `BeginPlay`, `ConfigureGerstnerWaves()` copies the actual eight zero-steepness
components through `ReadUvdGerstnerWaves`, shared with the CPU diagnostics. It
queries the mean ocean plane once and converts world Z into upward meters
relative to the configured run origin. That immutable vector, mean datum and
model-derived four-point footprint are ready before async ticking is enabled.
Live Unreal water queries remain on the game thread. Short mutex locks protect
shared diagnostic wave snapshots and measured clock offsets; wave evaluation
runs outside those locks. Changing the wave source/datum requires restarting
the run.

Each fixed physics step uses the current committed Chaos position and heading
to form the yaw-aligned footprint. Unreal tile offsets map to wave NE by
`(-Y,X)*0.01`; yaw is `atan2(forward_world_X,-forward_world_Y)`. The existing
four-point sampler evaluates the raw field at async `SimTime`, epoch zero and
fixed offset zero. Its fitted center plus the captured mean elevation becomes
`OtterEnvironment.local_water_plane`. The same plane is held throughout that
RK4 step. This is a 120 Hz, zero-order-held input, not stage-aware wave sampling.

Only the restoring displacement reference changes when a plane is present:

```text
water_pitch = atan(longitudinal_slope)
water_roll  = atan2(-lateral_slope, hypot(1, longitudinal_slope))
heave_error = boat_down + center_height_up - payload_heave_offset
roll_error  = boat_roll  - payload_roll_offset  - water_roll
pitch_error = boat_pitch - payload_pitch_offset - water_pitch
```

These ZYX angles align the downward normal with
`(longitudinal_slope,lateral_slope,1)` in the heading frame. Thus bow-up water
requests positive pitch and starboard-up water requests negative roll. Existing
hydrostatic stiffness, draft, payload treatment, damping, propulsion and the
RK4 algorithm remain intact. An absent plane follows the original scalar path
without extra displacement arithmetic; nonfinite supplied planes are rejected.
This activates Step 2C's existing optional fields, rather than adding another
environment representation. The storage-only behavior described in the
historical Step 2C section below is superseded for present planes.

The first implementation deliberately uses async time, without the more
elaborate future synchronization policy discussed below. `UVD Gerstner coupling`
logs water time minus physics wave time and the fitted raw center difference
at the same committed pose with those two clocks. Pausing stops the boat while
water keeps moving; resume uses current async time, so the forcing can jump in
phase. There is no hidden phase reset, tracking clock or renderer override.

Raw heights receive no attenuation. The diagnostic still reports Unreal's
attenuated CPU surface separately, so a nonzero difference from the rendered
water is expected (the test ocean previously reported attenuation 0.946586251).
Mean water level is kept separate from that displacement. The demo assumes a
fixed local Cesium frame, one ocean, no origin rebasing and a route away from
Unreal tile seams; shore masks, material blending and changing water depth are
outside this mode. It is a visible-response spring/restoring approximation,
not a validated hydrodynamic or capsizing model. Runtime clock/surface issues
should drive any further synchronization or surface-handling work.

#### Nominal-load pontoon visual calibration

The generic pontoon visual is calibrated for the existing 80 kg example, not
measured Otter hull geometry. `ConfigureVisual()` adds `5.990165 cm` below the
old cube, moving its center down by half that amount. Length, width, lateral
stations, top elevation and deck geometry stay fixed. It does not provide
mesh-derived buoyancy or change mass, initial state, hydrostatics, waves,
sampling, integration or alignment. Other payloads/hull shapes are unvalidated.

At the existing loaded equilibrium (body down `0.03771260857 m`, pitch
`-1.490632359 degrees`, mean world water Z zero), development automation read
the actual engine cube half-extents `(50,50,50) cm` and measured both pontoons:

| Quantity | Legacy visual | Calibrated visual |
| --- | ---: | ---: |
| Height | 0.19512195122 m | 0.25502360122 m |
| Relative Unreal Z center | 0 m | -0.029950825 m |
| Body-local upward top | 0.09756097561 m | 0.09756097561 m |
| World midships keel depth | 0.13524056991 m | 0.19512194868 m |
| World midships freeboard | 0.05981535037 m | 0.05981535037 m |

The top is preserved by construction; this correction does not add freeboard
or promise to prevent wave crests covering the hull. Water material refraction
still distorts the submerged outline. Rectangular visual cubes do not reproduce
the model's block/waterplane coefficients or establish physical displacement
geometry. Use measured hull sections and a verified keel-to-body-origin datum
before claiming physical hull accuracy.

To restore the original visual for a run, add the direct Unreal argument
`-UvdLegacyPontoonVisual`. Setting the extra depth to zero in `ConfigureVisual()`
also reverts it. Neither choice changes the physics mode or clocks.

After building with `-NoHotReloadFromIDE`, the native development test
`Uvd.Visuals.OtterPontoonBounds` verifies actual mesh bounds, keel depth,
preserved top/length/width/lateral/deck values, and disabled visual collision.
Optional viewport captures use a fixed world-level camera confined to the
test process. For comparable static images, copy the existing initial state
and use zero shaft demand in the validation run; existing example files stay
unchanged:

```powershell
$visualDir = "$PWD/runs/pontoon-visual-check" # use a fresh directory
New-Item -ItemType Directory -Path $visualDir | Out-Null
$visualRun = Get-Content examples/otter-run.json -Raw | ConvertFrom-Json
$visualRun.plant.parameters = (Resolve-Path examples/boats/fossen_otter.json).Path
$visualRun.command.left_propeller_speed_radps = 0
$visualRun.command.right_propeller_speed_radps = 0
$visualRun | ConvertTo-Json -Depth 10 | Set-Content "$visualDir/run.json" -Encoding utf8
& 'C:/Program Files/Epic Games/UE_5.8/Engine/Binaries/Win64/UnrealEditor.exe' `
  "$PWD/unreal/UnrealVehicleDynamics.uproject" /Game/Tests/OtterWater `
  -game -nosound -unattended -UvdOpenLoop -UvdFixedDt=0.008333333333333333 `
  "-UvdRun=$visualDir/run.json" "-UvdTruth=$visualDir/truth.csv" `
  -windowed -ResX=1280 -ResY=720 `
  '-ExecCmds=Automation RunTests Uvd.Visuals.OtterPontoonBounds' `
  "-UvdVisualCaptureFolder=$visualDir/calibrated" `
  '-TestExit=Automation Test Queue Empty'
# Repeat in a fresh process with -UvdLegacyPontoonVisual and a new capture folder.
```

The bounds test is separate from CTest and requires Unreal. A capture request
requires a rendered viewport. It uses the loaded initial transform to evaluate
the actual component bounds; the static trial also holds that rendered pose.
The fixed camera is not installed in ordinary runs. Front and side PNGs and
full before/after trial commands/logs are saved under
`runs/otter-pontoon-visual-20261203-verified/`.

Verification on December 3, 2026: CMake and Unreal Development Editor builds
with `-NoHotReloadFromIDE` succeeded, and CTest passed 3/3. Both native bounds
tests passed, including unchanged deck and horizontal geometry. The 30-second
static calm trials used zero shaft demand in their generated run files, with
the original initial state and physics parameters unchanged; all 601 truth
records matched exactly between legacy and calibrated visuals. The normal
75 rad/s calm/sine regressions each matched 161 saved records in four cases;
unaligned Gerstner matched all 601 prior records. The aligned rendered run
produced 601 finite records, steady clock residual `-0.01347` to `+0.02082 s`,
raw-point RMS `0.003772 m`, and full point-versus-plane RMS `0.10381 m`.

Separate live aligned runs have different game-thread clock observations, so
their trajectories are not expected to match bitwise. A controlled 120 Hz
clock-input regression linked the pre-change and current core libraries and
fed both the same aligned CSV clock trace, resampled piecewise linearly. All
601 output records matched exactly over 3600 steps. This checks input-identical
physics; it is not an exact replay of the native trajectory. The physics
callback text and model/wave/integrator/alignment/initial-condition source
hashes were also unchanged. Evidence: `aligned-replay-report.json`,
`unchanged-physics.json`, `measurements.json`, and `regressions/report.json`
in the trial directory. The ad hoc comparison harnesses remain in ignored
`build/`; native bounds/capture automation and the main regression entrypoint
are repository sources.

The captured front/side calm views were inspected: above-water tops and deck
framing are preserved, while the submerged mesh extends deeper. Animated water
reflections/refraction differ between captures, so these are qualitative
geometry observations, not pixel-identity checks or GPU Gerstner crest-height
validation. Heave/roll/pitch ranges in the aligned trial were respectively
`[-0.45368,+0.38244] m`, `[-26.753,+22.345] degrees`, and
`[-13.613,+12.044] degrees`; these are finite-motion observations, not physical
response validation. Existing Cesium startup metadata and Eigen alignment
warnings persist.

#### Opt-in measured wave-time alignment

```powershell
python run.py otter-open-loop --gerstner-wave-physics --align-wave-time --water-surface-diagnostics
# Uncorrected comparison: omit --align-wave-time.
```

`--align-wave-time` requires Gerstner physics. Direct Unreal flag:
`-UvdAlignWaveTime`. CSV logging is optional: alignment also runs without it.
The original async `SimTime` remains unchanged for the plant, controller
exchange and legacy sine. Only the time supplied to the Gerstner evaluator
changes. Wave amplitudes, four-point sampling/fitting, datum, attenuation,
hydrostatic stiffness/damping, geometry and RK4 remain unchanged.

The existing 10 Hz game-thread callback measures
`water_reference_time - latest_solver_original_time`. It publishes that scalar
under the existing snapshot mutex; it ignores paused or repeated-step samples.
The async callback copies the scalar under the same mutex, releases the lock,
then advances its privately owned `WaveTimeAlignment` state. No water UObject
is accessed on the physics thread. This is a measured approximation that
includes snapshot age, not an exact simultaneous epoch calibration.

After initializing at original time, each active fixed step computes:

```text
nominal = previous_corrected_time + dt
target  = original_async_time + measured_offset
corrected_time = nominal + clamp(target - nominal, -0.25*dt, +0.25*dt)
```

Corrected phase time therefore advances monotonically by 0.75 to 1.25 steps
per step. Startup catches up gradually rather than applying a phase jump. A
vessel pause makes no advance calls and publishes no new offset. Resume keeps
the prior phase and catches up within the same rate bound, even though global
async/water time advanced. A two-second pause can require about eight seconds
of active catch-up. No corrected-clock reset occurs on resume. Water-time
seeks, independent wave freezes and live source regeneration are not handled
as instantaneous resynchronization; restart the run for a new clock/source.

The CSV retains the exact used plane and adds original/corrected wave time,
residual clock difference, measured/applied offset and alignment flag. Its
existing `physics_time_s` means the actual wave-evaluation time; explicit
`original_physics_wave_time_s` and `corrected_physics_wave_time_s` remove any
ambiguity. `raw_original_error_m` and `raw_corrected_error_m` compare the same
Unreal raw CPU point at water time with C++ raw points at both clocks, at an
identical position. `uncorrected_full_error_m` is a same-pose counterfactual
using the original-time fitted plane; it is not another simulated trajectory.
The four-point clock term, point-versus-plane term, attenuation contribution
and datum remain separate and retain exact sum closure.

#### Reproduce the Gerstner validation from a checkout

Requirements: Python 3.10+, CMake 3.28+, a C++23 toolchain, Unreal Engine 5.8
with Water and CesiumForUnreal available, and a working desktop graphics device
for the two rendered processes. CMake downloads its pinned Eigen/JSON sources
on the first build. No ArduPilot container, private `.env`, Cesium token,
Matplotlib, historical `runs/`, or existing `build/` is needed.

From the repository root, with the editor/game closed:

```powershell
python validation/otter_waves.py --output runs/otter-wave-validation
```

This single entrypoint configures/builds CMake Debug, builds Unreal Development
Editor with `-NoHotReloadFromIDE`, checks unnumbered module manifests, runs
CTest (including the C++ wave tests), and launches six fresh game processes.
The four calm/sine cases run for eight seconds with diagnostics off/on; the
unaligned/aligned Gerstner cases each run for 30 seconds at 1280x720. The
output directory must be new, so results cannot silently mix with a prior run.

The existing launcher engine discovery is reused. For another installation:

```powershell
python validation/otter_waves.py --editor 'D:/UE_5.8/Engine/Binaries/Win64/UnrealEditor.exe' --output runs/otter-wave-validation-custom
# After a verified build, rerun experiments and CTest without rebuilding:
python validation/otter_waves.py --skip-build --output runs/otter-wave-validation-repeat
```

`examples/otter-wave-validation.json` fixes the initial position/heading,
commands, timestep, duration, current and datum. It references the existing
Otter parameter file. Each case saves an effective `run.json` with a relative
`parameters.json`, the copied parameters, actual `command.json`, eight generated
components in `waves.json`, `game.log`, `stdout.log`, `truth.csv`, and
`result.json`. Gerstner cases also save `water-surface.csv`; baseline cases
save the fixture used as `baseline.csv`. The output root records build/test
commands and logs, engine/Python/revision information, source hashes, baseline
provenance and a compact `report.json`. These outputs can be inspected after
copying the output directory without accessing an old run. The child process
environment explicitly removes the Cesium token and uses the ellipsoid.

The three numeric baseline CSVs in `validation/reference/otter_waves/` total
about 203 KiB: calm and sine each contain 161 records, and unaligned Gerstner
contains 601. They were captured with UE 5.8/Win64/MSVC 14.44 and the fixed
configuration, and confirmed by the preceding exact trajectory regressions.
`baseline.json` records configuration/parameter and normalized-record hashes,
the eight components, and compact historical rendered metrics. CSV hashes
ignore platform line endings; configuration hashes ignore JSON formatting.
The entrypoint never regenerates or updates these fixtures.

Default regression mode compares every recorded value exactly at the CSV's
saved precision. For another compiler/platform, explicitly select numeric
comparison of every value:

```powershell
python validation/otter_waves.py --regression-mode tolerant --output runs/otter-wave-validation-portable
```

That mode uses absolute tolerance `1e-6` in each column's stated units and
relative tolerance `1e-8`, reports whether the result was also exact, and does
not silently fall back after an exact failure. Legacy diagnostics off/on must
still match each other exactly within the same execution environment.

Rendered timing and aligned trajectories are nondeterministic. Their report
includes comparisons to the historical metrics, not exact acceptance against
the old `0.00490 m` raw or `0.08616 m` full RMS. Checks require finite complete
truth records, sufficient valid CPU samples, raw equation residual below
`1e-5 m`, exact solver-plane replay within `1e-10 m`, bounded phase advance,
steady aligned clock RMS at most `0.05 s`, and no worsening of the same-pose
raw point comparison beyond `1e-5 m`. These are diagnostic regression limits,
not physical-accuracy limits. Full height RMS uses plant time 0–30 seconds;
clock/raw statistics use 5–30 seconds. Rows outside those windows are counted
but excluded. Clock, footprint curvature, attenuation, datum and replay terms
remain separate. No GPU waterline or physical roll/pitch validation follows.

Checkout verification on December 2, 2026 ran the full documented command in
an isolated Git worktree with all required sources tracked and a clean source
status. CMake and Unreal builds passed, module manifests were unnumbered, and
CTest passed 3/3. All four legacy cases matched their 161-record fixtures
exactly; unaligned Gerstner matched its 601-record fixture exactly. Aligned
Gerstner also produced 601 finite truth records and passed all diagnostic
limits. The cold-start check waits for engine initialization, since component
`BeginPlay` can finish before the first physics tick is possible.

| Reproduced measurement | Unaligned | Aligned |
| --- | ---: | ---: |
| Valid surface samples, 0–30 s | 302 | 303 |
| Clock residual range, 5–30 s | +0.59655 to +0.62134 s | -0.01950 to +0.02023 s |
| Raw point RMS, 5–30 s | 0.32823 m | 0.003915 m |
| Full surface RMS, 0–30 s | 0.26575 m | 0.09543 m |
| Heave up range, 0–30 s | -0.44625 to +0.37347 m | -0.43903 to +0.38421 m |
| Roll range, 0–30 s | -23.302 to +23.230 degrees | -26.911 to +22.577 degrees |
| Pitch range, 0–30 s | -12.233 to +11.075 degrees | -12.811 to +11.978 degrees |

At identical aligned-trajectory positions, raw point RMS was `0.35500 m`
using original physics time and `0.003915 m` using corrected time. The larger
uncorrected clock lead explains why these CPU metrics differ from the older
rendered reference; it did not change the exact unaligned solver trajectory.
Runtime physics, wave generation, alignment and launcher source hashes were
unchanged during this reproduction work.

The output was copied out of the worktree and all six case configurations,
parameters, waves, baselines, truth records and surface summaries were checked
again using only the copied output data. Evidence is in
`runs/otter-wave-repro-20261202/report.json` and
`checkout-verification.json`. Generated reports/logs stay ignored; the tracked
CSV fixtures and compact historical reference are the only saved numeric
inputs needed by the entrypoint. Verification used Win64/MSVC; another
compiler/platform must explicitly select and assess tolerant mode.

Alignment verification on December 1, 2026 used two fresh rendered 1280x720
processes, the same 30-second run configuration, initial NE `(5,-3) m`, yaw
`0.63 rad`, generated field, mean and raw-height policy. Only alignment differed.
Each run produced 301 valid surface samples and 601 finite 20 Hz truth records.
Steady statistics below use plant time 5–30 seconds to exclude clock catch-up;
the full-run statistics include startup.

| Measurement | Alignment off | Alignment on |
| --- | ---: | ---: |
| Steady water minus used wave time, s | +0.2267 to +0.2506 | -0.0243 to +0.0231 |
| Steady raw CPU point minus used-time C++ point, RMS m | 0.14860 | 0.00490 |
| Same raw point error, maximum absolute m | 0.36657 | 0.02601 |
| Full-run CPU point minus actual solver plane, RMS m | 0.13513 | 0.08616 |
| Same full error, maximum absolute m | 0.35883 | 0.23809 |
| Steady raw point-versus-four-point term, RMS m | 0.09162 | 0.09826 |
| Steady attenuation term, RMS m | 0.01176 | 0.01193 |
| Full-run heave up range, m | -0.4462 to +0.3735 | -0.4711 to +0.3884 |
| Full-run roll range, degrees | -23.302 to +23.230 | -21.186 to +24.284 |
| Full-run pitch range, degrees | -12.233 to +11.075 | -13.200 to +11.060 |

The two trajectories diverge as intended. For a strictly identical-position
comparison on the aligned trajectory, the steady raw CPU point discrepancy
is `0.16897 m RMS` using original time and `0.00490 m RMS` using corrected
time (97.1% reduction). This original-time evaluation is a counterfactual
query at the aligned poses, not a second dynamics run. Unreal's original clock
lead in that run was `0.2500–0.2749 s`, slightly different from the off run.
The aligned steady full point-versus-plane RMS is `0.09122 m`; its same-pose
original-time counterfactual is `0.15369 m`.

At the largest remaining full error (`-0.23809 m` at plant time `13.525 s`),
the four-point clock term is `-0.00302 m`, the spatial footprint term is
`-0.25912 m`, and attenuation contributes `+0.02405 m`. Datum and replay are
zero. This remaining difference is predominantly spatial, not synchronization
error. The aligned maximum same-clock raw CPU reconstruction residual is
`2.76e-6 m`; coordinate/datum conventions were not changed.

The public launcher command above was also exercised in a fresh game. During
an interactive pause, 184 logged intervals showed identical solver step and
corrected time while water advanced `183.985 s`. On resume, five plant steps
advanced plant time by `0.041667 s` and corrected phase by `0.052083 s`, while
original async time jumped `179.833 s`. All observed active intervals respected
the 0.75–1.25 phase-rate bound, and logged scalars remained finite. This proves
bounded continuation, not instant realignment after a long pause; catching up
from this pause takes many minutes. Evidence is in `pause-report.json` and
`pause-game.log` beside the paired reports.

Validation commands:

```powershell
cmake -S . -B build
cmake --build build --config Debug --parallel 4
ctest --test-dir build -C Debug --output-on-failure
& 'C:/Program Files/Epic Games/UE_5.8/Engine/Build/BatchFiles/Build.bat' `
  UnrealVehicleDynamicsEditor Win64 Development `
  "$PWD/unreal/UnrealVehicleDynamics.uproject" -WaitMutex -NoHotReloadFromIDE
python validation/otter_waves.py --skip-build --output runs/otter-wave-validation
```

CMake and Unreal builds succeeded, CTest passed 3/3 (including startup,
offset convergence, pause/resume, backwards source time, invalid-input and
launcher-flag tests). The four existing calm/sine runtime cases each matched
all 161 saved truth records exactly. Gerstner with alignment disabled matched
all 601 prior Gerstner truth records exactly. Force/integrator/parameter,
wave-generator and camera source hashes were unchanged; wave evaluation and
four-point sampling code were unchanged. The existing Eigen alignment warning
and Cesium startup enum error remain. No GPU height or visible crest/waterline
tracking validation is claimed.

Reports, CSVs, game logs and the comparison plot are in
`runs/otter-time-align-20261201/`; the reused regression harnesses live in
ignored `build/`. Those are historical local artifacts; the tracked entrypoint
and fixtures above replace that dependency for new checkouts. This correction
changes `waves.hpp`, `waves.cpp`,
`UvdVehicleComponent.cpp`, `UvdWaveDiagnostics.h/.cpp`, `run.py`,
`waves_test.cpp`, `dual_contract_test.py`, `water_surface_report.py` and this
document. It leaves the pre-existing working-tree changes intact.

CSV write-failure isolation (December 2, 2026): a failed row write closes and
disables only the writer, returns without flushing that closed handle, and
retains the 10 Hz timer when `--align-wave-time` is active. Without alignment,
the failed CSV has no remaining timer work, so the timer is cleared. The
snapshot-enable flag remains fixed after startup; no new cross-thread flag
mutation or physics calculation is introduced. The writer is not retried.

The development-only Unreal automation test
`Uvd.Waves.SurfaceCsvWriteFailure` replaces an existing CSV writer with an
`IFileHandle` whose first `Write` returns false. It calls the actual diagnostic
callback and checks exactly one failed write, handle destruction, no subsequent
flush, and timer retention only when alignment is enabled. In the aligned
case it then waits for the real timer to publish a later physics-step clock
measurement with no writer. No production fault-injection flag is added.
Run it in a fresh Development Editor game process (it intentionally closes
that process's diagnostic writer):

```powershell
& 'C:/Program Files/Epic Games/UE_5.8/Engine/Binaries/Win64/UnrealEditor.exe' `
  "$PWD/unreal/UnrealVehicleDynamics.uproject" /Game/Tests/OtterWater `
  -game -nullrhi -nosound -unattended -UvdOpenLoop -UvdGerstnerWavePhysics `
  -UvdAlignWaveTime -UvdFixedDt=0.008333333333333333 `
  "-UvdRun=$PWD/examples/otter-run.json" `
  "-UvdTruth=$PWD/runs/csv-failure-test/truth.csv" `
  "-UvdWaterSurfaceCsv=$PWD/runs/csv-failure-test/water-surface.csv" `
  '-ExecCmds=Automation RunTests Uvd.Waves.SurfaceCsvWriteFailure' `
  '-TestExit=Automation Test Queue Empty'
# Repeat without -UvdAlignWaveTime to check the diagnostics-only timer stop.
```

The native test is separate from the three core/launcher CTest tests and needs
Unreal. It simulates a row `Write` failure, not an actual disk-full event;
handling of `Flush` failures is unchanged. Logs and regression measurements
for this correction are saved in `runs/otter-csv-failure-20261202/`.

The CMake build and Unreal rebuild with `-NoHotReloadFromIDE` succeeded;
CTest passed 3/3, and both native failure cases passed with process exit 0.
All four calm/sine cases matched 161 saved truth records each. Unaligned
Gerstner matched all 601 prior truth records; aligned Gerstner produced 601
finite records and steady (5–30 s) raw-point RMS error `0.003856 m`, with
clock residual `-0.01425` to `+0.03084 s`. A separate 30-second alignment run
without any CSV argument produced 601 finite records and 25 steady one-second
clock samples, residual `-0.00970` to `+0.00880 s`. The paired runs' measured
clock leads differed, as expected for separate rendered processes; these are
regression checks, not a new synchronization algorithm comparison. Wave/force,
integrator, environment, parameter, generator and launcher sources were
unchanged. Formatting and whitespace checks passed. No GPU validation is
claimed.

#### Deterministic timestep convergence (December 4, 2026)

From the repository root:

```powershell
python validation/otter_wave_convergence.py --output runs/otter-wave-convergence
# Existing runtime regressions, using already verified Unreal binaries:
python validation/otter_waves.py --skip-build --output runs/otter-wave-convergence-runtime
```

Both output directories must be new. The first command configures/builds CMake
Debug with testing enabled, runs CTest, and runs an offline experiment linked
to the production wave sampler, clock alignment, model and RK4. It needs the
core build dependencies described above; Unreal is needed only for the second
command. Matplotlib is optional for the PNG; CSV and JSON need no plotting
dependency. Use the full `otter_waves.py` command above if Unreal needs building.

The current runtime reads `fixed_dt_s` as a double from the run JSON and passes
that value to `step_fossen_otter_rk4()`. `run.py` also supplies `-UvdFixedDt`
from the same JSON. Module startup enables async physics with that interval
cast to float, with substepping disabled. The async callback uses JSON `FixedDtS`
for integration, rather than its `DeltaTime` argument. Changing frequency needs
only a copied JSON plus the matching native `-UvdFixedDt` argument; the launcher
already supplies that argument. Do not change only one of the two values.

| Frequency | Core integration interval (s) | Unreal scheduler float interval (s) |
| --- | ---: | ---: |
| 120 Hz | 0.008333333333333333 | 0.008333333767950535 |
| 240 Hz | 0.004166666666666667 | 0.004166666883975267 |

The runtime samples the plane once at the beginning of each physics step.
The RK4 derivative lambda captures one environment, so all four stages use
the same elevation and slopes, despite their different stage positions and
attitudes. The offline experiment reproduces this hold without changing RK4.

All primary cases copy `examples/otter-wave-validation.json`: identical loaded
initial state, propeller demands 75 rad/s on each side, zero current, zero mean
surface datum, raw heights and the same four body samples. The eight realized
components come from the tracked `validation/reference/otter_waves/baseline.json`,
with Unreal's float dispersion conversion. The fixture's logged directions have
finite decimal precision; this common import is adequate for timestep comparison,
not a claim of bitwise equality with live Unreal sampling. Spatial origin and
wave epoch are zero in the prescribed local NE frame in every case.

Each case runs for 30 seconds. The original physics clock is exactly `t`, and
a constant measured offset of 0.2 s is supplied to the actual alignment code.
Its bounded startup gives `W(t) = t + min(0.2, 0.25*t)`: catch-up finishes at
0.8 s, then the offset stays fixed. Every run checks that same continuous clock
at its sample times (maximum discrepancy below `3e-15 s` in the primary pair).
The correction bound is `0.25*dt` per step, or 0.25 seconds per second at either
frequency. This removes live game-thread snapshot age, render jitter and async
float-clock differences from the convergence measurement. It does not retest
pause/resume synchronization or GPU timing.

CSV state outputs use identical 120 Hz timestamps, including both endpoints
(3,601 records per case). The report saves full 0-30 s and 5-30 s comparisons,
early/late windows, motion ranges, commands, effective configurations, imported
components, source hashes and finite-state checks. Primary refinement cases are
120, 240, 480, 960 and 1,920 Hz. Two additional cases retain 120 Hz plane updates
while taking two or four production RK4 substeps per held interval. Calm-water
moving and zero-demand equilibrium controls run at both 120 and 240 Hz.

Measured differences over the full 30 seconds. Each cell gives RMS / maximum
absolute difference; heave is up positive:

| Frequencies compared | Heave (mm) | Roll (degrees) | Pitch (degrees) |
| --- | ---: | ---: | ---: |
| 120 / 240 Hz | 2.82476 / 9.66750 | 0.228875 / 0.687080 | 0.143605 / 0.428971 |
| 240 / 480 Hz | 1.39165 / 4.80932 | 0.113414 / 0.344013 | 0.071100 / 0.211502 |
| 480 / 960 Hz | 0.69076 / 2.39839 | 0.056483 / 0.172141 | 0.035372 / 0.104956 |
| 960 / 1920 Hz | 0.34412 / 1.19749 | 0.028189 / 0.086073 | 0.017641 / 0.052291 |
| 120 / 1920 Hz | 5.24921 / 18.06514 | 0.426518 / 1.288386 | 0.267592 / 0.797541 |
| 240 / 1920 Hz | 2.42633 / 8.40520 | 0.198044 / 0.602227 | 0.124101 / 0.368601 |

The successive RMS differences approximately halve with each refinement;
observed orders approach 1.00 for all three responses. Against the finite
1,920 Hz reference, 120 Hz RMS errors are 0.005249 m, 0.426518 degrees and
0.267592 degrees (2.68%, 4.64%, 6.02% of that reference's demeaned RMS response).
Their maxima are 0.018065 m, 1.288386 degrees and 0.797541 degrees. The reference
also holds its plane and is not an exact solution.

Holding the plane at 120 Hz but splitting RK4 in two changes the 120 Hz result
by only 0.000000726 m, 0.0000742 degrees and 0.0000300 degrees RMS. Splitting in
four reduces the remaining substep differences by about a factor of 17.
At the same mechanical interval of 1/240 s, changing plane refresh from 120 to
240 Hz still gives essentially the full primary difference. This identifies
the held forcing, including its frozen spatial reference, as the dominant
error; the state integrator's truncation error is much smaller in this run.

All 11 cases remain finite. At 120/240 Hz, heave ranges are respectively
[-0.46509, 0.38768]/[-0.46428, 0.38755] m; roll ranges
[-21.7257, 23.8565]/[-21.7685, 23.8507] degrees; pitch ranges
[-13.1438, 10.9727]/[-13.1479, 10.9642] degrees. The calm equilibrium controls
drift by less than `2e-16 m` and `6e-16 rad`. Calm moving controls differ by
less than `1e-9 m` heave and `1.1e-7` degrees pitch. A fitted constant lag over
5-30 s is 4.14 ms heave, 4.92 ms roll and 5.92 ms pitch at 120 relative to
240 Hz; early/late fits show no increasing lag over these 30 seconds. These
are shifts of an irregular response, not frequency-domain phase measurements.

120 Hz is stable and gives small absolute errors for a visual demonstration,
but is not fully timestep independent: it cannot support submillimeter or
0.1-degree trajectory accuracy here. No project-specific accuracy acceptance
limit is imposed by this experiment. The smallest follow-up for tighter
accuracy is a 240 Hz configuration trial; stage-dependent wave sampling would
need a separate integrator change and new validation. No such correction is
made here. Production model, integrator, wave, Unreal and launcher sources
remain unchanged. Numerical convergence does not establish physical fidelity
or agreement with rendered GPU water.

Artifacts for this measurement are in
`runs/otter-wave-convergence-20261204-final/`: `report.json`, `convergence.png`,
build/test logs, copied inputs and each case's 3,601-record `trajectory.csv`.
Generated runs remain ignored by Git; only the experiment driver, entrypoint,
CMake target and these instructions are source changes.

Completion verified on December 18, 2026: all 11 repeated trajectories matched
the initial experiment byte for byte (39,611 finite records). All stored
comparison windows were recomputed exactly, and the pre-experiment, initial,
repeated and runtime source-hash snapshots still match. A fresh CTest run passed
3/3; the repeated experiment's saved CMake build also passed. No Unreal source
changed, so runtime checks used the existing verified, unnumbered binaries.
`verification-20261218.json` records the repeat/hash checks, and
`ctest-20261218.log` records the fresh tests.

Runtime results are in `runs/otter-wave-convergence-runtime-20261204/report.json`.
The four legacy cases each match all 161 fixture records exactly, with identical
diagnostics-off/on outputs. The completed unaligned run was recovered after
checking that no matching Unreal process survived and its CSV was readable;
all 601 records match the Gerstner fixture exactly. No stale PID was terminated.
The successful aligned retry also has 601 finite records, matching components,
zero datum/replay terms, and passes the unchanged CPU/alignment checks:

| CPU diagnostic | Recovered unaligned | Sequential aligned retry |
| --- | ---: | ---: |
| Valid surface samples, 0-30 s | 323 | 310 |
| Clock residual range, 5-30 s | +0.68827 to +2.70288 s | -0.01442 to +0.06122 s |
| Clock residual RMS, 5-30 s | 1.28053 s | 0.011847 s |
| Raw point RMS, 5-30 s | 0.363732 m | 0.008532 m |
| Full point-minus-plane RMS, 0-30 s | 0.308197 m | 0.086526 m |

At the successful aligned run's identical positions, original-time raw RMS
was 0.357651 m versus corrected-time 0.008532 m. This CPU comparison does not
validate GPU waterline tracking. The full surface comparison still includes
footprint curvature and attenuation.

The first resumed aligned attempt, saved under `aligned/`, **failed** the
existing 0.05 s steady clock-RMS limit: 0.170533 s over 5-30 s despite 601 finite
truth records. CTest overlapped that attempt; water led the original clock by
1.76-4.46 s during the analysis window, and bounded startup catch-up continued
past 5 s. Later 10-30 s five-second clock-RMS windows were below 0.033 s.
A single retry without concurrent tests passed with identical flags, initial
state and parameters. Both attempts and the original file-lock failure remain
saved; limits/windows were not relaxed. This exposes a load-sensitive startup
assumption in the fixed five-second analysis cutoff, independently of timestep
convergence. A settling-aware clock experiment would require separately defined
windows and should retain this failed measurement.

The recovery commands (ignored experiment helpers, not checkout entrypoints)
and their logs/configurations are saved beside the runtime report. The final
retry used `taskkill /PID <launched-root> /T /F` while that root was still alive,
then waited before reading output. Its `sequential-retry/cleanup.json` confirms
termination of only the launched root and its two descendants; no matching
run process remained. This successfully exercised tree cleanup for normal
completion without changing the tracked validation entrypoint.

At that checkpoint, the recommended permanent cleanup improvement was a Windows Job
Object with `JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE`, containing the launcher before
it can create children. Terminate/wait for the owned job before reading CSVs;
closing its handle also handles interrupted validation. Killing only the root,
as the suite did then, loses descendants. Tree-scoped `taskkill` fixes the
observed normal-completion path, but cannot guarantee recovery after the root
has already exited. The subsequent implementation is documented below. All
requested numerical/regression checks have completed, including the disclosed
failed aligned attempt and successful sequential retry.

#### Validation process ownership and startup timing

`validation/processes.py` contains the process ownership used by both Otter
validation entrypoints. On Windows the validator creates an unnamed Job Object
with `JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE`. A Python bootstrap receives only that
job handle, assigns itself to the job before launching any requested command,
and closes its inherited copy. The validator then owns the only job handle.
Its abrupt exit therefore kills the bootstrap and descendants. If the validator
dies before assignment, the bootstrap's closing of the last handle kills it
before it can launch Unreal. Assignment failure stops the launch.

On normal completion, timeout, exception or interruption, cleanup first stops
and reaps the bootstrap so it cannot launch more work. It terminates the owned
job and waits for owned process handles to signal exit, then checks that its
active-process count is zero before closing the output log or reading CSVs.
Job accounting alone can reach zero before file-handle rundown finishes.
This also handles a launcher that exits while its
child still owns `truth.csv`. Cleanup failure raises an error and prevents
comparison. No process-name matching, global Unreal termination, shared job
names, clock changes or game-thread changes are involved. Each case saves
`process.json`; build/test commands save matching `*.process.json` records.
Process handles are checked for membership before waiting, protecting against
PID reuse. Cleanup has a bounded 30-second termination wait and refuses
comparison if a process does not signal exit.

The same ownership wraps CMake, UnrealBuildTool, CTest and offline convergence
commands. Each command's job is drained before the next stage starts. Both
entrypoints also take a fail-fast lock keyed by Git's common directory, so
linked worktrees share the lock. Windows uses a session-local named mutex;
POSIX uses a temporary-file advisory lock and process groups. This coordinates
these two entrypoints, not manual external CTest/build/editor invocations or
other Windows login sessions. Keep those idle when measuring rendered timing.

The existing commands still apply; use new output directories for every run:

```powershell
python validation/otter_waves.py --output runs/otter-wave-process-validation
python validation/otter_wave_convergence.py --output runs/otter-wave-convergence-repeat
# Focused lifecycle tests; CTest also includes these as validation_process:
python tests/validation_process_test.py
```

The eight focused tests cover descendant file locks on normal exit, root exit
before its child, timeout, exception with an unrelated job alive, keyboard
interruption, abrupt validator death, cross-worktree lock exclusion/release,
and saving a failed clock measurement. Windows Job/file-sharing cases skip on
other platforms. Windows 8+ nested Job Objects are required; an enclosing job
policy that rejects assignment causes failure before the requested command is
launched. POSIX process-group cleanup is a fallback, not a Windows-style
kernel guarantee against detached descendants. No third-party Python packages
are required for process management.

The five-second analysis cutoff and 0.05 s clock-RMS limit are unchanged.
`surface-result.json` now saves measured metrics, failure reasons and six
five-second startup clock windows before raising a clock-limit failure. Each
window reports sample count, residual clock range/RMS and original clock-lead
range. `failure.json` and the root report also record exceptions/interruption.
This exposes startup catch-up rather than silently changing the window or
retrying until a run passes. Existing failed runs are neither read as inputs
nor modified; output directories must not already exist.

Verification on December 18, 2026 used clean detached snapshot
`fb048e44b5acdb0707c96cadd9c0a3bdbcd676fe` in `build/otter-process-repro`:

```powershell
# From that worktree, with no historical runs copied in:
python validation/otter_waves.py --output runs/otter-wave-process-validation-v2
```

CMake and Unreal builds passed with `-NoHotReloadFromIDE`; CTest passed 4/4,
including all eight infrastructure tests. All four calm/sine cases matched
161 fixture records each, and unaligned Gerstner matched all 601 fixture
records exactly. Aligned Gerstner produced 601 finite records and passed the
unchanged checks. All ten build/test/game jobs drained to zero and CSVs opened
without retries. A separate real Unreal job retained six active processes
while a timed-out sibling was cleaned up; its own cleanup then left its CSV
immediately readable. The worktree remained clean before/after validation,
and the main branch/index were not moved or staged by the snapshot procedure.

The first accounting-only implementation exposed a real Unreal CSV lock even
after reporting zero active processes. That failed attempt remains saved as
`accounting-only-failure/`; explicit process-handle waits fixed the observed
gap. The original failed aligned experiment remains byte-for-byte unchanged
(all ten saved files), as do all 27 protected physics/runtime/config files.

| Current CPU measurement | Unaligned | Aligned |
| --- | ---: | ---: |
| Valid samples, 0-30 s | 300 | 299 |
| Clock residual RMS, 5-30 s | 0.428313 s | 0.007117 s |
| Clock residual range, 5-30 s | +0.413692 to +0.438643 s | -0.015402 to +0.017683 s |
| Raw point-height RMS, 5-30 s | 0.249833 m | 0.004904 m |
| Full surface RMS, 0-30 s | 0.204323 m | 0.087769 m |

At identical aligned-run positions, original-time raw RMS was 0.234950 m,
versus corrected-time 0.004904 m. These remain CPU diagnostics; full surface
RMS includes footprint curvature and attenuation and does not measure GPU
waterline agreement.

| Clock RMS window | Preserved overlapping run | Current serialized run |
| --- | ---: | ---: |
| 0-5 s | 0.731081 s | 0.132827 s |
| 5-10 s | 0.366558 s | 0.007224 s |
| 10-15 s | 0.032669 s | 0.006748 s |
| 15-20 s | 0.019835 s | 0.008773 s |
| 20-25 s | 0.012802 s | 0.006176 s |
| 25-30 s | 0.026382 s | 0.006358 s |

The current original-clock lead stayed around 0.37-0.40 s, whereas the failed
run's lead reached 1.76-4.46 s in the analysis window. With the unchanged
0.25 s/s slew bound, catching a constant offset needs at least four times that
offset in simulation seconds; a moving target can take longer. Serializing
these entrypoints removes their accidental stage overlap, but live startup,
shader/cache state and external CPU/GPU load still vary. This comparison does
not isolate CTest as the sole cause and does not guarantee settling by five
seconds under every load. No analysis window, threshold or physics clock
equation was changed.

The self-contained evidence is in `runs/otter-validation-process-20261218/`:
`summary.json`, `clean-worktree-validation/` (commands, configurations, waves,
logs, CSVs, metrics and job records), `ctest-details.log`, lifecycle/isolation
checks and the preserved failure summaries. Generated outputs and detached
worktree builds remain ignored by Git. No requested Windows build or regression
check remains incomplete; other-platform process-group behavior has not been
validated here.

#### Surface mismatch CSV (opt-in)

```powershell
python run.py otter-open-loop --gerstner-wave-physics --water-surface-diagnostics
# Close the game, then use the CSV path printed in the log:
python validation/water_surface_report.py path/to/water-surface.csv
```

The flag requires Gerstner physics and writes `water-surface.csv` in the run
directory. Direct Unreal argument: `-UvdWaterSurfaceCsv=<absolute-path>`.
The analyzer writes adjacent `water-surface-report.png` and `.json` files;
plotting requires Matplotlib. The numerical report/tests use the standard
library. The existing one-second diagnostic remains separate.

A game-thread timer samples at nominal 10 Hz, at most once per frame. Physics
copies its exact **input** pose, core attitude, plane actually passed to the
solver, mean datum, step and timestamps under the existing diagnostic mutex
after completing each step. The timer queries CPU water at that same input
position. It does not substitute an advanced pose or recomputed plane for the
actual solver input. This is the latest copied solver pose, not the interpolated
render-thread actor pose. Water/component queries and CSV I/O occur on the
game thread outside the lock. `EndPlay` closes the timer/file; CSV failure does
not alter physics.

Columns include game/plant/physics/query-water clocks, water-minus-physics
time, CPU point surface and actual solver-plane center, signed `CPU - solver`
and absolute errors, boat elevation/roll/pitch, mean datum, attenuation/depth,
world/core/tangent positions, and validity/tile-blend/exclusion flags. Surface
heights are upward meters relative to the same run-origin world Z. Boat height
is recorded in both core NED-up and world-axis form. Plots use game time so a
paused vessel does not collapse the time axis; physics timestamps and steps
identify the captured input. Unavailable queries produce warnings/gaps; the
analyzer excludes flagged rows and checks finite values and sum closure.

A point query differs spatially from a four-point fitted center. To distinguish
that effect from clock/conversion errors, let `P` be the stored total solver
plane center, `Mp` its captured mean, `M` the queried mean, `Fp/Fw` the raw fitted
centers at physics/water time, `Hw` the raw center-point height at water time,
and `A` the queried attenuation. The logged signed decomposition is:

```text
CPU - P = (M - Mp)                  datum
        + (Mp + Fp - P)             replay of actual input
        + (Fw - Fp)                 clock phase
        + (Hw - Fw)                 point-versus-footprint sampling
        + (A - 1)*Hw                attenuation
        + (CPU - M - A*Hw)          CPU reconstruction residual
```

A separate raw Unreal/core point comparison checks the coordinate/phase
conversion at identical position and water time. The report gives sampled RMS,
absolute-error correlations, peak-decile contributions and largest-error rows.
Subtracting one term is an algebraic same-pose comparison, not a corrected
simulation. A constant input has no defined Pearson correlation; a nearly
constant clock lead can still cause a phase-dependent height error.

December 1, 2026 measurements (`runs/otter-surface-20261201/`):

| Measurement | NullRHI | Rendered process, 1280x720 |
| --- | ---: | ---: |
| Valid samples | 328 | 321 |
| Signed height-error range (m) | -0.2205 to +0.2324 | -0.3280 to +0.3521 |
| Sampled RMS height error (m) | 0.08505 | 0.12768 |
| Water-minus-physics time (s) | 0.03934 to 0.05163 | 0.18457 to 0.23190 |
| Clock term RMS / max absolute (m) | 0.02076 / 0.04810 | 0.09743 / 0.23145 |
| Footprint term RMS / max absolute (m) | 0.08914 / 0.24845 | 0.08826 / 0.25023 |
| Attenuation term RMS / max absolute (m) | 0.01112 / 0.02981 | 0.01121 / 0.02949 |

The largest rendered error, at plant time 14.1583 s, was +0.352097 m:
+0.142840 m clock, +0.227403 m footprint, -0.018146 m attenuation and a
0.14 micrometer CPU residual. Absolute-error correlation was 0.511 with the
absolute clock term and 0.429 with footprint, but only 0.084 with clock-offset
magnitude alone. Removing only the clock term algebraically left 0.08185 m
RMS error. The NullRHI trace was dominated by footprint variation (correlation
0.923). Clock synchronization alone therefore would not make these two
different spatial measurements agree.

Both means were zero; datum and plane-replay terms were exactly zero. Depth
was the constant 30 m fallback and attenuation 0.946586251, so no varying-depth
correlation could be estimated. Attenuation was a smaller contribution and
sometimes cancelled part of the other terms. Raw CPU/core point residuals were
below 2.73 micrometers, and core/world vertical differences below 0.81 micrometers;
conversion was not a significant source of the decimeter errors on this local
route. This does not validate geodesy, rebasing or other water bodies.

All 601 truth records over 30 s in each run exactly matched the saved
pre-diagnostic Gerstner baseline. All three CTest tests passed, including new
argument/opt-in and attribution tests. CMake and Unreal Development Editor
builds passed with `-NoHotReloadFromIDE`; manifests named unnumbered DLLs.
Hashes confirmed unchanged force equations, integrator, wave evaluator,
generator and boat parameters. Existing Eigen padding and Cesium enum startup
messages persisted without preventing the runs. No physics correction was made.

Saved CSV/plots/JSON reports are in `nullrhi` and `rendered`; `comparison.json`
combines results. The traces cover about 32 s and did not reproduce the earlier
approximately 0.63 s clock lead. The rendered run exercised the renderer but
collected **CPU** water queries; no new visual inspection or GPU height readback
was used. These results do not establish GPU waterline alignment or physical
pitch tracking. Hull obscuration/material rendering remain separate questions.

```cpp
struct WaveComponent {
    double omega_radps;
    double wavenumber_radpm;
    Eigen::Vector2d direction_ne; // propagation vector (North, East)
    double amplitude_m;
    double phase_rad;
};
```

```text
eta_up:     positive upward
psi_j:      k_j d_j dot (x_NE-origin_NE) - omega_j (t-t_epoch) + phase_j
eta_up:     sum_j amplitude_j cos(psi_j)
```

The API accepts a span of components, position, time, and optional origin and
epoch (both default to zero). Inputs must be finite with nonnegative angular
frequency, wavenumber, and amplitude, and unit propagation directions up to
import rounding. It does not normalize directions or infer dispersion. For a
new physical wave set, dispersion is `omega^2 = g k tanh(k depth)`; for the
measured Unreal fixture, retain the supplied angular frequencies.

### Unreal 5.8 convention and limits

Installed engine source was inspected in the Water plugin:
`Source/Runtime/Private/GerstnerWaterWaves.cpp` (`FGerstnerWave::Recompute`),
`GerstnerWaveEvaluation.cpp`, and
`Shaders/Private/GerstnerWaveFunctions.ush` (`GetSingleGerstnerWaveNew`).
Raw vertical displacement is `A*cos(dot(XY,k*direction)-omega*time)`.
Unreal position, wavelength, and amplitude are in centimeters; time is seconds.
Its `WaveSpeed` field is angular frequency in rad/s, computed as
`sqrt((2*pi/wavelength_cm)*980)`, not linear speed. Convert wavelength and
amplitude by 0.01 and compute core wavenumber as `2*pi/wavelength_m`.

The repository's `UvdVehicleComponent.cpp::NedToUnreal` maps local NED to
Unreal `(X,Y,Z)=(East,-North,-Down)`, with a factor of 100 for meters to
centimeters. Thus an Unreal XY propagation vector `(dx,dy)` becomes
`direction_ne=(-dy,dx)` without normalization. This is the local tangent-axis
mapping; actual actor positions pass through Cesium geodesy, so it does not
establish exact position equivalence over a curved Earth or after rebasing.

`FGerstnerWave::PhaseOffset` is neither added by the inspected CPU evaluator
nor packed in GPU wave data (`WaterDataFunctions.ush`). The eight measured
components have zero phase. The core supports an explicit added `phase_rad`
for future use; a nonzero logged Unreal PhaseOffset must not be assumed to
affect the rendered wave. Relative to the previous positive-time formula in
this document, negate phase when converting to this negative-time convention.

At zero steepness horizontal displacement vanishes while vertical amplitude
remains. Unreal evaluates normalized large-world tile offsets and blends sine
and cosine within 400 cm of tile boundaries. Its separate depth attenuation
is `saturate(1-exp(-max(depth,0)/(target_mask_depth/2)))` for nonempty wave sets;
material/query callers may apply that factor. These effects, material detail,
and mean water level are outside the raw core evaluator. Unreal's Water
subsystem also supplies its own time (potentially smoothed or overridden);
the core uses only the caller's explicit time and epoch.

`tests/waves_test.cpp` stores the eight measured zero-steepness components as
fixed data and checks mathematical samples, phase signs, units, propagation,
origin/epoch shifts, zero amplitudes, and superposition. It does not establish
agreement with an Unreal runtime height query or GPU surface.

### Step 2A: four-point sampling and local plane

`otter_water_sample_points_body_m()` derives four horizontal stations from
`FossenOtterParameters`, also stored in `examples/boats/fossen_otter.json`:

| Station (array order) | Body x, forward (m) | Body y, starboard (m) |
| --- | ---: | ---: |
| Fore-port | +1.0 | -0.395 |
| Aft-port | -1.0 | -0.395 |
| Fore-starboard | +1.0 | +0.395 |
| Aft-starboard | -1.0 | +0.395 |

The model length is 2.0 m, pontoon beam is 0.25 m, and pontoon centerline
offset is 0.395 m (0.790 m between centerlines). The body origin is midships
on the centerline, as documented in `ARDUROVER.md`. The existing crossflow
strips span `[-length/2,+length/2]` in `fossen_otter.cpp`; Unreal's generic
pontoon cubes in `UvdVehicleComponent.cpp` use that length, centered at x=0,
and y=+/-the centerline offset. Thus fore/aft stations use the modeled ends
at x=+/-length/2 and each pontoon's centerline, rather than invented hull
dimensions. The CG and center-of-flotation offsets do not move these stations.
The helper follows configured length and pontoon offset and rejects
nonfinite/nonpositive values.

These are sampling stations on the idealized footprint, not measured wet-hull
locations or buoyancy application points. There is no measured waterline
shape to establish optimal sampling stations; end sampling is an explicit
approximation. The visual primitives do not validate the physical geometry.

`sample_local_water_plane()` accepts those offsets, boat NE position, yaw,
realized components, time, origin, and epoch. Positive yaw turns North toward
East. For each body-horizontal point `(x,y)` it computes:

```text
N = boat_N + cos(yaw)*x - sin(yaw)*y
E = boat_E + sin(yaw)*x + cos(yaw)*y
h = wave_height_up_m(components, (N,E), time, origin, epoch)
```

All four calls use the same supplied time, origin, and epoch, without clock
access. Boat position and wave origin must be in the same local NE frame.
The returned batch retains the four world-horizontal positions and elevations.
No mean water datum or Unreal attenuation is added. Roll/pitch and body z do
not affect this yaw-only footprint. Synchronizing physics time with Unreal's
water clock, Cesium coordinates, tile blending, rebasing, and water datum
remains work for a later runtime bridge.

`fit_local_water_plane()` solves the equal-weight overdetermined system:

```text
h_i ~= center_height_up_m + longitudinal_slope*x_i + lateral_slope*y_i
```

Elevation is positive upward relative to the wave mean surface; the NED-down
wave displacement would be its negative. The intercept is at the body origin.
Longitudinal slope is positive when water rises toward the bow; lateral slope
is positive when water rises toward starboard. Slopes are dimensionless rises,
not roll/pitch angles. This is a footprint least-squares plane: for curved
waves its intercept need not equal a wave query at the center, and its slopes
need not equal center-point derivatives.

The fixed-size Eigen solve centers the coordinates and scales both horizontal
axes by one common maximum offset before column-pivoted QR. Relative pivot
threshold `1e-10` rejects deficient or nearly collinear footprints, including
an unresolved short axis. Nonfinite data and coincident points also return an
empty optional plane. Callers must treat that as an invalid batch, not flat
water. Centering/scaling is numerical conditioning, not a physical length
threshold.

The existing `waves` CTest exercises exact flat/longitudinal/lateral/combined
planes, both slope signs, a nonplanar residual, an asymmetric footprint,
North/East/South/West and oblique headings, analytical two-component wave
samples, origin/epoch invariance, and invalid geometry/data. These functions
were used only by the deterministic tests in Step 2A. `OtterEnvironment`,
hydrostatic loads, RK4, and `--wave-physics` remain unchanged; there is no
four-point dynamics coupling or new physical-fidelity claim.

Verification on December 1, 2026: `cmake -S . -B build`,
`cmake --build build --config Debug --parallel 4`, and
`ctest --test-dir build -C Debug --output-on-failure` succeeded (3/3 tests:
`fossen_otter`, `waves`, `dual_contract`). The expanded cases run inside the
existing `waves` test. Formatting and `git diff --check` passed. The output of
`build/Debug/uvd.exe evaluate examples/otter-run.json` and the trajectory from
`build/Debug/uvd.exe simulate examples/otter-run.json --duration 1 --output <csv>`
were byte-identical before and after the change (120 RK4 steps). This verifies
the headless baseline, not an Unreal runtime bridge; no new game comparison
was performed for these unconnected helpers.

### Step 2B: opt-in Otter runtime plane diagnostic

Run from the repository root (close the game window to end an open-loop run):

```powershell
python run.py otter-open-loop --waves --water-plane-diagnostics
```

The launcher builds with `-NoHotReloadFromIDE`, opens `/Game/Tests/OtterWater`,
and passes `-UvdOtterWaterPlaneDiagnostics`. The diagnostic also works with
the `otter` controller profile and independently of `--wave-physics`. It does
not enable waves by itself; `--waves` supplies this example's eight generated
zero-steepness components. Search `unreal/Saved/Logs/UnrealVehicleDynamics.log`
for `UVD Otter water plane`. The original `-UvdWaveDiagnostics` one-shot CPU
comparison remains available separately.

An opt-in snapshot copies the committed kinematic position, quaternion, core
NED position, async callback timestamp, and plant step/time under a short
mutex after the existing RK4/pose commit. A game-thread timer reads that copy
once per game second, at most once per frame (no catch-up log bursts). Water
queries, wave extraction, fitting, and logs occur on the game thread, outside
the snapshot lock. No water UObject is queried by the physics thread.
The timer is cleared in `EndPlay`. Pausing the boat freezes its snapshot;
the water clock and diagnostic timer can continue advancing.

Each batch reads the actual water body's `GetGerstnerWaves()` list using the
same conversion as the earlier CPU diagnostic, retaining imported frequency
and direction and ignoring UE's unused phase offset. Missing waves, nonzero
steepness, a component count other than eight, multiple oceans, degenerate
heading/fit, rebased worlds, or a footprint at a tile seam prevent a valid
batch. No fallback surface is fed to the vehicle.

The boat's world-horizontal heading comes from its committed quaternion:
`yaw_NE=atan2(forward_world_X,-forward_world_Y)`. Sampling uses a yaw-only
footprint, with `(N,E)=(-Y,X)*0.01` and NED down `=-Z*0.01`. Wave positions
are normalized Unreal tile offsets; wave origin and epoch are explicitly
zero. Points are converted back to world XY for CPU queries. A footprint
within the engine's 400 cm tile-blending band or crossing tiles is rejected.
Unreal's per-point float coordinate/phase rounding remains in the comparison
residual. This is a local planar mapping, not a globe-wide NED conversion.

All four raw C++ samples use one captured `GetWaveReferenceTime()` from the
water subsystem. Logs record `water_time_s`, `async_callback_s`, their signed
difference `water_minus_async_s`, plant time and step. This compares the water
field at its current clock with the latest committed async pose; it does not
interpolate poses or synchronize the two clocks. Plant time is the count of
committed steps times fixed dt, including steps before controller release.

Each point logs body/world/wave coordinates, raw upward wave displacement,
an Unreal raw CPU comparison, query timestamp, depth, exclusion status,
attenuation, mean water-plane world elevation, attenuated displacement, and
predicted/query absolute surface elevation. The raw fitted plane is separate
from the fit of `mean + attenuation*raw` at each point. That second fit is
reported upward and downward relative to the configured run origin's world
Z; it requires four nonexcluded queries with exactly the captured timestamp.
Query failure/exclusion/clock disagreement invalidates the second fit.
Longitudinal and lateral slopes retain Step 2A's positive-bow/positive-starboard
rise conventions, not Euler roll/pitch angles.

The logs distinguish core geodetic NED position from the world-axis tangent
NED approximation. The diagnostic assumes the configured fixed, identity
Cesium georeference and centimeter scale; moving/rotating that frame is not
supported. A tangent-frame mean water level is not interchangeable with the
physics water datum over a curved Earth. Inter-body/material blending, baked
shallow-water corrections, origin rebasing, and GPU timestamps/heights are
not reproduced. Query residuals expose such differences rather than correcting
physics. `OtterEnvironment`, hydrostatic restoring forces, RK4, and the
independent `--wave-physics` sine disturbance are unchanged. These diagnostics
provide no visual GPU or physical wave-driven roll/pitch validation.

Step 2B verification on December 1, 2026:

- CMake Debug and Unreal Development Editor builds succeeded with hot reload
  disabled; both module manifests named the current unnumbered DLLs.
- CTest passed 3/3, including the existing plane mathematics and new mocked
  launcher cases for opt-in/opt-out and preservation of `--wave-physics`.
- Four fresh NullRHI open-loop processes compared diagnostics on/off, both
  with calm physics and with the existing sine disturbance. All 161 truth
  records over eight seconds matched exactly within each pair. The saved
  configuration starts at N/E=(5,-3) m with yaw=0.63 rad and uses the unchanged
  model-derived sampling footprint.
- Across 55 batches (220 sample points), maximum raw CPU comparison error was
  `2.11003439404e-6 m`, maximum mean-plus-attenuated surface error was
  `1.98882340691e-6 m`, and all query clock deltas were zero. Water-minus-async
  offsets ranged from `0.0408611` to `0.0601830 s` in these NullRHI runs;
  these are observations, not clock guarantees. Queries reported 30 m fallback
  depth, attenuation `0.946586251`, mean world elevation zero, and no exclusion.
  Independent checks of the logged coordinates, component equations, both
  plane fits, and attenuation composition passed. Logged-component rounding
  accounted for at most `2.79e-8 m` of the independent wave calculation.
- The actual `run.py otter-open-loop --waves --water-plane-diagnostics`
  profile also built, ran, logged batches, and exited normally. A subsequent
  fresh rendered game was inspected, paused with Space, resumed, and closed.
  While paused, step/pose/async time stayed fixed and water time kept moving;
  after resume the step advanced again. This was a window/lifecycle check,
  without GPU height readback.

Saved evidence: `runs/otter-water-plane-20261201/report.json`, its
`calm-off`, `calm-on`, `sine-off`, `sine-on` logs/truth files and `run.json`,
plus `window-game.log`; the launcher log/truth files are in
`runs/otter-open-loop-20261201-095451/`. Startup still reports the pre-existing
Cesium metadata enum initialization error and the build's existing Eigen
alignment padding warning; neither prevented these checks. A nonzero ocean
mean elevation, varying depth/attenuation, exclusions, and seams were not
exercised by this runtime fixture.

### Step 2C: local plane environment storage and integration boundary

`OtterEnvironment` now stores an optional copy of the existing `LocalWaterPlane`:

```cpp
struct OtterEnvironment {
    double water_surface_down_m{};
    Vector3 current_ned_mps = Vector3::Zero();
    std::optional<LocalWaterPlane> local_water_plane;
};
```

`local_water_plane.has_value()` explicitly indicates a valid supplied plane;
the default is empty. Producers must supply finite data and clear the optional
on an invalid fit/datum/query. This avoids a separate validity flag becoming
inconsistent with the stored plane. The three existing plane fields mean:

| Field | Environment convention |
| --- | --- |
| `center_height_up_m` | Total water elevation at the current vessel body origin (midships), positive upward relative to the run's NED origin. Include mean elevation and attenuated wave displacement before fitting. |
| `longitudinal_slope` | Upward meters per horizontal meter toward the bow. |
| `lateral_slope` | Upward meters per horizontal meter toward starboard. |

The plane axes follow the vessel's horizontal yaw-aligned frame, without
projecting roll/pitch. At local offsets `(x_forward,y_starboard)`, surface
NED-down is `-(center_height_up_m + longitudinal_slope*x + lateral_slope*y)`.
The intercept is an absolute elevation in the stated datum, not raw Gerstner
displacement and not an offset to add to `water_surface_down_m`. The plane is
specific to the reference pose/time of its producer; it is not a world-fixed
plane that can be reused after moving or turning the vessel without updating
its reference. Slopes are rises, not Euler angles.

Step 2C adds storage only. Even a present plane is ignored by dynamics:
`water_surface_down_m` retains exactly its previous role and sign. The
hydrostatic equations, scalar input validation, RK4 and the existing sine
disturbance are untouched. No JSON plane configuration or automatic conversion
from the diagnostic into the physics environment is introduced.

The construction/use audit found:

| Location | Existing behavior retained |
| --- | --- |
| `cli/config.hpp`, `cli/config.cpp::load_otter_run` | Default-construct the environment, then load scalar `water.surface_down_m` and horizontal current; the optional stays empty. |
| `cli/otter_simulation.cpp::environment_from_input` | Copy the fallback if water is omitted; otherwise construct the legacy scalar/current aggregate, with an empty plane. `evaluate` and `simulate` pass that environment to the core. |
| `UvdVehicleComponent.cpp::LoadConfiguration` | Construct scalar/current from the run JSON; the optional stays empty. |
| `AsyncPhysicsTickComponent` | Copy the configured environment; `--wave-physics` changes only the copied scalar with its existing 0.10 m, 3 s sine at float `SimTime`. |
| `fossen_otter.cpp::evaluate_fossen_otter` | Check/use the legacy scalar and current only. |
| `marine_integrator.cpp::step_fossen_otter_rk4` | Pass the same environment unchanged to all four stages. |
| `tests/fossen_otter_test.cpp` | Exercise default/legacy construction, fitted plane storage and validity, and unchanged dynamics with absent/flat/sloped planes. |

#### Clock policy for the later physics coupling

Installed UE 5.8 `WaterBodyComponent.cpp::GetWaveReferenceTime` delegates to
`UWaterSubsystem::GetWaterTimeSeconds`. `WaterSubsystem.cpp::Tick` advances a
separate float accumulator using game delta time unless waves are frozen or
paused. `GetWaterTimeSeconds` may instead return an explicit override or a
smoothed/overridden world time. It is not the async callback's `SimTime` and
not the plant's count of committed RK4 steps. Step 2B's logged difference
also includes the age of its last copied pose; it is not an exact clock-offset
measurement between simultaneous samples. A constant offset cannot generally
track smoothing, overrides, stalls, and independent pauses.

The chosen preparation strategy is a physics-owned wave timeline, anchored
explicitly to a captured water sample, for the future coupling:

```text
packet anchor: captured water time W0, selected committed plant time P0,
               corresponding async callback time A0 and state step
wave_time(P_stage) = W0 + (P_stage - P0)
```

That defines phase agreement at the selected reference state; it does not
pretend the water capture and async callback were simultaneous. Record the
anchor, `W0-A0`, pose age, component generation and frame/datum with the run.
Use plant-step time in seconds for `P_stage`, with future RK4 stage offsets
`0, dt/2, dt/2, dt`; evaluate at each stage's position and heading with one
fixed component/coordinate packet for the whole step. Preserve the realized
wave epoch and phase; do not replace them with the async clock or apply the
offset twice. Periodically replacing the anchor from game time would silently
change phase and is not this policy.

On a vessel pause, plant time and future physics wave phase freeze together.
Resume continues that phase without a re-anchor, even if the independently
rendered water has advanced; log the resulting visual/physics offset. A clock
reset, seek, water-time override or component regeneration requires an explicit
new generation/anchor and invalidation of old plane data. Matching rendering
through those operations will require the water renderer/subsystem to consume
the committed physics wave time. No water clock overrides or pause behavior
are changed here. The old sine disturbance still uses async `SimTime`, including
its existing resume behavior. The new timeline is a documented future contract,
not an implemented synchronization mechanism in Step 2C.

#### Thread and coordinate handoff still required

Keep actual `GetGerstnerWaves()` extraction and water mean/depth/attenuation
queries on the game thread. Reuse `ReadDiagnosticWaves` conversion rather than
regenerating the eight components from hardcoded parameters. A future return
packet must contain only owned C++ component values, clock anchors, spatial
origin/epoch, a validated coordinate mapping, datum/attenuation information,
and validity/generation/reference metadata. Publish/copy a complete packet
under a short lock (or an equivalent owned snapshot), release the lock, then
perform physics evaluation on the local copy. Never share mutable component
arrays, borrowed spans, or water UObjects across threads. Accept new packets
at step boundaries, not between RK4 stages.

Step 2B already transfers committed world pose/core NED pose and timestamps
from async physics to the game thread under a mutex. It has no game-to-physics
water-data path. That reverse packet and stage evaluation are deliberately not
added as unused machinery in this step. Existing pose-commit code is unchanged;
no new UObject accesses or locks are added to the async callback.

Use the committed world position/heading for the wave tile frame, and keep
the core geodetic NED frame distinct. The local mapping is
`(N,E)=(-Y,X)*0.01`, up `=Z*0.01`, with the run-origin world Z subtracted for
the environment datum. Keep mean elevation and wave displacement separate
until applying each point's attenuation and fitting the total surface. Four
attenuation/depth values queried at an old pose are not a spatial field that
can safely follow a moving vessel. Their valid area/time and update policy
must be established before using them in physics. Fixed Cesium frame/scale,
mean-datum equivalence, seams/rebasing, exclusions, and shallow-water corrections
retain Step 2B's limitations. The present RK4 API holds one environment across
all stages; a later, separately tested stage-aware evaluation path is required
for time-varying water forces. This step provides no GPU or physical-response
validation.

Step 2C verification on December 1, 2026:

- `cmake -S . -B build` and `cmake --build build --config Debug --parallel 4`
  succeeded. The Unreal Development Editor rebuild used `-NoHotReloadFromIDE`
  and succeeded; both manifests named unnumbered DLLs.
- `ctest --test-dir build -C Debug --output-on-failure` passed 3/3. The
  expanded Otter test checks default and legacy environments, a flat plane,
  mean-plus-attenuation composition and signed slope storage, invalid-fit
  propagation, and exact load/state equality over 960 steps in each of the
  calm and sine cases with four environment variants. Existing MSS reference
  derivatives and convergence checks also passed. Formatting and whitespace
  checks passed.
- The standalone Otter evaluation and all 961 rows of an eight-second CLI
  trajectory were byte-identical to the pre-Step-2C files.
- The existing Step 2B four-process runtime regression harness was rerun into
  a separate directory. Every one of the 161 truth records in each of
  `calm-off`, `calm-on`, `sine-off`, and `sine-on` matched its Step 2B baseline
  exactly. Twenty-one new diagnostic batches passed independent coordinate,
  wave, attenuation and plane checks, with zero query clock differences and
  maximum raw CPU residual `7.69478016555e-7 m`. The observed water-minus-async
  range was `0.139683` to `0.174946 s`, not the earlier run's offset. Different
  sampled times/counts preclude interpreting the smaller residual as improved
  accuracy. These were fresh NullRHI processes, with no new GPU validation.
- Hash checks confirmed that force/integrator sources, CLI environment loaders
  and the Unreal component (including the sine path and diagnostic snapshot)
  were unchanged. Only `marine.hpp`, `fossen_otter_test.cpp`, and this document
  changed in Step 2C. The pre-existing Cesium startup enum error and Eigen
  alignment warning persist; neither prevented the checks.

Evidence: `runs/otter-water-plane-step2c-20261201/report.json`, its four case
directories and `run.json`; CLI/source baselines are in
`build/step2c-baseline/`. The existing harness and independent log checks were
copied to `build/step2c_smoke.py` and `build/step2c_verify.py` with only the
output directory changed; `build/step2c_compare.py` checks against Step 2B.

### Opt-in Unreal CPU comparison

After a Development Editor build with `-NoHotReloadFromIDE`, start a fresh game:

```powershell
& 'C:/Program Files/Epic Games/UE_5.8/Engine/Binaries/Win64/UnrealEditor.exe' `
  "$PWD/unreal/UnrealVehicleDynamics.uproject" /Game/Tests/OtterWater `
  -game -log -UvdVisualWaves -UvdWaveDiagnostics
```

`UvdWaveDiagnostics.cpp` samples once, one second after world initialization,
at world XYZ `(0,0,0)`, `(125,-250,0)`, and `(-375,412.5,0)` cm. No run JSON
or controller is needed for this water-only check. Both flags are required;
ordinary runs do not schedule the diagnostic. Search the game log for
`UVD wave diagnostic`. `-nullrhi -nosound -unattended` can be added for a CPU-only
run, which provides no rendered-surface verification.

Components are converted from the actual `GetGerstnerWaves()` list. The bridge
preserves the engine's float dispersion and angular frequency and converts
amplitudes to meters. It uses normalized tile-offset XY, maps them to local NE,
and reports tile blending separately. This wave coordinate frame matches the
project's local axis convention; it is not a Cesium geodetic position query.

Raw comparison calls `UGerstnerWaterWaves::GetWaveHeightAtPosition()` and the
shared core at one captured `UWaterBodyComponent::GetWaveReferenceTime()`.
That time comes from `UWaterSubsystem::GetWaterTimeSeconds()`, also published
by `Tick()` as material collection `Time`/`PrevTime`; it is not physics time.
The subsystem can smooth, pause, or override that clock. This does not measure
the render-thread frame's actual sampled timestamp or GPU height.

A separate `TryQueryWaterInfoClosestToWorldLocation()` comparison logs absolute
surface Z, mean plane Z, wave displacement, depth, exclusion status, attenuation,
and the query's recorded timestamp. The C++ prediction uses that same timestamp
and the reported attenuation. The single-body query applies water-plane/ocean
height offsets, depth attenuation, exclusion handling and potentially baked
shallow-water data; it does not reproduce inter-body material blending. Its
unattenuated raw displacement must not be confused with absolute surface Z.
Residuals above `1e-5 m` produce warnings (an equation-comparison diagnostic
threshold, not a physical accuracy limit). Float arithmetic, tile blending,
or query corrections must be considered before interpreting a mismatch.

On November 10, 2026, a fresh UE 5.8 NullRHI game loaded `/Game/Tests/OtterWater`
and completed all three comparisons using the eight actual generated components.
At water time `1.00008619 s`, maximum raw displacement error was
`5.57282635039e-8 m`; maximum absolute surface-Z error after applying the query's
attenuation was `6.67180951597e-8 m`. Each query reported zero clock difference,
no exclusion, no tile blending, a 30 m fallback depth and attenuation
`0.946586251`. Log: `runs/wave-diagnostic-20261110/game.log`. This establishes
CPU equation agreement for these samples, not GPU or physical validation.
Startup also logged the existing Cesium metadata enum initialization error;
the water diagnostic nevertheless completed.

Amplitude is half regular-wave height. For a spectrum:

```text
a_j = sqrt(2 integral_bin S_omega d omega)
Hm0 = 4 sqrt(sum_j a_j^2/2)
```

Store the realized component list, epoch, and origin. A random seed alone is not
enough to reproduce the surface. The seakeeping equations above retain their
`exp(+i omega t)` phasor convention: the real wave here is equivalently
`cos(omega*t-k*d.dot(x)-phase)`. Capytaine uses `exp(-i omega t)`; conjugate its
complex excitation once when importing into the seakeeping equations.

Stock Unreal Water does not expose arbitrary component phase through every
render and query path. A seakeeping renderer must consume the solver's saved
components and committed timestamp, then compare GPU height with the core wave
function through run, pause, seek, and origin rebasing.

## Numerical checks

Use small waves with speed, current, viscous drag, propulsion, contact, and
rendering disabled. Ramp the input, remove the startup transient, and fit the
complex response over several periods.

Initial tolerances are 2% complex response error for direct convolution against
the frequency-domain solution, 2% for the fitted model against convolution,
and 5% through the final core-to-Unreal pose and log samples. Use absolute
tolerances near a zero response. Cover head, beam, and oblique waves and add a
chirp or multisine so steady RAOs do not hide transient errors.

Physical validation requires measured or published decay and complex RAO data.
Roll commonly needs a separate viscous damping fit.

## Maneuvering boundary

The current Otter model covers calm-water maneuvering. Linear seakeeping uses a
different force set. Combining them requires one definition for shared added
mass, damping, encounter frequency, and mean drift; simply summing both models
would count some loads twice.

Planing, forward-speed seakeeping, nonlinear hydrostatics, mooring, towing, and
engineering contact remain outside these notes.
