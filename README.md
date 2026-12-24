# car_simulator

A vehicle dynamics simulator that follows the "Car simulator physics plan" doc: a sprung body on four
suspension corners, Pacejka tyres with relaxation, brakes with ABS, traction control, a Torsen
differential with compliant halfshafts, aerodynamics with an active wing, and a powertrain that is
either **engine_simulator's own engine** (crank-angle physics, its clutch and gearbox logic, its sound)
or a simple torque map.

The first car is the **Lexus LFA**, driven by engine_simulator's `lfa` engine (the 1LR-GUE V10).

![The LFA in a 1 g left turn, its wing up](docs/drive_screenshot.png)

## Build

Put this folder next to `engine_simulator` and `tracks` (or pass `ENGSIM=/path/to/engine_simulator`,
`TRACKS=/path/to/tracks`; `tracks` is the circuit shared with motorcycle_sim).
You need a C++20 compiler and SFML 3 (the same SFML engine_simulator uses).

```sh
make meshes      # once: builds engine_simulator's engine list and the LFA engine mesh
make             # car_sim: engine_simulator engine + drive window + sound
make test        # every validation test (exit code 1 if any result is off)
```

If SFML is not in `/usr/local` (Linux) or `/opt/homebrew` (macOS), pass `SFML=/its/prefix`.

Without engine_simulator or SFML there is a headless build with the LFA's torque-map engine:

```sh
make car_sim_map
./car_sim_map --test all
```

## Run

```sh
./car_sim --drive              # drive the LFA in a 3D window, with the V10's sound
./car_sim --test all           # the plan's validation tests
./car_sim --test braking       # one test: static ride coastdown accel topspeed braking skidpad
                               #           stepsteer enginebraking slope numerics
./car_sim --test all --csv out # also write each run's telemetry to out/<run>.csv
./car_sim --info               # the car's parameters, what is published and what is estimated
./car_sim --engine map ...     # use the torque-map engine instead of engine_simulator's
./car_sim --screenshot a.png   # the window drives itself for 6 s, saves a picture and quits
./car_sim --camera orbit ...   # --drive, --screenshot: start in chase (default), bonnet, orbit, top or top-car
./car_sim --drive --assist off # start with the steering assist off (G still toggles it)
./car_sim --drive --assist 60  # a held key (or full stick) uses 60 % of the front grip instead of 95 %
./car_sim --drive --grip 1.3   # road grip multiplier (1 = dry asphalt)
./car_sim --drive --track flat # the old flat proving ground instead of the circuit
```

### Drive keys

| Key | Does |
| --- | --- |
| I, Enter (hold) | ignition on/off, starter: the car starts with the engine off (engine_simulator engines; the torque map starts running) |
| Up / W, Down / S | throttle, brake (ramped like a foot would) |
| Left / Right, A / D | steer: with the assist on, a held key works the front tyres at 95 % of their grip, released the wheels centre; slides are yours to catch (countersteer with the other key); with it off, the wheel ramps toward a ~1 g turn for the current speed |
| G | steering assist on/off |
| Space | handbrake |
| E / Q | shift up / down |
| M | automatic / manual, C clutch (manual) |
| X | automatic: sport shifts; manual: DCT (E/Q shift without the clutch, the box works it; engine_simulator engines) |
| T, B | traction control, ABS on/off |
| R | back to the start, P pause |
| V | next camera: chase, bonnet, orbit, top (north up), top turning with the car |
| Mouse drag, wheel or + / - | look round the car (orbit camera), zoom |
| H | sound on/off, F1 help, Esc quit |

### PS5 controller

On macOS a DualSense works beside the keys, by cable or Bluetooth, and can be connected at any time (the
window's title line then says `controller`). It drives only while the window is in front.

| Control | Does |
| --- | --- |
| Left stick | steer: with the assist on, its travel sets the share of the front grip used, up to a held key's 95 %; with it off, how far the wheel turns toward the ~1 g angle |
| R2, L2 | throttle, brake |
| Triangle / R3 (press the right stick) | shift up / down |
| Square (hold) | start the engine (turns the ignition on too) |
| Cross, Circle | handbrake, clutch (manual) |
| R1, right stick | next camera, look round the car |
| D-pad left, right, up, down | automatic / manual, sport / DCT, traction control, ABS (as M, X, T, B) |
| Options, Create | pause, back to the start |

The buttons stand for keys, listed in `PAD_KEYS` in `app/drive.hpp`.

The window shows the simulation's own state: the body heaves, pitches and rolls on its springs, and each
wheel travels, steers, cambers and spins as the chassis says (its spokes blur once they turn too fast to
follow). The wing rises when the aerodynamics raise it, and the brake lamps follow the pedal. Sliding
tyres leave marks, and smoke when they scrub hard enough.

The car drives on the circuit from `../tracks` (`track.hpp`, shared with motorcycle_sim): 5.4 km through
hills, with banked corners, kerbs, run-off, gravel traps, grass and concrete barriers. It starts on the
grid 30 m before the start gantry, and R takes it back there. The physics feels the same track the
window draws: each tyre stands on the surface's own height and slope (with its small bumps). Kerbs grip
94 % as well as the asphalt, run-off 97 %, gravel 45 % and grass 36 %, and gravel and grass also drag at
the wheels. The barriers are solid, and so is the ground under a car that rolls over.

`--track flat` gives the old proving ground: flat dry asphalt everywhere, the circuit and the yellow
300 ft skidpad circle only painted lines, and nothing solid. The validation tests always run on flat
ground.

Bottom left are the tyres from above, the front ones turned to their steer angle: green to red as each
uses more of its grip (bright red: locked), beside a bar for the load it carries (the tick is its load at
rest). The top-left readout gives the front road-wheel angle. Bottom right is the g-g diagram (half and
full ring: 0.75 and 1.5 g).

## How the engine is connected

engine_simulator's engine runs inside the chassis at its own 25 us step (40 substeps per 1 ms chassis
step). Each substep the adapter (`src/engsim_powertrain.hpp`):

1. tells engine_simulator's drivetrain the car's speed, the differential carrier's speed and the
   car's acceleration (its shift logic and launch control use them), with `tyreSlip` on so the clutch
   sees only the carrier's inertia instead of the whole car;
2. steps the engine (`engineSim::step`): combustion, crank, clutch, gearbox, shifts;
3. takes the clutch torque times the gear and final drive ratio as the torque on the carrier, which
   the chassis splits through the Torsen differential and halfshafts to the rear wheels.

So the engine's own clutch slip, launch control, shift timing and rev limiter all act on the simulated
car, and the car's wheel speeds act back on the engine. Traction control trims the engine through
engine_simulator's `hostTrim` (its fuel share). The sound is engine_simulator's synthesis of that same
engine state, one sample per substep.

The gearbox and final drive come from engine_simulator's LFA (6-speed ASG, 3.417 x 1.259 final drive,
0.340 m rolling radius). Two things are overridden for the car: the launch control's hold rpm
(3800 rpm, see below) and the clutch's driven inertia (the carrier and side gears, 0.14 kg m^2).

## Results against the real LFA

`./car_sim --test all` with the engine_simulator engine (27 ok, 5 close, 0 off), on a track suspension setup
stiffer than an estimated road one (ride frequencies 2.3 / 2.5 Hz, anti-roll bars 80 / 70 N/mm):

| Test | Simulated | Real LFA |
| --- | --- | --- |
| 0-60 mph (1 ft rollout) | 3.62 s | Edmunds 3.6, C&D 3.6, MT 3.8 |
| 0-100 km/h | 4.07 s | Lexus 3.7; Edmunds 0-60 mph 3.9 without rollout |
| Quarter mile | 11.91 s at 126.4 mph | Edmunds 11.63 s at 123.2, C&D 11.7 at 125, MT 11.8 at 124 |
| 0-200 km/h | 11.55 s | ~11 s |
| Top speed | 325.0 km/h in 6th at 8809 rpm | Lexus 325 km/h |
| 100-0 km/h braking | 33.12 m | AutoZeitung 32.3-33.5 m |
| 60-0 mph braking | 102.1 ft | MT 94, Edmunds 106 ft |
| 70-0 mph braking | 134.5 ft | C&D 164 ft, others scale to 128-144 ft |
| Skidpad (300 ft) | 0.99 g | C&D 0.98, Edmunds 1.02, MT 1.05 g |
| Understeer gradient | 0.76 deg/g | mild understeer expected |
| Roll gradient | 1.09 deg/g | estimated 0.6-1.4 |
| Step steer, yaw 90% time | 0.19 s, 3% overshoot | sports car 0.15-0.25 s |
| Drag (coastdown fit) | CdA 0.59 m^2, 0.72 with wing up | Cd 0.31 x 1.9 m^2 |
| Engine braking, 2nd at 5000 rpm | 0.19 g | 0.15-0.25 g expected |

The "close" results: the quarter mile is about 0.2 s slow with a trap speed 1-3 mph high (the car
pulls slightly harder at speed and launches slightly worse than the real one); 0-200 km/h is 0.5 s
slower than the ~11 s quoted; with ABS off a locked-wheel stop is only 7% longer than with ABS (the
plan expects 10-30%); the heave frequency, 2.48 Hz, is about 16% above the test's undamped estimate.

### What is published and what is estimated

Published (Lexus, road tests): wheelbase, tracks, kerb weight, weight split, steering ratio and turns,
gear ratios and final drive, tyre sizes, drag area, Torsen differential, and the engine (built and
calibrated in engine_simulator: 480 Nm at 6800 rpm and about 408 kW at 9000 rpm on its dyno).

Estimated: CG height, inertias, unsprung masses, wheel inertias, spring rates (from ride
frequencies), damping, anti-roll bars, roll centres, anti-dive/squat, camber and toe, brake torques,
downforce and the wing's drag, every tyre coefficient, the Torsen bias ratio, driveline efficiency
(0.88). The mass is the 1608 kg Edmunds weighed (with fuel) plus a 75 kg driver. The launch control
holds 3800 rpm because Edmunds found the best launches near 3000 rpm and that 4500 rpm "just smokes the
tires". `./car_sim --info` prints the full list.

## Layout

```
car_sim.cpp                 command line
Makefile
app/drive.hpp               the drive window (SFML 3): controls, the real-time loop, the readouts
app/gfx.hpp                 the 3D renderer (OpenGL 2.1): light, shadows, sky, ground, marks, smoke
app/car_model.hpp           the car's 3D model, built in code from the LFA's outline curves
app/scene.hpp               the flat proving ground (--track flat): its painted circuit, the skidpad, trees
app/track_world.hpp         the circuit from ../tracks as meshes: road, kerbs, land, barriers, trees, gantry
app/camera.hpp              the cameras
app/gamepad.hpp             the PS5 controller, through macOS's GameController framework
src/math.hpp                vectors, matrices, quaternions
src/tire.hpp                Pacejka tyre with load sensitivity, camber, combined slip, relaxation
src/vehicle_params.hpp      every parameter a car has
src/vehicle.hpp             the chassis: body, corners, suspension, steering, brakes, ABS, TC,
                            differential, halfshafts, aero, integration, barrier and body contacts
src/terrain.hpp             what the tyres stand on when the ground is not flat
src/track_terrain.hpp       the circuit from ../tracks as a terrain, and the car's place on its grid
src/powertrain.hpp          the powertrain interface and the torque-map engine
src/engsim_powertrain.hpp   engine_simulator's engine as a powertrain (and its sound)
src/cars.hpp                the list of cars
src/cars/lexus_lfa.hpp      the LFA: chassis, tyres, aero, torque map, sources and estimates
src/tests.hpp               the validation tests
src/telemetry.hpp           CSV telemetry
```

## Adding a car

1. Copy `src/cars/lexus_lfa.hpp` to `src/cars/<car>.hpp` and fill in its `vehicleParams` (and a
   torque map for the map engine).
2. Add a line to `carList()` in `src/cars.hpp`: id, name, the params function, the map engine, and the
   engine_simulator engine type id (or `nullptr` for the map engine only) with its final drive and
   rolling radius.
3. The window draws it with the LFA's body stretched to its length, width, height, wheelbase and
   overhang, on wheels sized from the tyres (`name` is read as `265/35 R20`). For a shape of its own,
   write it a `bodyCurves` in `app/car_model.hpp`.
4. `./car_sim --car <id> --test all`. The reference figures in `src/tests.hpp` are the LFA's; give
   another car its own if you want the ok/close/off marks to mean something for it.

## Left for later

- Stability control (VDIM): traction control watches wheel slip only, so full throttle in a tight turn
  can spin the car, as it can with VDIM switched off.
- On the flat proving ground (`--track flat`) the kerbs and grass are only drawn; the circuit has real
  surfaces. A crash is a stiff spring with friction, not crumpling, and a wheel goes through the ground
  rather than breaking.
- Tyre temperature and wear, brake fade.
- Steering wheel input in the drive window, and controllers on Linux (macOS only for now).
