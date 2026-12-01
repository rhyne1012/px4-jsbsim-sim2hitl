# F450

The toolkit's quadrotor test vehicle: JSBSim 1.3.3's own example `aircraft/F450`, with PX4 in place of its flight control. Its only job is to run the toolkit end to end (SITL, HITL, deployment) with a multirotor. It does not represent a real DJI F450, and its numbers are not corrected to one. Status: definition, JSBSim checks and one SITL flight (takeoff, 60 s hover, landing: `docs/verification.md`), in still air with ideal sensors; not flown in HITL. Fixed-wing parts of the toolkit (linear models, fast core) do not cover it.

| | |
|---|---|
| Mass | 1.4 kg, inertia 0.019 / 0.019 / 0.0252 kg m² |
| Frame | X, motors at ±0.165 m, PX4 quad X numbering and spin (below) |
| Propulsion | four DJI E305 (960 rpm/V, 14.63 V, 0.117 Ω) on DJI 9450 propellers (9.4 in) |
| Gear | three contact points (JSBSim's, "JSBSim struggles with a 4-point ground trim") |
| Aerodynamics | body drag only, CD 1.0 on 0.0161 m² |

## Files and licence

JSBSim's files are LGPL-2.1 and keep that licence here ([LICENSES/LGPL-2.1.txt](../../LICENSES/LGPL-2.1.txt); commit `66f7faf`, checked against the git blobs). Copied unchanged:

- `Aero.xml`, `Gear.xml`, `Mass.xml`, `Metrics.xml`, `Propulsion.xml`, `Effectors.xml` (from `aircraft/F450`)
- `Engines/DJI_E305.xml`, `Engines/DJI_9450.xml` (from `engine/`)

Changed or added:

- `F450.xml`: loads the files above. It leaves out JSBSim's `FlightControl.xml` (its own rate controller and mixer: PX4 is the flight control), the `SensorImu`, `SensorBaro` and `SensorGps` systems (simhost's avionics make PX4's sensors) and `initGrnd.xml`, and declares version 2.0, which is what JSBSim reads (it warns at the original's 3.0).
- `Systems/esc_commands.xml`: declares the four ESC command properties that `Effectors.xml` reads (in JSBSim's own F450 the flight control writes them). `vehicle.toml` drives them from PX4's motor outputs.

PX4 motor 1–4 (front right, rear left, front left, rear right; 1 and 2 counter-clockwise from above, airframe 4001) are JSBSim engines 0–3 in the same order and spin; `tools/vehicle_check.py` measures each motor's effect on the body rates and they agree with PX4's signs (below).

## Flying it

```sh
PY=<python with pymavlink and pyulog>
"$PY" -B tools/fly.py sitl vehicles/F450/recipes/f450_cubeorangeplus_hitl --vehicle vehicles/F450 --instance 9
```

- `vehicle.toml` `[pilot]`: the takeoff altitude (10 m, also the recipe's `MIS_TAKEOFF_ALT`) and the stick rate. The pilot lets PX4 do the takeoff and the hover (docs/pilot.md, Multirotors).
- `recipes/f450_cubeorangeplus_hitl`: airframe 4001 (generic quad X, default gains; `HIL_ACT_FUNC1`-`4` = motors 1-4, `MPC_THR_HOVER` 0.41 from the hover check). Its firmware folder is Testbird's (same PX4, board and no module). Nothing in it has been on a flight controller yet.
- `commands/hover_land.py`, `checks/hover_check.py`: 65 s of hover, PX4's land, PX4's own disarm; the limits are in the check.
- `recipes/.../params.json` `boot` is Testbird's and not read back from a board with this recipe.

## Checks

`python3 tools/vehicle_check.py vehicles/F450` (JSBSim 1.3.3, 1 ms, Adams-Bashforth 2 as simhost), 2026-12-01. Record: `~/.cache/px4-jsbsim-sim2hitl/v2/runs/20261201_vehicle_check_F450/check.json` on the test computer.

| | |
|---|---|
| Rest on the ground, dropped from 1 m | 0.1507 m, θ −0.33° (the one front contact carries half the weight), steady |
| Hover | throttle 0.408, 4914 rpm, 7.2 A per motor, 139 W; hand calculation 0.407, 4909 rpm |
| Full throttle | 62.8 N, thrust/weight 4.6; stronger than a typical quadrotor, kept as JSBSim has it |
| Motor time constant (63 % of a 2 % step) | 0.053 s; hand calculation 0.055 s |
| Motor 1 / 2 / 3 / 4, rolls | left / right / right / left |
| ... pitches | up / down / up / down |
| ... yaws | right / right / left / left |
| Flown hover, 30 s (attitude and altitude loops through the measured motor effects) | throttle 0.409 at 150 m, climb 0.000 m/s |
| Climb 3 / 1 m/s at the same height | throttle 0.428 / 0.413 |
| Descent 1 / 3 m/s at the same height | throttle 0.409 / 0.408: no benefit from descending (below) |
| Rate damping, motors at hover throttle | roll 0.35 /s, pitch 0.35 /s, yaw 0.002 /s |

## Known limits

- **The propeller table starts at J = 0.** JSBSim clamps it, so a descending or sideways-tilting rotor sees the static thrust: descents need the hover throttle, and the rotors' roll and pitch damping is about half of what a table to negative J would give (0.35 /s measured; about 0.65 /s by hand). Against PX4's control the difference is small, but a real vehicle's model should extend the table. Kept as JSBSim has it on purpose: this vehicle is for the pipeline.
- **Three contact points, close to the CG.** The edges of JSBSim's contact triangle pass 4.5 cm from the CG, so about 17° of tilt on the ground tips it over. With the false acceleration simhost sent on the ground until v2.1.2 (docs/architecture.md, known limits) PX4's land mode, started on the ground, tipped it in 4 of 120 SITL runs; normal landings did not (60 of 60).
- **No rotor drag, flapping, ground effect, vortex ring, rotor interaction or battery sag.** JSBSim's propeller uses the axial inflow only (docs/architecture.md, known limits).
- `DJI_9450.xml` has `version="1.1"`, so its gyroscopic moment has the right sign. A propeller file without a version gets JSBSim's legacy wrong sign (`FGPropeller.h`); `vehicles/testbird/Engines/APC_18x8E.xml` is one.
- simhost runs at 250 Hz; PX4's multirotor default is `IMU_GYRO_RATEMAX` 800. Rate-loop gains tuned here do not carry over to a real vehicle.
