# Predicted Vehicles — Setup

FishNet 4.7.2 (prediction v2), Unity 6000.3, new Input System.

## Scripts

Everything a vehicle needs is in this folder (`Vehicles.asmdef`) and depends on nothing outside it.

```
PredictedVehicle             <- rigidbody setup, network settings, input fallback, reconcile interval
├── GroundVehicleController  <- wheels, suspension, anti-roll, kerbs and edges, friction solver
│   ├── TankPredictionController     <- two tracks, skid steer, drivetrain
│   └── WheeledPredictionController  <- steering, open differentials
└── DronePredictionController        <- arcade flight
```

## Input

Controllers don't read the keyboard. Each has its own `SetInput`, and whatever drives the vehicle
calls it; the input holds until set again:

- ground (tank, wheeled): `SetInput(float throttle, float steer, bool brake)`
- drone: `SetInput(Vector2 move, float lift, bool boost, float heading = NaN)`; heading is world
  yaw in degrees, and leaving it out keeps the current one.

Only the machine that controls the vehicle uses it: the owning client, or the server when nobody
owns it (an AI or server-driven vehicle). Set anywhere else it is ignored. Axes are clamped to
-1..1, on the server too, so a client can't ask for more than full.

`KeyboardVehicleInput` (on every ground vehicle and drone prefab) is the keyboard source: W/S throttle, A/D steer,
Space brake or climb, Left Ctrl/C descend, Left Shift boost, heading from the camera (Left Alt to
free-look). Remove or disable it to drive a vehicle from something else. Aiming (`NetworkAimRotator`),
target lock and vehicle switching still read the mouse and keys themselves.

Each concrete controller owns its own input and reconcile data and its `[Replicate]` /
`[Reconcile]` methods: FishNet generates code for those per concrete class, so they can't be shared.
`DeterministicWheel` is one wheel or road wheel; `TankTrack` draws the track belt (looks only).

## 1. Scene managers (do this first)

On your `NetworkManager` object:

- **TimeManager → Physics Mode = `TimeManager`**. This is mandatory. The default is `Unity`,
  which runs physics in `FixedUpdate` decoupled from ticks — reconciliation then replays ticks
  without re-simulating physics and the tank desyncs. This is the single most common cause of
  "prediction doesn't work" and it fails quietly.
- **TimeManager → Tick Rate**: 30–60. Higher costs CPU on replay but tightens the sim.
- **PredictionManager → State Interpolation**: 2 is a good default. Raise to 3–4 for players on
  poor connections; this trades responsiveness for smoothness on spectated tanks.
- **PredictionManager → State Order**: `Appended` (default) is correct here.

## 2. Layers

Set the wheels' `Ground Mask` to your terrain/level layers. Self-hits are filtered by
rigidbody regardless, so a wrong mask can't make the tank ride its own hull — but a tight mask
is still cheaper and avoids picking up props you didn't intend to drive on.

## 3. Prefab hierarchy

```
Tank                         <- NetworkObject, Rigidbody, TankPredictionController, hull Collider
├── Wheels                   <- anchors ONLY, no renderers
│   ├── L0 ... L5            <- DeterministicWheel, Side = Left
│   └── R0 ... R5            <- DeterministicWheel, Side = Right
└── Graphical                <- assign as NetworkObject's "Graphical Object"
    ├── Hull_Mesh
    └── Wheel_L0 ... R5      <- assign each to its wheel's "Visual" field
```

Two rules that matter:

- `DeterministicWheel` components go **under the rigidbody root**, never under `Graphical`.
  The graphical object is offset every frame by prediction smoothing; casting from it would
  feed smoothing error back into the physics.
- Wheel *meshes* go under `Graphical` so they inherit that smoothing. This is why the wheel
  anchor and the wheel visual are two different transforms.

Place each wheel anchor at the hub's **fully compressed** position — the hub hangs down from
there by up to `Suspension Travel`. Select a wheel to see its gizmo: a wire cylinder at the
wheel's current position on its travel line, plus the arrows for its kerb resistance.

## 4. NetworkObject settings

- `Enable Prediction` = true
- `Prediction Type` = `Rigidbody`
- `Graphical Object` = the `Graphical` child
- **`Enable State Forwarding` = true** — this makes spectators run the same replicates as the
  owner rather than being lerped by a NetworkTransform. For a physics vehicle it is the
  difference between spectated tanks looking correct and looking like they're on ice.
- **`Owner Interpolation` = 2 or 3** (default is 1). This is how many ticks the graphical
  object blends a reconcile correction over. At 1 the correction lands almost immediately,
  which reads as a snap on attitude changes like the nose lifting under acceleration. 2–3 costs
  a barely perceptible amount of responsiveness and smooths the blend out.
- `Adaptive Interpolation` = on, `Spectator Interpolation` = 2+ for spectated tanks.
- Leave `Enable Teleport` **off**. With it on, any correction past the threshold skips
  smoothing entirely and hard-snaps the graphics.

## 5. Rigidbody

- Mass ≈ 20000 for a medium tank (the force defaults assume this order of magnitude).
- **Interpolation = None.** `Awake()` enforces this, because Unity's interpolation applies a
  second offset that fights FishNet's smoother and shows up as low-frequency wobble.
- Collision Detection = `Continuous Dynamic`.
- Leave Drag/Angular Drag at 0 — the wheel model and `Airborne Angular Damping` handle it.

## 6. Tuning

### Vehicle Tuner (start here for a new vehicle)

**Tools > Vehicles > Vehicle Tuner** sets the values that depend on a vehicle's size and
layout, so a tank or wheeled vehicle you built yourself drives like the ones in this project.

1. Select the vehicle (a prefab or a scene object). The window shows what it measured: mass,
   wheels per side, track width and length, plus warnings such as a wheel with no Side set or
   one rotated away from the hull's forward.
2. Press **Tune (test drive)**. It works out values from the reference vehicles (Tank.prefab
   and Wheeled_4x4.prefab), scaled to this vehicle. Then it drives a hidden copy: settle,
   accelerate, turn or pivot, fast turn and brake. It adjusts anything that fails, up to 5
   rounds. Your vehicle isn't changed yet.
3. Read the proposed values, with the reason for each, and the before → tuned test drive. Press
   **Apply** to write them in one undoable step.

It sets:
- inertia (it turns off Automatic Tensor; Unity's automatic value comes from the colliders and
  is the usual cause of a vehicle that slides like it's on ice, or is slow to start a pivot and
  then spins too fast);
- centre of mass height, drive force per wheel, anti-roll and damping ratio;
- pivot speed and grips, for tanks;
- per-wheel step resistance and track runs.

It never changes mass, speeds, acceleration, steering, drift feel, friction or rest
compression. Those are your vehicle's character, not its size.

### By hand

`Auto Calibrate Suspension` is on by default and derives every wheel's spring and damper from
hull mass on start, so `Spring Strength` and `Damper Strength` in the inspector are ignored
unless you turn it off. Tune with these instead:

- `Target Rest Compression` (0.35): where the hull sits at rest. Lower rides higher and keeps
  more travel for bumps; higher rides lower and bottoms out sooner.
- `Suspension Damping Ratio` (0.7): 1.0 is critically damped, lower is bouncier.

Turn auto-calibration off only if you want per-wheel spring rates (e.g. stiffer at the front).
You'll get a console warning with a recommended value if your hand-tuned springs can't carry
the hull.

Then:

- `Traction Response` / `Lateral Grip`: lower both if the tank shudders or rings at speed.
  Lower `Lateral Grip` specifically to let it drift on hard turns.
- `Friction Coefficient` caps total grip against suspension load — lower it for mud/ice.
- `Center Of Mass Offset`: pull down until the tank stops tipping in pivots. This does more
  for stability than any other single value.

## How wheels are kept out of the ground

Five independent layers, so no single one has to be perfect:

1. **The cast starts above the anchor**, never at it — by `wheel radius + Cast Lift Margin`.
   Unity's `SphereCast` does not reliably report colliders the sphere already overlaps at the
   start; it usually returns *no hit*. A cast centred on the anchor starts overlapping as soon
   as ground comes within one radius, which is normal under load, so the wheel read as
   airborne, applied no suspension force, and sank further every tick. Starting clear of the
   wheel means the sweep is always outside the ground at t=0.
2. **Negative hub travel is legal.** Ground above the anchor reports `Compression > 1` instead
   of "no contact", so intrusion produces a *stronger* push-out rather than nothing at all.
   `Bump Stop Multiplier` (10×) is how hard that ramps.
3. **Inward velocity is cancelled on contact.** Spring force is second-order — the wheel keeps
   descending for several ticks before it reverses, digging deeper each one. Killing the
   inward velocity component directly makes intrusion strictly non-worsening.
4. **Cast length scales with speed.** Each cast adds the distance that wheel travels in one
   tick. At 12 m/s on a 30 Hz tick that's 0.4 m against 0.35 m of travel — without this,
   ground rising faster than suspension travel is simply missed.
5. **Hard lift as a last resort.** Past `Depenetration Threshold` (8 cm) the hull is moved out
   directly, capped at `Max Depenetration Per Tick`. This is what rescues a spawn overlapping
   the floor or a collider that moved into the tank — cases forces can't fix in time. It is
   derived purely from reconciled state, so replays compute the same lift.

Also: wall and backface hits are rejected (normal must face the suspension axis), and hits
belonging to the tank's own rigidbody are filtered out of the cast results.

## Rotational jitter on clients (but not the host)

If the hull shows continuous rotational micro-jitter, or attitude changes like the nose lifting
under acceleration snap instead of easing, and it only happens on clients — the cause is
quaternion compression, not the physics.

FishNet's default `AutoPackType.Packed` compresses the hull rotation to 32 bits
(smallest-three, 10 bits per axis), quantizing it to roughly **0.16°**. Because a reconcile
lands every tick, that error is re-applied continuously: even a perfectly predicted client gets
nudged to a slightly different rotation every single tick. Position is already sent as full
floats, which is why the artifact is purely rotational.

The host never serializes its own state, so it never sees this — which is exactly why it looks
smooth when hosting and wrong on a client.

`High Precision Rotation` (on by default) sends the quaternion unpacked. Cost is 12 extra bytes
per reconcile, about 360 B/s per tank at a 30 Hz tick. Turn it off only if you are sending a
very large number of vehicles and have measured that it matters.

The second half of a snappy correction is `Owner Interpolation` on the NetworkObject — see
section 4. Fix the packing first; it is the one that causes *continuous* jitter.

## Scaling: lowering replay cost

Replay cost is the thing that limits how many tanks you can run. Every reconcile the client
receives forces it to re-run every tick since that state — all wheel casts, every time. At 12
wheels and a typical 2–6 tick replay depth that's up to ~72 sphere casts per tank per frame.

**Critically, you cannot cheapen the simulation during a replay.** A replayed tick must produce
bit-identical results to the original or reconciliation breaks. So no LOD, no cheaper casts, no
skipping wheels on replay. All the savings have to come from replaying *less often* or from
each tick being cheaper *always*.

In rough order of value:

1. **`Server Reconcile Interval`** (on this component). The server sends a reconcile every Nth
   tick instead of every tick. 2 roughly halves both replay work and bandwidth. This is by far
   the biggest lever. Above 3 the owner starts predicting noticeably far ahead of corrections,
   so corrections get larger when they do land.
2. **Fewer wheels.** Cost is linear. Six road wheels look nearly identical to twelve once the
   track mesh hides them, and halves the cast count.
3. **Turn off `Use Sphere Cast`** on wheels. Roughly 2× cheaper per cast. You lose some
   smoothness over rubble and gaps, so it's a fidelity trade, not free.
4. **`PredictionManager → Reduce Reconciles With Framerate`** — leave this on. It already skips
   reconciles when a client is struggling.
5. **Batch casts with `RaycastCommand`** (Unity Jobs). Real win at high tank counts, but a
   significant rewrite — the casts have to be gathered across all tanks and resolved in one
   scheduled batch, which restructures the tick loop. Only worth it past ~20 tanks.

Non-obvious: raising the tick rate multiplies this cost twice over — more ticks per second
*and* deeper replays for the same latency. 30 Hz is usually the right call for vehicles.

## Reaction forces

`Apply Reaction Forces` (Ground Contact section) makes wheels push back on non-kinematic rigidbodies
they rest on, so the tank sinks a raft or shoves debris instead of standing on it weightlessly.

These are deliberately applied **only outside a replay**. The bodies being pushed aren't part of
this tank's reconciliation — FishNet rewinds the tank, not the crate under its tracks. A
reconcile replays several ticks in one frame, so pushing during a replay would apply the same
shove three or four times and fling whatever you're standing on.

Caveat: pushing another *predicted* object goes straight to its Rigidbody rather than through
its own `PredictionRigidbody`, so that object's reconcile is what makes it converge. Fine for
props; if you need tank-on-tank pushing to feel exact, route it through the other object's
`PredictionRigidbody` instead.

## Kerbs, steps and walls

A wheel meeting an edge is held back rather than popping up on top of it the moment its cast
reaches it:

- `Obstacle Resistance` (controller, 0.2) is how hard an edge holds a tyre back. 1 is a rigid
  edge; lower lets the tyre push in and ride up more softly.
- `Edge Climb Grip` (controller) is the grip a turning wheel has against the edge it's pressed
  into, so a driven wheel claws its way up. `Edge Grip Multiplier` is the grip on a corner too
  steep to roll onto.
- `Resistance Ahead` / `Resistance Behind` (per wheel, 0 to 1) scale that for edges in front of
  and behind the wheel. On a tank only the front road wheel needs Ahead and the rear one Behind:
  the track rides over edges as one belt and the other wheels follow it up. Edges at a wheel's
  side push it sideways either way.

## Tracks

- `Track Flex Angle` (tank controller, 15°) is how far the track may bend between neighbouring
  road wheels. A wheel riding up on a rock lifts the wheels either side of it, so the load
  spreads along the track. 0 lets every wheel move on its own.
- `Visual Slip Deadzone` (tank controller, looks only) keeps a grounded belt still on the ground:
  the links run at the hull's ground speed, and slip shows only past this many m/s.

`TankTrack` draws the belt and never touches the simulation:

- **Obstacle Wrap**: with `Wrap Obstacles` on, the lower run wraps over rocks and edges under it
  instead of passing through them.
- **Tension**: the belt is a fixed length, sized at ride height. When the wheels compress it
  slackens and the top run droops; when they hang or the belt wraps an obstacle it tightens.
  `Top Run Sag` is the droop at rest, `Max Top Run Sag` the most it may droop, and
  `Stretch Allowance` how much it may stretch over an obstacle before the wrap eases flatter.
  The droop falls and lifts as if under gravity (`Sag Gravity`), at up to `Sag Speed`.

## Advanced drivetrain

`Advanced Drivetrain` (off by default) swaps the flat speed/force limits for an engine, torque
curve and automatic gearbox. Nothing above it needs retuning — traction, suspension and steering
are unchanged. It only changes *where the force limit comes from*.

What changes when it's on:

- Top speed is capped by the current gear, not `Max Speed` (whichever is lower wins).
- Available drive force comes from `torque × gear × final drive ÷ wheel radius`, replacing
  `Max Track Force Per Wheel`. A high gear physically can't pull away from a standstill.
- Track spool rate becomes the acceleration the engine can actually produce, so low gears pull
  hard and high gears feel lazy without tuning anything.
- Torque drops to zero while shifting, so you feel the clutch.

**Tuning, in order.** Most of the settings you can ignore:

1. `Peak Torque` — the one number that matters. Raise if the tank feels gutless.
2. `Gear Ratios` — more entries means more shifts. Highest (slowest, strongest) first.
3. `Shift Up Rpm` / `Shift Down Rpm` — keep these well apart or the gearbox hunts between gears.
4. `Torque Curve` — only if you want a specific engine character. The default is diesel-ish:
   strong low down, tapering at the top.

Three extra values are reconciled (RPM, gear, shift-end tick) — about 9 bytes. They're sent
even in simple mode, which is a negligible cost not worth branching for.

**For audio and UI**, the component exposes `EngineRpm`, `Gear`, `IsShifting` and `EngineLoad`
(0–1 across the rev range). `EngineLoad` is what you want for driving audio pitch.

## Wheeled vehicles

Use `WheeledPredictionController` instead of `TankPredictionController`, and tick **Steerable** on the wheels that turn.
The ground model (suspension, push caps, solid tyres, networking, reconciliation) works the same as the tanks.

- Steering: the Steerable wheels turn about one shared turning point level with the fixed axles
  (Ackermann), so steered wheels behind the fixed ones counter-steer. The lock narrows with
  speed to what the tyres can hold (**Steer Limit Grip**).
- Drive: the engine's push is shared evenly between grounded wheels (open differentials), and a
  wheel that cannot grip its share passes it to the others. Brakes share by load. No wheel is
  asked for more than 80% of its grip, so braking or accelerating in a turn keeps side grip.
- The steering angle is part of the reconcile data.

**Tools > Tanks > Build Wheeled Vehicles** builds Wheeled_4x4, _8x8, _12x12 and _16x16 from
Tank.prefab and gives all seven vehicles one switch list: keys 1-3 are the tanks, 4-7 the wheeled ones.
Re-run it after tuning Tank.prefab.

## Drone

`Tools > Tanks > Build Drone` builds `Assets/Drone.prefab` from Tank.prefab and adds it to every
vehicle's switch list as key 8. It is flown by `DronePredictionController` (prediction v2, only the
rigidbody is reconciled) and looks through the same `AimCamera`:

- Mouse looks; the drone turns to face where the camera points. Hold Left Alt to look around without turning it.
- W/S forward and back, A/D sideways, Space climb, Left Ctrl or C descend, Left Shift boost. Let go and it hovers.
- F5 swaps third person and first person. In first person the camera sits in the gimbal under the nose and the
  drone's own model is hidden (its shadow stays).
- The gimbal is a `NetworkAimRotator`, so other players see where the operator is looking. Q locks on as usual.

Speeds, acceleration and turn rate are on the controller. Its Network settings (including
`Server Reconcile Interval`) are the same as the ground vehicles'. Switching from the drone to a ground vehicle puts the
new vehicle on the ground under it.

## Race track

**Tools > Race Track > Build** (`Editor/RaceTrackBuilder.cs`) lays a 2.6 km loop round the map:
a 14 m road with banked, kerbed corners and 25 obstacle sections, each signed. The start line is
just in front of the spawn points, and the road runs east from there. Every vehicle can drive all of it.
At the jump, the right-hand table suits everything, and the left-hand kicker is for the smaller vehicles.

- Sections are methods in the builder, each one a height for each point on it. The builder places
  them wherever the road is straight enough for them. To move the track, edit `ControlPoints`.
- Building cuts the terrain under the road. The terrain from before the first build is kept in
  `Environment/RaceTrack/TerrainBeforeRaceTrack.bytes` and restored on every rebuild, so terrain
  edits made after that first build are lost when it rebuilds. **Remove** takes the track
  away and restores that terrain.
- `RaceTrack/RacingLine` is a hidden LineRenderer round the lap, with the line to take through the
  jump and the slalom, ready for a bot or an AI driver.

## Why not WheelCollider

WheelCollider keeps internal solver state that can't be read, snapshotted or restored. FishNet
reconciliation replays ticks, and on replay a WheelCollider resumes from whatever state it
happened to be in rather than the state that tick originally started from — so it desyncs.

`DeterministicWheel` holds **zero** simulation state between ticks. Every value is recomputed
each tick from the rigidbody pose and the static world, both of which FishNet already
reconciles. Suspension damping is read from rigidbody velocity at the hub rather than from
frame-to-frame compression change, specifically to avoid storing a previous-tick value.

Total reconciled state is the `RigidbodyState` plus two floats (the track speeds). Per-wheel
forces cost no bandwidth — `PredictionRigidbody` stopped serializing
pending forces, and `Simulate()` drains them during the tick anyway, before `CreateReconcile()`
runs in post-tick.

## Determinism rules if you extend this

- Use `(float)TimeManager.TickDelta`, never `Time.deltaTime`, in anything reachable from
  a `[Replicate]` method (`RunTank`, `RunVehicle`, `RunDrone`).
- No `Random`, `Time.time`, or frame-rate-dependent values in the tick path.
- Push the hull only through `PredictedVehicle`'s pending forces: `AddPendingForce`,
  `AddPendingForceAtPosition`, `AddPendingTorque`, and `AddGravity` (the Rigidbody's Use Gravity
  box decides whether it applies; Unity's own gravity is switched off at Awake). End the replicate
  with `SimulateForces()`, which applies the sums, clears them and steps the body. `PendingForce`
  and `PendingTorque` hold what is queued so far, which the ground friction solver reads.
- Any new field that persists across ticks and affects the simulation **must** be added to
  that vehicle's reconcile data (`TankReconcileData`, `WheeledReconcileData`, `DroneReconcileData`). If you skip this it will look fine in a local host test and drift only
  under real latency.
- Visual-only state (spin angle, smoothed suspension) stays out of reconcile — it lives in the
  `Visuals` region and never writes back to simulation fields.
