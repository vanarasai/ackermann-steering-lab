# Ackermann guidelines — runtime C# algorithm

`AckermannGuidelines.cs` is a self-contained, engine-independent C# file (System only — no Unity, no JSON, no editor code). Drop it into your project, change any parameter at runtime, and draw the result with your own renderer.

```csharp
var engine = new AckermannGuidelineEngine();
var p = engine.Params;            // every tweakable variable lives here
p.Wheelbase = 2500;               // change anything, any time
p.SteerInput = SteerInput.SteeringWheelAngle;

// every frame
p.SteeringWheelAngle = canSwa;    // live input
if (engine.Update())              // true only when something changed
    myRenderer.Upload(engine.Mesh);
```

| File | What it is |
|---|---|
| `AckermannGuidelines.cs` | The algorithm: parameters, solver, AVM driving tube / static guidelines, triangulation, and `TrajectoryGuidelines` for your own wheel trajectories |
| `Example_CustomEngine.cs` | How to feed it into your own render loop (triangles or polylines) |
| `Example_RawValues.cs` | Values only, no mesh: draw the polylines / points / angles with your own code |
| `SimpleWheelTrajectories.cs` | **Minimal standalone version** (~100 lines, no other file needed): parameters as plain variables and one `Generate(steeringWheelAngle)` that fills X/Y arrays for the four wheel trajectories |
| `AckermannRuntimeExample.cs` | Same thing as a runtime-only Unity script (compiled only inside Unity) |

## Pipeline (what `Update()` does)

1. **Input → centre steer angle δ** — road-wheel angle directly, or steering-wheel angle through `SwaTable` (linear lookup) or `SteeringRatio`; `SwaSign` flips ISO 8855 (+ = left) to this algorithm's + = right. Clamped to `MaxSteer`.
2. **Solve** (`AckermannMath.Solve`) — bicycle model: rear angle `δr = −RearSteerRatio·δ`, turn centre `Xc = L / (tan δ − tan δr)`, `Yc = −Xc·tan δr`. Each wheel's ideal angle `atan((y − Yc)/(Xc − x))` is blended with the centre angle by `AckermannPct`.
3. **Paths** — a body point moves rigidly about the turn centre: rotation `θ = OmegaSign · distance / R_rearAxle` (`MovePoint`).
4. **AVM driving tube** (`Tube`) — width = `AvmVehicleWidth + 2·TubeMargin`, ends on the bumper line at the final pose (bumper centre has travelled `TubeLength`). *From wheels* (default): the outer line starts at the front wheel (front axle), the inner line at the rear wheel (rear axle); each line follows its wheel's path and eases smoothly out to its side's bumper corner at the final pose, so the two curve ends are always exactly `AvmVehicleWidth + 2·TubeMargin` apart, at every steer angle, forward and reverse. *Swept envelope*: inner edge = exact edge of the swept area — arc of the body point nearest the turn centre (rear-wheel cut-in) while the car turns, then the car's side at the final pose, which is tangent to the arc (smooth join). Outer edge = arc of the outermost corner; when it starts behind the bumper (front swing while reversing) the arc runs on to the final bumper line — slightly wider than the exact sweep, i.e. on the safe side, and without a kink. *Bumper corners*: arcs of the two bumper corners.
5. **Static guidelines** (`StaticGuides`) — straight lines from the bumper, coloured zones split at `StaticMarks`, cross lines and inward markers.
6. **Draw items → triangles** (`MeshBuilder`) — thick lines become quad strips, dashed lines are split, tyre tracks are filled ribbons, the turn centre is a disc. Items are sorted by `Layer` (draw in index order).

## Using your own wheel trajectories

If you already have a function that predicts where each wheel goes (any vehicle model, steering that changes while driving, measured data, …), skip the built-in kinematics and let `TrajectoryGuidelines` build the driving tube from your points:

```csharp
// Your function: positions of the 4 wheel centres, sampled TOGETHER (index i = same instant),
// vehicle frame at the current pose (mm, x right, y forward, origin rear-axle centre), in driving order.
List<Vec2> fl = ..., fr = ..., rl = ..., rr = ...;   // make them longer than the tube (e.g. 8–10 m)

var ts = new TrajectoryTubeSettings {
    VehicleWidth = 1850, Margin = 100,          // tube width = 1850 + 2*100
    FrontBumperY = 3800, RearBumperY = -1050,   // bumper lines, from the rear-axle centre
    TubeLength = 3000, Thickness = 80,
};
var mesh = new GuidelineMesh();
TubeResult tube = TrajectoryGuidelines.BuildFromTrajectories(fl, fr, rl, rr, ts, mesh);
myRenderer.Upload(mesh);   // same mesh format as engine.Mesh
```

What it does:
1. Works out the car's pose at every sample (rear-axle middle + heading) from the four wheels, and reads forward/reverse and the turn side from the points.
2. Finds the sample where the leading bumper centre has travelled `TubeLength` → the final bumper corners.
3. Outer line = path of the body point beside the outer front wheel, inner line = path of the body point beside the inner rear wheel, both at `VehicleWidth/2 + Margin` (straight: both from the bumper line). Each line follows its own path and is pushed sideways smoothly (in proportion to how much it has turned) so it ends exactly at its final bumper corner — the tube end is always `VehicleWidth + 2·Margin` wide.

Fed with the built-in model's own wheel paths it reproduces the built-in tube (start points exact, end points within 0.02 mm, whole line within about 6 mm across −38°…+38°, forward and reverse).

## Values only (no mesh)

Set `engine.BuildMesh = false` and read plain values after `engine.Update()` (all mm, vehicle frame):

- `engine.Tubes`: per direction, `Outer` / `Inner` polylines and the end line `EndA`–`EndB`
- `engine.Items`: everything with its style (`Kind`, `Points`, `Points2` for tyre-track bands, `WidthMm`, `Color`, `Dashed`/`DashMm`/`GapMm`, `Centre`/`RadiusMm` for the turn centre), already in draw order
- `engine.Solution`: δ, per-wheel angles, turn centre, turning radius
- Your own trajectories: `TrajectoryGuidelines.BuildTube(fl, fr, rl, rr, settings)` returns just the tube lines

See `Example_RawValues.cs`.

## Output

- `engine.Items` — polylines with colour, width (mm), dash style, kind (`TubeOuter`, `TubeInner`, `StaticSide`, …), direction and wheel. Use these if your engine draws thick lines itself.
- `engine.Mesh` — `Positions` (mm), `Colors` (RGBA bytes), `Layers` (per vertex, use as a small lift or depth offset), `Indices` (clockwise seen from above). Render with alpha blending and no back-face culling.
- `engine.Solution` — turn centre, radius, per-wheel angles, kerb-to-kerb / wall-to-wall circles, swept width, off-tracking.
- `engine.Tubes` — the raw tube polylines and their outer / inner radii.
- `engine.Advance(pose, mm)` — moves a world pose along the current path (for driving the vehicle).

**Coordinates:** vehicle frame on the ground, millimetres. x = lateral (+ right), y = forward, origin = rear-axle centre. Steer angles + = right. Map to your engine's axes (Unity: `new Vector3(x * 0.001f, 0, y * 0.001f)`). For a camera overlay, transform these ground points with your camera extrinsics / intrinsics.

**Performance:** a rebuild is a few thousand points; `Update()` hashes the parameters and only rebuilds when something changed. Use `engine.Update(force: true)` to force it. Set `engine.BuildMesh = false` if you only use `Items`.

## Reference values (to check your integration)

Defaults (`new GuidelineParams()`: wheelbase 2850, tracks 1580 / 1600, overhangs 950 / 1050, body 1850, tyre 225, lock 38°), AVM width 1850, margin 100, tube length 3000, `TubeShape = SweptEnvelope`:

| Input | δ | Turn centre (mm) | R rear axle | FL / FR | Tube fwd R outer / inner | Tube fwd end line A → B |
|---|---|---|---|---|---|---|
| `SteerAngle = 25`, Ackermann 100 % | 25.000° | (6111.8, 0) | 6111.8 | 22.437° / 28.170° | 8085.5 / 5086.8 | (1124.7, 6364.2) → (2999.1, 5534.2) |
| `SteerAngle = −20`, Ackermann 80 % | −20.000° | (−7830.3, 0) | 7830.3 | −21.631° / −18.636° | 9636.2 / 6805.3 | (−2709.3, 5876.0) → (−779.9, 6568.7) |

Backward tube at 25°: end line (−1053.9, −3745.2) → (2097.1, −3295.5). Steering-wheel input: `SwaTable = {(0,0), (540,36)}`, `SwaSign = PlusIsLeftISO8855`, `SteeringWheelAngle = 300` → δ = −20.0° (left).

These match the web page, the Blender add-on and the exported C++ header.
