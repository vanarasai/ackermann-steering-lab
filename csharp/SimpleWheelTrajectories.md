# How `SimpleWheelTrajectories.cs` works

[`SimpleWheelTrajectories.cs`](SimpleWheelTrajectories.cs) turns a steering-wheel angle into the trajectories of all four wheels. It is one self-contained file (~100 lines, no structs, no other files needed).

```csharp
var t = new SimpleWheelTrajectories();
t.Wheelbase = 2500;            // parameters are plain variables
t.SteeringRatio = 15;
t.PositiveIsLeft = true;       // if your steering-wheel angle is + = left
t.Generate(steeringWheelAngle);

for (int i = 0; i < t.FLx.Length; i++)
{
    double x = t.FLx[i], y = t.FLy[i];   // front-left point i, in mm
    // ... your own drawing
}
// also t.FRx/FRy, t.RLx/RLy, t.RRx/RRy
```

## The idea

![Turn geometry](simple-geometry.svg)

*Left turn. Orange arcs = front-wheel trajectories (`FLx/FLy`, `FRx/FRy`), grey dashed = rear-wheel trajectories (`RLx/RLy`, `RRx/RRy`). All four are circles around the same turn centre; each front wheel points along its own arc.*

At low speed the tyres don't slide, so the whole car turns around **one point** — the turn centre — which lies on the rear-axle line. Every wheel therefore moves on a circle around that point. The code finds that point and swings the four wheels around it.

**In three lines:** road-wheel angle = SWA ÷ ratio → turn centre = wheelbase ÷ tan(angle) → each wheel rotates around the turn centre by distance ÷ radius.

---

## 1. Parameters ([line 17](SimpleWheelTrajectories.cs#L17))

```csharp
public double Wheelbase = 2850;      // rear axle to front axle
public double TrackFront = 1580;     // front wheel centre to wheel centre
public double TrackRear = 1600;      // rear wheel centre to wheel centre
public double SteeringRatio = 15;    // steering-wheel degrees per road-wheel degree
public double MaxRoadWheelAngle = 38;// steering lock
public bool PositiveIsLeft = false;  // see "PositiveIsLeft" below
public bool Reverse = false;         // true = paths go backwards
public double PathLength = 5000;     // how far each path goes
public double Step = 50;             // distance between points
```

Plain variables with default values. Change any of them, then call `Generate` again.

## 2. Results ([line 28](SimpleWheelTrajectories.cs#L28))

```csharp
public double[] FLx, FLy, FRx, FRy, RLx, RLy, RRx, RRy;
```

Each wheel has two arrays: X and Y. Point `i` of the front-left wheel is `(FLx[i], FLy[i])`.

**Coordinate system:** the origin `(0, 0)` is the middle of the rear axle, x points right, y points forward, units are millimetres. At the start the front-left wheel is at `(−TrackFront/2, Wheelbase)`, e.g. `(−790, 2850)`.

Also filled: `RoadWheelAngle`, `FrontLeftAngle`, `FrontRightAngle`, `TurnCentreX`, `TurnRadius`.

## 3. Step 1 — steering wheel → road wheel ([line 37](SimpleWheelTrajectories.cs#L37))

```csharp
double delta = steeringWheelAngle / SteeringRatio;   // e.g. 300° / 15 = 20°
if (PositiveIsLeft) delta = -delta;                  // inside this code, + always means right
delta = Math.Max(-MaxRoadWheelAngle, Math.Min(MaxRoadWheelAngle, delta));   // never past the lock
```

`delta` (δ) is the angle of an imaginary single front wheel in the middle of the car (the "bicycle model"). The two real front wheels get their own angles in step 2.

## 4. Making the arrays ([line 43](SimpleWheelTrajectories.cs#L43))

```csharp
int count = (int)Math.Ceiling(PathLength / Step) + 1;   // 5000 / 50 + 1 = 101 points
double direction = Reverse ? -1 : 1;
```

Allocates the eight arrays. `direction` decides forward or backward.

## 5. Driving straight ([line 50](SimpleWheelTrajectories.cs#L50))

If δ is (almost) zero there is no turn centre — it is infinitely far away — so each wheel just moves along y:

```csharp
FLx[i] = -TrackFront / 2;   FLy[i] = Wheelbase + d;    // x stays, y grows by d
```

## 6. Step 2 — the turn centre ([line 66](SimpleWheelTrajectories.cs#L66))

```csharp
double cx = Wheelbase / Math.Tan(rad);   // e.g. 2850 / tan(20°) = 7830 mm
TurnRadius = Math.Abs(cx);
```

The line from the front wheel to the turn centre must be at 90° to the wheel. That makes a right-angled triangle with height `L` (wheelbase) and base `cx`, so `tan δ = L / cx`. Positive `cx` = centre on the right (right turn), negative = left.

Front wheel angles ([line 72](SimpleWheelTrajectories.cs#L72)) use the same triangle, measured from each wheel's own position:

```csharp
FrontLeftAngle  = atan(Wheelbase / (cx + TrackFront / 2));
FrontRightAngle = atan(Wheelbase / (cx - TrackFront / 2));
```

The wheel closer to the turn centre has a smaller base, so a larger angle — that is Ackermann steering (the inner wheel turns more). These angles are for information only; the trajectories don't use them.

## 7. Step 3 — swinging the wheels ([line 76](SimpleWheelTrajectories.cs#L76))

```csharp
double spin = cx > 0 ? -1 : 1;           // right turn = clockwise, left turn = counter-clockwise
for (int i = 0; i < count; i++)
{
    double d = direction * i * Step;      // distance travelled so far (rear-axle middle)
    double a = spin * d / TurnRadius;     // rotation angle = distance / radius (radians)
    double c = Math.Cos(a), s = Math.Sin(a);
    Rotate(-TrackFront / 2, Wheelbase, cx, c, s, out FLx[i], out FLy[i]);   // front-left start, rotated
    ...                                                                     // same for the other three
}
```

For every distance `d`, the car has turned by `a = d / R` radians (one full circle `2πR` = one full turn `2π`). Every wheel is turned by that **same angle** around the turn centre — each ends up on its own circle because each sits at a different distance from the centre.

## 8. `Rotate` ([line 92](SimpleWheelTrajectories.cs#L92))

```csharp
double dx = x - cx;            // position relative to the turn centre
rx = cx + dx * c - y * s;      // standard 2D rotation, then move back
ry = dx * s + y * c;
```

The textbook 2D rotation, applied around `(cx, 0)` instead of the origin (the turn centre is on the rear-axle line, so its y is 0).

---

## `PositiveIsLeft`

Tells the code **which way a positive steering-wheel angle turns**, because systems use opposite conventions:

| `PositiveIsLeft` | SWA +300° | SWA −300° | Typical source |
|---|---|---|---|
| `false` (default) | turns **right** | turns **left** | this code's internal convention |
| `true` | turns **left** | turns **right** | ISO 8855 — most vehicle CAN signals |

In the code it is one line — after it, everything works in **+ = right**:

```csharp
if (PositiveIsLeft) delta = -delta;
```

**How to set it:** turn the steering wheel **left** and look at your signal — value goes **up** → `true`; value goes **down** → `false`.
**Quick check:** `Generate(+300)` and look at `TurnCentreX` — negative means the turn centre is on the left.

## Limits of this simple version

- Uses one constant `SteeringRatio`. For a variable-ratio rack use a lookup table (see `AckermannGuidelines.cs`, `SwaTable`).
- Front-wheel angles are true Ackermann; real linkages differ slightly. This does **not** change the trajectories — the car turns around the same point either way.
- Low-speed model: no tyre slip, so it is accurate for parking speeds, not fast cornering.
