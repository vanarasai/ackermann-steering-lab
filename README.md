# Ackermann Steering Lab

An interactive Three.js tool for exploring Ackermann steering geometry. It draws the path of all four wheels, the turn centre and the swept envelope of the vehicle, and exports the tuned geometry as a header-only C++ file.

Everything runs in one HTML file — no build step.

![Top view: tyre tracks for all four wheels, lines to the turn centre and the swept envelope](docs/screenshots/hero-top-view.png)

## Screenshots

| 3D view | Ackermann scrub + rear-wheel steer |
|---|---|
| ![3D view of an SUV turning left](docs/screenshots/3d-view.png) | ![55 % Ackermann with counter-phase rear steer, showing ideal vs actual wheel angles](docs/screenshots/ackermann-scrub-rear-steer.png) |
| **City bus at full lock — outer-front and inner-rear paths** | **C++ export** |
| ![City bus full circle with swept envelope and results panel](docs/screenshots/bus-swept-envelope.png) | ![Generated ackermann_steering.hpp in the export dialog](docs/screenshots/cpp-export.png) |

## Run it

Open `ackermann-steering.html` in a browser (it loads Three.js from a CDN, so you need an internet connection), or serve the folder:

```bash
python3 -m http.server 8000
```

then open <http://localhost:8000/ackermann-steering.html>.

## Features

- **Per-wheel guidelines** — tyre tracks, wheel-centre paths, lines to the turn centre and wheel axle lines for FL, FR, RL and RR.
- **Show / hide wheels** by position (FL/FR/RL/RR) or by turn side (inner/outer front/rear), so the selection stays consistent when you steer left or right.
- **Body corner paths and swept envelope**, with kerb-to-kerb and wall-to-wall turning circles.
- **Adjustable vehicle** (all lengths in mm): wheelbase, front/rear track, overhangs, body width/height, wheel diameter, tyre width.
- **Adjustable steering**: steer angle, max lock, Ackermann % (−50 % anti-Ackermann to 150 %), rear-wheel steer ratio (counter- or in-phase), steering ratio.
- **Presets**: sedan, compact hatch, SUV, city bus, small robot.
- **Top (2D) and 3D views**, animated drive along the path, adjustable grid spacing and ground offset.
- **Export C++** — generates `ackermann_steering.hpp` with your parameters.

### Controls

| Input | Action |
|---|---|
| Drag / scroll | Pan / zoom (top view) · orbit (3D view) |
| ← / → | Steer left / right |
| Space | Play / pause the drive animation |
| F | Fit view |

### Shareable links

Any parameter can be set from the URL hash, which is handy for sharing a configuration:

```
ackermann-steering.html#preset=SUV&steer=-28&ackermann=80&view=3D
```

Keys match the parameter names in the source (`steer`, `maxSteer`, `ackermann`, `rearSteerRatio`, `wheelbase`, `trackFront`, … all lengths in mm). Extras: `gui=closed`, `hud=closed`, `export=1`.

## C++ export

The **⬇ Export C++ code** button produces a header-only, C++11 file containing:

- `kVehicle` — your current parameters (mm, degrees)
- `computeSteering(steer_deg)` — per-wheel steer angles, ideal angles, path radii, inner/outer flags, turn centre, turn radius, steering-wheel angle, turning circles and swept width
- `steerForRadius(radius_mm)` — inverse: steer angle for a wanted turn radius
- `kWheelAngleTable` — pre-computed wheel angles for every whole degree of steer (handy on microcontrollers)

Build the included demo:

```bash
g++ -std=c++11 -DACKERMANN_EXAMPLE_MAIN -x c++ ackermann_steering.hpp -o demo && ./demo
```

## Conventions and model

- Vehicle frame: x = lateral (+ right), y = forward, origin = rear-axle centre.
- Steer sign: + = right, − = left.
- Low-speed rigid-body kinematics about a single (bicycle-model) turn centre, no tyre slip. With Ackermann ≠ 100 % the per-wheel "error" is the scrub angle against the ideal.

## License

[MIT](LICENSE)
