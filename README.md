# Ackermann Steering Lab

An interactive Three.js tool for exploring Ackermann steering geometry. It draws the path of all four wheels, the turn centre and the swept envelope of the vehicle, and exports the tuned geometry as a header-only C++ file.

Everything runs in one HTML file — no build step. There is also a **[Blender add-on](#blender-add-on)** with the same geometry, guidelines and C++ export.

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

## Blender add-on

The same tool as a Blender add-on: it builds the vehicle and every guideline as real Blender objects, so you can render them, animate the drive or use them as layout guides.

![Blender add-on: sidebar panel with steering, guideline toggles and live results](docs/screenshots/blender-addon-ui.png)

| Eevee render, top camera | Eevee render, SUV turning left |
|---|---|
| ![Top-view render of the sedan at 30° right steer](docs/screenshots/blender-render-top.jpg) | ![Perspective render of an SUV at 28° left steer](docs/screenshots/blender-render-3d.jpg) |

**Install (Blender 4.2 or newer):** download [`blender/ackermann_steering_lab-1.0.0.zip`](blender/ackermann_steering_lab-1.0.0.zip), then in Blender go to *Edit › Preferences › Get Extensions › ⌄ (top right) › Install from Disk…* and pick the zip. You can also drag the zip into the Blender window.

**Blender 3.6 – 4.1:** zip the `blender/ackermann_steering_lab` folder itself and use *Preferences › Add-ons › Install…*.

**Use it:** in the 3D Viewport press **N**, open the **Ackermann** tab and click **Build / Rebuild**. Everything goes into an `Ackermann Steering Lab` collection.

- **Steering** — steer angle (− left / + right), max lock, Ackermann %, rear steer ratio, steering ratio.
- **Vehicle (mm)** — presets (Sedan, Compact hatch, SUV, City bus, Small robot) or your own dimensions.
- **Guidelines** — show or hide each wheel by turn side (inner/outer) or by position (FL/FR/RL/RR); toggle tyre tracks, centre lines, radius lines, axle lines, body traces, swept envelope, labels and ground; body as wire, solid or hidden.
- **Results** — turn radius, turn centre, steering-wheel angle, kerb-to-kerb and wall-to-wall circles, swept width, off-tracking and a per-wheel angle table, in mm.
- **Animation & Camera** — *Drive on timeline* moves the car along its path as you play or scrub. *Bake Keyframes* writes the motion to keyframes so the animation plays without the add-on, for example after FBX or glTF export. *Top-view Camera* adds an orthographic camera framed on the guidelines. Keyframing the steer angle also works: the guidelines follow it during playback.
- **Export C++** — save `ackermann_steering.hpp`, copy it to the clipboard or open it in Blender's Text Editor. It is the same header the web page exports.

### Export to Godot or Unity

1. Set the scene frame range, tick **Drive on timeline**, then click **Bake Keyframes**. The car body and all four wheels are keyed on one NLA track named **Drive**.
2. Export:
   - **Godot** — *File › Export › glTF 2.0 (.glb)*. Under *Animation*, set **Mode = NLA Tracks**. You get one `Drive` animation in the imported `AnimationPlayer`.
   - **Unity** — *File › Export › FBX*. Under *Bake Animation*, untick **NLA Strips** and **All Actions**. You get one take with the body and wheel motion.
3. To export only the car, untick the `ASL Guides` collection or use *Limit to › Selected Objects*. Keep the guides if you want them as on-ground path markings; curves and labels are exported as meshes.

The steer angle is a fixed pose of the wheel pivots (`ASL_Steer_*`). The bake does not animate the steer angle itself. In the engine, drive those pivots from your own code, or use `computeSteering()` from the exported C++ header.

Units: the panel uses mm, and the scene is built in metres (1 Blender unit = 1 m). Tip: in Solid shading, set *Lighting* to **Flat** and *Color* to **Material** to get the clearest guideline colours.

## C++ export

The **⬇ Export C++ code** button (or **Export C++** in the Blender add-on) produces a header-only, C++11 file containing:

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
