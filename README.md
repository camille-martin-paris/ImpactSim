# ImpactSim

**English** · [Français](README.fr.md)

An open-source vehicle crash simulator written in C++23 with modules: four solvers, articulated crash-test dummies, a
Vulkan renderer and an interface served by [WebFront](https://github.com/BareNative/WebFront).

![The ImpactSim interface during an impact between a saloon and an SUV, in hidden line, plastic strain and X-ray views](docs/interface.gif)

*The whole interface: a saloon against an SUV at 50 km/h each, with explicit finite elements. The impact is played in
hidden line, as plastic strain, then in the X-ray view, which shows the dummies and their airbags.*

> **A teaching tool.** The models are simplified and have not been validated against any physical test. The results give
> orders of magnitude and trends; they must not inform any design or safety decision.

## About the project

ImpactSim shows what happens during the tenth of a second of a crash: how a body shell crumples, where the energy
goes, and what the occupants go through. It is a single executable with nothing to install and no run-time dependency
other than a Vulkan driver, meant for teaching, for outreach and for the curious.

- **A test in a few clicks**: seven test configurations, among them two vehicles against each other, four vehicles, the speed, the overlap, the occupants and their
  restraints.
- **Four solvers** for the same scenario, from explicit finite elements to a three-mass model, so that what each one
  sees, and what it costs, can be compared.
- **Articulated dummies** of the Hybrid III kind, adults and children, in four seats, belted or not, with airbags,
  and the injury criteria of regulatory tests.
- **Glass that breaks**, openings a dummy can leave by, and vehicles that can be turned or have their nose lifted, so
  that one rides over the other.
- **Eight views** in the manner of the industry's tools, from wireframe to stress contours and to a textured, shadowed
  rendering.
- **Free playback**: from real time down to 1/200, with a slider that moves anywhere in the impact.
- **A native window** on Linux, Windows and macOS, or the browser on request.

Everything is written in C++23 with modules, with no third-party library other than WebFront for the interface and the
Vulkan headers; the image encoders, the measurement filters, the solvers and the tests all live in this repository.

## Using it

```sh
build/release/bin/impactsim            # the interface, in its own window
build/release/bin/impactsim --browser  # or in the system's browser
build/release/bin/impactsim run --scenario offsetDeformable --solver finiteElement --csv measurements.csv
build/release/bin/impactsim render --time 0.09 --mode realistic --png crash.png
```

In the interface:

- **Test**: seven configurations (full-width frontal, offset frontal against a deformable barrier, small overlap,
  frontal pole, side pole, oblique wall, two vehicles head-on), four vehicles, four solvers, speed, overlap, the
  azimuth and the elevation of each vehicle, duration, mesh size, and four seats: a driver, a passenger and two rear
  seats, each with or without its belt and airbag, and for all but the driver a choice of adult or child dummy.
- **Playback**: from real time down to 1/200, looping or not; the time slider moves freely along the deceleration
  pulse, even while the computation is running, within the part already computed. Space, arrow keys (1 ms, 10 ms with
  Shift), Home and End on the keyboard.
- **Views**: wireframe, hidden line, shaded, plastic strain, von Mises stress, displacement, X-ray, realistic (keys 1 to
  8). Drag to orbit, Shift or the right button to pan, the wheel or a pinch to zoom.
- **Results**: the measurements of the test, curves synchronised with the slider (a click on one moves the time), the
  energy balance, and the injury criteria of each dummy against their limits.

The interface is available in French and in English, in a dark or a light theme, and folds into stacked panels on a
narrow screen. The pictures are drawn by the engine and sent as JPEG; their resolution drops during a movement when the
machine draws slowly (a software driver) and comes back when it stops.

## Building

You need CMake 4.2 or later, Ninja, and a compiler that knows C++23 modules and `import std;`: GCC 16.1, Clang 20 with
libc++ (on macOS, Homebrew's LLVM), or MSVC 19.40.

```sh
cmake --preset release
cmake --build build/release
ctest --test-dir build/release --output-on-failure
```

[cppmcache](https://github.com/ambroise-leclerc/cppmcache), the compilation cache that understands C++ modules, is used
as the compiler launcher: the one on the machine if it is installed, otherwise the pinned release, downloaded and
checked against its SHA-256. `-DIMPACTSIM_ENABLE_CACHE=OFF` builds without a cache.

On Linux the native window needs WebKitGTK 6.0 at build time (`libwebkitgtk-6.0-dev` on Debian and Ubuntu); without it
the build still succeeds and the interface opens in the browser.

## Layout

| Directory | Contents |
| --- | --- |
| `src/core` | module `impactsim.core`: algebra, SAE J211 filters and injury criteria, PNG and JPEG encoders |
| `src/model` | module `impactsim.model`: materials, vehicles generated from their dimensions, obstacles, test scenarios |
| `src/physics` | module `impactsim.physics`: the four solvers, contact, the running of a simulation and its measurements |
| `src/occupant` | module `impactsim.occupant`: articulated dummies, belts, airbags, injury criteria |
| `src/render` | module `impactsim.render`: off-screen Vulkan rendering, eight views |
| `shaders` | GLSL sources; the compiled SPIR-V is kept under version control (`src/render/Shaders.inc`) |
| `src/app` | the `impactsim` executable: command line, engine of the interface (`Backend`), WebFront host (`Host.cpp`) |
| `ui` | the interface: HTML, CSS and JavaScript with no dependency and no build step, embedded in the executable |
| `tests` | test suites, with no third-party library |
| `tools` | shader compilation, animations |
| `cmake` | `import std;`, compilation cache, warnings |

## Solvers

Four methods simulate the same scenario:

| Method | Principle | Use |
| --- | --- | --- |
| Explicit finite elements | thin shells: constant-strain membrane in large displacements, von Mises plasticity in plane stress, bending hinges with a plastic moment, brittle failure of glazing | the reference of the project |
| Mass-spring | a 3D lattice of masses joined by elastic-plastic bars | faster, less faithful in bending |
| Position-based dynamics (XPBD) | distance constraints solved on positions, unconditionally stable | a quick preview |
| Lumped parameters | three masses and crush springs with a plateau, after Kamal (1970) | a deceleration pulse in a fraction of a second |

Contact covers the ground, rigid obstacles, the deformable honeycomb barrier (crushed cell by cell) and the
self-contact of the structure. Measurements follow test practice: acceleration filtered at CFC 60 (SAE J211), dynamic
crush, barrier force, energy balance.

```sh
build/release/bin/impactsim run --scenario offsetDeformable --solver finiteElement --csv test.csv --obj final.obj
```

Worth knowing: the vehicles are generic models built from their dimensions, not models validated against tests. The
explicit time step is held by redistributing mass (of the order of 10 % of the mass moved between nodes, the total
being conserved), reported with every run. The energy balance reported is the largest drop of the dissipated energy,
which should never decrease. ImpactSim is for understanding and for showing, not for type approval.

## Vehicles

Vehicles are generated from their dimensions: a body of shells, front rails and their crash boxes, a bumper beam, a
firewall, a powertrain, four wheels and two seats.

| Vehicle | Length | Mass | Notes |
| --- | --- | --- | --- |
| `cityCar` | 3.75 m | 1,050 kg | a city car with a short bonnet |
| `sedan` | 4.60 m | 1,450 kg | a three-box saloon |
| `suv` | 4.65 m | 1,850 kg | a tall body on large wheels |
| `van` | 4.95 m | 2,050 kg | a panel van |

## Dummies

Each of the four seats can carry an articulated dummy with the masses and dimensions of the 50th-percentile male Hybrid III
(77.7 kg): fifteen rigid bodies joined at the neck, the spine, the shoulders, elbows, hips, knees and ankles, with joint
stiffnesses and stops. It is carried by the passenger cell computed by the structural solver (seat, floor, toe pan,
steering wheel, door, windscreen), with the intrusion measured on the mesh, and does not act back on the structure, as
on a sled. Behind, what a dummy meets in front of it is the back of a front seat, and there is no frontal airbag.

Every seat but the driver's can take a child instead: the Hybrid III six-year-old (23.4 kg), on a booster cushion under
the belt of the vehicle, or the Hybrid III three-year-old (16.2 kg), in a forward-facing seat with a five-point harness
held by its shell. A child dummy is the adult one brought to scale: the trunk by the sitting height, the limbs by their
length, the head by its size, the masses to those of the dummy, and the joints and contacts softened in proportion. It
is not a separate model of the body of a child.

| Dummy | Mass | HIC15 | Chest, 3 ms | Chest deflection | Neck: tension, compression | Neck: flexion, extension |
| --- | --- | --- | --- | --- | --- | --- |
| `adult`, 50th percentile male | 77.7 kg | 700 | 60 g | 63 mm | 6806 N, 6160 N | 310 N m, 135 N m |
| `child6`, six years | 23.4 kg | 700 | 60 g | 40 mm | 2800 N, 2800 N | 93 N m, 37 N m |
| `child3`, three years | 16.2 kg | 570 | 55 g | 34 mm | 2120 N, 2120 N | 68 N m, 27 N m |

These are the limits and the Nij intercepts of FMVSS 208 for each dummy. The standard sets no femur limit for a child.
The risk curves are those of the adult: the criteria of a child are first brought to the scale of the adult by the ratio
of the limits, which is an approximation.

Restraints: a three-point belt (an elastic webbing that slides over the shoulder, the sternum and the pelvis, with a
pretensioner and a 4.5 kN load limiter), a frontal airbag for the driver or the passenger, a side airbag. Each airbag
can be switched off, per seat in the interface, with `--no-airbag` and `--no-side-airbag` on the command line.

The frontal airbag is a volume of gas, not a prescribed cushion: an inflator fills it in 25 to 35 ms, vents empty it,
and the head and the torso that sink into it take some of its volume, which raises its pressure. That pressure, over the
area in contact, is what holds the dummy back, so an unbelted occupant loads the bag harder and finds it stiffer. The gas
is taken at a constant temperature and the bag as a ball; the fabric, its folds and its tethers are not modelled, nor is
an occupant sitting too close to a bag that is still unfolding. The side airbag remains a cushion of set stiffness. The
pressure of the frontal airbag is recorded with the other channels.

Criteria recorded: HIC15, chest acceleration over 3 ms, femur loads, Nij, belt load, with the limits of FMVSS 208 and NHTSA's
risk curves. Chest deflection is an estimate drawn from the loads applied to the chest, not a measurement.

```sh
build/release/bin/impactsim run --solver lumpedParameter --unbelted --no-airbag --injuries measurements.csv
build/release/bin/impactsim run --passenger adult --rear-left child6 --rear-right child3
```

With this model, in a full-width frontal impact at 50 km/h, the belted six-year-old behind reads a HIC15 of about 150
and a chest deflection of 32 mm, the harnessed three-year-old a HIC15 of about 120; loose, both go over their limits
against the seat in front.

## Rendering

Rendering is done by Vulkan, off screen: the picture is read back, then shown by the interface or written to a file.
The system's Vulkan library is loaded at run time (`libvulkan`, `vulkan-1.dll`, MoltenVK on macOS); the build needs
neither an SDK nor a driver, only the Khronos headers, which are downloaded. A software driver (lavapipe) is enough,
and is what the tests run on.

| View | Use |
| --- | --- |
| `wireframe` | every edge of the mesh, and the links |
| `hiddenLine` | the mesh with hidden lines removed, as in a pre-processor |
| `shaded` | flat shading, one colour per part |
| `plasticStrain`, `stress`, `deformation` | banded colour maps: plastic strain, von Mises stress, displacement relative to the passenger cell |
| `xray` | a translucent body over the structure and the occupants |
| `realistic` | textured paint, glazing, tyres and asphalt, sunlight and cast shadows |

```sh
build/release/bin/impactsim render --scenario offsetDeformable --time 0.09 --mode realistic --png crash.png
```

`--sequence <n>` writes n pictures from the start of the impact to the instant asked; `tools/make-animation.py` (which
needs Pillow) uses it to assemble an animation:

```sh
tools/make-animation.py build/release/bin/impactsim crash.gif
```

The animated capture of the interface at the top of this page is recorded by `tools/capture-interface.py`, which drives
a headless Firefox (it needs Firefox and Pillow):

```sh
tools/capture-interface.py build/release/bin/impactsim docs/interface.gif --language en
```

After changing a shader, `tools/compile-shaders.py` (which needs `glslang`) regenerates `src/render/Shaders.inc`.

## Glazing

The glass of the body is made of panes: a laminated windscreen, and tempered side and rear windows. A pane breaks when
the structure strains one of its elements beyond what glass takes, when the obstacle reaches it, or when its frame is
strained or warped beyond what a sheet of glass follows (the bending limit is that of a sheet whose surface reaches the
strength of the glass). The last two are read on the positions of the nodes, so that they hold for the four solvers.

- **Laminated glass** cracks and stays on its interlayer: the cracks start where the glass broke and run, one ring of
  elements per millisecond, through the glass that is strained. The realistic and shaded views draw it crazed.
- **Tempered glass** goes at once: the whole pane leaves the structure, which loses its stiffness, and becomes shards
  that keep the velocity the glass had, scatter a little and fall to the ground.

A dummy breaks glass too, and leaves the vehicle by an opening only. Beside it, the door holds it below the sill and
the glass above: tempered glass gives way under a load of 2 kN, and once it is gone, whoever broke it, nothing holds the
head but an inflated curtain, which the frame of the window keeps taut. In front, the laminated windscreen gives under
the head, stars around the point of impact, and tears when it has given 14 cm: what follows goes through the hole. A
body that is out meets the ground and the obstacle. The results give the share of the mass of the dummy that is outside
the vehicle, as a partial or a complete ejection. With this model an unbelted driver stars the windscreen at 50 km/h
and tears it at about 100 km/h, and against a pole a belted driver without a curtain puts the head through the window
and onto the pole.

`impactsim run` reports the panes that broke and when; the interface lists them under the figures of the structure.
How much glass breaks depends on the solver, since each gives the greenhouse its own stiffness: the finite elements
keep the passenger cell stiff and break little glass in a frontal impact, where the mass-spring and position-based
models break most of it.

## Two vehicles

`vehicleToVehicle` runs two vehicles against each other: any of the four against any other, each at its own speed,
with a full or a partial overlap (the drivers' sides meet), and each with its own attitude (see below).

```sh
build/release/bin/impactsim run --scenario vehicleToVehicle --vehicle cityCar --opponent suv --speed 50 --opponent-speed 30
```

Each vehicle has its own solver. The two meet on a rigid surface that lies halfway between their two fronts, which
each sees as an obstacle. The surface is read once, before the impact, along the direction of travel: where both
vehicles show a front, it stands midway between the two skins; where only one does, there is nothing. Two fronts that
mirror each other give a plane; a nose that is lifted gives a ramp that runs back over the bonnet of the lower vehicle,
up which the first one climbs. The surface is light and moves along the path as the difference between the two
reactions commands, so that the vehicles exchange momentum through it. Each structure is computed in the frame of that
surface, where its obstacle is at rest, with the inertial force of the frame applied to every node. The summary
reports, for both vehicles, the change of velocity, the peak deceleration and the crush, and how well momentum and
energy are kept.

Two identical vehicles at the same speed give what one gives against a rigid wall, and the changes of velocity are in
the inverse ratio of the masses: both are checked by the tests, with each of the four solvers. The dummies sit in the
first vehicle only.

## Attitude of the vehicles

Each vehicle can be given two angles before the impact, in every scenario:

- an **azimuth**, from -45 to 45 degrees: the vehicle is turned about the vertical, away from the path it keeps
  travelling on, nose to the left when positive, as one that skids;
- an **elevation**, from -10 to 15 degrees: its nose is lifted about the rear wheels when positive, as over a bump, or
  dropped about the front wheels when negative, as under hard braking. The velocity stays horizontal.

```sh
build/release/bin/impactsim run --scenario vehicleToVehicle --elevation 8 --opponent-elevation -3
build/release/bin/impactsim run --scenario fullWidthFrontal --azimuth 20
```

With the elevation, one vehicle rides over the other: the lifted nose passes above the bonnet of the opponent and
climbs it up to the windscreen, which the glazing model then breaks. With the mass-spring solver, two saloons at
50 km/h each read 46 g and 369 mm of crush when level; with one nose lifted by 8 degrees, that vehicle reads 28 g, takes
twice as long to stop and travels 0.71 m after the contact, over its opponent. The lumped-parameter model, which knows one
direction only, crushes each column of the structure from the moment the obstacle reaches it, so that it too shows what
passes above and what is held.

What this leaves out: the surface keeps the shape it had before the impact and does not follow the structures as they
fold; it moves along the path only, so the vehicles exchange momentum along that direction and not sideways or
vertically (what one presses down on the other is taken by the surface, not by the suspension of the lower vehicle);
and a part of one vehicle that goes past the edge of the surface meets nothing of the other. A rail of one entering the
other between its rails is not modelled either.

## Interface

![The ImpactSim interface: offset frontal impact of an SUV, dummies and injury criteria](docs/interface.jpg)

The executable serves the interface on `127.0.0.1` with WebFront and opens it in a window of its own: WebView2 on
Windows, WKWebView on macOS, WebKitGTK 6.0 on Linux. `--browser` opens it in the system's browser instead, `--serve`
serves it without opening anything, and `--port <n>` chooses the port. Without a window engine at build time, or
without a display at run time, the system's browser takes over and the program says so.

The page computes nothing: it chooses the test, keeps the playback clock and asks for one picture at a time through
WebFront's bridge (`view.render`), which matches the frame rate to what the machine can draw. The computation runs on
one thread and the rendering on another; pictures between two recorded instants (one per millisecond) are
interpolated.

`Host.cpp` is the only translation unit that includes WebFront; it is compiled without the modules and sees the engine
through an ordinary header, `Backend.hpp`. To work on the interface without rebuilding, `impactsim ui --ui ui` serves
the files of the `ui` directory ahead of the embedded ones.

## Known limitations

- No model is calibrated against a test: generic geometry, nominal materials, no spot welds and no failure of joints.
- To keep a reasonable time step, the explicit solvers make the smallest elements heavier; the share of added mass is
  reported with the results.
- A child dummy is the adult model brought to scale, with nominal child restraints fixed rigidly to the vehicle: no
  ISOFIX slack, no top tether, no misuse, no rear-facing seat.
- Dummies do not meet each other, and one that crosses the vehicle finds nothing on the far side.
- The dummies follow the passenger cell without acting on it. Chest deflection is estimated from loads, not measured on
  a deformable rib cage. The criteria are those of a frontal impact: they are not relevant in a side impact.
- Intrusion in a side impact against a pole is probably overestimated.
- Glass breaks on criteria of strain, not of stress at a flaw: when a pane breaks is indicative. The shards are drawn
  larger than those of a real pane, do not collide with anything but the ground, and fall through the vehicle.
- A pane that a dummy breaks is broken for the picture and for that dummy only: the structure, computed first, keeps
  its stiffness, and the other dummy still finds it whole. Each dummy knows the window beside it and the windscreen;
  it cannot leave by another opening, and the opposing vehicle is not an obstacle for a body that is out.
- Two vehicles meet on a rigid surface drawn before the impact halfway between their fronts: it lets one ride over
  the other, but does not follow the structures as they fold, carries momentum along the path only, and leaves out
  the interlocking of their structures. The vehicles travel towards each other on one line: no impact from the side
  or from behind. No dummies in the opposing vehicle. In the interface, a camera that follows the vehicle follows the
  first one.
- On Windows and macOS, continuous integration builds and tests the computation but does not run the renderer or open
  the window (its machines have no Vulkan driver); both are exercised on Linux, with the lavapipe software driver and
  WebKitGTK under a virtual display.

## Licence

Apache-2.0, see [LICENSE](LICENSE).
