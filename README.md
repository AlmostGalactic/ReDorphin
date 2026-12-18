# ReDorphin

ReDorphin is an open-source tool for making character animation with physics. Characters are
active ragdolls: simulated bodies with muscles driven by behaviours such as balancing,
stepping, bracing for a fall or writhing. You lay behaviours, forces and constraints out on a
timeline, the simulation fills a frame buffer, and you scrub, tweak and export the result.

It is a fan-made spiritual successor to NaturalMotion's endorphin, written from scratch. It
contains no code, data or assets from endorphin and is not affiliated with or endorsed by
NaturalMotion.

## Status

Early development. What works today:

- Editor with viewport, timeline, behaviour library, properties and undo/redo
- 33 behaviours across arms, legs, whole body and physical effects
- Forces, active poses, constraints, severing and simulation-mode events
- Live mode: run the scene in real time and drag or poke the characters
- Scene files (`.rdscene`, JSON), BVH export and PNG image sequence export

Balance and stepping recovery are still being tuned. A character recovers from a moderate
push from behind (it steps forward and stops), but not yet from pushes from the front or the
side. Progress is measured with the `redorphin-cli scenario` command described below.

## Building

Needs CMake 3.24+, a C++20 compiler and OpenGL 3.3. Dependencies (Jolt Physics, GLFW, Dear
ImGui, nlohmann/json, stb, cgltf) are downloaded by CMake.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

On Windows with Visual Studio the executables end up in `build/Release/`. On Linux, GLFW
needs the usual X11/Wayland development packages (see `.github/workflows/build.yml`).

After the first build, `ReDorphin.exe` (`ReDorphin` on Linux) sits in the checkout. Starting it
pulls any new commits, rebuilds what changed and opens the editor; pass `--no-update` to skip the
pull. It leaves the checkout alone if you have local changes.

To build only the simulation library and command-line tool, add `-DREDORPHIN_BUILD_APP=OFF`.

## Using the editor

```sh
redorphin [scene.rdscene]
```

- Camera: right drag or Alt + left drag to orbit, middle drag to pan, wheel to zoom, `F` to
  frame the selected character.
- Timeline: right-click a track to add an event, drag events to move them, drag their ends to
  change their length. Ctrl + wheel zooms, `Z` fits the whole scene.
- Library: drag a behaviour onto a track, or double-click it to add it at the playhead.
- `Space` plays, the arrow keys step a frame, `L` toggles live mode.

The editor can also render without a window, which is handy for checking changes:

```sh
redorphin scene.rdscene --render out/ --frames 0:300:2 --size 1280x720
redorphin scene.rdscene --screenshot shot.png --at 120
```

## Command-line tool

`redorphin-cli` runs scenes headless and reports what happened, measured from the simulation:

```sh
redorphin-cli scenario all          # built-in test scenes with upright time, tilt, speed
redorphin-cli run scene.rdscene --bvh out.bvh
redorphin-cli behaviours            # list behaviours and their parameters
redorphin-cli selftest
```

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) and
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## License

MIT. See [LICENSE](LICENSE).

The character model is "Prototyping Mannequin" by
[burning_barb](https://burning-barb.itch.io/mannequin), released under CC0. See
[assets/characters/CREDITS.md](assets/characters/CREDITS.md).
