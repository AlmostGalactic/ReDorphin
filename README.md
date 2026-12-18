# ReDorphin

ReDorphin makes character animation by simulating it. The characters are active ragdolls:
physical bodies with muscles, driven by behaviours like balancing, stepping, bracing for a fall
or writhing on the ground. You put behaviours, pushes and constraints on a timeline, the
simulation plays it out, and you scrub through the result, adjust it and export it as BVH.

![The editor](docs/images/editor.png)

It is a fan-made successor to NaturalMotion's endorphin, written from scratch. It contains no
code, data or assets from endorphin and is not affiliated with NaturalMotion.

## What it does

Nothing is keyframed. A push is a force on the body, and what happens next comes from the
muscles and the behaviours that are running.

![A push from the front](docs/images/push-recovery.png)

*Shoved in the chest: the character catches itself with a few steps, arms out, and settles.*

- 33 behaviours for the arms, the legs and the whole body, which can be layered on separate
  tracks (arms windmilling on top of balance, for example).
- Forces, active poses, constraints between bodies and props, severing joints, and switching
  parts of the body between simulated and animated.
- Reaching for targets with the hands and feet. When the target is beyond arm's length, the
  body bends at the hips and knees to get there.
- Animation events play a BVH clip on the body. They can follow the clip through the muscles, so
  a hit knocks the character off it, and can blend back into it from wherever the body is.
- Live mode: run the scene in real time and drag or poke the characters with the mouse.
- Runs are deterministic: the same scene gives the same motion every time.
- Export to BVH or to a PNG image sequence.

## Custom characters

Any human-shaped model can be turned into a ragdoll. **Edit → New custom character** (or
**New...** under *Body* in a character's properties) opens a window that goes through it in
five steps:

1. **Model.** Load a glTF or GLB file and set its height. The model doesn't need a skeleton
   or skin weights, and a T-pose or arms-down pose both work.
2. **Joints.** Drag the twenty joints onto the model in the front and side views. They
   start from a guess based on the model's size, and left and right mirror each other unless
   you turn that off.
3. **Colliders.** The capsules and boxes the body collides with are fitted to the model. You
   can adjust any of them by hand.
4. **Body.** Name, weight and strength. The weight is shared out over the body by the size of
   each part.
5. **Test.** Stand it up, push it or let it go limp, with the real behaviours running.

![Placing the joints](docs/images/custom-character.png)

The result is saved as a `.rdrig` file, which any character in a scene can use. A custom
character keeps the standard character's skeleton, so every behaviour, pose and clip works on
it. Its own model is drawn bound to the body.

Some limits:

- Only human-shaped bodies, with the standard twenty joints.
- The model is drawn in the character's colour. Textures are not used yet.
- The skin bends at the joints with simple two-bone blending, so shoulders stretch a little
  in extreme poses.
- Body size changes how well a character balances, as it would in life. A model with small
  feet falls over sooner.

## Status

Usable but young. What still needs work:

- Standing on one leg for more than about two seconds drifts sideways and falls.
- Very hard shoves knock the character straight down; there is no step that could save it, but
  the fall itself could look better.
- The Tackle behaviour has not been tried against a running character.

`redorphin-cli scenario all` runs the built-in test scenes and is the way to check whether a
change to a behaviour helps or hurts.

## Building

You need CMake 3.24 or later, a C++20 compiler and OpenGL 3.3. CMake downloads the dependencies
(Jolt Physics, GLFW, Dear ImGui, nlohmann/json, stb and cgltf).

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

With Visual Studio the programs end up in `build/Release/`. On Linux, GLFW needs the usual
X11/Wayland development packages (see `.github/workflows/build.yml`).

After the first build there is a `ReDorphin.exe` (`ReDorphin` on Linux) in the checkout.
Starting it pulls new commits, rebuilds what changed and opens the editor. `--no-update` skips
the pull, and it leaves the checkout alone if you have local changes.

`-DREDORPHIN_BUILD_APP=OFF` builds only the simulation library and the command-line tool.

## Using the editor

```sh
redorphin [scene.rdscene]
```

- **Camera:** right drag (or Alt + left drag) orbits, middle drag pans, the wheel zooms and `F`
  frames the selected character.
- **Timeline:** right-click a track to add an event. Drag an event to move it, or its ends to
  change its length. Ctrl + wheel zooms, and `Z` fits the whole scene.
- **Library:** drag a behaviour onto a track, or double-click it to add it at the playhead.
- `Space` plays, the arrow keys step one frame, and `L` toggles live mode.

The editor can also render without a window:

```sh
redorphin scene.rdscene --render out/ --frames 0:300:2 --size 1280x720
redorphin scene.rdscene --screenshot shot.png --at 120
```

## Command-line tool

`redorphin-cli` runs scenes without the editor and reports what the characters did:

```sh
redorphin-cli scenario all          # built-in test scenes: time upright, tilt, speed
redorphin-cli run scene.rdscene --bvh out.bvh
redorphin-cli behaviours            # every behaviour and its parameters
redorphin-cli selftest
```

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) and [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## License

MIT. See [LICENSE](LICENSE).

The character model is "Prototyping Mannequin" by
[burning_barb](https://burning-barb.itch.io/mannequin), released under CC0. See
[assets/characters/CREDITS.md](assets/characters/CREDITS.md).
