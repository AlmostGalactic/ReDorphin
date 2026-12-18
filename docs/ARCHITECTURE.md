# Architecture

ReDorphin is a C++20 project in three layers: a simulation library with no UI, a command-line
tool, and the editor.

```
src/
  core/        math helpers (Jolt types, slerp, smoothing, random numbers)
  character/   character definition, the standard character, poses and IK
  sim/         physics world, simulated characters, scenes, events, the simulator
  behaviours/  the behaviour library (motor control)
  io/          scene files and BVH export
  cli/         redorphin-cli
  app/         the editor (GLFW + Dear ImGui + OpenGL 3.3)
    render/    renderer, meshes, scene drawing, binding a custom character's model to its body
    panels/    viewport, timeline, properties, scene outliner, library
```

## Simulation

- **Physics** is Jolt Physics, built in cross-platform deterministic mode, so a scene gives
  the same result every time. Physics runs at 120 Hz; the frame buffer stores 60 frames per
  second.
- **Characters** (`sim/SimCharacter`) are 20 rigid bodies joined by six-degree-of-freedom
  constraints with swing and twist limits. Each joint has a motor that drives the joint
  towards a target rotation with a stiffness and damping, limited to the joint's maximum
  torque. Proportions and masses follow published anthropometric data
  (`character/StandardCharacter`). A custom character (`character/Rig`) is the same skeleton
  fitted to an imported model: its joints are placed on the model, its bones keep the standard
  rest directions with the model's lengths, and its colliders and masses follow the model. Each
  scene character names its rig file, or none for the standard body.
- **Events** (`sim/Events`) are timeline entries: behaviours, forces, active poses,
  constraints, severing and simulation modes. Each has a start and end frame and a track.
- **The simulator** (`sim/Simulator`) steps the scene one frame at a time: it starts and stops
  events, applies forces, lets behaviours set joint targets, steps physics and records the
  frame.

## Behaviours

A behaviour (`behaviours/Behaviour.h`) is updated every physics step and writes joint targets
through `Muscles`. Targets carry a level: base muscle tone, `hold` and `drive`. Events on
higher tracks are applied last and win over lower ones, which is how behaviours are layered
(for example arms windmilling on top of balance).

Balance and stepping (`behaviours/Balance.cpp`) use the capture point: the spot on the ground
where the character would have to step to come to rest. Standing shifts the pelvis to keep it
over the feet; stepping predicts where the capture point will be when the foot lands and
places the foot just beyond it. Legs are positioned with analytic two-bone IK
(`character/Pose`).

## Editor

`app/Editor` holds the scene, its simulation and the undo history. Editing a value
re-simulates the scene in the background within a per-frame time budget; finishing an edit
records an undo step. Live mode runs a separate simulation in real time for interactive
grabbing and poking.

## Measuring

`redorphin-cli scenario` runs built-in scenes and prints measured results: time spent upright,
lowest pelvis height, largest trunk tilt, where the character ended up, and simulation speed.
Use it to check that a change actually improves motion.
