# Contributing to ReDorphin

Thanks for helping. Bug reports, behaviour tuning, new behaviours, editor features and
documentation are all welcome.

## Ground rules

- **Clean room.** ReDorphin is an independent project. Do not contribute code, data, motion,
  text or art taken from endorphin or any other NaturalMotion product, whether copied,
  decompiled or decrypted. Describing how something looked or felt is fine; copying it is not.
- **Measure motion changes.** If you change a behaviour, run `redorphin-cli scenario all`
  before and after and put both results in the pull request. Screenshots or a short clip from
  `redorphin --render` help reviewers see the difference.
- **Keep it tidy.** Follow the existing style (`.clang-format`), name things clearly and only
  comment what the code cannot say for itself. No generated boilerplate.

## Getting started

1. Build as described in the README.
2. Read [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for where things live.
3. Pick an issue, or open one describing what you want to change before starting large work.

## Pull requests

- One topic per pull request.
- The CI build must pass on Windows and Linux.
- Scene files that reproduce a bug or show off a behaviour are welcome under `scenes/`.

## Adding a behaviour

1. Write the class in the matching file under `src/behaviours/` (or a new file for a new
   family), deriving from `Behaviour` and driving joints through `Muscles`.
2. Register it in that file's `reg::` function with its category, a one-line summary in your
   own words and its parameters.
3. Add a scenario for it in `src/cli/main.cpp` so its effect can be measured.
