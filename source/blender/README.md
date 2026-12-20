# Blender tree sources

Generators for the battle map trees (kit `trees`). The game repo's `scripts/build-trees.mjs` asks Blender
(`trees.py`) for the wood of every tree, crowns it with its own code and writes the GLBs.

- `trees.py`: Blender script. Grows broadleaf wood and rebuilds limbs of the other trees; bakes occlusion.
- `out/*.json`: what Blender wrote, so the trees can be rebuilt without Blender (`<id>.json` wood, `<id>.limbs.json` limbs).
- `polish.mjs`: bakes occlusion/damp/moss into vertex colours of finished props (mushrooms, logs, bones, ruins).
- `sheet.py`: contact sheet of GLBs, drawn as the board draws them.
- `pilot.mjs`: the first single-oak pilot, kept for reference.

Copy `trees.py`, `polish.mjs`, `sheet.py` into the game repo's `scripts/blender/` and `out/` next to them.
Set `BLENDER` to the path of `blender.exe` (Blender 5.3).
