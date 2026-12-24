# Flora Grows Right (FGR)

Flora doesn't clip. It grows around objects like it should.

FGR is planned as a standalone tool you run before generating LOD. This repo currently holds
the tested geometry engine, readers for SE meshes and textures, and a writer that saves
bent plants as game meshes. **It cannot process a load order yet, so there is nothing to run.**

![Before and after, on test plants](docs/before-after.png)

## Rules, in order

1. Plant fully inside an object: removed.
2. Any part of the plant's base inside an object: the whole plant is removed. Plants don't
   grow inside things. When one mesh holds several plants, each is judged separately.
3. Anything else that clips: bent clear of the object, keeping its length and leaves.
4. If bending from the base doesn't clear it, bend from further up, then branch by branch.
5. No bend up to the limit clears it: cut. Grass is cut to the ground, or to the base it
   shares with other blades. Branches are cut to the joint, and solid
   ones get a capped nub. A main stem is cut just under the contact.

Trees and terrain are never treated as something to fix or avoid.

## Planned order

Grass cache, then FGR, then 3D TreeLODGen, TexGen and DynDOLOD, so distant flora is
built from the corrected plants.

## Build and test

    cmake -S . -B build && cmake --build build && ./build/tests

C++20. Texture decoding uses the bundled [bcdec](https://github.com/iOrange/bcdec) (its license is at the end of `external/bcdec.h`).

## Still to build

- Read plugins and BSA archives from the active load order
- Place the bent shrubs through an output plugin and meshes
- Read and rewrite the grass cache, and get the bent grass drawn by the game's grass shader
- Handle Base Object Swapper and Seasons of Skyrim, which change flora while the game runs
