# Flora Grows Right (FGR)

Flora doesn't clip. It grows around objects like it should.

FGR is planned as a standalone tool you run after DynDOLOD. This repo currently holds
the tested geometry engine. **It does not read or write Skyrim files yet.**

![Before and after, on test plants](docs/before-after.png)

## Rules, in order

1. Plant fully inside an object: removed.
2. Blade, stem or branch whose base is inside an object: removed. The rest of the plant stays.
3. Anything else that clips: bent clear of the object, keeping its length and leaves.
4. No bend up to the limit clears it: cut. Grass is cut to the ground, or to the base it
   shares with other blades. Branches are cut to the joint, leaving a capped nub.

Trees and terrain are never treated as something to fix or avoid.

## Planned order

Grass cache, then TexGen, then DynDOLOD, then FGR.

## Build and test

    cmake -S . -B build && cmake --build build && ./build/tests

C++20, no dependencies.

## Still to build

- Read plugins, BSA archives, NIF meshes and texture alpha from the active load order
- Place the bent shrubs through an output plugin and meshes
- Read and rewrite the grass cache, and get the bent grass drawn by the game's grass shader
- Handle Base Object Swapper and Seasons of Skyrim, which change flora while the game runs
