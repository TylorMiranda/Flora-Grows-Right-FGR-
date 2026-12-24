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
3. Anything else that clips grows around the object, the way a real plant would (see below).
4. A shoot pushed under an object has to grow out the side into the open. If it can't, it is
   removed. Shoots that naturally sit under a ledge without touching it are left alone.
5. A leaf or twig with no room is dropped. The stem it was on stays bent.
6. Only if nothing above works is it cut: grass to the ground or the base it shares, branches
   to the joint, a main stem just under the contact. If only a stump would be left, the whole
   plant is removed.

No clipping is the hard rule: plant to object, plant to ground, and plant to plant. Plants are
settled one after another, and each has to avoid the ones already placed. A final pass removes
any visible sliver that still touches something. Leaves that touched their own plant in the
original mesh are left as the artist made them.

Each plant is stood on the ground under its own base, so nothing is buried or floating on a
slope.

The landscape counts as solid too, across tile borders. Only the part of a plant that is
naturally rooted in the ground may be in it. A plant that is entirely underground is removed.

## How it grows around things

The main goal is that flora bends the way it does in real life. Each shoot is grown from its
base as an elastic stem:

- It keeps its natural shape until it touches something, then slides along the surface.
- Every joint turns by the leverage on it divided by its stiffness, so thin tips bend more
  than thick bases.
- A shoot that hits a surface head-on heads for the nearest open sky.
- Past the object, it turns back toward its natural direction.

Trees are left alone.

## Planned order

Grass cache, then FGR, then 3D TreeLODGen, TexGen and DynDOLOD, so distant flora is
built from the corrected plants.

## Build and test

    cmake -S . -B build && cmake --build build && ./build/tests

C++20. Texture decoding uses the bundled [bcdec](https://github.com/iOrange/bcdec) (its license is at the end of `external/bcdec.h`).

## Still to build

- Read plugins and BSA archives from the active load order, including the landscape height tiles
- Place the bent shrubs through an output plugin and meshes
- Read and rewrite the grass cache, and get the bent grass drawn by the game's grass shader
- Handle Base Object Swapper and Seasons of Skyrim, which change flora while the game runs
