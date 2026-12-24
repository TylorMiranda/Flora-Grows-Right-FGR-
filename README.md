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

No clipping is the hard rule: plant to object, plant to ground, and plant to plant. Where two
plants meet, both give way: the newcomer grows as if the other had leaned aside, then the other
grows around it. If that would cost more leaf than one plant yielding alone, only one yields. A
final pass removes any visible sliver that still touches something. Leaves that touched their
own plant in the original mesh are left as the artist made them.

Each plant is stood on the ground under its own base, so nothing is buried or floating on a
slope.

Objects are solid even when their mesh is a shell with no floor or back, as game houses and
cliffs often are. Low ground cover roots all along its length, so one contact doesn't remove
the whole mat.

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

## Wind and characters

Plants keep their own wind and collision weights, so they sway and get pushed aside as before.
What changes is where they can go: movement into a face becomes movement along it.

- The tool stores, in every vertex, the nearest object face, the ground under it, and how far
  the vertex can travel before it meets anything else. It uses a slot the grass shader ignores.
- `shaders/FloraGrowsRight.hlsli` applies that after wind and collision. `PatchGrassShader`
  adds it to the installed `RunGrass.hlsl` of Community Shaders or Open Shaders, and stops if
  the shader looks unfamiliar.
- Plants press on each other and move together. A vertex near another plant stores that plant's
  root, its wind weight there, and how close it is. The shader works out how both plants would
  move and shares the result: half each where they touch, fading out over 32 units. So a plant
  nobody walked into still moves when its neighbour is pushed against it. Several plants in a
  row pass a push on only one plant at a time, to the closest neighbour.
- Shrubs placed as statics stand still in the game, so grass slides along them instead.
- Grass the tool did not touch is only kept above the ground it stands on.

ENB's grass shader is closed, so there the plants move freely and can sway into things.

## Planned order

Grass cache, then FGR, then 3D TreeLODGen, TexGen and DynDOLOD, so distant flora is
built from the corrected plants.

## Tested on real assets

96 scenes: 32 plant meshes (Freak's Floral Fields, DrJacopo's libraries), 36 rocks, cliffs,
houses and props, and landscape from Dawnguard and Hearthfire. 1,013 plants, packed far tighter
than the game places them. A separate checker compared before and after:

| At rest | Before | After |
|---|---|---|
| Plant touching object | 32,838 | 0 |
| Plant touching plant | 26,856 | 0 |
| Sample points inside an object | 136,504 | 3 |
| Sample points in the ground | 36,576 | 7 |

| Moved by wind or by someone walking through | Moving freely | With FGR |
|---|---|---|
| Plant touching plant | 2,941 | 342 |
| Plant touching object | 2,149 | 81 |
| Sample points in the ground | 2,568 | 58 |

48% of the leaf area was lost in these scenes. 159 plants were removed whole: 108 had their base
in an object, 51 had no room to bend. Movement was simulated, not seen in game.

Dense scenes are slow: a median of 75 seconds for about 11 plants, on one thread.

## Build and test

    cmake -S . -B build && cmake --build build && ./build/tests

C++20. Texture decoding uses the bundled [bcdec](https://github.com/iOrange/bcdec) (its license is at the end of `external/bcdec.h`).

## Still to build

- Read plugins and BSA archives from the active load order, including the landscape height tiles
- Place the bent shrubs through an output plugin and meshes
- Read and rewrite the grass cache, and get the bent grass drawn by the game's grass shader
- Handle Base Object Swapper and Seasons of Skyrim, which change flora while the game runs
