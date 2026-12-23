# CarMeshCrash

A 3D car crash sandbox that runs in the browser. Nothing is preset: every dent is computed from the metal, the speed and whatever got hit.

**To play:** unzip, then double-click `index.html`. It needs no install, server or internet. On a Chromebook, open the zip in Files, copy the folder out to My files, then open `index.html` in Chrome.

## How to use it

1. Pick a vehicle on the left and click the pad to place it. Obstacles and ready-made setups are in the other two tabs.
2. Click a car and add commands on the right: drive at 60 mph for 3 seconds, turn left, brake, and so on. They run top to bottom.
3. **Preview** runs straight away with a light mesh, to check your aim.
4. **Render** computes the crash with the full mesh. It takes as long as that crash needs, then plays back at 60 fps.
5. In the replay: scrub, slow down to 1/100 speed, change camera, show the mesh lines or the damage map, or save a video.

Mesh or Beams is a choice per car. Mesh is thousands of small sheet-metal pieces and is the most realistic. Beams is a node-and-beam frame like BeamNG.drive: it renders much faster, and the hood, trunk, bumpers, doors, roof, glass and engine hang on springy links, so they shake for a moment after a hard landing or a hit. An undamaged car on a normal drive does not shake at all.

Turns: every turn command really turns, at any speed. The driver gets extra grip that a real car would not have, and slows down in very fast turns. If something solid is in the way before the turn, the editor shortens the drive before it, or marks the commands that will never happen.

Replays are drawn at 1440p. With "1440p, smooth" the picture drops in resolution only while playing, and only if the computer cannot hold 60 fps. It remembers what your computer can do, and pausing brings back the full 1440p. If it still stutters, pick 720p. "Slow down at impact" plays each hit at about 1/8 speed on purpose, and the corner of the picture says so. "1440p always", 1080p and 720p are in the same menu, and saved videos can be 1440p too.

## Render quality

| Setting | Panel piece size | Use it for |
|---|---|---|
| High | 5.8 cm | quick, already detailed |
| Ultra | 4.3 cm | the default |
| Insane | 3.1 cm | one car, when you can wait |

A crash between two Mesh cars takes several times longer than one car hitting a wall. "Stop here and watch" plays whatever is finished so far.

## Folders

- `index.html`: the whole game, built from `src`
- `src/physics`: the solver, written in C and compiled to WebAssembly
- `src/car`: the two cars, built entirely from code
- `src/world`: obstacles and ready-made setups
- `src/view`, `src/app`: drawing, editor, replay, sound, video
- `tools`: build scripts and tests

## Changing the code

```bash
npm install
npm run build
```

`npm run wasm` recompiles the physics (needs clang with the wasm32 target). `npm test` runs the crash tests against a rigid block. `node tools/presets-test.mjs 1 mesh` runs one ready-made setup without a screen, and `node tools/spin-test.mjs` checks that a tumbling car keeps its spin. The tests need `npm run wasm` first.

Uses three.js and mp4-muxer, both under the MIT licence.
