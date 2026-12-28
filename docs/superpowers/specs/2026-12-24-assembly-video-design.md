# Assembly guide video: short design

**Date:** 2026-12-24 · **Status:** waiting for Marco's approval

## Why

The device has steps that are easy to get wrong, above all passing the head's cables through the middle layer before
anything is screwed. A short video in the style of the demo video lets someone assemble it without asking Marco.

## What gets built

A new video in `demo-video/`, composition `AssemblyGuide`: 1920 × 1080, 30 fps, about 75 seconds, MP4.
The device is built up in 3D from the case's CAD, one step at a time. Each step has a step number, a short caption,
and the screws it uses. Captions and quiet music; no voice.

It shows the thermal head (`thermal_head.py`): event camera, RGB camera, three thermal cameras, mux.

## Steps, in Marco's order

| # | Step | Screws shown |
|---|---|---|
| 1 | Cameras and mux onto the head. The cover goes on with the mux's two lower screws (marked optional). | 1/4"-20 bolt (event), 4 × M2 × 6 + nuts (RGB), 12 × M2.5 (thermal), 4 × M3 (mux) |
| 2 | Short cables from the three thermal cameras to the mux. | none |
| 3 | **The head's cables go through the opening of the middle layer, before any screw.** Two ribbons and the mux cable. | none |
| 4 | Head screwed to the middle layer at the four corners. | 4 × M3 + nuts |
| 5 | Cables plugged into the Pi 5 + AI HAT+ 2, which arrives as one finished block. | none |
| 6 | The block fitted into the body. | none (see the open point) |
| 7 | Middle layer closed onto the body; four screws from the sides. Then the device on the harness hook. | 4 × M3 + nuts |

Step 3 is the one people get wrong, so it is slower and has its own warning caption.

## Approaches considered

| Way | Trade-off | Result |
|---|---|---|
| **3D animation from the CAD, in Remotion** | Needs nobody to film; always matches the files; cables are stiff stand-ins | **Chosen**: the demo video already works this way, and Marco asked for the same style |
| Filmed assembly with captions | Shows real hands and real cables; needs the printed head, the parts and someone filming | Not now: the thermal head is not printed yet. Short clips can be added later |
| Rendered stills with labels | Quickest; does not show movement, which is the point of step 3 | Rejected |

## How

- A new script, `scripts/export_guide_models.py`, writes the parts into `public/guide/`: the printed parts, cameras,
  mux, every screw and nut as its own group, and the cables. The demo video's models and script stay as they are.
- A new scene file per group of steps under `src/guide/`, and one new line in `src/Root.tsx`.
- Music: a quiet original track from a new small script. `launch.wav` and `make_music.py` are not touched.
- Marco's uncommitted work in `demo-video/` is left alone, except that one added line in `Root.tsx`.

## Limits

- The cables are drawn as stiff shapes along a likely path; real ones bend differently.
- The thermal head is not printed yet. If the fit test changes it, the models are exported again and the video
  rendered again; nothing is drawn by hand.

## Open point

The body has four screw holes under the Pi. Marco described that step as "just like fitting", so the video shows the
block resting on its four posts with no screws. If screws are used there, step 6 gets them.

## Done means

- `npx remotion render AssemblyGuide out/assembly-guide.mp4` finishes, and `npm run lint` passes.
- A still of every step has been looked at: the right parts, the right screws, readable captions.
- The MP4 is sent to Marco in the chat.
