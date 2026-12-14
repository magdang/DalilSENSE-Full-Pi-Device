# DalilSENSE demo video (Remotion)

A launch-style product video that also documents the device: the 3D assembly (from the case CAD),
the dashboard (screenshots of the Pi's page), and a real recording (event camera + AI Camera, paired).

```
npm i
npx remotion studio          # preview; composition "DalilSENSE", single scenes under "Scenes"
npx remotion render DalilSENSE out/dalilsense.mp4
```

Inputs in `public/`, and how to make them again:

| Folder | From |
|---|---|
| `models/` | `python scripts/export_models.py` (needs manifold3d, numpy): the Compact Pi5 case, minimal sensor head, Pi 5 + AI HAT+ 2 and the two cameras, in assembled position |
| `screens/` | `node scripts/screenshot.mjs http://<pi>/ public/screens/dashboard_desktop.png 1600 1000 2 6000 0 1` (and `390 844 3 6000 1 1` for the phone); headless Edge, it only loads the page |
| `results/` | `python scripts/prepare_results.py ../data/g20261214T023014 --from 11.5 --seconds 6` (reads the recording, writes event frames, RGB images and `results.json`); `stats_long.json` holds the totals of `g20261213T164923` (same script, `results.json` without its excerpt) |
| `photos/`, `logos/` | photos of the built device; logos from `tools/dashboard/logos` |

Music: `public/music/launch.wav` is an original track made by `python scripts/make_music.py` (numpy, no samples).
Its bars and the final hit are timed to the scene lengths, so run it again after changing a scene's length.
