# Robot files and print files

One folder for each version, with its MuJoCo files (`*_scene.xml`), parts (`meshes/`, one STL per part, in metres) and notes.
**Use [v0.12.3](v0.12.3/README.md).** The older versions are kept for reference: [design journey](../docs/DESIGN.md).

```bash
python jog.py                             # move the joints of the humanoid with sliders
python jog.py biped                       # humanoid | biped | desk_bimanual | desk_companion
python jog.py humanoid --hands three_finger
python jog.py humanoid --version v0.8     # an older version
python render_images.py v0.12.3             # pictures of all robots of a version
```

URDF files exist only for the original, [v0.7.3r](v0.7.3r/README.md).
