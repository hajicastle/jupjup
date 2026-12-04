# Capstone2 Map Editor v2

Run on Ubuntu laptop. Existing Pi checkout is read via SSH; no source modifications, ROS launch, camera or motor commands. Default Pi: `capstone-pi`, source `~/capstone2/source`.

```bash
sudo apt install python3-tk
cd ~/jupjup/jupjup-tools/map_editor_v2
python3 map_editor.py --host pi5@YOUR_PI_IP
```

SSH key auth required (`ssh-copy-id pi5@YOUR_PI_IP` if necessary). Pi host needs PyYAML and, for legacy preview geometry resolution, NumPy and the existing repo's normal Python dependencies.

## Live size and audit

Load / Reload reads the actual `config/pi_patrol.local.yaml`. Adjust X/Y; the central box and other obstacle vertices remain fixed. Orange lines and IDs show calculated marker positions, not camera detections. The audit checks that the face-mounted box dimensions match exactly one centered rectangular obstacle, its height fits the marker, the tag is 15 cm, and the left border fits each face. `PASS` means YAML consistency only; measure the physical box separately. Legacy cube/floor layouts show CHECK rather than claiming verification. A detected mismatch blocks GUI saving; it must be corrected in the underlying configuration first. No automatic changes to box size, marker layout, or other robot settings.

Default repository example (not a measurement): X 18.5 cm, Y 20 cm, Z 20 cm; marker 15 cm, left margin 2 cm, bottom margin 1 cm. Marker IDs: 1 +X, 2 -Y, 3 -X, 4 +Y.

## Actual patrol

Stop the existing patrol on the Pi, then Save to Pi. The editor uses the same patrol lock, checks file SHA, and makes a backup; the write is atomic and preserves other YAML values/comments. It does not start the robot. Then start your usual `bash deploy/pi.sh patrol --detach` on the Pi from `~/capstone2/source` when safe. The latest default planner is `boustrophedon_local_repair`: it constructs the boundary from the new X/Y values and regenerates the planning grid on the next session. If launched with a non-default `--config`, this editor does not update that alternative config. Running missions are intentionally not hot-reloaded.

## Previous staged visualizer

Use `Preview old sweep stages` after each adjustment (even unsaved). It resolves real geometry using the Pi's existing `load_patrol`, `load_patrol_calibration` and `coverage_view`, produces a timestamped `previews/map_*.json` on the laptop, and launches the previous 9-stage fixed-route trace (including stage 7 A* joins). It needs the previous `sweep_visualizer` directory with its already-imported `original/` sources (`fixed_route.py`, `footprint_map.py`, `patrol_core.py`) and NumPy/Matplotlib in that environment. No old repo changes. If absent, first use the old visualizer's `import_original.py` with the compatible `feature/local-astar-obstacle-sim` checkout. Use `--sweep-dir /path/to/sweep_visualizer` if needed. Each preview is a separate immutable snapshot, not a continuous recalculation while dragging the slider. The preview uses a safe example initial pose and configured hard + navigation margins (not adaptive clearance). To use a measured starting pose:

```bash
~/jupjup/jupjup-tools/sweep_visualizer/.venv/bin/python sweep_live.py \
  --original-dir ~/jupjup/jupjup-tools/sweep_visualizer \
  --map-json previews/map_TIMESTAMP.json --start -0.65 -0.65 45
```

Use actual safe map pose instead of example values. The viewer uses the previous fixed-route algorithm, not the current real BT's sparse sweep/repair algorithm. It is not a route to execute on the actual robot. If a preview fails, inspect its paired `.log` file. If Pi dependencies are missing, install appropriate host dependencies or use the existing project's supported environment; no fallback to guessed geometry.

## Tests

`python3 -m unittest -v` tests configuration editing, lock, backups, and box consistency. GUI mock load tested with Xvfb. Real Pi SSH, resolved geometry on Pi, and physical driving not tested here.
