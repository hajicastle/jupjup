# Capstone2 Map Editor v2

Run on Ubuntu laptop. Existing Pi checkout is read via SSH; no source modifications, ROS launch or motor commands; optional live camera preview. Default Pi: `capstone-pi`, source `~/capstone2/source`.

```bash
sudo apt install python3-tk python3-pil python3-pil.imagetk
cd ~/jupjup/jupjup-tools/map_editor_v2
python3 map_editor.py --host pi5@YOUR_PI_IP
```

SSH key auth required (`ssh-copy-id pi5@YOUR_PI_IP` if necessary). Pi host needs PyYAML and, for legacy preview geometry resolution, NumPy and the existing repo's normal Python dependencies.

## Live size and audit

Load / Reload reads the actual `config/pi_patrol.local.yaml`. Adjust X/Y; the central box and other obstacle vertices remain fixed. Orange lines and IDs show calculated marker positions, not camera detections. The audit checks that the face-mounted box dimensions match exactly one centered rectangular obstacle, its height fits the marker, the tag is 15 cm, and the left border fits each face. `PASS` means YAML consistency only; measure the physical box separately. Legacy cube/floor layouts show CHECK rather than claiming verification. A detected mismatch blocks GUI saving; it must be corrected in the underlying configuration first. No automatic changes to box size, marker layout, or other robot settings.

Default repository example (not a measurement): X 18.5 cm, Y 20 cm, Z 20 cm; marker 15 cm, left margin 2 cm, bottom margin 1 cm. Marker IDs: 1 +X, 2 -Y, 3 -X, 4 +Y.

## Actual patrol

Stop the existing patrol on the Pi, then select Pi saving and click Save selected destinations. The editor uses the same patrol lock, checks file SHA, and makes a backup; the write is atomic and preserves other YAML values/comments. It does not start the robot. Then start your usual `bash deploy/pi.sh patrol --detach` on the Pi from `~/capstone2/source` when safe. The latest default planner is `boustrophedon_local_repair`: it constructs the boundary from the new X/Y values and regenerates the planning grid on the next session. If launched with a non-default `--config`, this editor does not update that alternative config. Running missions are intentionally not hot-reloaded.

## Independent Pi and laptop saves

`Load / Reload` prefers the real Pi YAML. It never silently overwrites the laptop file. If SSH or the read fails, the editor loads the last saved local map (if available), explicitly marks itself OFFLINE, and unchecks Pi saving. Reconnect and reload before selecting Pi again.

Choose one or both checkboxes, then click `Save selected destinations`:

- `Save to robot (Pi)` changes only the real YAML (patrol stopped, as before).
- `Save to this laptop` saves a resolved simulation snapshot at `map_editor_v2/map.json` and does not modify the Pi. If online, it derives from the loaded Pi map; offline, it uses cached geometry and changes only the arena dimensions.
- Both checked (default): resolve the geometry on the Pi before changing the YAML, then save the matching snapshot locally. If geometry resolution fails the Pi is not changed. If the local write fails after the Pi write, the UI reports a partial save; reload and retry local-only. No distributed atomic write or automatic restart.

The snapshot includes boundary, obstacle polygons/heights, ArUco settings/audit, grid resolution, resolved footprint, axle offset, camera view, overlap, margins, source commit, and Pi YAML SHA. Local-only edits are not represented as a verified copy of the current robot. `map.json` is ignored by Git. Use `--local-map PATH` for a different local file; pass the same path to the viewer explicitly if overriding the default.

## Stage 7 from the saved local map (offline)

Click `Run saved local sweep (Stage 7)`. It opens stage 7 using the last saved local snapshot, not unsaved slider values or live SSH. Or run from the repository root:

```bash
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py
```

By default this reads `map_editor_v2/map.json`. If the original planner was imported into a different folder:

```bash
~/jupjup/sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py \
  --original-dir ~/jupjup/sweep_visualizer
```

Both viewers accept `--map-json`, `--stage 1` (or 1–9) and `--start X Y YAW_DEG`. The standalone `sweep_visualizer/viewer.py` also defaults to the saved laptop map. To explicitly use the old imported simulation map, pass `--map-json sweep_visualizer/map.json`.

The previous `sweep_visualizer` must contain imported `original/` sources and NumPy/Matplotlib. Import instructions are in its README. The legacy planner uses a safe example start, unless `--start` supplies a measured pose, and configured hard + navigation margins rather than adaptive clearance. It is a visualization, not the real BT's current sparse sweep/repair planner or a route for robot execution. The snapshot remains offline-usable but does not track later changes to Pi geometry until you save again. Check logs in `previews/` if the viewer fails.

## Tests

`python3 -m unittest -v` tests configuration editing, lock, backups, box consistency, and local snapshot/dual-save behavior. Real Pi SSH, resolved geometry on Pi, and physical driving still require live verification.

## BCD axis-locked exploration (new; legacy retained)

The GUI algorithm selector offers `fixed-y` (default), `online`, `offline`, `axis`, `legacy`, `bcd`, and `compare`.
All use the exact same saved laptop `map.json` and the existing imported
footprint and A* primitives. No changes to the team's private source or Pi
patrol. From the repository root:

```bash
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm bcd --stage 7
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm legacy --stage 7
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm compare --stage 9
```

The previous `sweep_visualizer/viewer.py` remains a legacy-only entry point.
`compare` displays the connected-region axis route and prints metrics for axis and legacy on the same map
and start; stage 9 also displays the legacy totals. Use `--original-dir`
if your imported planner lives outside this checkout.

BCD scans the conservative full-turn mask row by row, separating regions
at split/merge events. Each region evaluates 8 variants (X/Y, row order,
first sign), then keeps one scan axis. Straight blue scan strips are distinct
from orange dashed A* transit joins and purple entry connectors. Transit
and between-region turns may move perpendicular to the scan axis. Connectors
and final paths are checked using the imported footprint geometry. Small
branches between nominal scan rows receive additional strips on the same axis.
Visit order is greedy nearest reachable region, not a globally optimal tour.
Failed regions remain omitted; a return is attempted only if checked safe.

The score is nominal traversal time plus 5 seconds per change of axis between
regions and 10 seconds/m² of overlapping **geometric strip bands** within a
region. Defaults `--speed .09 --omega .15 --switch-penalty 5 --overlap-penalty 10`
are tunable. Metrics count path length, segment travel-heading turns and end
heading adjustments, nominal time, omitted cells, and BCD axis changes.
Legacy route selection itself is unchanged; its metrics use the same nominal
speeds as BCD. A lateral band is a planning proxy, not actual camera coverage;
no claims about real detection, occlusion, measured time, or improved actual
coverage. The default start is the same safe demonstrative pose unless supplied.

`test_bcd_sweep.py` tests decomposition, axis lock, path checking, unreachable
regions and metrics on synthetic grids. Real imported-planner integration and
physical robot evaluation require the user's local environment.

## Connected-region axis lock

`--algorithm axis` retains the original connected components (no BCD). Rank up to eight variants by inexpensive Manhattan-transit and strip-band estimates, then collision-check in rank order until one succeeds. The chosen scan axis stays fixed in that component. Perpendicular or detouring transit is allowed and shown separately. `--axis x` or `--axis y` forces that scan axis; default `auto`. Failed components remain omitted. This is a first-feasible heuristic, not a globally optimal path or a proof of camera coverage. `compare` now compares axis mode with legacy; `bcd` remains explicitly selectable.

```bash
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm axis --stage 7
```

## Online axis-locked sweep + A*

```bash
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm online --stage 7
```

The saved laptop `map.json` and imported original footprint/collision/A* primitives are used. No SSH, ROS, camera, or motors. The window starts before full-path planning: click **Run**, **Pause**, or **Step**. The delay slider controls playback (not physical robot speed). One axis is chosen per connected component; `--axis x` / `--axis y` can force it. No BCD subdivision. Candidate strip order is cheap to generate; the actual next connector is checked only when needed, and A* is invoked only when the straight connection fails. Skip strips whose nominal view predicts no new cells. A simulated forward rectangle, with planar obstacle occlusion, marks floor cells only from executed sampled poses (not planned goals). Transit also produces observations. The origin is the base reference, not calibrated optical centre; camera images, height-dependent occlusion, dynamic obstacles, detection errors and localization corrections are not simulated. The final bounded repair searches same-axis observation poses; remaining cells are reported as partial, not proven unreachable. `--repair-limit 0` disables repair; default 120 decisions. A* counts searches, including failed searches. `--export PATH` runs the incremental engine headlessly and writes `online_final.png` and `online_summary.json`; `--stage` applies to static viewers, online always opens its live stage 7 window. Use `--algorithm axis`, `legacy`, `bcd` or `compare` for previous static modes. No automatic return-to-start in online mode; the robot remains at the last simulated observation pose.

## Offline camera coverage: greedy set cover + open TSP

Select `offline` in the GUI, or run:

```bash
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm offline --stage 7
```

Uses the same saved map and imported original footprint/A* helpers. Samples the starting conservative full-turn component at nominal `--viewpoint-step 0.12` metres with `--view-headings 8` (4, 8 or 16). Each viewpoint caches visible floor cell centres using the existing nominal base-relative camera rectangle and planar obstacle occlusion. Greedy maximum uncovered cells selects viewpoints (including initial-view credit); directed nearest neighbour and bounded 2-opt order them using nominal straight-line time including arrival headings. Each selected leg is then independently collision checked, with A* fallback. This is an open route, not a guaranteed global optimum, and the nominal 2-opt improvement does not guarantee a reduction in the actual obstacle-constrained travel time. Failed views and remaining cells are reported. The sampled union is not proof of physical visibility or impossibility. Transit observations are credited in the final simulated coverage, but offline visits are kept fixed. No real images, YOLO confidence, dynamic obstacles, SSH, motor commands or Pi changes.

Stages 1–9: map; safe sampled positions; candidate headings; individual view and occlusion; union of all candidate views; greedy selection replay; initial nearest-neighbour order (not a safe drive path); optimized order with checked connections; final simulated coverage. Use Stage and Item sliders and Previous/Next buttons. Item selects a position/view or the greedy prefix. `--export PATH` writes all nine PNG stages and `offline_summary.json`. Computation precedes the GUI and reports progress in the terminal (GUI launcher writes a log). Increase viewpoint spacing for large maps if limits are exceeded. Existing modes unchanged; fixed-y is now the default.

## Fixed Y sweep (default)

```bash
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm fixed-y --stage 7
```

A global lattice is centred at the arena X midpoint, with x = midpoint + k * 0.168 m. Exact metric coordinates, not rounded pixel indices, determine each lane. Only Y-axis scans are allowed (both directions); obstacles clip or split each lane along Y. One-cell intervals and unsafe scans or unreachable connections are skipped. No extra edge lanes, coverage repair, or denser spacing. If a whole lane is omitted, the remaining spacing is an integer multiple of 0.168 m. The original conservative full-turn grid limits candidates; actual off-grid endpoint headings and entire scan segments are checked, with checked direct/A* transit between runs. Transit may move in other directions; it does not count as a scan lane. Open route; camera coverage (including transit) is reported without forcing completion. Nine stages and --export PATH supported. This affects laptop simulation only, not actual robot patrol. --axis and camera overlap do not change this mode's fixed axis or spacing.

## Live robot camera in the map editor

The right-hand **Live Pi camera** panel uses the SSH host already entered in the editor. Choose `rgb2` (default, navigation/front) or `rgb1` (arm view), then click **Start camera**. Click **Stop** before switching cameras or starting an independent capture process. The GUI does not start cameras automatically when loading maps. It uses `python3-pil` and `python3-pil.imagetk` on the laptop, and the actual Pi camera YAML (`camera_config` in `config/pi_patrol.local.yaml`, otherwise `pi_camera.local.yaml` or `pi_camera.yaml`). RGB2's configured 180-degree orientation correction is applied once on the laptop. If the existing Pi camera server at loopback `127.0.0.1:8772/frame/rgb2` (or rgb1) is running, the relay reads its fresh JPEG snapshots without reopening the camera. If the server connection is refused, the relay attempts direct Picamera2 capture of only the selected device (Pi packages `python3-picamera2`, `python3-opencv`, `python3-yaml`). An unhealthy server or a busy camera is reported rather than killing or restarting anything. Do not independently open a camera already in use. Stop preview before launching patrol if using direct capture. Video travels over the existing SSH connection; no additional listening port, robot file upload, ROS launch, recording, detection, or motor command. The preview uses latest-frame buffering and shows source, resolution and displayed FPS. Stop or close the GUI to release the relay; if SSH disconnects the GUI clears the last image and reports the error. Network delays may affect displayed FPS. The saved map and existing sweep algorithms remain independent of camera preview.

## Smooth fixed-Y connectors

Fixed-Y keeps its exact 0.168 m world-coordinate scan lattice and original scan endpoints. For opposite headings the connector first tries a tangent semicircle, with longitudinal straight extensions when needed. Otherwise it uses the existing checked direct/A* connector, removes redundant waypoints by line-of-sight shortcutting, then tries circular fillets with adaptive radii. Preferred fillet radius is 0.20 m (`--turn-radius`); this is not a guaranteed minimum radius. Every accepted circular arc is sampled with tangent headings and conservative footprint padding, and sampled chords are rechecked by the original segment/turn checks. Unsafe smoothing falls back to a safe shortcut or original connector; not all corners can be rounded. Stage 7 shows the original connector in gray dotted lines and the final connector in orange; `--raw-connectors` disables the change. The existing reported motion time remains a sampled stop/turn estimate, not a continuous-curvature trajectory time. Preview coordinates describe the nominal base reference and are not a differential-drive axle trajectory or real motor commands. This does not change scan order, spacing, or robot patrol.

## Relaxed transit clearance (fixed-Y default)

Scan lines and their safety checks remain unchanged. During connections only, use the actual rectangular footprint and heading, with the hard margin from the saved editor snapshot instead of hard + navigation reserve (only when the saved margins reconcile exactly; otherwise retain the existing margin). Try a checked straight or tangent circular connection, then heading-aware A* rather than forcing the route to follow the conservative full-turn grid; use the old checked connector as fallback. The full-turn mask remains visible in Stage 7, so orange transit may cross its boundary. Actual obstacles, arena boundaries, hard margin and checked turn/chord geometry still apply. `--strict-connectors` restores the original clearance and search priority. Combine with `--raw-connectors` to compare the unsmoothed original. No changes to the Pi or actual motor execution. The base-reference trajectory remains a simulation, not a certified real-world command.

## Nearest fragment connections (fixed-Y)

The first scan starts on the nearer outer usable lane. Subsequent scans select the closest reachable endpoint of an unvisited fragment on a different lane, testing either travel direction. Euclidean endpoint distance is the ordering heuristic; ties favour a U-turn. A split fragment on the current lane is deferred until no other lane has a feasible connector. Failed candidates are reconsidered after moving to a different scan. All scan lines and endpoints retain their original 0.168 m lattice, and checked arc smoothing, hard transit clearance and A* fallback are unchanged. This is a greedy ordering heuristic, not global route optimisation. Stage 5 and 7 label actual visit order; summary counts same-lane gap joins and failed connector attempts. Only laptop preview changes.

## Ordered circuit (fixed-Y default)

The starting point is projected onto the nearest reachable longitudinal scan interval, including its interior; the already-traversed part of that starting interval is not scanned again. The planner partitions intervals at the entry and at the arena Y-midline (continuous inner columns near split lanes use the adjacent inner endpoint as a seam). It scans the entry-side fragments in increasing X, uses the rightmost continuous usable lane to cross to the opposite side, scans remaining opposite-side pieces in decreasing X, uses the leftmost continuous usable lane to return to the entry side, and scans the remaining entry-side pieces in increasing X toward the start. Starting in the upper half reflects the sequence vertically. The two-state direction optimizer strongly prioritizes an alternating outbound zigzag, then short connectors and alternating headings, with the full right and left turn lanes constrained to opposite directions when available. A final collision-checked connector returns to the initial pose if feasible. This is a heuristic, not a guarantee of a globally shortest path or perfect alternation for every parity and obstacle arrangement. If an outer lane is split or is itself the start lane, a full-length side-crossing scan may not exist; disconnected pieces or unsafe connectors may be skipped. All original scan pieces are partitioned without overlap, no new lateral lines are created, and camera observation is computed from executed preview segments rather than assumed. Wide semicircles spanning more than 0.336 m are disabled in circuit mode; other checked connector types may still be necessary. Stage 5/7 shows visit numbers, a green entry marker, and a purple final return. Restore the previous nearest-fragment strategy with `--visit-policy nearest`. Laptop simulation only.
