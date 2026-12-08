# object_scan: measure an object with the OAK-D Lite, for the twin

A guided scan in the browser. The person puts the object on the table and turns it when asked; the scan captures by
itself once the object stands still. Nothing on pib moves.

```
1 Table   clear table        -> table plane: camera height and tilt above it
2 Place   object in the middle, let go         -> view 1
3 Turn    turn ~45 deg, let go (x N, default 8) -> a view each time it was moved and is still again
4 Noise   move it to 3 spots, let go           -> how much the camera's numbers scatter while nothing moves
5 Save    a new folder <name>-<date>/:
            object.json            shape (box / cylinder / other), size in m, colour, scatter, MuJoCo geom line
            object.glb             the measured shape in the measured colour
            object_scan_mesh.glb   the scanned surface: every view's depth as a coloured mesh, turned together
            object_footprint.glb   footprint seen from all sides x height (experimental)
            detector_hsv.json      colour thresholds in sim/tools/oak_real/detectors.py's format
            photos/                every view, plain and with the outline
```

Size is read from the depth: points standing out of the table, the top face's median height, the footprint's extents
in the table plane (1st-99th percentile). Flying pixels at depth edges are dropped. A box, a cylinder or "other"
is decided per view (rectangle fill, circle fit) and by majority over the views. On rendered scenes a 45 mm cube
measures within 2 mm and a mug-sized cylinder within 2 mm (tests). Real numbers come from the first real scans.

## Two ways to run it

**On pib (ROS 2, this package):** frames come from the camera node's existing services `get_camera_image`,
`get_depth_frame` and `get_scene` (intrinsics). It never opens the OAK itself, so the camera node keeps running.

```
docker compose --profile object_scan up -d ros-object-scan     # then open http://<pib>:8095
```
Results go to `/home/pib/app/data/skill-lab/objects/`.

**On a laptop with the OAK-D Lite on USB (demo):** the same code with DepthAI v3 directly.

```
pip install "depthai>=3" opencv-python numpy pyyaml
python -m object_scan.laptop --name "red cube"           # run in this folder; opens the browser
python -m object_scan.laptop --synthetic                  # no camera: a rendered cube turned by script
```
Results go to `./object_scans/`. When the scan is saved the page shows both models in 3-D (three.js is in
`object_scan/vendor`, so no internet is needed) and the folder opens. On the Windows laptop,
`OBJECT_SCAN_DEMO.bat` in pib-sim-video installs everything the first time and runs it
(`OBJECT_SCAN_DEMO_no_camera.bat` without a camera).

## Settings
`config/object_scan.yaml`: views, stillness and movement limits, noise spots, segmentation, shape rules, the
services' names, frames per second and every text on the page. `--config my.yaml` on the laptop.

## Tests
`python -m pytest test` (rendered table and objects; ROS replaced by stand-ins): sizes, the whole guided flow,
files, never overwriting a folder, the ROS source (including missing intrinsics and unaligned depth), the page.

## Limits
- The OAK-D Lite has no IR projector: plain, shiny or transparent surfaces give holes. Matte objects work best.
- Close range: depth starts at about 20 cm with extended disparity; 30-60 cm from the object is the sweet spot.
- The footprint mesh is only as good as the views: it is a prism, not a scan of the surface.
- The scanned mesh shows what the camera saw (sides and top, not the bottom). Views are put together by turning
  them about the table's normal (ICP on the points), so the object should stay on the table while it turns; a
  very round or very symmetric object can be put together with a small error, which `object.json` reports.
- A cylinder turned in place looks the same, so turning is detected from your hand entering the picture or the
  object moving; "Capture now" always works.
