# Robot 3D model on the Flask API

Cerebra loads the pib URDF viewer from the robot itself so the machine in front of the user
matches the firmware, without fetching assets from the public internet.

## Directory

The bundles live under `ROBOT_MODEL_DIR`, one directory per hardware variant:

| Environment | Path |
|-------------|------|
| Docker (`flask-app` in `docker-compose.yaml`) | `/data/robot-model` (persistent host volume under `/home/pib/app/data`) |
| Local dev (default) | `pib_api/flask/robot_model` |

Expected layout after install:

```
<variant>/version.json
<variant>/model.json
<variant>/mapping.json    (optional)
<variant>/meshes/*.glb
```

The API serves the bundle of the hardware variant the robot is set to (`hardware.variant`
in the system properties). A robot that carries several variants - an advanced and an edu
robot differ in their motor layout, not in their shell - keeps one directory per variant, and
`GET /robot-model/variants` names the installed ones.

`pib4edu` and `pib5edu` share one bundle: the two robots are the same apart from the number of
Servo Bricklets (3 vs 4), so the release ships a native bundle for `pib5edu` only and
`setup/installation_scripts/install_robot_model.sh` installs it into `<root>/pib4edu` through
its `BUNDLE_VARIANT_ALIASES` (`pib4edu=pib5edu`). The installed `version.json` names the
variant it serves (`pib4edu`) and keeps the bundle it came from as `assetVariant`
(`pib5edu`); `robot_model_version.txt` therefore has no pin line of its own for `pib4edu`.

A model root that carries `version.json`, `model.json` and `meshes/` directly, without a
variant directory, is still served: that is the layout of an installation from before the
variant directories, and it is used when the active variant has no bundle of its own.

`mapping.json` is optional. The native model names its joints the way the joint catalogue
does, so the manifest takes the driven joint names and keys from the catalogue when the
bundle ships no mapping.

`version.json` carries the release label (`version`) and optional per-file sha256 entries.
The meshes and JSON files are produced by [pib-3d](https://github.com/pib-rocks/pib-3d)
(`tools/build_web_assets.py`).

## HTTP routes

All routes are under `/robot-model`:

| Route | Description |
|-------|-------------|
| `GET /robot-model/manifest.json` | Index: version, variant, joint sets, build stamp, mesh list with sizes and URLs |
| `GET /robot-model/variants` | The installed variant directories, the active variant and the served one |
| `GET /robot-model/model.json` | Kinematic tree |
| `GET /robot-model/mapping.json` | Joint mapping (`404` with a hint when the bundle has none) |
| `GET /robot-model/meshes/<name>` | One GLB (`name` must match `[A-Za-z0-9._-]+\\.glb`) |

The manifest reports `joints` (the count in the model, 44 for the native model), `modelJoints`
(the same count from `model.json`), `jointNames` (the 26 driven joints as the model names
them) and `jointKeys` (the 26 stable keys the joint definition and the calibration are stored
under). `files.mapping` is `null` when the bundle has no mapping.

When nothing is installed, JSON routes return `404` with
`{"error":"no robot model installed","hint":"run tools/install_robot_model.py --variant <hardware variant>"}`.

Caching: append `?v=<version>` (the value from `version.json`) to enable
`Cache-Control: public, max-age=31536000, immutable`. Without a matching `v`, responses use
`no-cache`. All file responses include an `ETag` (mtime and size); send `If-None-Match` to
receive `304 Not Modified`.

## Install

From the repository root, with a release zip built by pib-3d:

```bash
python3 tools/install_robot_model.py --from /path/to/pib-3d-web-assets.zip --variant pib5advanced
```

Download and verify:

```bash
python3 tools/install_robot_model.py \
  --url https://example.com/pib-3d-web-assets-v0.1.1.zip \
  --sha256 <hex-digest-of-zip> \
  --variant pib5advanced
```

Override the model root:

```bash
python3 tools/install_robot_model.py \
  --from assets.zip --dest /data/robot-model --variant pib5edu
```

The installer checks the zip digest (when `--sha256` is given), unpacks beside the target,
validates the bundle and then swaps the variant directory in. Validation compares the bundle
with the release joint catalogue in `pib_api/flask/joint_catalogue.json`: the model has to
describe exactly the 44 joints of the release (26 driven, 18 followers), every driven joint's
limit has to match the catalogue, and every mesh the model references has to be inside the
bundle. A bundle that disagrees is refused by name and the installed bundle stays active.

Install is one transaction. With `--variant` the joint definition and the variant bindings
are seeded and every pose is deleted in the same transaction as the file swap: a pose records
motor positions against the model it was recorded against, so a new model clears them. Each
deleted pose is logged with the programs that referenced it. A database error restores the
previous bundle; a calibration this robot measured survives a reinstall. `--skip-db` installs
the files only.

Without `--variant` the zip is unpacked into `--dest` itself (the layout from before the
variant directories) and no database is written.

Any failure exits non-zero and leaves the previous installation untouched.

## Update

Install again with a newer zip and the same `--variant` (same commands as above). The tool
replaces the whole variant directory in one rename, so clients should refetch `manifest.json`
without `?v=` (or with a new `v`) after an update.
