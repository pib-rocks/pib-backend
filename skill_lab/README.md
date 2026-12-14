# pib Skill Lab service

Backend of Cerebra's **Skill Lab** tab: ask for a skill, Claude plans it and writes a teacher program
from tested building blocks, the MuJoCo twin tests it, you start the training, and the trained skill
runs in the twin or on pib through the ROS skill runner (`ros_packages/skill_runner`).

Claude has three bounded jobs (plan, teacher program, parameter fixes), each answered as JSON that
is checked against a schema. Everything else is fixed code driven by the files in `config/`.

## Layout

| Path | What |
| --- | --- |
| `config/` | every setting, the block catalogue, scenes, built-in skills, prompts, schemas, training recipes, tab texts, docs pages |
| `skill_lab/` | the service: API, interpreter, blocks, twin adapters, ONNX export, job queue, Claude client |
| `skill_lab/pipeline/` | the fixed scripts each job runs in its own process |
| `pibsim/`, `pibsim_tools/` | the sim code from the pib-sim-video laptop folder (3-17 Nov 2026), unchanged |
| `tests/` | pytest suite (`pytest skill_lab/tests`) |

## Twin files and networks (no separate download)

`/data/skill-lab/assets/` holds the twin model (`model/pib.xml`, `model/meshes/`) and the networks of
the built-in skills (`networks/`). The service makes it on its first start (`skill_lab/twin_assets.py`)
from two things every pib already has:

- `skill_lab/assets/` in this repository: the twin's physics (`pib.xml`, the 47 collision hulls, the
  cups, the modelled camera, display and buttons, the textures) and the three trained networks with
  their training records, 40 MB, listed with their SHA-256 in `assets/MANIFEST.json`;
- pib's robot model (pib-rocks/pib-3d), which setup installs for the Movement tab and pib's API serves
  under `/robot-model/`: the display meshes are made from it, part by part, with the colour rule and
  triangle counts in `assets/model/display_from_pib3d.json` (about 10 s on a Raspberry Pi 5).

The display meshes only change how the twin looks in the replay viewer: every task scene drops them and
the simulated camera sees the collision shapes, so the networks and the test results do not depend on
pib-3d. A new robot model (when pib-backend bumps `robot_model_version.txt`) is used only if every part
lines up with its collision shape; otherwise the display made before stays and `GET /status` says why.

Nothing is overwritten: an assets folder installed from the old Skill Lab data zip
(`setup/installation_scripts/install_skill_lab_data.sh` with `PIB_SKILL_LAB_DATA_ZIP` or
`PIB_SKILL_LAB_DATA_URL`) is used as it is, and an older shipped set or display is moved aside with a
timestamp. After changing a file in `assets/`, run `python -m skill_lab.twin_assets manifest`.
Skills, jobs and run replays are written next to the assets folder.

## Run locally

```bash
pip install -r skill_lab/requirements.txt torch
cat > /tmp/sl.yaml <<YAML
paths: {data_dir: /tmp/sl-data, assets_dir: /path/to/assets, workspace_dir: /tmp/skill-lab}
YAML
SKILL_LAB_CONFIG_OVERRIDE=/tmp/sl.yaml ANTHROPIC_API_KEY=... PYTHONPATH=skill_lab:pib_api/client \
    python -m uvicorn skill_lab.api:app --port 8090
```

`SKILL_LAB_CLAUDE_MOCK=skill_lab/tests/fixtures/claude_mock` answers from canned files instead of
calling Claude (tests and offline demos).

## API (Cerebra calls it under /api/skill-lab)

`GET /ui`, `GET /status`, `GET /skills`, `GET /skills/{id}`, `POST /skills` (plan),
`PUT /skills/{id}/teacher`, `POST /skills/{id}/test`, `POST /skills/{id}/fix`,
`GET /skills/{id}/estimate`, `POST /skills/{id}/train`, `POST /skills/{id}/run` (twin | robot),
`GET /runs/{id}`, `GET /runs/{id}/replay/{layout}`, `GET /jobs`, `GET /jobs/{id}`,
`POST /jobs/{id}/cancel`, `POST /benchmark`, `POST /config/reload`, `GET /docs-pages`,
`GET /results`, `GET /videos/{name}`.
