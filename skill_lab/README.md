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

## Data (not in git)

`/data/skill-lab/assets/` holds the twin model (`model/pib.xml`, `model/meshes/`), the networks of
the built-in skills (`networks/*.npz`) and optional videos (`videos/*.mp4`). Install it with
`setup/installation_scripts/install_skill_lab_data.sh` (a zip given by `PIB_SKILL_LAB_DATA_ZIP` or
`PIB_SKILL_LAB_DATA_URL`). Skills, jobs and run replays are written next to it.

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
