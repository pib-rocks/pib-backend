# Files and settings

Everything that can change is a file, not code:

| File | What it sets |
| --- | --- |
| `config/skill_lab.yaml` | paths, Claude model and limits, twin test layouts and seeds, workers, runner topics, estimate references |
| `config/blocks.yaml` | the building blocks, grasp types, parameter ranges |
| `config/scenes.yaml` | scenes, objects, places, success tests, what the network sees; `generic:` the settings of every described scene |
| `<data_dir>/scenes/gen_*.json` | the tables Claude described, as checked (one file per description, never overwritten) |
| `config/library.yaml` | the built-in skills, their networks, results and videos |
| `config/train_templates/*.json` | training recipes (full, coarse, smoke) |
| `config/prompts/*.md` | what Claude is told (pib facts, plan, teacher, fix) |
| `config/schemas/*.json` | the JSON formats Claude's answers must match |
| `config/ui.yaml` | the tab's texts, tabs, statuses and timings |

Any value in `skill_lab.yaml` can also be set by an environment variable, for example `SKILL_LAB__TWIN__TEST_LAYOUTS=10`.

A skill is one folder in `/data/skill-lab/skills/<id>/`. Files are never overwritten: a changed teacher program is saved as `teacher_r1.json`, `teacher_r2.json`, and `skill.json` points at the current one.
