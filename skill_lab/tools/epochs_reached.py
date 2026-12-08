"""Epochs each finished training reached on this machine, per template: the epoch counts for new template versions
with training.epochs (8 Dec 2026: only dice_table had a VM training on record in the cloud, 7.1 epochs).

  docker exec pib-backend-skill-lab-1 sh -c "cd /app/skill_lab && python3 -m tools.epochs_reached"
"""
from __future__ import annotations

import json
from collections import defaultdict

from skill_lab.store import SkillStore, read_json


def main() -> None:
    store = SkillStore()
    by = defaultdict(list)
    for folder in sorted(store.root.iterdir()) if store.root.exists() else []:
        doc = read_json(folder / "skill.json") or {}
        train = read_json(folder / "train.json") or {}
        tr = (doc.get("results") or {}).get("training") or {}
        if not tr.get("epochs"):
            continue
        by[train.get("template") or "?"].append((folder.name, tr["epochs"], (train.get("training") or {}).get("minutes")))
    for template, rows in sorted(by.items()):
        print(f"{template}: " + "; ".join(f"{sid} {ep} epochs ({m} min)" for sid, ep, m in rows))
    print(json.dumps({t: round(max(e for _, e, _ in rows)) for t, rows in by.items()}))


if __name__ == "__main__":
    main()
