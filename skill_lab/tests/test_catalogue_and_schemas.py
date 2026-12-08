import copy
import json

from conftest import MOCK
from skill_lab import catalogue, schemas

TEACHER = json.loads((MOCK / "teacher.json").read_text())


def test_mock_answers_match_the_schemas():
    for name in ("plan", "teacher", "fix"):
        assert schemas.errors(name, json.loads((MOCK / f"{name}.json").read_text())) == []


def test_good_program_passes_and_gets_defaults():
    res = catalogue.check_program(copy.deepcopy(TEACHER))
    assert res.ok, [i.message for i in res.issues]
    look = res.program["steps"][0]
    assert look["block"] == "look" and "frames" in look


def test_unknown_block_and_out_of_range_value():
    p = copy.deepcopy(TEACHER)
    p["steps"].insert(1, {"block": "teleport"})
    p["steps"][2]["lift_cm"] = 500
    res = catalogue.check_program(p)
    assert not res.ok
    text = " ".join(i.message for i in res.issues)
    assert "teleport" in text and "lift_cm" in text


def test_missing_block_implementation_needs_a_developer():
    p = copy.deepcopy(TEACHER)
    p["steps"].insert(1, {"block": "pour"})
    res = catalogue.check_program(p)
    assert not res.ok and res.needs_developer


def test_unknown_place_is_caught():
    p = copy.deepcopy(TEACHER)
    p["steps"][2]["to"] = "pad_purple"
    assert not catalogue.check_program(p).ok


def test_catalogue_texts_for_the_prompts():
    assert "pick" in catalogue.blocks_text("cube_table")
    text = catalogue.scenes_text()
    assert "- gen_foam_dice_table_" in text and "- cube_table [" not in text     # 22 Nov: the table has dice now
    assert "- cube_table [" in catalogue.scenes_text(only=["cube_table"])  # its skills and networks still run
    ui = catalogue.ui_catalogue()
    assert {"groups", "scenes"} <= set(ui)


def test_plan_may_list_up_to_16_reused_blocks_and_errors_count():
    # Claude's plan for "... then rotate green cube" listed 9 reused blocks against at most 8, and its corrected
    # answer too, because "[...] is too long" did not say by how much.
    plan = json.loads((MOCK / "plan.json").read_text())
    plan["reuses"] = [f"block {i}" for i in range(9)]
    assert schemas.errors("plan", plan) == []
    plan["reuses"] = [f"block {i}" for i in range(17)]
    assert schemas.errors("plan", plan) == ["reuses: 17 items, at most 16 allowed"]
    plan["reuses"] = ["x" * 201]
    assert schemas.errors("plan", plan) == ["reuses/0: 201 characters, at most 200 allowed"]
