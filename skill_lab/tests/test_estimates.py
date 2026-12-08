"""Training time estimates: measured on this machine, from the skill's own teacher test when there is one."""

import os

import pytest

from conftest import needs_assets

RECIPE = {"data": {"layouts": 3000}, "training": {"minutes": 24}, "tests": {"layouts": 100}}
CORES = os.cpu_count() or 1


def _skill(s_per_layout, cores=CORES):
    return {"results": {"teacher_test": {"passed": 5, "total": 5, "s_per_layout": s_per_layout, "cores": cores}}}


def test_the_skills_teacher_test_sets_the_speed():
    from skill_lab import estimates
    from skill_lab.config import settings
    e = estimates.estimate("cube_table", RECIPE, skill=_skill(8.0))
    f = float(settings().get("estimates.parallel_factor"))
    assert e["quality"] == "measured" and "teacher test" in e["basis"]
    assert e["s_per_demo"] == pytest.approx(8.0 * f, abs=0.01)
    workers = settings().workers()
    assert e["data_min"] == pytest.approx(3000 * 8.0 * f / workers / 60 * 1.05, abs=0.1)
    # a teacher test measured on another machine does not count
    assert estimates.estimate("cube_table", RECIPE, skill=_skill(8.0, cores=CORES + 7))["quality"] != "measured"


def test_a_finished_training_is_remembered_for_the_next_estimate():
    from skill_lab import estimates
    entry = estimates.record_training("cube_table", "sk1", workers=3, s_per_demo=12.0, s_per_test=15.0,
                                      teacher_s_per_layout=8.0, data_min=100.0, tests_min=8.0, train_min=24.0)
    assert entry["parallel_factor"] == pytest.approx(1.5)
    f, basis = estimates.parallel_factor()
    assert f == pytest.approx(1.5) and "training" in basis
    e = estimates.estimate("cube_table", RECIPE)                 # no teacher test: the last training in the scene
    assert e["quality"] == "measured" and e["s_per_demo"] == pytest.approx(12.0)
    e2 = estimates.estimate("cube_table", RECIPE, skill=_skill(10.0))   # with one: its time x the measured factor
    assert e2["s_per_demo"] == pytest.approx(15.0)


def test_described_scenes_use_the_described_speed_test_not_the_cubes(monkeypatch):
    from skill_lab import estimates
    bench = {"measured_at": "2026-11-20T10:00:00", "cores": CORES,
             "scenes": {"cube_table": {"s_per_demo": 2.0}, "generic": {"s_per_demo": 7.0}},
             "parallel": {"workers": 3, "factor": 1.4}}
    monkeypatch.setattr(estimates, "benchmark", lambda: bench)
    from skill_lab import catalogue
    monkeypatch.setattr(catalogue, "is_generic", lambda sid: sid.startswith("gen_"))
    e = estimates.estimate("gen_mug_and_coaster_12345678", RECIPE)
    assert e["quality"] == "speed test" and e["s_per_demo"] == pytest.approx(7.0 * 1.4)
    assert estimates.estimate("cube_table", RECIPE)["s_per_demo"] == pytest.approx(2.0 * 1.4)


def test_without_any_measurement_the_estimate_says_it_is_rough():
    from skill_lab import estimates
    e = estimates.estimate("cube_table", RECIPE)
    assert e["quality"] == "rough" and "rough" in e["basis"] and e["total_min"] > 0


@needs_assets
def test_teacher_test_records_seconds_per_layout(tmp_path):
    from skill_lab.pipeline import teacher_test
    from skill_lab.store import SkillStore
    st = SkillStore()
    doc = st.create(name="red to pad", request={"text": "red cube to the red pad"})
    prog = {"skill": "red_to_pad", "scene": "cube_table", "target": {"object": "cube_red", "place": "pad_red"},
            "steps": [{"block": "look"}, {"block": "pick", "object": "cube_red"}, {"block": "carry", "to": "pad_red"},
                      {"block": "place", "to": "pad_red"}, {"block": "release"}, {"block": "retreat"}],
            "success": {"test": "on_place", "object": "cube_red", "place": "pad_red"}}
    st.save_file(doc["id"], "teacher", prog)
    job = tmp_path / "job"
    job.mkdir()
    out = teacher_test.run(job, {"skill_id": doc["id"], "layouts": 1})
    tt = st.get(doc["id"])["results"]["teacher_test"]
    assert out["total"] == 1 and tt["s_per_layout"] > 0 and tt["cores"] == CORES


@needs_assets
def test_speed_test_measures_a_described_scene_and_the_parallel_slowdown(tmp_path):
    from skill_lab import catalogue, estimates
    from skill_lab.pipeline import benchmark
    job = tmp_path / "job"
    job.mkdir()
    out = benchmark.run(job, {"layouts": 1, "described_layouts": 1, "workers": 2})
    assert out["scenes"]["generic"]["s_per_demo"] > 0 and out["parallel"]["factor"] >= 1.0
    assert estimates.benchmark()["scenes"]["generic"]["scene"].startswith("gen_")
    # the speed test's mug is not offered to Claude as a table
    assert out["scenes"]["generic"]["scene"] not in catalogue.scenes_text()
