"""versionProvenance on installed revision facts (PR-2111).

The PR-2392 half runs the setup-pib.sh revision helpers against a real temporary git
repository: a fresh installation has to leave pib-backend.revision.json and
cerebra.revision.json behind, in the schema this service reads.
"""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import json
import os
import re
import subprocess
from pathlib import Path

import pytest

from service import revision_service
from service.version_service import is_release_tag, version_provenance

REPO_ROOT = Path(__file__).resolve().parents[2]
SETUP_PIB = REPO_ROOT / "setup" / "setup-pib.sh"

# The helpers print through `print` and validate their arguments with `require_nonempty`;
# both come from setup-pib.sh and would otherwise be missing from the extracted fragment.
SETUP_PRELUDE = """
function print() { echo "[$1][[ ${2:-} ]]"; }
"""

REVISION_FUNCTIONS = (
    "require_nonempty",
    "revision_channel_for_ref",
    "revision_ref_for_checkout",
    "revision_build_time",
    "write_installed_revision_file",
    "record_installed_revisions",
)


def _setup_pib_function(name: str) -> str:
    text = SETUP_PIB.read_text(encoding="utf-8")
    match = re.search(
        rf"^(?:function )?{re.escape(name)}\(\) \{{\n.*?^\}}\n",
        text,
        re.DOTALL | re.MULTILINE,
    )
    assert match, f"function {name} not found in {SETUP_PIB}"
    return match.group(0)


def _run_setup_function(body: str, env: dict[str, str] | None = None):
    script = (
        SETUP_PRELUDE
        + "".join(_setup_pib_function(name) for name in REVISION_FUNCTIONS)
        + body
    )
    overrides = dict(os.environ)
    # `id -u pib` decides whether record_installed_revisions chowns; keep the caller's PATH so
    # git and date resolve, and let the helper degrade to a warning when sudo is not available.
    overrides.update(env or {})
    return subprocess.run(
        ["bash", "-c", script],
        capture_output=True,
        check=False,
        env=overrides,
        text=True,
    )


def _init_git_repo(path: Path, *, branch: str = "develop") -> None:
    subprocess.run(
        ["git", "init", "-b", branch, str(path)],
        check=True,
        capture_output=True,
        text=True,
    )
    subprocess.run(
        ["git", "-C", str(path), "config", "user.email", "test@example.com"],
        check=True,
        capture_output=True,
    )
    subprocess.run(
        ["git", "-C", str(path), "config", "user.name", "test"],
        check=True,
        capture_output=True,
    )
    (path / "marker").write_text("x", encoding="utf-8")
    subprocess.run(
        ["git", "-C", str(path), "add", "marker"],
        check=True,
        capture_output=True,
    )
    subprocess.run(
        ["git", "-C", str(path), "commit", "-m", "init"],
        check=True,
        capture_output=True,
    )


def _head_sha(path: Path) -> str:
    return subprocess.run(
        ["git", "-C", str(path), "rev-parse", "HEAD"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


@pytest.mark.parametrize(
    ("version", "expected"),
    [
        ("v0.7.4", True),
        ("dev", False),
        ("v0.7.3-43-g6a1f91d4", False),
        ("unknown", False),
        ("", False),
    ],
)
def test_is_release_tag(version: str, expected: bool) -> None:
    assert is_release_tag(version) is expected


@pytest.mark.parametrize(
    "version",
    ["dev", "v0.7.3-43-g6a1f91d4", "unknown", ""],
)
def test_version_provenance_warning_when_not_a_release_tag(version: str) -> None:
    provenance = version_provenance(version)
    assert provenance["isReleaseTag"] is False
    assert provenance["warning"]
    assert "release tag" in provenance["warning"].lower()


def test_version_provenance_no_warning_for_release_tag() -> None:
    provenance = version_provenance("v0.7.4")
    assert provenance["isReleaseTag"] is True
    assert provenance["warning"] is None
    assert provenance["imageVersion"] == "v0.7.4"


def test_installed_revisions_keeps_existing_keys_and_adds_provenance(
    tmp_path, monkeypatch
) -> None:
    (tmp_path / "pib-backend.revision.json").write_text(
        '{"gitSha":"abc","buildTime":"now","channel":"release"}',
        encoding="utf-8",
    )
    monkeypatch.setattr(revision_service, "read_app_version", lambda: "v0.7.4")

    revisions = revision_service.installed_revisions(tmp_path)

    assert set(revisions) == {"imageVersion", "versionProvenance", "repositories"}
    assert revisions["imageVersion"] == "v0.7.4"
    assert revisions["repositories"]["pib-backend"]["gitSha"] == "abc"
    assert revisions["repositories"]["cerebra"]["gitSha"] == "unknown"
    assert revisions["versionProvenance"] == {
        "imageVersion": "v0.7.4",
        "isReleaseTag": True,
        "warning": None,
    }


@pytest.mark.parametrize(
    ("branch", "expected_channel"),
    [
        ("develop", "develop"),
        ("PR-2272", "develop"),
        ("main", "release"),
    ],
)
def test_git_revision_fallback_derives_channel_from_branch(
    tmp_path: Path, branch: str, expected_channel: str
) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    _init_git_repo(repo, branch=branch)

    fallback = revision_service._git_revision_fallback(
        "pib-backend", {"pib-backend": repo}
    )

    assert fallback is not None
    assert fallback["gitSha"] == _head_sha(repo)
    assert fallback["channel"] == expected_channel
    assert fallback["buildTime"] != revision_service.UNKNOWN


def test_git_revision_fallback_release_tag_on_detached_head(tmp_path: Path) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    _init_git_repo(repo, branch="main")
    subprocess.run(
        ["git", "-C", str(repo), "tag", "v1.2.3"],
        check=True,
        capture_output=True,
    )
    subprocess.run(
        ["git", "-C", str(repo), "checkout", "v1.2.3"],
        check=True,
        capture_output=True,
    )

    fallback = revision_service._git_revision_fallback("cerebra", {"cerebra": repo})

    assert fallback is not None
    assert fallback["channel"] == "release"


def test_installed_revisions_fills_from_git_when_json_missing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    backend = tmp_path / "backend"
    cerebra = tmp_path / "cerebra"
    backend.mkdir()
    cerebra.mkdir()
    _init_git_repo(backend, branch="develop")
    _init_git_repo(cerebra, branch="main")

    update_dir = tmp_path / "update"
    update_dir.mkdir()
    monkeypatch.setenv("PIB_UPDATE_DIR", str(update_dir))
    monkeypatch.setattr(revision_service, "read_app_version", lambda: "dev")

    revisions = revision_service.installed_revisions(
        update_dir,
        checkout_dirs={"pib-backend": backend, "cerebra": cerebra},
    )

    assert revisions["repositories"]["pib-backend"]["gitSha"] == _head_sha(backend)
    assert revisions["repositories"]["pib-backend"]["channel"] == "develop"
    assert revisions["repositories"]["cerebra"]["gitSha"] == _head_sha(cerebra)
    assert revisions["repositories"]["cerebra"]["channel"] == "release"


def test_installed_revisions_partial_json_merges_git_fallback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    backend = tmp_path / "backend"
    backend.mkdir()
    _init_git_repo(backend, branch="PR-2272")

    update_dir = tmp_path / "update"
    update_dir.mkdir()
    (update_dir / "pib-backend.revision.json").write_text(
        '{"gitSha":"from-file","buildTime":"unknown","channel":"unknown"}',
        encoding="utf-8",
    )

    revisions = revision_service.installed_revisions(
        update_dir,
        checkout_dirs={"pib-backend": backend, "cerebra": backend},
    )

    repo = revisions["repositories"]["pib-backend"]
    assert repo["gitSha"] == "from-file"
    assert repo["buildTime"] != revision_service.UNKNOWN
    assert repo["channel"] == "develop"


def test_installed_revisions_tmp_path_without_checkout_dirs_skips_git(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(revision_service, "read_app_version", lambda: "dev")

    revisions = revision_service.installed_revisions(tmp_path)

    assert (
        revisions["repositories"]["pib-backend"]["gitSha"] == revision_service.UNKNOWN
    )
    assert revisions["repositories"]["cerebra"]["gitSha"] == revision_service.UNKNOWN


# ---- PR-2392: setup-pib.sh records the installed revisions ---------------------------------


def _revision_document(update_dir: Path, repository: str) -> dict[str, str]:
    path = update_dir / f"{repository}.revision.json"
    assert path.is_file(), f"missing {path}"
    document = json.loads(path.read_text(encoding="utf-8"))
    assert set(document) == {"gitSha", "buildTime", "channel"}
    return document


def test_record_installed_revisions_writes_both_files_for_main_and_develop(
    tmp_path: Path,
) -> None:
    """A fresh install leaves the two files the API reads; only an update used to."""
    backend = tmp_path / "pib-backend"
    cerebra = tmp_path / "cerebra"
    _init_git_repo(backend, branch="main")
    _init_git_repo(cerebra, branch="develop")
    app_dir = tmp_path / "app"
    update_dir = app_dir / ".update"

    result = _run_setup_function(
        'record_installed_revisions\necho "rc=$?"\n',
        {
            "APP_DIR": str(app_dir),
            "BACKEND_DIR": str(backend),
            "FRONTEND_DIR": str(cerebra),
            "BRANCH_BACKEND": "main",
            "BRANCH_FRONTEND": "develop",
            "UPDATE_DIR": str(update_dir),
        },
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert "Recorded pib-backend release revision" in result.stdout
    assert "Recorded cerebra develop revision" in result.stdout

    backend_document = _revision_document(update_dir, "pib-backend")
    assert backend_document["gitSha"] == _head_sha(backend)
    assert backend_document["channel"] == "release"
    cerebra_document = _revision_document(update_dir, "cerebra")
    assert cerebra_document["gitSha"] == _head_sha(cerebra)
    assert cerebra_document["channel"] == "develop"


def test_recorded_build_time_is_an_iso_utc_commit_timestamp(tmp_path: Path) -> None:
    backend = tmp_path / "pib-backend"
    _init_git_repo(backend, branch="main")
    update_dir = tmp_path / "update"

    result = _run_setup_function(
        'write_installed_revision_file pib-backend "$REPO" main "$UPDATE"\n'
        'echo "rc=$?"\n',
        {"REPO": str(backend), "UPDATE": str(update_dir)},
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    document = _revision_document(update_dir, "pib-backend")
    parsed = datetime.fromisoformat(document["buildTime"])
    assert parsed.tzinfo is not None
    assert parsed.utcoffset() == timedelta(0)
    assert parsed == datetime.fromtimestamp(
        int(
            subprocess.run(
                ["git", "-C", str(backend), "show", "-s", "--format=%ct", "HEAD"],
                check=True,
                capture_output=True,
                text=True,
            ).stdout.strip()
        ),
        tz=timezone.utc,
    )


def test_a_release_tag_on_a_detached_checkout_records_release(tmp_path: Path) -> None:
    """`git clone -b v1.2.3` checks the tag out detached; that is still a release."""
    backend = tmp_path / "pib-backend"
    _init_git_repo(backend, branch="main")
    subprocess.run(
        ["git", "-C", str(backend), "tag", "v1.2.3"], check=True, capture_output=True
    )
    subprocess.run(
        ["git", "-C", str(backend), "checkout", "v1.2.3"],
        check=True,
        capture_output=True,
    )
    update_dir = tmp_path / "update"

    result = _run_setup_function(
        'write_installed_revision_file pib-backend "$REPO" v1.2.3 "$UPDATE"\n'
        'echo "rc=$?"\n',
        {"REPO": str(backend), "UPDATE": str(update_dir)},
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert _revision_document(update_dir, "pib-backend")["channel"] == "release"


@pytest.mark.parametrize(
    ("ref", "expected"),
    [
        ("main", "release"),
        ("v0.7.13", "release"),
        ("v1.0.0", "release"),
        ("develop", "develop"),
        ("PR-2392", "develop"),
        ("v0.7.3-43-g6a1f91d4", "unknown"),
        ("feature/foo", "unknown"),
    ],
)
def test_revision_channel_for_ref_matches_the_service_rule(
    ref: str, expected: str
) -> None:
    result = _run_setup_function(f'revision_channel_for_ref "{ref}"\n')

    assert result.stdout.strip() == expected, result.stdout + result.stderr


def test_a_directory_that_is_not_a_checkout_is_skipped_not_fatal(
    tmp_path: Path,
) -> None:
    """The step-log tests clone with stubs; a missing HEAD must not abort the step."""
    update_dir = tmp_path / "update"

    result = _run_setup_function(
        'write_installed_revision_file cerebra "$REPO" develop "$UPDATE"\n'
        'echo "rc=$?"\n',
        {"REPO": str(tmp_path / "not-a-repo"), "UPDATE": str(update_dir)},
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert "cerebra.revision.json was not written" in result.stdout
    assert not (update_dir / "cerebra.revision.json").exists()


def test_installed_revisions_reads_what_setup_pib_wrote(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The point of the ticket: no field comes back "unknown" for either repository."""
    backend = tmp_path / "pib-backend"
    cerebra = tmp_path / "cerebra"
    _init_git_repo(backend, branch="main")
    _init_git_repo(cerebra, branch="develop")
    app_dir = tmp_path / "app"
    update_dir = app_dir / ".update"

    result = _run_setup_function(
        'record_installed_revisions\necho "rc=$?"\n',
        {
            "APP_DIR": str(app_dir),
            "BACKEND_DIR": str(backend),
            "FRONTEND_DIR": str(cerebra),
            "BRANCH_BACKEND": "main",
            "BRANCH_FRONTEND": "develop",
            "UPDATE_DIR": str(update_dir),
        },
    )
    assert "rc=0" in result.stdout, result.stdout + result.stderr
    monkeypatch.setattr(revision_service, "read_app_version", lambda: "v1.2.3")

    revisions = revision_service.installed_revisions(update_dir)

    assert revisions["repositories"]["pib-backend"] == {
        "repository": "pib-backend",
        "gitSha": _head_sha(backend),
        "buildTime": _revision_document(update_dir, "pib-backend")["buildTime"],
        "channel": "release",
    }
    assert revisions["repositories"]["cerebra"] == {
        "repository": "cerebra",
        "gitSha": _head_sha(cerebra),
        "buildTime": _revision_document(update_dir, "cerebra")["buildTime"],
        "channel": "develop",
    }
    for repository in revisions["repositories"].values():
        assert repository["gitSha"] != revision_service.UNKNOWN
        assert repository["buildTime"] != revision_service.UNKNOWN
        assert repository["channel"] != revision_service.UNKNOWN
