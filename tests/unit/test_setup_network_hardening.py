"""PR-2448: unit tests for host network hardening, sequential Docker pulls, and download retries."""

from __future__ import annotations

import hashlib
import importlib.util
import io
import json
import os
import re
import subprocess
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
SETUP_PIB = REPO_ROOT / "setup" / "setup-pib.sh"
SET_SYSTEM_SETTINGS = (
    REPO_ROOT / "setup" / "installation_scripts" / "set_system_settings.sh"
)
DOCKER_INSTALL = REPO_ROOT / "setup" / "installation_scripts" / "docker_install.sh"
INSTALL_ROBOT_MODEL = (
    REPO_ROOT / "setup" / "installation_scripts" / "install_robot_model.sh"
)
UPDATE_RUNNER = REPO_ROOT / "setup" / "update_runner.sh"
SUPERTONE_HELPER = (
    REPO_ROOT / "setup" / "installation_scripts" / "provision_supertone_model.py"
)


def _extract_functions(path: Path, names: list[str]) -> str:
    text = path.read_text(encoding="utf-8")
    blocks: list[str] = []
    for name in names:
        pattern = re.compile(
            rf"^(?:function\s+)?{re.escape(name)}\s*\(\)\s*\{{.*?\n\}}",
            re.MULTILINE | re.DOTALL,
        )
        match = pattern.search(text)
        assert match, f"{name} not found in {path}"
        blocks.append(match.group(0))
    return "\n\n".join(blocks)


def _make_stub_bin(tmp_path: Path) -> Path:
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir(exist_ok=True)
    sudo_stub = bin_dir / "sudo"
    sudo_stub.write_text(
        "#!/usr/bin/env bash\n"
        'while [ $# -gt 0 ]; do case "$1" in -*) shift ;; *) break ;; esac; done\n'
        "if [ $# -eq 0 ]; then exit 0; fi\n"
        'exec "$@"\n',
        encoding="utf-8",
    )
    sudo_stub.chmod(0o755)
    return bin_dir


def test_setup_pib_runs_host_network_resilience_before_package_or_git_steps():
    text = SETUP_PIB.read_text(encoding="utf-8")
    net_step = text.index(
        'run_step "Configure host network resilience" configure_early_host_network_resilience'
    )
    pkg_step = text.index('run_step "Install system packages" install_system_packages')
    clone_step = text.index('run_step "Clone repositories" clone_repositories')
    assert net_step < pkg_step < clone_step


def test_host_network_dropins_are_written_and_idempotent(tmp_path: Path):
    bin_dir = _make_stub_bin(tmp_path)
    nmcli_stub = bin_dir / "nmcli"
    nmcli_stub.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    nmcli_stub.chmod(0o755)

    nm_dir = tmp_path / "nm"
    apt_dir = tmp_path / "apt"
    gai_conf = tmp_path / "etc" / "gai.conf"
    gai_conf.parent.mkdir(parents=True)
    # Deliberately omit trailing newline to test newline handling.
    gai_conf.write_text("# existing comment\nprecedence ::1/128 50", encoding="utf-8")

    env = os.environ.copy()
    env["PATH"] = f"{bin_dir}:{env['PATH']}"
    env["PIB_SYSTEM_SETTINGS_DEFINE_ONLY"] = "1"
    env["PIB_NM_CONF_DIR"] = str(nm_dir)
    env["PIB_APT_CONF_DIR"] = str(apt_dir)
    env["PIB_GAI_CONF"] = str(gai_conf)
    env["PIB_HAS_IPV6_DEFAULT_ROUTE"] = "0"

    script = (
        "print() { :; }\n"
        'command_exists() { command -v "$1" >/dev/null 2>&1; }\n'
        'require_nonempty() { for v in "$@"; do [ -n "${!v:-}" ] || return 1; done; }\n'
        f'source "{SET_SYSTEM_SETTINGS}"\n'
        "configure_host_network_resilience\n"
    )
    res1 = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res1.returncode == 0, res1.stderr

    nm_file = nm_dir / "99-pib-wifi-powersave.conf"
    apt_file = apt_dir / "99-pib-network"
    assert "wifi.powersave = 2" in nm_file.read_text(encoding="utf-8")
    apt_text = apt_file.read_text(encoding="utf-8")
    assert 'Acquire::ForceIPv4 "true";' in apt_text
    assert 'Acquire::Retries "5";' in apt_text
    assert 'Acquire::http::Timeout "30";' in apt_text
    assert 'Acquire::https::Timeout "30";' in apt_text

    gai_lines = gai_conf.read_text(encoding="utf-8").splitlines()
    assert gai_lines == [
        "# existing comment",
        "precedence ::1/128 50",
        "precedence ::ffff:0:0/96 100",
    ]

    nm_inode = nm_file.stat().st_ino
    apt_inode = apt_file.stat().st_ino
    res2 = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res2.returncode == 0, res2.stderr
    assert nm_file.stat().st_ino == nm_inode
    assert apt_file.stat().st_ino == apt_inode
    assert (
        gai_conf.read_text(encoding="utf-8").count("precedence ::ffff:0:0/96 100") == 1
    )

    # When a default IPv6 route exists, ForceIPv4 is omitted.
    env["PIB_HAS_IPV6_DEFAULT_ROUTE"] = "1"
    res3 = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res3.returncode == 0, res3.stderr
    apt_v6 = apt_file.read_text(encoding="utf-8")
    assert "Acquire::ForceIPv4" not in apt_v6
    assert 'Acquire::Retries "5";' in apt_v6


def test_configure_docker_daemon_network_merges_and_handles_invalid_json(
    tmp_path: Path,
):
    bin_dir = _make_stub_bin(tmp_path)
    daemon_json = tmp_path / "docker" / "daemon.json"
    daemon_json.parent.mkdir(parents=True)
    daemon_json.write_text(
        json.dumps({"log-driver": "json-file", "features": {"buildkit": True}}),
        encoding="utf-8",
    )

    body = _extract_functions(DOCKER_INSTALL, ["configure_docker_daemon_network"])
    script = (
        'print() { echo "$*"; }\n'
        'command_exists() { command -v "$1" >/dev/null 2>&1; }\n'
        'require_nonempty() { for v in "$@"; do [ -n "${!v:-}" ] || return 1; done; }\n'
        + body
        + "\nconfigure_docker_daemon_network\n"
    )
    env = os.environ.copy()
    env["PATH"] = f"{bin_dir}:{env['PATH']}"
    env["PIB_DOCKER_DAEMON_JSON"] = str(daemon_json)
    env["PIB_SKIP_DOCKER_RELOAD"] = "1"

    res = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res.returncode == 0, res.stderr
    merged = json.loads(daemon_json.read_text(encoding="utf-8"))
    assert merged["log-driver"] == "json-file"
    assert merged["features"] == {"buildkit": True}
    assert merged["max-concurrent-downloads"] == 2

    # Second run is a no-op (existing key preserved, even if operator set 1).
    daemon_json.write_text(
        json.dumps({"max-concurrent-downloads": 1}), encoding="utf-8"
    )
    res2 = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res2.returncode == 0, res2.stderr
    assert json.loads(daemon_json.read_text(encoding="utf-8")) == {
        "max-concurrent-downloads": 1
    }

    # Malformed JSON is left untouched and does not abort setup.
    daemon_json.write_text("{not valid json", encoding="utf-8")
    res3 = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res3.returncode == 0, res3.stderr
    assert daemon_json.read_text(encoding="utf-8") == "{not valid json"


def test_docker_install_sequential_pull_retries_and_skips_build_on_transient_network(
    tmp_path: Path,
):
    bin_dir = _make_stub_bin(tmp_path)
    calls_log = tmp_path / "docker_calls.log"
    attempt_counter = tmp_path / "svc_a_attempts"
    docker_stub = bin_dir / "docker"
    docker_stub.write_text(
        "#!/usr/bin/env bash\n"
        f'echo "$*" >> "{calls_log}"\n'
        'if [ "$1" = "compose" ]; then\n'
        '  for arg in "$@"; do\n'
        '    if [ "$arg" = "--services" ]; then\n'
        '      printf "svc-a\\nsvc-b\\n"\n'
        "      exit 0\n"
        "    fi\n"
        "  done\n"
        '  if [[ "$*" == *" pull svc-a"* ]]; then\n'
        f'    n=0; [ -f "{attempt_counter}" ] && n=$(cat "{attempt_counter}")\n'
        f'    n=$((n + 1)); echo "$n" > "{attempt_counter}"\n'
        '    echo "Get https://ghcr.io/v2/: net/http: timeout awaiting response headers" >&2\n'
        "    exit 1\n"
        "  fi\n"
        "fi\n"
        "exit 0\n",
        encoding="utf-8",
    )
    docker_stub.chmod(0o755)

    # Extract pull helpers + pull_failure_reason from docker_install.sh
    snippet = _extract_functions(
        DOCKER_INSTALL,
        ["pull_failure_reason", "pull_with_retry", "pull_project_services"],
    )
    log_file = tmp_path / "pull.log"
    compose_file = tmp_path / "docker-compose.yaml"
    compose_file.write_text("services: {}\n", encoding="utf-8")

    script = (
        'print() { echo "$*"; }\n'
        'command_exists() { command -v "$1" >/dev/null 2>&1; }\n'
        f'BACKEND_DIR="{REPO_ROOT}"\n'
        "PIB_PULL_MAX_ATTEMPTS=2\n"
        "PIB_PULL_RETRY_DELAY_SECONDS=0\n"
        'PULL_FAILURE_REASON=""\n'
        "PULL_SUDO_ENV=()\n"
        + snippet
        + f'\npull_project_services "pib-backend" "{log_file}" "{compose_file}"\n'
        "rc=$?\n"
        'echo "RC=$rc REASON=$PULL_FAILURE_REASON"\n'
    )
    env = os.environ.copy()
    env["PATH"] = f"{bin_dir}:{env['PATH']}"
    res = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res.returncode == 0
    assert "RC=1 REASON=transient_network" in res.stdout
    assert attempt_counter.read_text(encoding="utf-8").strip() == "2"
    # svc-b must not be attempted after svc-a fails
    calls = calls_log.read_text(encoding="utf-8")
    assert "pull svc-a" in calls
    assert "pull svc-b" not in calls


def test_update_runner_per_attempt_classification_does_not_bleed_across_services(
    tmp_path: Path,
):
    bin_dir = _make_stub_bin(tmp_path)
    calls_log = tmp_path / "docker_calls.log"
    svc_a_count = tmp_path / "svc_a_count"
    docker_stub = bin_dir / "docker"
    docker_stub.write_text(
        "#!/usr/bin/env bash\n"
        f'echo "$*" >> "{calls_log}"\n'
        'for arg in "$@"; do\n'
        '  if [ "$arg" = "--services" ]; then\n'
        '    printf "svc-a\\nsvc-b\\n"\n'
        "    exit 0\n"
        "  fi\n"
        "done\n"
        'if [[ "$*" == *" pull svc-a"* ]]; then\n'
        f'  n=0; [ -f "{svc_a_count}" ] && n=$(cat "{svc_a_count}")\n'
        f'  n=$((n + 1)); echo "$n" > "{svc_a_count}"\n'
        '  if [ "$n" -eq 1 ]; then\n'
        '    echo "lookup ghcr.io on 192.168.1.1:53: i/o timeout" >&2\n'
        "    exit 1\n"
        "  fi\n"
        "  exit 0\n"
        "fi\n"
        'if [[ "$*" == *" pull svc-b"* ]]; then\n'
        '  echo "manifest for ghcr.io/pib-rocks/pib-backend-svc-b:v0.7.22 not found: manifest unknown" >&2\n'
        "  exit 1\n"
        "fi\n"
        "exit 0\n",
        encoding="utf-8",
    )
    docker_stub.chmod(0o755)

    snippet = _extract_functions(
        UPDATE_RUNNER,
        ["classify_pull_log", "pull_service_with_retry", "pull_compose_project"],
    )
    log_file = tmp_path / "pull.log"
    script = (
        'log() { echo "$*"; }\n'
        f'BACKEND_IMAGES_HELPER="{REPO_ROOT / "setup" / "update_backend_images.py"}"\n'
        "PULL_MAX_ATTEMPTS=3\n"
        "PULL_RETRY_DELAY_SECONDS=0\n"
        'PULL_FAILURE_REASON=""\n'
        + snippet
        + f'\npull_compose_project "{log_file}" docker compose -f /tmp/stub.yaml\n'
        "rc=$?\n"
        'echo "RC=$rc REASON=$PULL_FAILURE_REASON"\n'
    )
    env = os.environ.copy()
    env["PATH"] = f"{bin_dir}:{env['PATH']}"
    res = subprocess.run(
        ["bash", "-c", script], env=env, capture_output=True, text=True
    )
    assert res.returncode == 0
    # svc-a retried once and succeeded; svc-b failed with manifest_missing and was NOT
    # polluted by svc-a's earlier i/o timeout in the shared log_file.
    assert "RC=1 REASON=manifest_missing" in res.stdout
    assert svc_a_count.read_text(encoding="utf-8").strip() == "2"
    calls = calls_log.read_text(encoding="utf-8").splitlines()
    svc_b_pulls = [line for line in calls if "pull svc-b" in line]
    assert len(svc_b_pulls) == 1


def test_update_runner_git_with_retry_and_no_stray_line_numbers(tmp_path: Path):
    runner_text = UPDATE_RUNNER.read_text(encoding="utf-8")
    assert "970|" not in runner_text
    assert runner_text.count("git_with_retry -C") >= 4

    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    attempts_file = tmp_path / "git_attempts"
    git_stub = bin_dir / "git"
    git_stub.write_text(
        "#!/usr/bin/env bash\n"
        f'n=0; [ -f "{attempts_file}" ] && n=$(cat "{attempts_file}")\n'
        f'n=$((n + 1)); echo "$n" > "{attempts_file}"\n'
        'if [ "$1" = "ls-remote" ] && [ "$2" = "--exit-code" ]; then\n'
        "  exit 2\n"
        "fi\n"
        'if [ "$n" -lt 3 ]; then\n'
        "  exit 128\n"
        "fi\n"
        "exit 0\n",
        encoding="utf-8",
    )
    git_stub.chmod(0o755)

    snippet = _extract_functions(UPDATE_RUNNER, ["git_with_retry"])
    env = os.environ.copy()
    env["PATH"] = f"{bin_dir}:{env['PATH']}"

    # Exit 2 returns immediately without retrying.
    res_exit2 = subprocess.run(
        [
            "bash",
            "-c",
            "log() { :; }\nGIT_RETRIES=4\nGIT_RETRY_DELAY=0\n"
            + snippet
            + "\ngit_with_retry ls-remote --exit-code origin v0.0.0\n",
        ],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res_exit2.returncode == 2
    assert attempts_file.read_text(encoding="utf-8").strip() == "1"

    # Exit 128 retries and succeeds on 3rd attempt.
    attempts_file.unlink()
    res_retry = subprocess.run(
        [
            "bash",
            "-c",
            "log() { :; }\nGIT_RETRIES=4\nGIT_RETRY_DELAY=0\n"
            + snippet
            + "\ngit_with_retry fetch origin develop\n",
        ],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res_retry.returncode == 0
    assert attempts_file.read_text(encoding="utf-8").strip() == "3"


def test_curl_with_retry_falls_back_to_ipv4_on_exit_7(tmp_path: Path):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    curl_log = tmp_path / "curl.log"
    curl_stub = bin_dir / "curl"
    curl_stub.write_text(
        "#!/usr/bin/env bash\n"
        f'echo "$*" >> "{curl_log}"\n'
        'for a in "$@"; do\n'
        '  if [ "$a" = "-4" ]; then exit 0; fi\n'
        "done\n"
        "exit 7\n",
        encoding="utf-8",
    )
    curl_stub.chmod(0o755)

    setup_snippet = _extract_functions(SETUP_PIB, ["curl_with_retry"])
    env = os.environ.copy()
    env["PATH"] = f"{bin_dir}:{env['PATH']}"
    env["PIB_CURL_RETRIES"] = "2"
    env["PIB_CURL_RETRY_DELAY"] = "0"

    res = subprocess.run(
        [
            "bash",
            "-c",
            "print() { :; }\n"
            + setup_snippet
            + "\ncurl_with_retry https://example.invalid/asset -o /dev/null\n",
        ],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res.returncode == 0
    logged = curl_log.read_text(encoding="utf-8").splitlines()
    assert len(logged) == 2
    assert " -4 " in f" {logged[1]} "

    # install_robot_model.sh download() also retries with -4 on exit 7.
    curl_log.unlink()
    irm_snippet = _extract_functions(INSTALL_ROBOT_MODEL, ["download"])
    res_irm = subprocess.run(
        [
            "bash",
            "-c",
            'log() { :; }\nhave() { [ "$1" = "curl" ]; }\n'
            + irm_snippet
            + "\ndownload https://example.invalid/model.tar.gz /dev/null\n",
        ],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res_irm.returncode == 0
    logged_irm = curl_log.read_text(encoding="utf-8").splitlines()
    assert len(logged_irm) == 2
    assert " -4 " in f" {logged_irm[1]} "


class _FakeRangeResponse(io.BytesIO):
    def __init__(self, payload: bytes, status: int = 200) -> None:
        super().__init__(payload)
        self.status = status

    def __enter__(self):
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def test_supertone_provisioning_resumes_truncated_download_with_range(
    tmp_path: Path, monkeypatch
):
    spec = importlib.util.spec_from_file_location(
        "provision_supertone_model", SUPERTONE_HELPER
    )
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    payload = b"0123456789abcdef" * 1024
    digest = hashlib.sha256(payload).hexdigest()

    repo = tmp_path / "repo"
    (repo / "voice").mkdir(parents=True)
    doc = {
        "path": "/data/voice/models/supertone/",
        "download": {
            "repository": "https://models.test/supertone",
            "revision": "rev1",
            "files": {
                "onnx/tts.json": {"sha256": digest, "size": len(payload)},
            },
        },
    }
    (repo / "voice" / "supertone-model.yaml").write_text(
        yaml.safe_dump(doc), encoding="utf-8"
    )

    seen_ranges: list[str | None] = []
    call_idx = 0

    def fake_urlopen(request, timeout):
        nonlocal call_idx
        call_idx += 1
        range_header = request.headers.get("Range")
        seen_ranges.append(range_header)
        if call_idx == 1:
            # First attempt drops mid-stream (truncated).
            return _FakeRangeResponse(payload[:2048], status=200)
        if call_idx == 2:
            # Second attempt fails with transient URLError before returning bytes.
            raise module.urllib.error.URLError("temporary DNS hiccup")
        assert range_header == "bytes=2048-"
        return _FakeRangeResponse(payload[2048:], status=206)

    monkeypatch.setattr(module.urllib.request, "urlopen", fake_urlopen)
    monkeypatch.setattr(module.time, "sleep", lambda _s: None)
    monkeypatch.setenv("PIB_SUPERTONE_DOWNLOAD_ATTEMPTS", "4")

    store = tmp_path / "store"
    assert module.main(["--repo-root", str(repo), "--destination", str(store)]) == 0
    assert (store / "onnx" / "tts.json").read_bytes() == payload
    assert seen_ranges == [None, "bytes=2048-", "bytes=2048-"]
