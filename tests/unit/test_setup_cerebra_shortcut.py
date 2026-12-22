"""PR-2449: the Cerebra desktop shortcut is a Type=Link plus a pib-cerebra:// handler.

PCManFM shows an "Execute File" prompt for a Type=Application desktop entry, even with
mode 755, so the click goes through a URL scheme: ~/Desktop/Cerebra.desktop names
pib-cerebra://open, its handler calls the launcher /usr/local/bin/pib-cerebra with %u,
and the launcher starts Chromium in app mode on a profile of its own.

install_cerebra_desktop_shortcut() is cut out of setup/setup-pib.sh and run in a bash
subprocess with stubs on PATH. The launcher itself is run against a stub Chromium.
Nothing outside tmp_path is touched (PIB_CEREBRA_LAUNCHER_TARGET moves the link, the
launcher's PIB_CEREBRA_* variables move profile and pidfile).
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SETUP_PIB = REPO_ROOT / "setup" / "setup-pib.sh"
LAUNCHER = REPO_ROOT / "setup" / "pib-cerebra-launcher.sh"

CORE_TOOLS = (
    "bash",
    "grep",
    "cat",
    "chmod",
    "printf",
    "dirname",
    "date",
    "ln",
    "python3",
    "tr",
    "ps",
    "sleep",
    "rm",
    "mkdir",
)

SUDO_STUB = """#!/usr/bin/env bash
printf 'sudo %s\\n' "$*" >> "$STUB_LOG"
while [ $# -gt 0 ]; do
    case "$1" in -*) shift ;; *) break ;; esac
done
if [ $# -eq 0 ]; then exit 0; fi
exec "$@"
"""

XDG_MIME_STUB = """#!/usr/bin/env bash
printf 'xdg-mime %s\\n' "$*" >> "$STUB_LOG"
exit 0
"""

UPDATE_DESKTOP_DATABASE_STUB = """#!/usr/bin/env bash
printf 'update-desktop-database %s\\n' "$*" >> "$STUB_LOG"
exit 0
"""

# Stays alive so the launcher's startup poll sees a running browser, and records argv.
CHROMIUM_STUB = """#!/usr/bin/env bash
printf '%s\\n' "$*" >> "$STUB_ARGS"
sleep "${STUB_CHROMIUM_SLEEP:-30}"
"""

PRELUDE = """
function print() { echo "[$1][[ ${2:-} ]]"; }
"""

SHORTCUT = (
    "[Desktop Entry]\n"
    "Type=Link\n"
    "Name=Cerebra\n"
    "URL=pib-cerebra://open\n"
    "Icon=web-browser\n"
)


def _extract(name: str) -> str:
    text = SETUP_PIB.read_text(encoding="utf-8")
    match = re.search(
        rf"^(?:function )?{re.escape(name)}\(\) ?\{{\n.*?^}}\n",
        text,
        re.DOTALL | re.MULTILINE,
    )
    assert match, f"function {name} not found in setup-pib.sh"
    return match.group(0)


def _functions() -> str:
    return (
        PRELUDE
        + _extract("require_nonempty")
        + _extract("command_exists")
        + _extract("install_cerebra_desktop_shortcut")
    )


def _install_tools(tmp_path: Path, stubs: dict[str, str]) -> tuple[Path, Path]:
    stub_bin = tmp_path / "bin"
    stub_bin.mkdir(exist_ok=True)
    for name, body in stubs.items():
        script = stub_bin / name
        script.write_text(body, encoding="utf-8")
        script.chmod(0o755)

    core_bin = tmp_path / "core"
    core_bin.mkdir(exist_ok=True)
    for tool in CORE_TOOLS:
        link = core_bin / tool
        if link.exists() or link.is_symlink():
            continue
        resolved = shutil.which(tool)
        assert resolved, f"{tool} is needed by the extracted functions"
        link.symlink_to(resolved)
    return stub_bin, core_bin


def _workspace(tmp_path: Path, *, chromium: bool = True):
    home = tmp_path / "home"
    (home / "Desktop").mkdir(parents=True)
    backend = tmp_path / "pib-backend"
    (backend / "setup").mkdir(parents=True)
    launcher = backend / "setup" / "pib-cerebra-launcher.sh"
    launcher.write_text(LAUNCHER.read_text(encoding="utf-8"), encoding="utf-8")
    launcher.chmod(0o644)
    target = tmp_path / "usr-local-bin" / "pib-cerebra"
    target.parent.mkdir(parents=True)
    return home, backend, launcher, target


def _run(tmp_path: Path, script: str, *, chromium: bool = True, **env_overrides):
    stubs = {
        "sudo": SUDO_STUB,
        "xdg-mime": XDG_MIME_STUB,
        "update-desktop-database": UPDATE_DESKTOP_DATABASE_STUB,
    }
    if chromium:
        stubs["chromium"] = "#!/usr/bin/env bash\nexit 0\n"
    stub_bin, core_bin = _install_tools(tmp_path, stubs)
    log = tmp_path / "stub.log"
    log.unlink(missing_ok=True)
    log.touch()

    env = dict(os.environ)
    env.update(PATH=f"{stub_bin}{os.pathsep}{core_bin}", STUB_LOG=str(log))
    env.update({key: str(value) for key, value in env_overrides.items()})
    result = subprocess.run(
        ["bash", "-c", script], capture_output=True, check=False, env=env, text=True
    )
    return result, log.read_text(encoding="utf-8").splitlines()


def _shortcut_script() -> str:
    return _functions() + '\ninstall_cerebra_desktop_shortcut; echo "rc=$?"\n'


# ---- the shortcut, the handler and the migration of the old HTML page --------------------------


def test_setup_installs_the_link_shortcut_its_handler_and_removes_the_html_page(
    tmp_path,
):
    home, backend, launcher, target = _workspace(tmp_path)
    old_html = home / "Desktop" / "Cerebra.html"
    old_html.write_text("<meta refresh>", encoding="utf-8")

    result, calls = _run(
        tmp_path,
        _shortcut_script(),
        HOME=str(home),
        BACKEND_DIR=str(backend),
        PIB_CEREBRA_LAUNCHER_TARGET=str(target),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert "[SUCCESS]" in result.stdout

    # PCManFM opens a non-executable Type=Link without the "Execute File" prompt.
    assert (home / "Desktop" / "Cerebra.desktop").read_text(
        encoding="utf-8"
    ) == SHORTCUT
    assert not old_html.exists(), "the HTML shortcut from older setups has to go"

    handler = home / ".local" / "share" / "applications" / "pib-cerebra.desktop"
    lines = handler.read_text(encoding="utf-8").splitlines()
    assert lines[0] == "[Desktop Entry]"
    assert "Type=Application" in lines
    assert f"Exec={target} %u" in lines
    assert "MimeType=x-scheme-handler/pib-cerebra;" in lines
    assert "NoDisplay=true" in lines
    assert "Terminal=false" in lines

    # absolute path in Exec: the labwc session does not put ~/.local/bin on PATH
    assert str(target).startswith("/")

    assert target.is_symlink()
    assert target.resolve() == launcher.resolve()
    assert f"sudo chmod 755 {launcher}" in calls, calls
    assert f"sudo ln -sfn {launcher} {target}" in calls, calls

    handler_dir = home / ".local" / "share" / "applications"
    assert (
        f"xdg-mime default pib-cerebra.desktop x-scheme-handler/pib-cerebra" in calls
    ), calls
    assert f"update-desktop-database {handler_dir}" in calls, calls


def test_a_second_setup_run_keeps_one_shortcut_one_handler_and_one_link(tmp_path):
    home, backend, launcher, target = _workspace(tmp_path)
    script = _shortcut_script() + "\n" + _shortcut_script()

    result, calls = _run(
        tmp_path,
        script,
        HOME=str(home),
        BACKEND_DIR=str(backend),
        PIB_CEREBRA_LAUNCHER_TARGET=str(target),
    )

    assert result.stdout.count("rc=0") == 2, result.stdout + result.stderr
    assert (home / "Desktop" / "Cerebra.desktop").read_text(
        encoding="utf-8"
    ) == SHORTCUT
    assert sorted(p.name for p in (home / "Desktop").iterdir()) == ["Cerebra.desktop"]
    assert target.is_symlink() and target.resolve() == launcher.resolve()
    assert [call for call in calls if call.startswith("sudo ln")].count(
        f"sudo ln -sfn {launcher} {target}"
    ) == 2


def test_without_chromium_setup_reports_it_and_keeps_the_html_page(tmp_path):
    home, backend, launcher, target = _workspace(tmp_path)

    result, calls = _run(
        tmp_path,
        _shortcut_script(),
        chromium=False,
        HOME=str(home),
        BACKEND_DIR=str(backend),
        PIB_CEREBRA_LAUNCHER_TARGET=str(target),
    )

    assert "rc=1" in result.stdout, result.stdout + result.stderr
    assert "[ERROR]" in result.stdout
    assert "Chromium is not installed" in result.stdout
    # the desktop keeps a working Cerebra entry instead of none
    assert (home / "Desktop" / "Cerebra.html").read_text(encoding="utf-8") == (
        '<meta content="0; url=http://localhost" http-equiv=refresh>'
    )
    assert not (home / "Desktop" / "Cerebra.desktop").exists()
    assert not (
        home / ".local" / "share" / "applications" / "pib-cerebra.desktop"
    ).exists()
    assert not [call for call in calls if call.startswith("xdg-mime")], calls
    assert not target.is_symlink()


def test_the_data_shortcut_stays_an_html_page_and_cerebra_html_is_gone_from_move_setup_files():
    move = _extract("move_setup_files")

    assert "pib_data.html" in move
    assert "Cerebra.html" not in move
    assert "pib-cerebra-launcher" not in move


def test_the_shortcut_step_runs_after_the_setup_files_step():
    main = SETUP_PIB.read_text(encoding="utf-8").split(
        "# ---------- SETUP STARTS FROM HERE -----------", 1
    )[1]

    assert (
        'run_step "Install Cerebra desktop shortcut" install_cerebra_desktop_shortcut'
        in main
    )
    assert main.index('run_step "Install setup files" move_setup_files') < main.index(
        'run_step "Install Cerebra desktop shortcut" install_cerebra_desktop_shortcut'
    )
    assert main.index('run_step "Install Chromium" install_chromium') < main.index(
        'run_step "Install Cerebra desktop shortcut" install_cerebra_desktop_shortcut'
    )


# ---- the launcher --------------------------------------------------------------------------


def _launcher_env(tmp_path: Path):
    stub_bin, core_bin = _install_tools(tmp_path, {"chromium": CHROMIUM_STUB})
    state = tmp_path / "state"
    state.mkdir(exist_ok=True)
    args = tmp_path / "chromium-args"
    args.unlink(missing_ok=True)
    args.touch()
    env = dict(os.environ)
    env.pop("XDG_RUNTIME_DIR", None)
    env.pop("WAYLAND_DISPLAY", None)
    env.update(
        PATH=f"{stub_bin}{os.pathsep}{core_bin}",
        HOME=str(tmp_path),
        STUB_ARGS=str(args),
        STUB_CHROMIUM_SLEEP="30",
        PIB_CEREBRA_CHROMIUM="chromium",
        PIB_CEREBRA_USER_DATA_DIR=str(state / "chromium"),
        PIB_CEREBRA_PID_FILE=str(state / "chromium.pid"),
        PIB_CEREBRA_LOG_FILE=str(state / "launcher.log"),
    )
    return env, state, args


def _kill_pidfile(state: Path):
    pidfile = state / "chromium.pid"
    if not pidfile.exists():
        return
    pid = pidfile.read_text(encoding="utf-8").strip()
    if not pid.isdigit():
        return
    for signal_name in ("TERM", "KILL"):
        subprocess.run(["kill", f"-{signal_name}", "--", f"-{pid}"], check=False)
    deadline = time.time() + 5
    while time.time() < deadline and Path(f"/proc/{pid}").exists():
        time.sleep(0.1)


def _launch(env: dict[str, str], uri: str | None = "pib-cerebra://open"):
    argv = ["bash", str(LAUNCHER)]
    if uri is not None:
        argv.append(uri)
    return subprocess.run(argv, capture_output=True, check=False, env=env, text=True)


def test_the_launcher_maps_the_uri_to_app_mode_on_its_own_profile(tmp_path):
    env, state, args = _launcher_env(tmp_path)
    try:
        result = _launch(env)

        assert result.returncode == 0, result.stdout + result.stderr
        started = args.read_text(encoding="utf-8").split("\n")
        assert len([line for line in started if line.strip()]) == 1, started
        argv = started[0]
        assert "--app=http://localhost" in argv
        assert "--start-maximized" in argv
        assert "--password-store=basic" in argv
        assert "--ozone-platform=wayland" in argv
        assert f"--user-data-dir={state / 'chromium'}" in argv
        assert (state / "chromium").is_dir()
        pid = (state / "chromium.pid").read_text(encoding="utf-8").strip()
        assert pid.isdigit()
    finally:
        _kill_pidfile(state)


def test_a_second_click_does_not_open_a_second_window(tmp_path):
    env, state, args = _launcher_env(tmp_path)
    try:
        first = _launch(env)
        second = _launch(env)

        assert first.returncode == 0, first.stdout + first.stderr
        assert second.returncode == 0, second.stdout + second.stderr
        started = [
            line
            for line in args.read_text(encoding="utf-8").split("\n")
            if line.strip()
        ]
        assert len(started) == 1, started
        log = (state / "launcher.log").read_text(encoding="utf-8")
        assert "already running" in log
    finally:
        _kill_pidfile(state)


def test_the_shortcut_works_again_after_the_window_was_closed(tmp_path):
    env, state, args = _launcher_env(tmp_path)
    try:
        assert _launch(env).returncode == 0
        _kill_pidfile(state)
        # stale pidfile: the browser is gone, so a click has to start a new window
        result = _launch(env)

        assert result.returncode == 0, result.stdout + result.stderr
        started = [
            line
            for line in args.read_text(encoding="utf-8").split("\n")
            if line.strip()
        ]
        assert len(started) == 2, started
    finally:
        _kill_pidfile(state)


def test_the_launcher_rejects_a_foreign_uri_and_reports_a_missing_browser(tmp_path):
    env, state, args = _launcher_env(tmp_path)

    foreign = _launch(env, "pib-cerebra://elsewhere")

    assert foreign.returncode == 2
    assert "unsupported Cerebra URI" in foreign.stderr
    assert args.read_text(encoding="utf-8").strip() == ""

    env["PIB_CEREBRA_CHROMIUM"] = str(tmp_path / "no-such-browser")
    missing = _launch(env)

    assert missing.returncode == 1
    assert "Chromium is not available" in missing.stderr
    assert args.read_text(encoding="utf-8").strip() == ""
