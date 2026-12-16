"""PR-2447: setup installs Chromium and makes it the default browser.

setup/display_web_runner.sh starts `chromium` in kiosk mode and the Desktop shortcuts
open Cerebra in the default browser. Without the package /usr/bin/x-www-browser is
browser-choice, so the robot showed a browser chooser (or nothing) instead of Cerebra.

install_chromium() and ensure_chromium_default_browser() are cut out of
setup/setup-pib.sh and run in a bash subprocess with stubs on PATH for sudo, apt-get,
update-alternatives, xdg-mime and chromium. Nothing outside tmp_path is touched.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SETUP_PIB = REPO_ROOT / "setup" / "setup-pib.sh"

# Tools the extracted functions need besides the stubs; resolved from the test's PATH so
# the subprocess never falls through to a real chromium/apt-get on the host.
CORE_TOOLS = ("bash", "grep", "cat", "chmod", "printf", "dirname")

SUDO_STUB = """#!/usr/bin/env bash
while [ $# -gt 0 ]; do
    case "$1" in -*) shift ;; *) break ;; esac
done
if [ $# -eq 0 ]; then exit 0; fi
exec "$@"
"""

# `chromium` is only "installed" by apt-get when STUB_APT_CREATES_CHROMIUM=1, which is what
# the real package does to /usr/bin.
APT_GET_STUB = """#!/usr/bin/env bash
printf 'apt-get %s\\n' "$*" >> "$STUB_LOG"
case "$*" in
    *install*)
        if [ "${STUB_APT_INSTALL_STATUS:-0}" -ne 0 ]; then
            exit "$STUB_APT_INSTALL_STATUS"
        fi
        if [ "${STUB_APT_CREATES_CHROMIUM:-1}" = "1" ] && [ -n "${STUB_BIN:-}" ]; then
            printf '#!/usr/bin/env bash\\nexit 0\\n' > "$STUB_BIN/chromium"
            chmod 755 "$STUB_BIN/chromium"
        fi
        ;;
esac
exit 0
"""

# Records the alternative, so a second run sees the value the first run set.
UPDATE_ALTERNATIVES_STUB = """#!/usr/bin/env bash
printf 'update-alternatives %s\\n' "$*" >> "$STUB_LOG"
current() {
    if [ -n "${STUB_ALT_VALUE_FILE:-}" ] && [ -f "$STUB_ALT_VALUE_FILE" ]; then
        cat "$STUB_ALT_VALUE_FILE"
    else
        printf '%s' "${STUB_ALT_VALUE:-}"
    fi
}
case "$1" in
    --list)
        [ -n "${STUB_ALT_CANDIDATES:-}" ] || exit 2
        printf '%s\\n' "$STUB_ALT_CANDIDATES"
        ;;
    --query)
        echo "Name: x-www-browser"
        echo "Link: /usr/bin/x-www-browser"
        echo "Value: $(current)"
        ;;
    --set)
        if [ -n "${STUB_ALT_VALUE_FILE:-}" ]; then printf '%s\\n' "$3" > "$STUB_ALT_VALUE_FILE"; fi
        ;;
esac
exit 0
"""

# query prints the stored handler (nothing on a fresh image), default stores it.
XDG_MIME_STUB = """#!/usr/bin/env bash
printf 'xdg-mime %s\\n' "$*" >> "$STUB_LOG"
case "$1" in
    query)
        if [ -n "${STUB_XDG_FILE:-}" ] && [ -f "$STUB_XDG_FILE" ]; then cat "$STUB_XDG_FILE"; fi
        ;;
    default)
        if [ -n "${STUB_XDG_FILE:-}" ]; then printf '%s\\n' "$2" > "$STUB_XDG_FILE"; fi
        ;;
esac
exit 0
"""

CHROMIUM_STUB = "#!/usr/bin/env bash\nexit 0\n"

DESKTOP_FILE = """[Desktop Entry]
Name=Web Browser
Exec=x-www-browser %U
Type=Application
"""

PRELUDE = """
function print() { echo "[$1][[ ${2:-} ]]"; }
"""


def _extract(name: str) -> str:
    text = SETUP_PIB.read_text(encoding="utf-8")
    match = re.search(
        rf"^(?:function )?{re.escape(name)}\(\) ?\{{\n.*?^\}}\n",
        text,
        re.DOTALL | re.MULTILINE,
    )
    assert match, f"function {name} not found in setup-pib.sh"
    return match.group(0)


def _functions() -> str:
    return (
        PRELUDE
        + _extract("command_exists")
        + _extract("is_supported_raspbian")
        + _extract("ensure_chromium_default_browser")
        + _extract("install_chromium")
    )


def _install_tools(tmp_path: Path, stubs: dict[str, str]) -> tuple[Path, Path]:
    """stub directory first on PATH, then symlinks to the host's core tools."""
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


def _run(tmp_path: Path, script: str, **env_overrides):
    stub_bin, core_bin = _install_tools(
        tmp_path,
        {
            "apt-get": APT_GET_STUB,
            "sudo": SUDO_STUB,
            "update-alternatives": UPDATE_ALTERNATIVES_STUB,
            "xdg-mime": XDG_MIME_STUB,
        },
    )
    log = tmp_path / "stub.log"
    log.unlink(missing_ok=True)
    log.touch()

    env = dict(os.environ)
    for key in ("XDG_CURRENT_DESKTOP", "PIB_X_WWW_BROWSER_DESKTOP"):
        env.pop(key, None)
    env.update(
        PATH=f"{stub_bin}{os.pathsep}{core_bin}",
        STUB_LOG=str(log),
        STUB_BIN=str(stub_bin),
        STUB_ALT_CANDIDATES=str(stub_bin / "chromium"),
        STUB_ALT_VALUE_FILE=str(tmp_path / "alt.value"),
        STUB_XDG_FILE=str(tmp_path / "xdg.value"),
        DISTRIBUTION="debian",
        DIST_VERSION="trixie",
    )
    env.update({key: str(value) for key, value in env_overrides.items()})
    result = subprocess.run(
        ["bash", "-c", script], capture_output=True, check=False, env=env, text=True
    )
    return result, log.read_text(encoding="utf-8").splitlines()


def _chromium_install_script() -> str:
    return _functions() + '\ninstall_chromium; echo "rc=$?"\n'


def _desktop_file(tmp_path: Path) -> Path:
    desktop = tmp_path / "x-www-browser.desktop"
    desktop.write_text(DESKTOP_FILE, encoding="utf-8")
    return desktop


# ---- fresh Raspberry Pi OS image -------------------------------------------------------------


def test_a_fresh_image_installs_chromium_and_aligns_both_browser_mechanisms(tmp_path):
    desktop = _desktop_file(tmp_path)

    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        STUB_ALT_VALUE="/usr/bin/browser-choice",
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    # APT actually installed the package, update first as the other steps do.
    assert "apt-get update -qq" in calls, calls
    assert "apt-get install -y chromium" in calls, calls
    assert (tmp_path / "bin" / "chromium").exists()
    # x-www-browser: browser-choice (priority 10) is replaced by chromium.
    assert (
        f"update-alternatives --set x-www-browser {tmp_path / 'bin' / 'chromium'}"
        in calls
    )
    # text/html and the http(s) schemes now open x-www-browser.desktop.
    xdg_default = [call for call in calls if call.startswith("xdg-mime default")]
    assert xdg_default == [
        "xdg-mime default x-www-browser.desktop text/html "
        "x-scheme-handler/http x-scheme-handler/https"
    ], calls
    assert (tmp_path / "xdg.value").read_text(encoding="utf-8").strip() == (
        "x-www-browser.desktop"
    )
    assert "Installed Chromium and made it the default browser" in result.stdout
    assert "[ERROR]" not in result.stdout


def test_an_empty_xdg_handler_is_filled_in(tmp_path):
    desktop = _desktop_file(tmp_path)

    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        STUB_ALT_VALUE=str(tmp_path / "bin" / "chromium"),
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert [call for call in calls if call.startswith("xdg-mime default")]
    # The alternative already pointed at chromium, so it is left alone.
    assert not [call for call in calls if "--set" in call], calls


def test_a_browser_choice_handler_is_replaced(tmp_path):
    desktop = _desktop_file(tmp_path)
    handler = tmp_path / "xdg.value"
    handler.write_text("browser-choice.desktop\n", encoding="utf-8")

    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        STUB_ALT_VALUE=str(tmp_path / "bin" / "chromium"),
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert [call for call in calls if call.startswith("xdg-mime default")]
    assert handler.read_text(encoding="utf-8").strip() == "x-www-browser.desktop"


def test_an_operator_chosen_browser_is_left_alone(tmp_path):
    desktop = _desktop_file(tmp_path)
    handler = tmp_path / "xdg.value"
    handler.write_text("firefox-esr.desktop\n", encoding="utf-8")

    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        STUB_ALT_VALUE=str(tmp_path / "bin" / "chromium"),
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert not [call for call in calls if call.startswith("xdg-mime default")], calls
    assert handler.read_text(encoding="utf-8").strip() == "firefox-esr.desktop"
    assert "already firefox-esr.desktop" in result.stdout


# ---- already installed ------------------------------------------------------------------------


def test_an_installed_chromium_skips_apt_and_only_aligns_the_alternative(tmp_path):
    desktop = _desktop_file(tmp_path)
    stub_bin = tmp_path / "bin"
    stub_bin.mkdir()
    (stub_bin / "chromium").write_text(CHROMIUM_STUB, encoding="utf-8")
    (stub_bin / "chromium").chmod(0o755)

    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        STUB_ALT_VALUE="/usr/bin/browser-choice",
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert not [call for call in calls if call.startswith("apt-get")], calls
    assert "Chromium already installed" in result.stdout
    assert f"update-alternatives --set x-www-browser {stub_bin / 'chromium'}" in calls
    assert [call for call in calls if call.startswith("xdg-mime default")]


def test_a_second_run_changes_nothing(tmp_path):
    desktop = _desktop_file(tmp_path)

    first, _ = _run(
        tmp_path,
        _chromium_install_script(),
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        STUB_ALT_VALUE="/usr/bin/browser-choice",
        HOME=str(tmp_path / "home"),
    )
    second, calls = _run(
        tmp_path,
        _chromium_install_script(),
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in first.stdout and "rc=0" in second.stdout
    assert not [call for call in calls if "--set" in call], calls
    assert not [call for call in calls if call.startswith("xdg-mime default")], calls
    assert "Chromium already installed" in second.stdout


# ---- non-Raspbian -----------------------------------------------------------------------------


def test_a_non_raspbian_host_skips_apt_without_failing(tmp_path):
    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        DISTRIBUTION="ubuntu",
        DIST_VERSION="noble",
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert not [call for call in calls if call.startswith("apt-get")], calls
    assert "Skipping APT Chromium installation" in result.stdout
    assert "[ERROR]" not in result.stdout


def test_a_bookworm_install_is_also_covered(tmp_path):
    desktop = _desktop_file(tmp_path)

    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        DIST_VERSION="bookworm",
        PIB_X_WWW_BROWSER_DESKTOP=str(desktop),
        STUB_ALT_VALUE=str(tmp_path / "bin" / "chromium"),
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert "apt-get install -y chromium" in calls, calls


# ---- failures ---------------------------------------------------------------------------------


def test_a_failed_apt_install_prints_an_error_and_fails_the_step(tmp_path):
    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        STUB_APT_INSTALL_STATUS=100,
        HOME=str(tmp_path / "home"),
    )

    assert "rc=1" in result.stdout, result.stdout + result.stderr
    assert "[ERROR][[ Failed to install Chromium via APT ]]" in result.stdout
    assert "Installed Chromium" not in result.stdout
    assert "apt-get install -y chromium" in calls
    # No binary, so neither browser mechanism is touched.
    assert not [call for call in calls if "update-alternatives" in call], calls


def test_a_missing_binary_after_apt_prints_an_error_and_fails_the_step(tmp_path):
    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        STUB_APT_CREATES_CHROMIUM="0",
        HOME=str(tmp_path / "home"),
    )

    assert "rc=1" in result.stdout, result.stdout + result.stderr
    assert "[ERROR][[ Chromium is still missing after apt-get install chromium ]]" in (
        result.stdout
    )
    assert not [call for call in calls if "update-alternatives" in call], calls
    assert "Installed Chromium" not in result.stdout


def test_the_alignment_warns_when_chromium_is_not_on_path(tmp_path):
    script = _functions() + '\nensure_chromium_default_browser; echo "rc=$?"\n'

    result, calls = _run(tmp_path, script, HOME=str(tmp_path / "home"))

    assert "rc=1" in result.stdout, result.stdout + result.stderr
    assert "chromium is not on PATH" in result.stdout
    assert not [call for call in calls if call.startswith("xdg-mime default")]


def test_a_missing_desktop_file_only_skips_the_xdg_part(tmp_path):
    result, calls = _run(
        tmp_path,
        _chromium_install_script(),
        STUB_ALT_VALUE="/usr/bin/browser-choice",
        HOME=str(tmp_path / "home"),
    )

    assert "rc=0" in result.stdout, result.stdout + result.stderr
    assert "apt-get install -y chromium" in calls
    assert not [call for call in calls if call.startswith("xdg-mime default")], calls
    assert "x-www-browser.desktop is not installed" in result.stdout


# ---- step ordering ----------------------------------------------------------------------------


def test_the_setup_installs_chromium_right_after_the_system_packages():
    text = SETUP_PIB.read_text(encoding="utf-8")
    main = text.split("# ---------- SETUP STARTS FROM HERE -----------", 1)[1]

    chromium_step = main.index('run_step "Install Chromium" install_chromium')
    assert chromium_step > main.index(
        'run_step "Install system packages" install_system_packages'
    )
    for later in (
        'run_step "Clone repositories" clone_repositories',
        'run_step "Install setup files" move_setup_files',
        'run_step "Adjust system settings" source',
        "docker_install.sh",
    ):
        assert chromium_step < main.index(later), later
    # A broken installation is reported, the setup goes on to the remaining steps.
    assert re.search(
        r'run_step "Install Chromium" install_chromium \|\| print ERROR "failed to install Chromium"',
        main,
    )


def test_the_installer_never_calls_plain_apt():
    for line in SETUP_PIB.read_text(encoding="utf-8").splitlines():
        code = line.split("#", 1)[0]
        assert not re.search(r"\bapt\s+(update|install)\b", code), line
