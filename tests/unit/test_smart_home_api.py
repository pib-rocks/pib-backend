"""SmartHome hub API and hardware-variant coverage."""

import os
import re
import subprocess
from pathlib import Path

import pytest
import yaml

from seed_profiles import PROFILES, get_profile
from service.system_property_service import ALLOWED_HARDWARE_VARIANTS

REPO_ROOT = Path(__file__).resolve().parents[2]
HA_CONFIG = REPO_ROOT / "setup" / "setup_files" / "homeassistant_configuration.yaml"
COMPOSE = REPO_ROOT / "docker-compose.yaml"
SETUP_PIB = REPO_ROOT / "setup" / "setup-pib.sh"

ALL_VARIANTS = (
    "pib4edu",
    "pib4advanced",
    "pib5edu",
    "pib5advanced",
    "pib5museum",
)


@pytest.mark.parametrize("variant", ALL_VARIANTS)
def test_all_variants_have_seed_profiles(variant: str):
    profile = get_profile(variant)
    assert profile.variant == variant
    assert variant in PROFILES


@pytest.mark.parametrize("variant", ALL_VARIANTS)
def test_smart_home_status_on_every_hardware_variant(app, monkeypatch, variant: str):
    monkeypatch.setenv("PIB_HARDWARE_VARIANT", variant)
    with app.test_client() as client:
        response = client.get("/smart-home/status")
    assert response.status_code == 200
    body = response.get_json()
    assert set(body["supportedVariants"]) == set(ALLOWED_HARDWARE_VARIANTS)
    assert body["homeAssistant"]["profile"] == "minimal-in-memory"
    assert body["homeAssistant"]["memoryCapMib"] == 384
    assert body["matterServer"]["memoryCapMib"] == 192


def test_hub_initialize_endpoint(app):
    with app.test_client() as client:
        response = client.post("/smart-home/initialize")
    assert response.status_code == 200
    assert "homeAssistant" in response.get_json()


def test_minimal_home_assistant_config_file():
    text = HA_CONFIG.read_text(encoding="utf-8")
    assert "default_config:" not in text
    assert "recorder:" not in text
    assert "sqlite:///:memory:" not in text
    assert "matter:" not in text
    config = yaml.safe_load(text)
    assert config["http"] == {"server_port": 8123}
    assert "api" in config
    assert "websocket_api" in config


MATTER_SERVER = "matter-server"
MATTER_STORAGE_ARGS = ("--storage-path", "/data")
MATTER_PAA_ARGS = ("--paa-root-cert-dir", "/data/credentials")


def _matter_server_service() -> dict:
    compose = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))
    return compose["services"][MATTER_SERVER]


def _matter_start_script() -> str:
    """The container start command with Compose's ``$$`` escaping undone."""
    service = _matter_server_service()
    command = service["command"]
    if isinstance(command, list):
        command = "\n".join(str(part) for part in command)
    return command.replace("$$", "$")


def test_compose_matter_server_parses_and_keeps_the_image_default_arguments():
    compose = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))
    assert MATTER_SERVER in compose["services"]

    service = _matter_server_service()
    assert service["entrypoint"] == ["/bin/sh", "-c"]
    script = _matter_start_script()
    assert " ".join(MATTER_STORAGE_ARGS) in script
    assert " ".join(MATTER_PAA_ARGS) in script
    # Both the with- and the without-interface branch carry the image's own
    # storage/PAA arguments.
    execs = [
        line.strip() for line in script.splitlines() if "exec matter-server" in line
    ]
    assert len(execs) == 2, execs
    for line in execs:
        assert " ".join(MATTER_STORAGE_ARGS) in line
        assert " ".join(MATTER_PAA_ARGS) in line


def test_compose_matter_server_detects_the_primary_interface_at_startup():
    script = _matter_start_script()
    assert "--primary-interface" in script
    # No interface is hardcoded: neither in the compose file nor in the script.
    assert "wlan0" not in COMPOSE.read_text(encoding="utf-8")
    assert "eth0" not in COMPOSE.read_text(encoding="utf-8")
    # Default route first, then the first UP physical interface.
    assert "ip -o route show default" in script
    assert "/sys/class/net" in script
    assert "operstate" in script


def _run_matter_start_script(tmp_path: Path, default_dev: str | None) -> str:
    """Run the start script with a stub ``ip`` and a fake /sys/class/net tree."""
    net_dir = tmp_path / "net"
    net_dir.mkdir()
    for name, state in (
        ("lo", "unknown"),
        ("docker0", "down"),
        ("veth1234", "up"),
        ("tailscale0", "up"),
        ("eth0", "down"),
        ("wlan0", "up"),
    ):
        interface = net_dir / name
        interface.mkdir()
        (interface / "operstate").write_text(f"{state}\n", encoding="utf-8")

    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    if default_dev is None:
        route = ""
    else:
        route = f"default via 100.75.97.1 dev {default_dev} proto dhcp metric 600"
    (bin_dir / "ip").write_text(f"#!/bin/sh\necho '{route}'\n", encoding="utf-8")
    (bin_dir / "ip").chmod(0o755)
    (bin_dir / "matter-server").write_text(
        '#!/bin/sh\necho "started $*"\n', encoding="utf-8"
    )
    (bin_dir / "matter-server").chmod(0o755)

    script = _matter_start_script().replace("/sys/class/net", str(net_dir))
    result = subprocess.run(
        ["/bin/sh", "-c", script],
        capture_output=True,
        check=False,
        text=True,
        env={
            "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
            "HOME": str(tmp_path),
        },
    )
    assert result.returncode == 0, result.stderr
    return result.stdout


def test_the_start_script_uses_the_default_route_interface(tmp_path):
    out = _run_matter_start_script(tmp_path, default_dev="wlan0")

    assert (
        "started --storage-path /data --paa-root-cert-dir /data/credentials "
        "--primary-interface wlan0" in out
    ), out


def test_the_start_script_falls_back_to_the_up_interface_without_a_route(tmp_path):
    # eth0 is DOWN, so the fallback must pick wlan0 and never the up veth or
    # tailscale interfaces.
    out = _run_matter_start_script(tmp_path, default_dev=None)

    assert "--primary-interface wlan0" in out, out
    assert "--primary-interface eth0" not in out, out


def test_the_start_script_ignores_a_non_physical_default_route(tmp_path):
    out = _run_matter_start_script(tmp_path, default_dev="tailscale0")

    assert "--primary-interface wlan0" in out, out
    assert "--primary-interface tailscale0" not in out, out


def test_the_start_script_starts_without_an_interface_when_none_is_up(tmp_path):
    net_dir = tmp_path / "net"
    net_dir.mkdir()
    for name in ("lo", "eth0"):
        (net_dir / name).mkdir()
        (net_dir / name / "operstate").write_text("down\n", encoding="utf-8")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "ip").write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
    (bin_dir / "ip").chmod(0o755)
    (bin_dir / "matter-server").write_text(
        '#!/bin/sh\necho "started $*"\n', encoding="utf-8"
    )
    (bin_dir / "matter-server").chmod(0o755)

    script = _matter_start_script().replace("/sys/class/net", str(net_dir))
    result = subprocess.run(
        ["/bin/sh", "-c", script],
        capture_output=True,
        check=False,
        text=True,
        env={"PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}"},
    )

    assert result.returncode == 0, result.stderr
    assert "--primary-interface" not in result.stdout.split("started", 1)[1]
    assert "started --storage-path /data --paa-root-cert-dir /data/credentials" in (
        result.stdout
    )


def _extract_shell_function(name: str) -> str:
    text = SETUP_PIB.read_text(encoding="utf-8")
    match = re.search(
        rf"^function {re.escape(name)}\(\) \{{\n.*?^\}}\n",
        text,
        re.DOTALL | re.MULTILINE,
    )
    assert match, f"function {name} not found in setup-pib.sh"
    return match.group(0)


def _seed_config(tmp_path: Path, existing: str | None) -> tuple[str, Path]:
    """Run seed_homeassistant_minimal_config in bash; return (output, dest).

    Covers both the seed branch (no config yet) and the migration branch (an
    older, broken config is present). ``sudo -u pib`` becomes a pass-through, so
    the run only touches tmp_path, and PIB_HA_CONFIG points at the sandbox file.
    """
    app_dir = tmp_path / "app"
    ha_dir = app_dir / "homeassistant"
    ha_dir.mkdir(parents=True)
    dest = ha_dir / "configuration.yaml"
    if existing is not None:
        dest.write_text(existing, encoding="utf-8")

    backend = tmp_path / "backend"
    setup_files = backend / "setup" / "setup_files"
    setup_files.mkdir(parents=True)
    (setup_files / "homeassistant_configuration.yaml").write_text(
        HA_CONFIG.read_text(encoding="utf-8"), encoding="utf-8"
    )

    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    # A pass-through sudo: "-u pib" only names the owner in the sandbox.
    (bin_dir / "sudo").write_text(
        '#!/bin/sh\ncase "$1" in -u) shift 2 ;; esac\nexec "$@"\n',
        encoding="utf-8",
    )
    (bin_dir / "sudo").chmod(0o755)

    script = (
        'function print() { echo "[$1][[ ${2:-} ]]"; }\n'
        'BACKEND_DIR="${STUB_BACKEND_DIR}"\n'
        + _extract_shell_function("seed_homeassistant_minimal_config")
        + '\nseed_homeassistant_minimal_config\necho "rc=$?"\n'
    )
    result = subprocess.run(
        ["bash", "-c", script],
        capture_output=True,
        check=False,
        text=True,
        env={
            "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
            "HOME": str(tmp_path),
            "STUB_BACKEND_DIR": str(backend),
            "PIB_HA_APP_DIR": str(app_dir),
            "PIB_HA_CONFIG": str(dest),
        },
    )
    return result.stdout + result.stderr, dest


def test_seeding_writes_the_clean_minimal_config_when_missing(tmp_path):
    output, dest = _seed_config(tmp_path, existing=None)

    assert "rc=0" in output, output
    text = dest.read_text(encoding="utf-8")
    assert "matter:" not in text
    assert "recorder:" not in text
    assert "sqlite:///:memory:" not in text
    assert yaml.safe_load(text) == yaml.safe_load(HA_CONFIG.read_text(encoding="utf-8"))
    assert (tmp_path / "app" / "matter-server").is_dir()


def test_seeding_keeps_a_healthy_existing_configuration_untouched(tmp_path):
    existing = (
        "http:\n  server_port: 8123\napi:\n"
        "homekit:\n  filter:\n    include_domains: [light]\n"
    )
    output, dest = _seed_config(tmp_path, existing=existing)

    assert "rc=0" in output, output
    assert dest.read_text(encoding="utf-8") == existing
    assert not (dest.parent / "configuration.yaml.bak").exists()


def test_seeding_strips_the_broken_matter_and_recorder_keys(tmp_path):
    broken = (
        "# Resource-minimal Home Assistant configuration\n"
        "http:\n  server_port: 8123\n"
        "api:\n"
        "websocket_api:\n"
        "matter:\n  port: 5580\n"
        "logger:\n  default: warning\n"
        "recorder:\n"
        '  db_url: "sqlite:///:memory:"\n'
        "  purge_keep_days: 1\n"
        "  commit_interval: 3600\n"
        "homekit:\n"
        "  filter:\n"
        "    include_domains:\n"
        "      - light\n"
    )
    output, dest = _seed_config(tmp_path, existing=broken)

    assert "rc=0" in output, output
    repaired = dest.read_text(encoding="utf-8")
    assert "matter:" not in repaired
    assert "recorder:" not in repaired
    assert "sqlite:///:memory:" not in repaired
    # Unrelated user entries survive the migration.
    assert "http:\n  server_port: 8123" in repaired
    assert "websocket_api:" in repaired
    assert "logger:\n  default: warning" in repaired
    assert "homekit:" in repaired and "light" in repaired
    # The original is kept for reference.
    backup = dest.parent / "configuration.yaml.bak"
    assert backup.read_text(encoding="utf-8") == broken
    assert yaml.safe_load(repaired)["homekit"] == {
        "filter": {"include_domains": ["light"]}
    }


def test_matter_commission_valid_setup_code(app):
    with app.test_client() as client:
        response = client.post(
            "/smart-home/matter/commission",
            json={
                "pairingCode": "3497-011-2332",
                "friendlyName": "Desk Lamp",
                "room": "Office",
            },
        )
    assert response.status_code == 201
    body = response.get_json()
    assert body["commissioned"] is True
    assert body["device"]["friendlyName"] == "Desk Lamp"
    assert body["device"]["room"] == "Office"
    assert body["device"]["entityId"].startswith("light.matter_")


def test_matter_commission_valid_mt_qr_payload(app):
    with app.test_client() as client:
        response = client.post(
            "/smart-home/matter/commission",
            json={"pairingCode": "MT:ABC123DEF", "domain": "switch"},
        )
    assert response.status_code == 201
    assert response.get_json()["device"]["domain"] == "switch"


def test_matter_commission_rejects_invalid_code(app):
    with app.test_client() as client:
        response = client.post(
            "/smart-home/matter/commission",
            json={"pairingCode": "not-a-valid-code"},
        )
    assert response.status_code == 400
    assert "Invalid Matter pairing code" in response.get_json()["error"]


def _create_light(client, entity_id="light.living_room_lamp", **extra):
    payload = {
        "entityId": entity_id,
        "domain": "light",
        "friendlyName": extra.pop("friendlyName", "Living Room Lamp"),
        "room": extra.pop("room", "Living Room"),
        "exposeToVoice": extra.pop("exposeToVoice", True),
        **extra,
    }
    return client.post("/smart-home/devices", json=payload)


def test_device_crud_filter_and_actions(app):
    with app.test_client() as client:
        assert _create_light(client).status_code == 201

        listed = client.get("/smart-home/devices")
        assert listed.status_code == 200
        assert len(listed.get_json()["devices"]) == 1

        by_room = client.get(
            "/smart-home/devices", query_string={"room": "Living Room"}
        )
        assert len(by_room.get_json()["devices"]) == 1
        by_domain = client.get("/smart-home/devices", query_string={"domain": "light"})
        assert len(by_domain.get_json()["devices"]) == 1

        patch = client.patch(
            "/smart-home/devices/light.living_room_lamp",
            json={
                "friendlyName": "Main Lamp",
                "room": "Lounge",
                "exposeToVoice": False,
            },
        )
        assert patch.status_code == 200
        updated = patch.get_json()
        assert updated["friendlyName"] == "Main Lamp"
        assert updated["room"] == "Lounge"
        assert updated["exposeToVoice"] is False

        voice_only = client.get(
            "/smart-home/devices", query_string={"voiceOnly": "true"}
        )
        assert voice_only.get_json()["devices"] == []

        on = client.post(
            "/smart-home/devices/light.living_room_lamp/action",
            json={"action": "turn_on"},
        )
        assert on.status_code == 200
        assert on.get_json()["state"] == "on"
        assert on.get_json()["applied"] is True

        brightness = client.post(
            "/smart-home/devices/Main Lamp/action",
            json={"action": "set_brightness", "value": 180},
        )
        assert brightness.status_code == 200
        assert brightness.get_json()["attributes"]["brightness"] == 180

        off = client.post(
            "/smart-home/devices/light.living_room_lamp/action",
            json={"action": "turn_off"},
        )
        assert off.get_json()["state"] == "off"

        deleted = client.delete("/smart-home/devices/light.living_room_lamp")
        assert deleted.status_code == 200
        assert deleted.get_json()["deleted"] is True
        assert client.get("/smart-home/devices").get_json()["devices"] == []


def test_climate_set_temperature_action(app):
    with app.test_client() as client:
        client.post(
            "/smart-home/devices",
            json={
                "entityId": "climate.office",
                "domain": "climate",
                "friendlyName": "Office AC",
                "room": "Office",
            },
        )
        response = client.post(
            "/smart-home/devices/climate.office/action",
            json={"action": "set_temperature", "value": 21.5},
        )
    assert response.status_code == 200
    assert response.get_json()["state"] == "21.5"


def test_v1_smart_home_mirror(app):
    with app.test_client() as client:
        base = client.get("/smart-home/status").get_json()
        mirrored = client.get("/v1/smart-home/status").get_json()
    assert mirrored == base
