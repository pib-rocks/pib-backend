import pytest

from pib_hermes_config import compose_soul_text
from service import personality_service, soul_service

# SOUL.md is the daemon's composition (identity + robot context, PR-2418); keep a
# live motion model out of the compared text (PR-2176).
pytestmark = pytest.mark.usefixtures("no_live_motion_model")


@pytest.fixture()
def client(app):
    return app.test_client()


def test_soul_append_is_bounded_and_appends(
    client, make_personality, tmp_path, monkeypatch
):
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    personality = make_personality(description="Basis.")
    base_description = personality.description

    response = client.post(
        f"/voice-assistant/personality/{personality.personality_id}/soul/append",
        json={"lesson": "Der Nutzer heißt Jürgen."},
    )

    assert response.status_code == 200
    description = personality_service.get_personality(
        personality.personality_id
    ).description
    # Default SOUL already ends with "\n", so append_soul_lesson adds no extra separator.
    assert description == base_description + "Der Nutzer heißt Jürgen."
    # The file is the same composition the daemon writes: the stored identity,
    # the appended lesson, and the trailing newline the daemon's writer adds.
    assert soul_service.read_soul(personality.personality_id) == compose_soul_text(
        soul_text=description, personality_name=personality.name
    )
    assert (
        soul_service.read_soul(personality.personality_id).rstrip("\n") == description
    )
    # PR-2424: the stored identity is the custom text, written once — appending a
    # lesson neither adds nor stacks a fixed robot line.
    assert soul_service.read_soul(personality.personality_id).startswith("Basis.")
    assert "Du bist der humanoide Roboter" not in soul_service.read_soul(
        personality.personality_id
    )
    assert soul_service.read_soul(personality.personality_id).count("Basis.") == 1

    empty_response = client.post(
        f"/voice-assistant/personality/{personality.personality_id}/soul/append",
        json={"lesson": "   "},
    )
    assert empty_response.status_code == 400
    assert (
        personality_service.get_personality(personality.personality_id).description
        == description
    )


def test_soul_append_rejects_oversized_lesson(
    client, make_personality, tmp_path, monkeypatch
):
    monkeypatch.setenv("PIB_HERMES_PROFILES_DIR", str(tmp_path))
    personality = make_personality(description="Basis.")
    original = personality.description

    response = client.post(
        f"/voice-assistant/personality/{personality.personality_id}/soul/append",
        json={"lesson": "x" * 5000},
    )

    assert response.status_code == 400
    assert (
        personality_service.get_personality(personality.personality_id).description
        == original
    )
    # A failed creation-time daemon call must not leave a SOUL-only profile.
    assert soul_service.read_soul(personality.personality_id) == ""
