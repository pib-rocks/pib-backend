"""Unit coverage for Marimo notebook templates in marimo_service."""

import stat

import service.marimo_service as marimo_service
from service.marimo_service import DEFAULT_DEMO_NOTEBOOK, EMPTY_NOTEBOOK


def test_default_demo_notebook_uses_clean_pib_sdk_import():
    """Demo must use clean pib_sdk imports; system Python provides the package via setup."""
    assert "import pib_sdk" in DEFAULT_DEMO_NOTEBOOK
    assert "from pib_sdk import Write" in DEFAULT_DEMO_NOTEBOOK
    assert "pib = Write()" in DEFAULT_DEMO_NOTEBOOK
    assert "sys.path" not in DEFAULT_DEMO_NOTEBOOK
    assert "import glob" not in DEFAULT_DEMO_NOTEBOOK
    assert "/usr/local/lib/python3.*/dist-packages" not in DEFAULT_DEMO_NOTEBOOK
    assert "from pib_sdk import Write as Pib" not in DEFAULT_DEMO_NOTEBOOK

    import_idx = DEFAULT_DEMO_NOTEBOOK.index("from pib_sdk import Write")
    instantiate_idx = DEFAULT_DEMO_NOTEBOOK.index("pib = Write()")
    assert import_idx < instantiate_idx


def test_empty_notebook_is_minimal_starter():
    assert "import marimo" in EMPTY_NOTEBOOK
    assert "from pib_sdk" not in EMPTY_NOTEBOOK
    assert "def __():\n    return" in EMPTY_NOTEBOOK


def test_ensure_dir_makes_the_demo_notebook_writable(tmp_path, monkeypatch):
    """The flask app runs as root; pib-marimo runs as pib and must be able to save."""
    notebooks = tmp_path / "notebooks"
    monkeypatch.setattr(marimo_service, "NOTEBOOKS_DIR", str(notebooks))

    marimo_service._ensure_dir()

    demo = notebooks / "pib_sdk_demo.py"
    assert demo.exists()
    assert demo.read_text(encoding="utf-8") == DEFAULT_DEMO_NOTEBOOK
    mode = demo.stat().st_mode
    assert mode & stat.S_IWUSR
    assert mode & stat.S_IWGRP
    assert mode & stat.S_IWOTH
    assert stat.S_IMODE(mode) == 0o666


def test_create_notebook_makes_the_new_notebook_writable(tmp_path, monkeypatch):
    notebooks = tmp_path / "notebooks"
    monkeypatch.setattr(marimo_service, "NOTEBOOKS_DIR", str(notebooks))

    status, body = marimo_service.create_notebook("my notebook")

    assert status == 201, body
    created = notebooks / "my_notebook.py"
    assert created.exists()
    assert created.read_text(encoding="utf-8") == EMPTY_NOTEBOOK
    mode = created.stat().st_mode
    assert mode & stat.S_IWGRP
    assert mode & stat.S_IWOTH
    assert stat.S_IMODE(mode) == 0o666


def test_make_user_writable_never_raises_on_a_missing_path(tmp_path):
    """Best effort: a chmod failure must not break notebook creation."""
    missing = str(tmp_path / "does-not-exist.py")

    marimo_service._make_user_writable(missing)
