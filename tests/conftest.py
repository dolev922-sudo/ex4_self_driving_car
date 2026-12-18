"""Shared test fixtures."""

import pytest


@pytest.fixture(autouse=True)
def _races_to_tmp(tmp_path, monkeypatch):
    """Live sessions record every ARMED period to recordings/races; tests must never
    write there (it would show up as real races in the dashboard)."""
    import racelab.live.recorder as rec
    monkeypatch.setattr(rec, "RACES_DIR", tmp_path / "races")
