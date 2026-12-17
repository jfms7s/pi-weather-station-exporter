import logging

import pytest

import Weather_Station as ws


def test_log_level_defaults_to_info():
    assert ws.load_log_level({}) == logging.INFO


@pytest.mark.parametrize("raw", ["", "  "])
def test_log_level_empty_means_default(raw):
    assert ws.load_log_level({"WEATHER_LOG_LEVEL": raw}) == logging.INFO


@pytest.mark.parametrize(("raw", "level"), [
    ("debug", logging.DEBUG),
    ("INFO", logging.INFO),
    (" Warning ", logging.WARNING),
    ("error", logging.ERROR),
])
def test_log_level_is_case_insensitive(raw, level):
    assert ws.load_log_level({"WEATHER_LOG_LEVEL": raw}) == level


@pytest.mark.parametrize("raw", ["loud", "critical", "10", "warn"])
def test_log_level_rejects_other_values(raw):
    with pytest.raises(SystemExit) as excinfo:
        ws.load_log_level({"WEATHER_LOG_LEVEL": raw})
    assert "WEATHER_LOG_LEVEL" in str(excinfo.value)
