"""Snapshot of every metric family the exporter exposes: the metric contract v1.

Change EXPECTED only together with a `feat!:` / `BREAKING CHANGE` commit: dashboards and
the planned consumers (Ansible role, scrape job) depend on these names. README "Metrics"
lists the same names."""

import platform
import re

import hardware_stubs
from conftest import REPO_ROOT
from prometheus_client import CollectorRegistry, generate_latest

import Weather_Station as ws

EXPECTED = {
    "weather_temperature_celsius",
    "weather_humidity_ratio",
    "weather_pressure_pascals",
    "weather_uv_index",
    "weather_wind_vane_ratio",
    "weather_anemometer_pulses_total",
    "weather_sensor_up",
    "weather_sensor_last_success_timestamp_seconds",
    "weather_exporter_info",
}


def start_everything(monkeypatch):
    hardware_stubs.install(monkeypatch)
    hw = ws.load_hardware()
    registry = CollectorRegistry()
    families = ws.create_families(registry)
    ws.start_sensors(hw, hw.GPIO, families)
    ws.register_dht_metrics(ws.DhtState(), families)
    return registry


def exposed_names(registry):
    """Family names as /metrics shows them, from the `# TYPE` lines."""
    text = generate_latest(registry).decode()
    return {line.split()[2] for line in text.splitlines() if line.startswith("# TYPE ")}


def test_exposed_metric_names_match_the_snapshot(monkeypatch):
    assert exposed_names(start_everything(monkeypatch)) == EXPECTED


def test_metric_table_in_the_code_matches_the_snapshot():
    assert {family.name for family in ws.METRICS} == EXPECTED


def test_readme_metrics_table_lists_exactly_the_snapshot():
    readme = (REPO_ROOT / "README.md").read_text()
    section = readme.split("## Metrics", 1)[1].split("\n## ", 1)[0]
    rows = re.findall(r"^\| `(weather_[a-z_]+)` \|", section, flags=re.M)
    assert sorted(rows) == sorted(EXPECTED)


def test_every_help_string_states_a_unit_or_range():
    units = ("degrees Celsius", "ratio", "pascals", "unitless", "pulses", "1 if",
             "Unix time in seconds", "version")
    for family in ws.METRICS:
        assert any(unit in family.help for unit in units), family


def test_series_exposed_with_all_fakes_working(monkeypatch):
    text = generate_latest(start_everything(monkeypatch)).decode()
    series = {line.split(" ")[0] for line in text.splitlines() if not line.startswith("#")}

    sensors = ("bme280", "bmp3xx", "dht22", "veml6075", "pcf8591")
    assert series == {
        'weather_temperature_celsius{sensor="bme280"}',
        'weather_temperature_celsius{sensor="bmp3xx"}',
        'weather_temperature_celsius{sensor="dht22"}',
        'weather_humidity_ratio{sensor="bme280"}',
        'weather_humidity_ratio{sensor="dht22"}',
        'weather_pressure_pascals{sensor="bme280"}',
        'weather_pressure_pascals{sensor="bmp3xx"}',
        "weather_uv_index",
        "weather_wind_vane_ratio",
        "weather_anemometer_pulses_total",
        *(f'weather_sensor_up{{sensor="{s}"}}' for s in sensors),
        *(f'weather_sensor_last_success_timestamp_seconds{{sensor="{s}"}}' for s in sensors),
        f'weather_exporter_info{{python="{platform.python_version()}",version="1.0.0"}}',
    }
