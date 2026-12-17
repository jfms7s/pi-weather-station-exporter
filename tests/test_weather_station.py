import math
import subprocess
import sys

import hardware_stubs
import pytest
from conftest import REPO_ROOT
from prometheus_client import CollectorRegistry, Gauge

import Weather_Station as ws


def sample(registry, name):
    value = registry.get_sample_value(name)
    assert value is not None, f"{name} not exposed"
    return value


def test_module_imports_without_hardware_modules():
    code = (
        "import sys, Weather_Station\n"
        "hw = {'board', 'busio', 'RPi', 'RPi.GPIO', 'adafruit_dht', 'adafruit_veml6075',"
        " 'adafruit_bmp3xx', 'adafruit_bme280', 'adafruit_pcf8591'}\n"
        "loaded = sorted(hw & set(sys.modules))\n"
        "assert not loaded, loaded\n"
    )
    result = subprocess.run(
        [sys.executable, "-c", code], cwd=REPO_ROOT, capture_output=True, text=True, check=False
    )
    assert result.returncode == 0, result.stderr


def test_safe_gauge_failing_read_is_nan_and_sibling_keeps_value():
    registry = CollectorRegistry()

    def broken():
        raise hardware_stubs.SensorReadError("sensor gone")

    broken_gauge = Gauge("broken_metric", "always fails", registry=registry)
    healthy_gauge = Gauge("healthy_metric", "always works", registry=registry)
    ws.safe_gauge(broken_gauge, "broken_metric", broken)
    ws.safe_gauge(healthy_gauge, "healthy_metric", lambda: 42.0)

    assert math.isnan(sample(registry, "broken_metric"))
    assert sample(registry, "healthy_metric") == 42.0


def test_safe_gauge_reports_each_read_outcome():
    outcomes = []
    results = iter([1.0, hardware_stubs.SensorReadError("gone"), 2.0])

    def read():
        result = next(results)
        if isinstance(result, Exception):
            raise result
        return result

    registry = CollectorRegistry()
    gauge = Gauge("outcome_metric", "reports outcomes", registry=registry)
    ws.safe_gauge(gauge, "outcome_metric", read, on_result=outcomes.append)
    for _ in range(3):
        sample(registry, "outcome_metric")

    assert outcomes == [True, False, True]


@pytest.fixture
def hw(monkeypatch):
    hardware_stubs.install(monkeypatch)
    return ws.load_hardware()


def test_start_sensors_configures_the_hardware(hw):
    families = ws.create_families(CollectorRegistry())
    units = ws.start_sensors(hw, hw.GPIO, families)

    assert set(units) == {"veml6075", "bme280", "bmp3xx", "pcf8591", "anemometer"}
    assert all(device is not None for device in units.values()), units
    assert ("BMP3XX_I2C.set", "pressure_oversampling", ws.BMP_PRESSURE_OVERSAMPLING) in (
        hardware_stubs.EVENTS
    )
    assert ("setup", ws.ANEMOMETER_PIN, "IN", "PUD_UP") in hardware_stubs.EVENTS
    assert ("add_event_detect", ws.ANEMOMETER_PIN, "BOTH") in hardware_stubs.EVENTS
    analog_in = [event for event in hardware_stubs.EVENTS if event[0] == "AnalogIn"]
    assert [event[1][1] for event in analog_in] == [hw.pcf8591.A0]
