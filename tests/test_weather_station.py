import subprocess
import sys

import hardware_stubs
import pytest
from conftest import REPO_ROOT
from prometheus_client import CollectorRegistry

import Weather_Station as ws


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


@pytest.fixture
def hw(monkeypatch):
    hardware_stubs.install(monkeypatch)
    return ws.load_hardware()


def test_start_sensors_configures_the_hardware(hw):
    families = ws.create_families(CollectorRegistry())
    samplers = ws.start_sensors(hw, hw.GPIO, families)

    assert set(samplers) == {"veml6075", "bme280", "bmp3xx", "pcf8591"}
    assert all(sampler is not None for sampler in samplers.values()), samplers
    assert ("BMP3XX_I2C.set", "pressure_oversampling", ws.BMP_PRESSURE_OVERSAMPLING) in (
        hardware_stubs.EVENTS
    )
    assert ("setup", ws.ANEMOMETER_PIN, "IN", "PUD_UP") in hardware_stubs.EVENTS
    assert ("add_event_detect", ws.ANEMOMETER_PIN, "BOTH") in hardware_stubs.EVENTS
    analog_in = [event for event in hardware_stubs.EVENTS if event[0] == "AnalogIn"]
    assert [event[1][1] for event in analog_in] == [hw.pcf8591.A0]
