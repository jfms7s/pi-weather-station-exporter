import hardware_stubs
import pytest
from prometheus_client import CollectorRegistry

import Weather_Station as ws

FULL_SCALE_8BIT = 255 << 8  # the largest AnalogIn.value the PCF8591 driver returns


def test_vane_fraction_bounds():
    assert ws.vane_fraction(0) == 0.0
    assert ws.vane_fraction(128 << 8) == pytest.approx(128 / 255)
    assert ws.vane_fraction(FULL_SCALE_8BIT) == 1.0


@pytest.mark.parametrize("raw, expected",
                         [(0, 0.0), (1 << 8, 1 / 255), (128 << 8, 128 / 255),
                          (FULL_SCALE_8BIT, 1.0)])
def test_vane_ratio_is_the_8bit_adc_fraction(monkeypatch, raw, expected):
    monkeypatch.setattr(hardware_stubs.AnalogIn, "readings",
                        {"value": raw, "reference_voltage": 3.3})
    vane = hardware_stubs.AnalogIn()
    registry = CollectorRegistry()
    families = ws.create_families(registry)
    ws.start_sensor("pcf8591", lambda: vane, ws.SENSOR_READINGS["pcf8591"], families)

    assert registry.get_sample_value("weather_wind_vane_ratio") == pytest.approx(expected)
