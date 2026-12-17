"""Behaviour of the metric contract v1: per-sensor health, unit conversions, the anemometer
Counter and the exporter info."""

import math
import platform

import hardware_stubs
import pytest
from prometheus_client import CollectorRegistry, generate_latest

import Weather_Station as ws


@pytest.fixture
def hw(monkeypatch):
    hardware_stubs.install(monkeypatch)
    return ws.load_hardware()


def start(hw):
    registry = CollectorRegistry()
    families = ws.create_families(registry)
    samplers = ws.start_sensors(hw, hw.GPIO, families)
    return registry, families, samplers


def fail(samplers, sensor, *values):
    """Make `values` of `sensor` fail to read, and run one sampler cycle."""
    samplers[sensor].device.raise_on_read.update(values)
    samplers[sensor].sample()


def value(registry, name, **labels):
    return registry.get_sample_value(name, labels or None)


def test_fake_readings_are_exported_in_base_units(hw):
    registry, _, samplers = start(hw)
    assert all(sampler is not None for sampler in samplers.values()), samplers

    assert value(registry, "weather_temperature_celsius", sensor="bme280") == 20.0
    assert value(registry, "weather_temperature_celsius", sensor="bmp3xx") == 19.0
    assert value(registry, "weather_humidity_ratio", sensor="bme280") == pytest.approx(0.55)
    assert value(registry, "weather_pressure_pascals", sensor="bme280") == pytest.approx(101200.0)
    assert value(registry, "weather_pressure_pascals", sensor="bmp3xx") == pytest.approx(101300.0)
    assert value(registry, "weather_uv_index") == 1.5
    assert value(registry, "weather_wind_vane_ratio") == 32768 / ws.WIND_VANE_FULL_SCALE


def test_failing_bme280_read_is_nan_and_down_while_bmp3xx_stays_up(hw):
    registry, _, samplers = start(hw)
    fail(samplers, "bme280", "temperature")

    text = generate_latest(registry).decode()

    assert 'weather_temperature_celsius{sensor="bme280"} NaN' in text
    assert 'weather_sensor_up{sensor="bme280"} 0.0' in text
    assert 'weather_sensor_up{sensor="bmp3xx"} 1.0' in text
    # The BME280's other values still read; only the sensor as a whole is down.
    assert value(registry, "weather_humidity_ratio", sensor="bme280") == pytest.approx(0.55)


def test_sensor_comes_back_up_when_its_read_recovers(hw):
    registry, _, samplers = start(hw)
    fail(samplers, "bme280", "humidity")
    assert value(registry, "weather_sensor_up", sensor="bme280") == 0.0

    samplers["bme280"].device.raise_on_read.clear()
    samplers["bme280"].sample()
    assert value(registry, "weather_sensor_up", sensor="bme280") == 1.0


def test_every_read_sensor_is_up_with_a_last_success_after_start_up(hw):
    registry, _, _ = start(hw)  # start-up takes the first sample

    for sensor in ws.SENSOR_READINGS:
        assert value(registry, "weather_sensor_up", sensor=sensor) == 1.0, sensor
        last = value(registry, "weather_sensor_last_success_timestamp_seconds", sensor=sensor)
        assert last > 1_700_000_000, sensor


def test_health_reports_the_latest_sampler_cycle(hw):
    registry, _, samplers = start(hw)
    fail(samplers, "bmp3xx", "pressure")

    text = generate_latest(registry).decode()

    assert 'weather_sensor_up{sensor="bmp3xx"} 0.0' in text
    assert 'weather_sensor_up{sensor="bme280"} 1.0' in text


def test_sensor_unavailable_at_startup_is_down_with_nan_last_success(monkeypatch, hw):
    monkeypatch.setattr(hardware_stubs.VEML6075, "raise_on_init", ValueError("no device"))
    registry, _, samplers = start(hw)
    generate_latest(registry)

    assert samplers["veml6075"] is None
    assert math.isnan(value(registry, "weather_uv_index"))
    assert value(registry, "weather_sensor_up", sensor="veml6075") == 0.0
    assert math.isnan(value(registry, "weather_sensor_last_success_timestamp_seconds",
                            sensor="veml6075"))


def test_seven_anemometer_edges_count_seven_pulses(hw):
    registry, _, _ = start(hw)
    callback = hw.GPIO.callbacks[ws.ANEMOMETER_PIN]
    for _ in range(7):
        callback(ws.ANEMOMETER_PIN)

    text = generate_latest(registry).decode()

    assert "weather_anemometer_pulses_total 7.0" in text
    assert "# TYPE weather_anemometer_pulses_total counter" in text
    assert "_created" not in text
    # Reading it does not consume it.
    assert value(registry, "weather_anemometer_pulses_total") == 7.0


def test_anemometer_unavailable_at_startup_is_absent_not_zero(hw, caplog):
    hw.GPIO.raise_on_add_event_detect = RuntimeError("Failed to add edge detection")
    registry, _, _ = start(hw)

    assert "weather_anemometer_pulses_total" not in generate_latest(registry).decode()
    assert value(registry, "weather_uv_index") == 1.5


def test_exporter_info_reports_version_and_python():
    registry = CollectorRegistry()
    ws.create_families(registry)

    labels = {"version": ws.__version__, "python": platform.python_version()}
    assert ws.__version__ == "1.0.0"
    assert value(registry, "weather_exporter_info", **labels) == 1.0
