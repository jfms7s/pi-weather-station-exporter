"""A sensor (or the I2C bus) failing at start-up takes down only its own series."""

import logging
import math

import hardware_stubs
import pytest
from prometheus_client import CollectorRegistry, generate_latest

import Weather_Station as ws

I2C_UNITS = tuple(ws.SENSOR_READINGS)
ALL_UNITS = (*I2C_UNITS, "anemometer")
LABELS = {family.name: family.labels for family in ws.METRICS}
READING_FAMILIES = {family for readings in ws.SENSOR_READINGS.values() for family, _ in readings}


@pytest.fixture
def hw(monkeypatch):
    hardware_stubs.install(monkeypatch)
    return ws.load_hardware()


def break_unit(monkeypatch, hw, unit):
    if unit == "anemometer":
        hw.GPIO.raise_on_add_event_detect = RuntimeError("Failed to add edge detection")
        return
    fake = {
        "veml6075": hardware_stubs.VEML6075,
        "bme280": hardware_stubs.Adafruit_BME280_I2C,
        "bmp3xx": hardware_stubs.BMP3XX_I2C,
        "pcf8591": hardware_stubs.PCF8591,
    }[unit]
    monkeypatch.setattr(fake, "raise_on_init", ValueError(f"No I2C device for {unit}"))


def start(hw, caplog):
    registry = CollectorRegistry()
    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        ws.start_sensors(hw, hw.GPIO, ws.create_families(registry))
    return registry


def exposed_names(registry):
    text = generate_latest(registry).decode()
    return {line.split()[2] for line in text.splitlines() if line.startswith("# TYPE ")}


def unit_values(registry, unit):
    values = []
    for family, _ in ws.SENSOR_READINGS[unit]:
        labels = {"sensor": unit} if "sensor" in LABELS[family] else None
        values.append(registry.get_sample_value(family, labels))
    return values


def up(registry, unit):
    return registry.get_sample_value("weather_sensor_up", {"sensor": unit})


@pytest.mark.parametrize("unit", ALL_UNITS)
def test_startup_failure_of_one_unit_only_takes_down_its_own_series(
        monkeypatch, hw, caplog, unit):
    break_unit(monkeypatch, hw, unit)
    registry = start(hw, caplog)

    assert READING_FAMILIES <= exposed_names(registry)
    for other in I2C_UNITS:
        values = unit_values(registry, other)
        if other == unit:
            assert all(math.isnan(value) for value in values), values
            assert up(registry, other) == 0.0
        else:
            assert not any(math.isnan(value) for value in values), (other, values)
            assert up(registry, other) == 1.0
    anemometer_exported = "weather_anemometer_pulses_total" in exposed_names(registry)
    assert anemometer_exported == (unit != "anemometer")

    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert len(errors) == 1
    assert unit in errors[0].getMessage()


def test_startup_with_i2c_bus_unavailable_keeps_the_anemometer(monkeypatch, hw, caplog):
    monkeypatch.setattr(hardware_stubs.I2C, "raise_on_init", OSError("no /dev/i2c-1"))
    registry = start(hw, caplog)

    for unit in I2C_UNITS:
        assert all(math.isnan(value) for value in unit_values(registry, unit)), unit
        assert up(registry, unit) == 0.0
    hw.GPIO.callbacks[ws.ANEMOMETER_PIN](ws.ANEMOMETER_PIN)
    assert registry.get_sample_value("weather_anemometer_pulses_total") == 1.0


@pytest.mark.parametrize("unit", ALL_UNITS)
def test_scrape_after_unavailable_startup_logs_nothing(monkeypatch, hw, caplog, unit):
    break_unit(monkeypatch, hw, unit)
    registry = start(hw, caplog)
    caplog.clear()

    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        generate_latest(registry)
        generate_latest(registry)

    assert caplog.records == []
