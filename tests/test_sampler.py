"""The I2C sensors are read on one sampler thread; scrapes only serialise cached values."""

import logging
import math
import threading
import time
from collections import Counter

import hardware_stubs
import pytest
from prometheus_client import CollectorRegistry, generate_latest

import Weather_Station as ws


class Clock:
    def __init__(self, start):
        self.now = start

    def __call__(self):
        return self.now


@pytest.fixture
def hw(monkeypatch):
    hardware_stubs.install(monkeypatch)
    return ws.load_hardware()


def start(hw):
    registry = CollectorRegistry()
    samplers = ws.start_sensors(hw, hw.GPIO, ws.create_families(registry))
    return registry, samplers


def value(registry, name, **labels):
    return registry.get_sample_value(name, labels or None)


def warnings(caplog):
    return [r for r in caplog.records if r.levelno == logging.WARNING]


def test_sample_period_is_15_seconds_and_stale_after_five_periods():
    assert ws.SAMPLE_PERIOD_SECONDS == 15
    assert ws.SAMPLE_STALE_AFTER_SECONDS == 5 * ws.SAMPLE_PERIOD_SECONDS


def test_scrapes_after_start_up_never_touch_the_bus(hw):
    registry, _ = start(hw)
    hardware_stubs.READS.clear()

    for _ in range(10):
        generate_latest(registry)

    assert hardware_stubs.READS == []
    assert value(registry, "weather_temperature_celsius", sensor="bme280") == 20.0


def test_start_up_takes_one_sample_before_any_scrape(hw):
    registry, _ = start(hw)

    reads = Counter(hardware_stubs.READS)

    assert reads[("AnalogIn", "value")] == 1
    assert max(reads.values()) == 1
    assert value(registry, "weather_uv_index") == 1.5


def test_one_sampler_cycle_reads_each_value_once(hw):
    _, samplers = start(hw)
    hardware_stubs.READS.clear()

    ws.sample_all(samplers.values())

    reads = Counter(hardware_stubs.READS)
    assert reads[("AnalogIn", "value")] == 1
    assert max(reads.values()) == 1
    assert set(reads) == {
        ("VEML6075", "uv_index"),
        ("Adafruit_BME280_I2C", "temperature"),
        ("Adafruit_BME280_I2C", "humidity"),
        ("Adafruit_BME280_I2C", "pressure"),
        ("BMP3XX_I2C", "temperature"),
        ("BMP3XX_I2C", "pressure"),
        ("AnalogIn", "value"),
    }


def test_failing_device_nans_only_its_own_values_and_warns_once(hw, caplog):
    registry, samplers = start(hw)
    for name in ("temperature", "pressure"):
        samplers["bmp3xx"].device.raise_on_read.add(name)

    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        for _ in range(5):
            ws.sample_all(samplers.values())

    assert math.isnan(value(registry, "weather_temperature_celsius", sensor="bmp3xx"))
    assert math.isnan(value(registry, "weather_pressure_pascals", sensor="bmp3xx"))
    assert value(registry, "weather_sensor_up", sensor="bmp3xx") == 0.0
    assert value(registry, "weather_temperature_celsius", sensor="bme280") == 20.0
    assert value(registry, "weather_sensor_up", sensor="bme280") == 1.0
    assert value(registry, "weather_uv_index") == 1.5
    (warning,) = warnings(caplog)
    assert "bmp3xx" in warning.getMessage()
    assert warning.exc_info


def test_recovery_logs_one_info_and_a_new_outage_warns_again(hw, caplog):
    registry, samplers = start(hw)
    sampler = samplers["bme280"]

    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        sampler.device.raise_on_read.add("humidity")
        sampler.sample()
        sampler.sample()
        sampler.device.raise_on_read.clear()
        sampler.sample()
        sampler.sample()
        sampler.device.raise_on_read.add("humidity")
        sampler.sample()

    infos = [r for r in caplog.records if r.levelno == logging.INFO]
    assert len(warnings(caplog)) == 2
    assert [r.getMessage() for r in infos] == ["sensor bme280 recovered"]
    assert all(r.levelno < logging.ERROR for r in caplog.records)


def test_values_and_up_go_stale_when_the_sampler_stops_completing_cycles():
    monotonic = Clock(1000.0)
    wall = Clock(1_700_000_000.0)
    device = hardware_stubs.Adafruit_BME280_I2C()
    registry = CollectorRegistry()
    sampler = ws.SensorSampler("bme280", device, ws.SENSOR_READINGS["bme280"],
                               monotonic=monotonic, wall=wall)
    sampler.register(ws.create_families(registry))

    def temperature():
        return value(registry, "weather_temperature_celsius", sensor="bme280")

    def up():
        return value(registry, "weather_sensor_up", sensor="bme280")

    assert math.isnan(temperature())  # nothing sampled yet
    assert up() == 0.0

    sampler.sample()
    assert temperature() == 20.0
    assert up() == 1.0

    monotonic.now += ws.SAMPLE_STALE_AFTER_SECONDS
    assert temperature() == 20.0  # exactly at the window: still fresh
    monotonic.now += 0.001
    assert math.isnan(temperature())
    assert up() == 0.0
    last = value(registry, "weather_sensor_last_success_timestamp_seconds", sensor="bme280")
    assert last == 1_700_000_000.0


def test_last_success_is_the_last_cycle_where_every_value_read():
    wall = Clock(100.0)
    device = hardware_stubs.Adafruit_BME280_I2C()
    sampler = ws.SensorSampler("bme280", device, ws.SENSOR_READINGS["bme280"], wall=wall)

    assert math.isnan(sampler.last_success_unix())
    sampler.sample()
    assert sampler.last_success_unix() == 100.0

    wall.now = 200.0
    device.raise_on_read.add("humidity")
    sampler.sample()
    assert sampler.last_success_unix() == 100.0
    assert sampler.value("weather_temperature_celsius") == 20.0

    wall.now = 300.0
    device.raise_on_read.clear()
    sampler.sample()
    assert sampler.last_success_unix() == 300.0


def test_scrape_does_not_block_while_the_sampler_is_stuck_in_a_read(hw):
    registry, samplers = start(hw)
    entered = threading.Event()
    release = threading.Event()

    def stuck_read(_device):
        entered.set()
        release.wait(5)
        return 1.0

    sampler = samplers["veml6075"]
    sampler.readings = (("weather_uv_index", stuck_read),)
    worker = threading.Thread(target=sampler.sample, daemon=True)
    worker.start()
    assert entered.wait(1)

    scraped = []
    scraper = threading.Thread(target=lambda: scraped.append(generate_latest(registry)),
                               daemon=True)
    scraper.start()
    scraper.join(1)
    try:
        assert not scraper.is_alive(), "scrape blocked behind the stuck sampler"
        assert b"weather_uv_index 1.5" in scraped[0]  # the previous cycle's value
    finally:
        release.set()
        worker.join(1)


def test_sampler_loop_samples_every_period_and_stops(hw):
    registry, samplers = start(hw)
    samplers["pcf8591"].device.raise_on_read.add("value")
    stop = threading.Event()

    thread = threading.Thread(target=ws.run_sampler,
                              args=(list(samplers.values()), stop, 0.01), daemon=True)
    thread.start()
    deadline = time.monotonic() + 2
    while (time.monotonic() < deadline
           and not math.isnan(value(registry, "weather_wind_vane_ratio"))):
        time.sleep(0.01)
    stop.set()
    thread.join(1)

    assert not thread.is_alive()
    assert math.isnan(value(registry, "weather_wind_vane_ratio"))


def test_start_sampler_runs_a_daemon_thread_that_ends_on_stop(hw):
    _, samplers = start(hw)
    stop = threading.Event()

    thread = ws.start_sampler(samplers, stop)
    assert thread.daemon
    assert thread.is_alive()
    stop.set()
    thread.join(1)
    assert not thread.is_alive()


def test_start_sampler_skips_sensors_unavailable_at_start_up(monkeypatch, hw):
    monkeypatch.setattr(hardware_stubs.VEML6075, "raise_on_init", ValueError("no device"))
    _, samplers = start(hw)
    stop = threading.Event()
    stop.set()  # the loop exits at once; this only checks None is filtered out

    thread = ws.start_sampler(samplers, stop)
    thread.join(1)

    assert samplers["veml6075"] is None
    assert not thread.is_alive()


def test_a_bug_in_one_sampler_cycle_is_logged_and_skips_no_other_sensor(hw, caplog):
    registry, samplers = start(hw)
    samplers["bme280"].sample = lambda: (_ for _ in ()).throw(RuntimeError("bug"))
    samplers["veml6075"].device.raise_on_read.add("uv_index")

    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        ws.sample_all(samplers.values())

    errors = [r for r in caplog.records if r.levelno == logging.ERROR]
    assert len(errors) == 1
    assert "bme280" in errors[0].getMessage()
    assert math.isnan(value(registry, "weather_uv_index"))  # sampled after the bug
