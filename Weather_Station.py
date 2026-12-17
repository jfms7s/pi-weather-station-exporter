#!/usr/bin/env python3

import functools
import logging
import os
import platform
import signal
import threading
import time
import types
from pathlib import Path
from typing import NamedTuple

from prometheus_client import (
    REGISTRY,
    Counter,
    Gauge,
    Info,
    disable_created_metrics,
    start_http_server,
)

__version__ = "1.0.0"

log = logging.getLogger("weather_station")

# Where /metrics listens. Override with the WEATHER_BIND and WEATHER_PORT environment
# variables (for example `Environment=` in a systemd unit); unset means these defaults.
HTTP_BIND = "0.0.0.0"
HTTP_PORT = 8705

# Log level, overridable with WEATHER_LOG_LEVEL (one of these names, any case).
LOG_LEVEL = "INFO"
LOG_LEVELS = {"DEBUG": logging.DEBUG, "INFO": logging.INFO, "WARNING": logging.WARNING,
              "ERROR": logging.ERROR}

# Hardware wiring: README "Hardware wiring" lists these; keep the two in step.

# Anemometer: pulse input on a GPIO pin (BCM numbering), internal pull-up, both edges
# counted.
ANEMOMETER_PIN = 17
# Anemometer edges (rising + falling) per full rotation, unverified. Not used in the code:
# rotations per second are rate(weather_anemometer_pulses_total[5m]) / 40 in PromQL.
PULSES_PER_ROTATION = 40

# Wind vane: analog voltage on a PCF8591 ADC channel (name of the channel constant in the
# adafruit_pcf8591.pcf8591 module).
WIND_VANE_ADC_CHANNEL = "A0"
# The divisor weather_wind_vane_ratio uses. adafruit_pcf8591's AnalogIn.value is the 8-bit
# reading shifted left by 8 (analog_in.py:70 in 1.0.25), so it tops out at 255 << 8 =
# 65280 and a full-scale reading gives 0.996, not 1.0. Kept at 65535 until the scale fix
# lands (issue note review-wind-vane-scale-and-duplicated-conversion).
WIND_VANE_FULL_SCALE = 65535

# DHT22: read through the kernel's `dht11` IIO driver (it handles the DHT22 too),
# enabled on the Pi with `dtoverlay=dht11,gpiopin=19` (README: DHT22). The kernel does the
# bit timing and exposes the reading in sysfs, in milli-degrees Celsius and milli-percent.
IIO_DEVICES_DIR = Path("/sys/bus/iio/devices")
DHT_IIO_DRIVER_NAME = "dht11"  # the device's `name` is this, or `dht11@<pin in hex>`
# Two reads per 30 s Prometheus scrape interval; the DHT22 can't be read faster than 2 s.
DHT_POLL_INTERVAL_SECONDS = 15
# After this long without a good read the DHT gauges report NaN instead of the last value.
DHT_STALE_AFTER_SECONDS = 5 * DHT_POLL_INTERVAL_SECONDS

# The I2C sensors are read once per period on one sampler thread; a /metrics request only
# serialises the cached values and never touches the bus. 15 s gives two samples per 30 s
# Prometheus scrape interval, the same as the DHT22.
SAMPLE_PERIOD_SECONDS = 15
# After this long without a completed sample (a sampler stuck inside a wedged I2C call),
# a sensor's values report NaN and its weather_sensor_up 0.
SAMPLE_STALE_AFTER_SECONDS = 5 * SAMPLE_PERIOD_SECONDS

# I2C sensors (bus 1, board.SCL/board.SDA). VEML6075, PCF8591 and BME280 use their
# drivers' default addresses.
BMP3XX_I2C_ADDRESS = 0x76
BMP_PRESSURE_OVERSAMPLING = 8
BMP_TEMPERATURE_OVERSAMPLING = 2

VEML6075_INTEGRATION_TIME_MS = 200


class MetricFamily(NamedTuple):
    name: str     # as exposed on /metrics
    kind: str     # "gauge", "counter" or "info"
    help: str     # states the unit or range
    labels: tuple


# The metric contract, v1. README "Metrics" has the same table and
# tests/test_metric_names.py pins it; change a name, unit or label only in a `feat!:`
# commit, since dashboards copy these names. Every family is created from this table in
# create_families(), so a half-rename is impossible.
METRICS = (
    MetricFamily("weather_temperature_celsius", "gauge",
                 "Air temperature in degrees Celsius", ("sensor",)),
    MetricFamily("weather_humidity_ratio", "gauge",
                 "Relative humidity as a ratio (0-1)", ("sensor",)),
    MetricFamily("weather_pressure_pascals", "gauge",
                 "Barometric pressure in pascals", ("sensor",)),
    MetricFamily("weather_uv_index", "gauge",
                 "UV index (unitless, VEML6075)", ()),
    MetricFamily("weather_wind_vane_ratio", "gauge",
                 "Wind vane ADC reading as a ratio of full scale (0-1, uncalibrated)", ()),
    MetricFamily("weather_anemometer_pulses_total", "counter",
                 "Anemometer pulses (rising and falling edges) since start", ()),
    MetricFamily("weather_sensor_up", "gauge",
                 "1 if the last read of every value of the sensor succeeded, 0 if not",
                 ("sensor",)),
    MetricFamily("weather_sensor_last_success_timestamp_seconds", "gauge",
                 "Unix time in seconds of the sensor's last successful read "
                 "(NaN before the first)", ("sensor",)),
    MetricFamily("weather_exporter_info", "info",
                 "Exporter version and Python version", ()),
)

_FAMILY_LABELS = {family.name: family.labels for family in METRICS}
_FAMILY_CLASSES = {"gauge": Gauge, "counter": Counter, "info": Info}
# prometheus_client appends these itself, so a family is registered without them.
_EXPOSED_SUFFIXES = {"counter": "_total", "info": "_info"}


class Families(dict):
    """{exposed name: metric} for every METRICS family, plus the registry they live in."""

    def __init__(self, registry):
        super().__init__()
        self.registry = registry


def create_families(registry=REGISTRY):
    """Create every METRICS family in `registry`, in table order, and set the info."""
    # Without this every Counter also exposes a `<name>_created` gauge, a name outside the
    # contract. It is a process-wide prometheus_client setting and calling it twice is fine.
    disable_created_metrics()
    families = Families(registry)
    for family in METRICS:
        base = family.name.removesuffix(_EXPOSED_SUFFIXES.get(family.kind, ""))
        families[family.name] = _FAMILY_CLASSES[family.kind](
            base, family.help, family.labels, registry=registry)
    families["weather_exporter_info"].info(
        {"version": __version__, "python": platform.python_version()})
    return families


def series(families, name, sensor):
    """The child of family `name` for `sensor`, or the family itself if it has no
    `sensor` label (weather_uv_index, weather_wind_vane_ratio). Returns (metric, the
    series name for log lines)."""
    family = families[name]
    if "sensor" in _FAMILY_LABELS[name]:
        return family.labels(sensor=sensor), f'{name}{{sensor="{sensor}"}}'
    return family, name


def load_http_config(environ):
    """Return (bind address, port) for the metrics server from WEATHER_BIND and
    WEATHER_PORT in `environ`, defaulting to HTTP_BIND and HTTP_PORT. Port 0 picks a free
    ephemeral port. An invalid port stops start-up with a message naming the variable."""
    addr = environ.get("WEATHER_BIND", "").strip() or HTTP_BIND
    raw_port = environ.get("WEATHER_PORT", "").strip()
    if not raw_port:
        return addr, HTTP_PORT
    try:
        port = int(raw_port)
    except ValueError:
        port = None
    if port is None or not 0 <= port <= 65535:
        raise SystemExit(f"WEATHER_PORT must be an integer from 0 to 65535, got {raw_port!r}")
    return addr, port


def load_log_level(environ):
    """Return the logging level from WEATHER_LOG_LEVEL in `environ` (DEBUG, INFO, WARNING
    or ERROR, any case), defaulting to LOG_LEVEL. Any other value stops start-up with a
    message naming the variable."""
    raw = environ.get("WEATHER_LOG_LEVEL", "").strip()
    level = LOG_LEVELS.get((raw or LOG_LEVEL).upper())
    if level is None:
        raise SystemExit(
            f"WEATHER_LOG_LEVEL must be one of {', '.join(LOG_LEVELS)}, got {raw!r}")
    return level


def load_hardware():
    """Import the hardware driver modules. Kept out of module level so the script
    can be imported (and tested) on a machine that is not a Raspberry Pi."""
    import adafruit_bmp3xx
    import adafruit_veml6075
    import board
    import busio
    from adafruit_bme280 import basic as adafruit_bme280
    from adafruit_pcf8591 import pcf8591
    from adafruit_pcf8591.analog_in import AnalogIn
    from RPi import GPIO

    return types.SimpleNamespace(
        board=board,
        busio=busio,
        adafruit_veml6075=adafruit_veml6075,
        adafruit_bmp3xx=adafruit_bmp3xx,
        adafruit_bme280=adafruit_bme280,
        GPIO=GPIO,
        pcf8591=pcf8591,
        AnalogIn=AnalogIn,
    )


class SensorSampler:
    """One live I2C device: the sampler thread reads each of its values once per cycle
    with sample(), and scrapes only read the cached result.

    A value whose read fails is NaN until a later cycle reads it again. The sensor is up
    only while every value of its last cycle read fine (so one failing value, say
    humidity, marks it down), and its last success is the end of the last such cycle.
    Freshness is judged at collection time: if no cycle has completed for
    SAMPLE_STALE_AFTER_SECONDS (the sampler is stuck in a wedged I2C call), every value
    is NaN and the sensor is down.

    Logging is per sensor and per state change: one WARNING (with the first error's
    traceback) when it starts failing, one INFO when it recovers, DEBUG in between. The
    sampler runs at a fixed period whatever the request rate, so a flapping sensor logs at
    most twice per cycle.

    Each series takes its own snapshot of the cache, so within one scrape two values of the
    same sensor (or a value and `up`) can come from adjacent cycles; each value on its own
    is always consistent."""

    def __init__(self, sensor, device, readings, monotonic=time.monotonic, wall=time.time):
        self.sensor = sensor
        self.device = device
        self.readings = tuple(readings)
        self._monotonic = monotonic
        self._wall = wall
        self._lock = threading.Lock()
        self._values = {}
        self._all_ok = False
        self._sampled_monotonic = None
        self._last_success_unix = None
        self._failing = False  # touched only by the sampling thread

    def sample(self):
        """Read every value once. Never raises: a failed read becomes NaN."""
        values, errors = {}, []
        for family, read in self.readings:
            try:
                values[family] = read(self.device)
            except Exception as error:
                values[family] = float("nan")
                errors.append((family, error))
        with self._lock:
            self._values = values
            self._all_ok = not errors
            self._sampled_monotonic = self._monotonic()
            if not errors:
                self._last_success_unix = self._wall()
        self._log_state(errors)

    def _log_state(self, errors):
        if errors and not self._failing:
            self._failing = True
            log.warning("sensor %s read failed (%s); reporting NaN until it recovers",
                        self.sensor, ", ".join(family for family, _ in errors),
                        exc_info=errors[0][1])
        elif errors:
            log.debug("sensor %s read still failing: %s", self.sensor, errors[0][1])
        elif self._failing:
            self._failing = False
            log.info("sensor %s recovered", self.sensor)

    def _fresh(self):
        sampled = self._sampled_monotonic
        return (sampled is not None
                and self._monotonic() - sampled <= SAMPLE_STALE_AFTER_SECONDS)

    def value(self, family):
        with self._lock:
            if not self._fresh():
                return float("nan")
            return self._values.get(family, float("nan"))

    def up(self):
        with self._lock:
            return 1.0 if self._all_ok and self._fresh() else 0.0

    def last_success_unix(self):
        with self._lock:
            last = self._last_success_unix
        return float("nan") if last is None else last

    def register(self, families):
        """Export the cached values and the sensor's health series."""
        for family, _ in self.readings:
            metric, _ = series(families, family, self.sensor)
            metric.set_function(functools.partial(self.value, family))
        register_health(families, self.sensor, self.up, self.last_success_unix)


def register_health(families, sensor, up, last_success_unix):
    """Export `up()` and `last_success_unix()` as the sensor's weather_sensor_up and
    weather_sensor_last_success_timestamp_seconds series."""
    families["weather_sensor_up"].labels(sensor=sensor).set_function(up)
    families["weather_sensor_last_success_timestamp_seconds"].labels(
        sensor=sensor).set_function(last_success_unix)


def vane_fraction(raw16):
    """The vane's ADC reading (AnalogIn.value, 16-bit scaled) as a fraction of
    WIND_VANE_FULL_SCALE."""
    return raw16 / WIND_VANE_FULL_SCALE


# Each I2C device is one unit of failure and one `sensor` label value. Its values, as
# (family, read(device)), are registered against the live device, or as NaN when the
# device can't be built. Units are converted here, not in PromQL: the drivers report
# humidity in percent and pressure in hPa.
SENSOR_READINGS = {
    "veml6075": (
        ("weather_uv_index", lambda veml: veml.uv_index),
    ),
    "bme280": (
        ("weather_temperature_celsius", lambda bme280: bme280.temperature),
        ("weather_humidity_ratio", lambda bme280: bme280.humidity / 100),
        ("weather_pressure_pascals", lambda bme280: bme280.pressure * 100),
    ),
    "bmp3xx": (
        ("weather_temperature_celsius", lambda bmp: bmp.temperature),
        ("weather_pressure_pascals", lambda bmp: bmp.pressure * 100),
    ),
    "pcf8591": (
        ("weather_wind_vane_ratio", lambda vane: vane_fraction(vane.value)),
    ),
}


def _report_nan():
    return float("nan")


def _report_zero():
    return 0.0


def start_sensor(sensor, build, readings, families):
    """Build one device with `build()`, take its first sample and register its series.

    The first sample is taken here, before the sampler thread starts, so the first scrape
    already has values. If building fails (missing device, wrong address, bus error), log
    one ERROR naming the sensor and register its values as a constant NaN and its
    weather_sensor_up as 0, which never raise or log on a scrape, so every other sensor
    keeps working. Returns the SensorSampler, or None when the device is unavailable.
    There is no retry: a reseated sensor comes back on the next restart."""
    try:
        device = build()
    except Exception:
        log.exception("sensor %s unavailable at start-up; its metrics report NaN", sensor)
        for family, _ in readings:
            metric, _ = series(families, family, sensor)
            metric.set_function(_report_nan)
        register_health(families, sensor, _report_zero, _report_nan)
        return None
    sampler = SensorSampler(sensor, device, readings)
    sampler.sample()
    sampler.register(families)
    return sampler


def build_i2c(hw):
    """Open the I2C bus, or return None (logged once) if it can't be opened."""
    try:
        return hw.busio.I2C(hw.board.SCL, hw.board.SDA)
    except Exception:
        log.exception("I2C bus unavailable at start-up; every I2C sensor reports NaN")
        return None


def _require_i2c(i2c):
    if i2c is None:
        raise RuntimeError("I2C bus unavailable")
    return i2c


def build_veml6075(hw, i2c):
    return hw.adafruit_veml6075.VEML6075(
        _require_i2c(i2c), integration_time=VEML6075_INTEGRATION_TIME_MS)


def build_bme280(hw, i2c):
    return hw.adafruit_bme280.Adafruit_BME280_I2C(_require_i2c(i2c))


def build_bmp3xx(hw, i2c):
    bmp = hw.adafruit_bmp3xx.BMP3XX_I2C(_require_i2c(i2c), BMP3XX_I2C_ADDRESS)
    bmp.pressure_oversampling = BMP_PRESSURE_OVERSAMPLING
    bmp.temperature_oversampling = BMP_TEMPERATURE_OVERSAMPLING
    return bmp


def build_wind_vane(hw, i2c):
    pcf = hw.pcf8591.PCF8591(_require_i2c(i2c))
    return hw.AnalogIn(pcf, getattr(hw.pcf8591, WIND_VANE_ADC_CHANNEL))


def setup_anemometer(gpio, pulses):
    """Count every anemometer edge on the `pulses` Counter; the callback runs on the GPIO
    library's event thread and Counter.inc() is thread-safe."""
    gpio.setup(ANEMOMETER_PIN, gpio.IN, pull_up_down=gpio.PUD_UP)
    gpio.add_event_detect(ANEMOMETER_PIN, gpio.BOTH, callback=lambda _channel: pulses.inc())
    return pulses


def start_anemometer(gpio, families):
    """Set up anemometer edge counting, or, if the GPIO library refuses, log one ERROR and
    unregister weather_anemometer_pulses_total: an absent series says "unknown", where a
    counter stuck at 0 would read as a calm day. Returns the Counter or None."""
    pulses = families["weather_anemometer_pulses_total"]
    try:
        return setup_anemometer(gpio, pulses)
    except Exception:
        log.exception("sensor anemometer unavailable at start-up; "
                      "weather_anemometer_pulses_total is not exported")
        families.registry.unregister(pulses)
        return None


I2C_BUILDERS = {
    "veml6075": build_veml6075,
    "bme280": build_bme280,
    "bmp3xx": build_bmp3xx,
    "pcf8591": build_wind_vane,
}


def start_sensors(hw, gpio, families):
    """Build every I2C sensor and the anemometer and register their series in `families`
    (from create_families()); one failing at start-up only takes down its own series.
    `gpio.setmode` must already have been called. Returns {I2C sensor: SensorSampler or
    None}; the anemometer counts edges on its own and needs no sampling."""
    i2c = build_i2c(hw)
    samplers = {
        sensor: start_sensor(sensor, functools.partial(I2C_BUILDERS[sensor], hw, i2c),
                             readings, families)
        for sensor, readings in SENSOR_READINGS.items()
    }
    start_anemometer(gpio, families)
    return samplers


def sample_all(samplers):
    """Run one cycle. sample() catches read errors itself; this guard only keeps an
    unexpected bug in one sensor's cycle from skipping the others or ending the sampler
    thread (which would leave every I2C value to go stale)."""
    for sampler in samplers:
        try:
            sampler.sample()
        except Exception:
            log.exception("sampler cycle for sensor %s failed", sampler.sensor)


def run_sampler(samplers, stop, period=SAMPLE_PERIOD_SECONDS):
    """Sample every live I2C sensor once per `period` until `stop` is set. The first
    sample was already taken at start-up, so the loop waits first."""
    while not stop.wait(period):
        sample_all(samplers)


def start_sampler(samplers, stop):
    """Start the I2C sampler loop on a daemon thread that ends when `stop` is set. It is
    one thread for all I2C sensors, so they never contend for the bus; the DHT22 keeps its
    own thread, so a stuck DHT read cannot stall the I2C sensors (or the reverse)."""
    live = [sampler for sampler in samplers.values() if sampler is not None]
    thread = threading.Thread(target=run_sampler, args=(live, stop), name="sampler",
                              daemon=True)
    thread.start()
    return thread


def find_dht_iio_device(devices_dir=IIO_DEVICES_DIR):
    """Return the sysfs directory of the kernel `dht11` IIO device.

    Found by driver name rather than a fixed `iio:deviceN` path, because N depends on what
    other IIO devices the Pi has and the order they probe in."""
    for device in sorted(devices_dir.glob("iio:device*")):
        try:
            name = (device / "name").read_text().strip()
        except OSError:
            continue
        if name == DHT_IIO_DRIVER_NAME or name.startswith(DHT_IIO_DRIVER_NAME + "@"):
            return device
    raise FileNotFoundError(
        f"no {DHT_IIO_DRIVER_NAME!r} IIO device under {devices_dir}; "
        "is dtoverlay=dht11,gpiopin=19 in /boot/firmware/config.txt (README: DHT22)?"
    )


def read_dht_sysfs(device_dir):
    """Read (temperature in Celsius, relative humidity in percent) from the dht11 IIO device.

    Raises OSError when the driver fails the read (it returns EIO or ETIMEDOUT)."""
    temperature = int((device_dir / "in_temp_input").read_text()) / 1000
    humidity = int((device_dir / "in_humidityrelative_input").read_text()) / 1000
    return temperature, humidity


def read_dht(devices_dir=IIO_DEVICES_DIR):
    return read_dht_sysfs(find_dht_iio_device(devices_dir))


class DhtState:
    """The DHT22's latest good reading, written by the poll thread and read by scrapes."""

    def __init__(self):
        self.lock = threading.Lock()
        self.temperature = None
        self.humidity = None
        self.last_success_monotonic = None
        self.last_success_unix = None


def poll_dht_once(read_fn, state, monotonic=time.monotonic, wall=time.time):
    """Read the DHT22 once and record the reading if both values are present.

    Exceptions from read_fn propagate to the caller (the poll loop logs them)."""
    temperature, humidity = read_fn()
    if temperature is None or humidity is None:
        return False
    with state.lock:
        state.temperature = temperature
        state.humidity = humidity
        state.last_success_monotonic = monotonic()
        state.last_success_unix = wall()
    return True


def register_dht_metrics(state, families, monotonic=time.monotonic):
    """Export the DHT22 reading as the `sensor="dht22"` series of the shared families: NaN
    until the first good read and whenever the last good read is older than
    DHT_STALE_AFTER_SECONDS, and weather_sensor_up 1 only while it is fresh. Staleness is
    judged at collection time, so a poll thread stuck inside a read still turns the gauges
    to NaN.

    Each series takes its own snapshot, so within one scrape temperature, humidity and the
    timestamp can come from adjacent polls; each value on its own is always consistent."""

    def is_fresh(last):
        return last is not None and monotonic() - last <= DHT_STALE_AFTER_SECONDS

    def fresh(read):
        def value():
            with state.lock:
                if not is_fresh(state.last_success_monotonic):
                    return float("nan")
                return read(state)

        return value

    def up():
        with state.lock:
            return 1.0 if is_fresh(state.last_success_monotonic) else 0.0

    def last_success_unix():
        with state.lock:
            last = state.last_success_unix
        return float("nan") if last is None else last

    families["weather_temperature_celsius"].labels(sensor="dht22").set_function(
        fresh(lambda s: s.temperature))
    families["weather_humidity_ratio"].labels(sensor="dht22").set_function(
        fresh(lambda s: s.humidity / 100))
    register_health(families, "dht22", up, last_success_unix)


def start_dht_poller(stop, families, read_fn=read_dht):
    """Register the DHT22 series and start their poll loop on a daemon thread that ends
    when `stop` is set. Both get the same DhtState, so what the loop reads is what scrapes
    see. Returns (state, thread)."""
    state = DhtState()
    register_dht_metrics(state, families)
    thread = threading.Thread(target=scrape_dht_metrics, args=(state, read_fn, stop),
                              name="dht", daemon=True)
    thread.start()
    return state, thread


def poll_dht_and_log(read_fn, state, failing):
    """Poll the DHT22 once and log only when the sensor changes between working and
    failing; returns the new `failing` flag for the next call.

    A read that keeps failing logs one WARNING when it starts failing (with traceback only
    for an unexpected exception; OSError is the driver's normal EIO/ETIMEDOUT) and one INFO
    line when it recovers. Good reads and repeat failures log at DEBUG, so a steady state
    writes nothing to the journal. A read with a missing value neither starts nor ends an
    outage."""
    try:
        recorded = poll_dht_once(read_fn, state)
    except Exception as error:
        if not failing:
            log.warning("DHT22 read failed (%s); logging again when it recovers", error,
                        exc_info=not isinstance(error, OSError))
        else:
            log.debug("DHT22 read still failing: %s", error)
        return True
    if not recorded:
        log.debug("DHT22 read returned an incomplete reading")
        return failing
    if failing:
        log.info("DHT22 recovered")
    log.debug("Temp=%.1f*C Humidity=%.1f%%", state.temperature, state.humidity)
    return False


def scrape_dht_metrics(state, read_fn, stop):
    failing = False
    while not stop.is_set():
        failing = poll_dht_and_log(read_fn, state, failing)
        stop.wait(DHT_POLL_INTERVAL_SECONDS)


# How long shutdown waits for each poll thread (DHT22, I2C sampler) to finish a read in
# progress; they are daemon threads, so the process exits even if a read is stuck.
SHUTDOWN_JOIN_SECONDS = 2


class StopRequest:
    """Set by the SIGTERM/SIGINT handler. A plain attribute, not a threading.Event: the
    handler runs on the main thread between bytecodes, and Event.set() there can deadlock
    if the main thread was interrupted while holding the Event's internal lock."""

    def __init__(self):
        self.requested = False


# How often main() checks for a stop request; also the worst-case delay before shutdown.
STOP_POLL_SECONDS = 0.5


def install_stop_handlers(request):
    """Make SIGTERM (what `systemctl stop` sends) and SIGINT (Ctrl-C) mark `request`, so
    main() leaves its wait and runs the cleanup instead of being killed or raising mid-call."""

    def request_stop(signum, _frame):
        request.requested = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)


def main():
    logging.basicConfig(level=load_log_level(os.environ),
                        format="%(asctime)s %(levelname)s %(message)s")
    addr, port = load_http_config(os.environ)
    hw = load_hardware()
    gpio = hw.GPIO

    gpio.setmode(gpio.BCM)

    # Installed only now, right before the try whose finally does the cleanup: a signal
    # during the steps above keeps its default action (exit) instead of being deferred.
    request = StopRequest()
    install_stop_handlers(request)
    stop = threading.Event()
    threads = []
    try:
        families = create_families()
        samplers = start_sensors(hw, gpio, families)
        threads.append(start_sampler(samplers, stop))

        _, dht_thread = start_dht_poller(stop, families)
        threads.append(dht_thread)
        # Open /metrics only once every series is registered, so the first scrape already
        # sees the full set.
        start_http_server(port, addr=addr)
        log.info("metrics server listening on %s:%d", addr, port)
        while not request.requested:
            time.sleep(STOP_POLL_SECONDS)
        log.info("stop requested, shutting down")
    finally:
        stop.set()
        for thread in threads:
            thread.join(SHUTDOWN_JOIN_SECONDS)
        gpio.cleanup()
        log.info("stopped")


if __name__ == "__main__":
    main()
