# pi-weather-station-exporter

A Prometheus exporter for a Raspberry Pi weather station. It reads a BME280
(temperature, humidity, pressure), a BMP3xx (temperature, pressure), a DHT22
(temperature, humidity), a VEML6075 (UV index), a wind vane on a PCF8591 ADC and an
anemometer on a GPIO pin, and serves them on `http://<pi>:8705/metrics`. The exported
names are a fixed contract, listed in [Metrics](#metrics).

To set up a station from a fresh Raspberry Pi OS install, work through these sections in
order: [Hardware wiring](#hardware-wiring), [Install](#install),
[Configuration](#configuration), [Run as a service](#run-as-a-service) and
[Smoke check](#smoke-check). You end with a working `/metrics`. The sections after that
are reference.

## Hardware wiring

As configured in code (`Weather_Station.py`), **not verified on hardware**. Addresses
marked "driver default" are the defaults of the pinned driver versions in
`requirements.in`, read from the driver source; the code does not pass an address.

| Instrument | Interface | Pin / channel / address | Source |
|---|---|---|---|
| Anemometer | GPIO input, internal pull-up, both edges | BCM 17 | `ANEMOMETER_PIN` |
| Wind vane | PCF8591 ADC channel | `A0` | `WIND_VANE_ADC_CHANNEL` |
| DHT22 | kernel `dht11` IIO driver | BCM 19 (`dtoverlay=dht11,gpiopin=19`, see [DHT22 kernel driver](#dht22-kernel-driver)) | `/boot/firmware/config.txt` on the Pi |
| I2C bus | I²C | `board.SCL` / `board.SDA` (bus 1, BCM 3 / BCM 2) | `build_i2c()` |
| VEML6075 (UV) | I²C | 0x10 (driver default) | `adafruit-circuitpython-veml6075` |
| PCF8591 (ADC) | I²C | 0x48 (driver default) | `adafruit-circuitpython-pcf8591` |
| BME280 | I²C | 0x77 (driver default) | `adafruit-circuitpython-bme280` |
| BMP3xx | I²C | 0x76 | `BMP3XX_I2C_ADDRESS` |

## Install

Python 3.11 or newer, on the Pi, in a checkout of this repository, as the unprivileged
user that will run the exporter.

1. Enable I²C, then reboot: `sudo raspi-config nonint do_i2c 0` (or interactively,
   `sudo raspi-config` → Interface Options → I2C).
2. Give the user access to the GPIO and I²C devices, then log out and in again:
   `sudo usermod -aG gpio,i2c <user>`.
3. Check the I²C boards answer:

   ```sh
   sudo apt install i2c-tools
   i2cdetect -y 1
   ```

   With everything wired, the grid shows `10` (VEML6075), `48` (PCF8591), `76` (BMP3xx)
   and `77` (BME280), as in [Hardware wiring](#hardware-wiring). A missing address means a
   wiring or address problem; the exporter still starts, but that sensor reports `NaN`.
4. Enable the DHT22's kernel driver: see [DHT22 kernel driver](#dht22-kernel-driver)
   below (one line in `/boot/firmware/config.txt` and a reboot).
5. Install the build prerequisites (some dependencies, such as `sysv_ipc` and, on Python
   3.13+, `lgpio`, may be built from source):
   `sudo apt install python3-venv python3-dev build-essential`.
6. On Python 3.13 and later, build `lgpio` into the virtualenv first (see
   [GPIO library](#gpio-library-rpi-lgpio) below): `python3 -m venv .venv`, then run that
   recipe with `.venv/bin/pip` and `PATH=$PWD/.venv/bin:$PATH` (so the `swig` it installs
   is found).
7. `make install`. It creates `.venv/` in the checkout and installs the fully pinned,
   hash-checked set from `requirements.txt` into it (`pip install --require-hashes`).

> [!WARNING]
> Never `sudo pip install` and never `--break-system-packages`. Both run every package's
> install-time code as root on a networked device with GPIO and I²C access; the venv
> needs no root at all.

### DHT22 kernel driver

The DHT22 is sited apart from the BME280 (so it measures somewhere the BME280 cannot) and
is read through the kernel's `dht11` IIO driver, which also handles the DHT22. The kernel
does the bit timing; the exporter only reads two sysfs files, so there is no userspace
driver or helper process.

Enable the driver on the Pi for the sensor's data pin (BCM 19), then reboot:

```sh
echo 'dtoverlay=dht11,gpiopin=19' | sudo tee -a /boot/firmware/config.txt
sudo reboot
```

After the reboot, check the device is there and reads:

```sh
grep -H . /sys/bus/iio/devices/*/name                      # one of them is dht11 or dht11@13
cat /sys/bus/iio/devices/iio:device*/in_temp_input          # milli-degrees Celsius
```

The exporter finds the device by its driver name, so the `iio:deviceN` number does not
matter. The exporter reads the sensor every 15 s (`DHT_POLL_INTERVAL_SECONDS`). A failed
read (the driver returns `EIO` or `ETIMEDOUT`, which the DHT22 does now and then) is
retried on the next poll; the log gets one WARNING when reads start failing and one INFO
line ("DHT22 recovered") when they work again. Good reads log only at DEBUG.

## Configuration

Everything is set with environment variables; the script needs no editing.

| Variable | Default | Meaning |
|---|---|---|
| `WEATHER_BIND` | `0.0.0.0` | Address the `/metrics` server listens on (for example `127.0.0.1` or the Pi's LAN address). |
| `WEATHER_PORT` | `8705` | Port for `/metrics`, 0–65535 (`0` picks a free port). An invalid value stops start-up. |
| `WEATHER_LOG_LEVEL` | `INFO` | `DEBUG`, `INFO`, `WARNING` or `ERROR`, any case. `WARNING` keeps only sensor failures and start-up errors. An invalid value stops start-up. |

Unset or empty means the default, so an existing install keeps listening on
`0.0.0.0:8705` and logging at `INFO`. Under systemd, set them with `Environment=`.

## Run as a service

The exporter is a long-running foreground process that logs to stderr, so under systemd
it is a plain `Type=simple` service. What the unit needs:

- `User=` the unprivileged user from [Install](#install), in the `gpio` and `i2c` groups.
  Never run it as root or with `sudo`.
- `ExecStart=<checkout>/.venv/bin/python <checkout>/Weather_Station.py` (absolute paths,
  since the working directory need not be the checkout).
- `WorkingDirectory=` a directory that user can write to: `lgpio` creates a notification
  pipe in the current directory (see [GPIO library](#gpio-library-rpi-lgpio)).
- `Environment=` lines for anything in [Configuration](#configuration) that differs from
  the default, for example `Environment=WEATHER_LOG_LEVEL=WARNING`.
- `systemctl stop` sends SIGTERM. The exporter stops within a few seconds (it waits at
  most 2 s for each poll thread to finish a read in progress) and releases the GPIO pins,
  so the default `KillSignal=` and `TimeoutStopSec=` are fine.

### The sample unit

[`weather-station.service`](weather-station.service) is a hardened sample unit that
expects the checkout at `/opt/weather-station`, owned by a system user `weather`. It is
not verified on hardware. To use it:

1. Create the user, in the `i2c` and `gpio` groups, with no login shell:

   ```sh
   sudo useradd --system --home-dir /opt/weather-station --shell /usr/sbin/nologin \
     --groups i2c,gpio weather
   ```

2. Clone into `/opt/weather-station`, owned by `weather`, and install as that user, never
   as root ([Install](#install) steps 6 and 7, run with `sudo -u weather`):

   ```sh
   sudo install -d -o weather -g weather /opt/weather-station
   sudo -u weather git clone https://github.com/jfms7s/pi-weather-station-exporter.git \
     /opt/weather-station
   cd /opt/weather-station && sudo -u weather make install
   ```

3. Install and start the unit, then check it:

   ```sh
   sudo cp /opt/weather-station/weather-station.service /etc/systemd/system/
   sudo systemctl daemon-reload
   sudo systemctl enable --now weather-station
   systemctl status weather-station
   ```

4. Cap the journal, so a failing sensor cannot fill the SD card: set `SystemMaxUse=`
   (the same setting as in `/etc/systemd/journald.conf`, here as a drop-in; use
   `RuntimeMaxUse=` if the journal lives only in `/run`), then restart journald:

   ```sh
   sudo install -d /etc/systemd/journald.conf.d
   printf '[Journal]\nSystemMaxUse=100M\n' |
     sudo tee /etc/systemd/journald.conf.d/size.conf
   sudo systemctl restart systemd-journald
   ```

   The unit also sets `LogRateLimitIntervalSec=30s` and `LogRateLimitBurst=100`.

Don't run the exporter with `sudo`: it listens on the network, and as root any bug in the
HTTP path or a dependency would be root on the Pi.

The unit runs from `/var/lib/weather-station` (`StateDirectory=`), so the checkout stays
read-only under `ProtectSystem=strict`. Its `DeviceAllow=` lines are commented out: turn
them on only after checking on the Pi that the I²C reads and the anemometer's edge
detection still work.

## Smoke check

Start it by hand (or `systemctl start` the service) and scrape it from the Pi:

```sh
.venv/bin/python Weather_Station.py &
curl -s localhost:8705/metrics | grep '^weather_'
```

Every sensor should report `weather_sensor_up{sensor="..."} 1.0` (`bme280`, `bmp3xx`,
`dht22`, `veml6075` and `pcf8591`). A `0.0` names the sensor to check; the log has one
WARNING or ERROR line saying why. The DHT22 shows `1.0` only after its first good read,
up to 15 s after start-up. `weather_anemometer_pulses_total` grows while the cups turn.

## Metrics

The metric contract, v1. `Weather_Station.py` creates every family from the same table
(`METRICS`) and `tests/test_metric_names.py` pins the names, so this list is what a
dashboard or scrape job can rely on. A rename is a breaking change (`feat!:`).

| Family | Type | Unit / range | Labels | Source |
|---|---|---|---|---|
| `weather_temperature_celsius` | gauge | °C | `sensor` = `bme280`, `bmp3xx`, `dht22` | BME280, BMP3xx, DHT22 |
| `weather_humidity_ratio` | gauge | 0–1 | `sensor` = `bme280`, `dht22` | BME280, DHT22 |
| `weather_pressure_pascals` | gauge | Pa | `sensor` = `bme280`, `bmp3xx` | BME280, BMP3xx |
| `weather_uv_index` | gauge | UV index (unitless) | none | VEML6075 |
| `weather_wind_vane_ratio` | gauge | 0–1 of ADC full scale, uncalibrated | none | PCF8591 channel A0 |
| `weather_anemometer_pulses_total` | counter | edges (rising + falling) | none | GPIO 17 |
| `weather_sensor_up` | gauge | 1 last read ok, 0 failed | `sensor` = `bme280`, `bmp3xx`, `dht22`, `veml6075`, `pcf8591` | every read sensor |
| `weather_sensor_last_success_timestamp_seconds` | gauge | Unix seconds, NaN before the first success | `sensor` as above | every read sensor |
| `weather_exporter_info` | info | — | `version`, `python` | the exporter |

- A failed read reports `NaN` for that value and `weather_sensor_up{sensor} 0`. A sensor
  that could not be set up at start-up reports `NaN` and `up` 0 until the next restart.
- Sensors are read in the background, never during a scrape: the I²C sensors once every
  15 s on one sampler thread (`SAMPLE_PERIOD_SECONDS`, each value read once), the DHT22
  every 15 s on its own thread. A scrape only returns the cached values, so values are up
  to 15 s old and the scrape rate does not change how often the bus is used.
- A sensor is up only while the last read of **every** one of its values succeeded, so
  one failing value (say BME280 humidity) marks the whole sensor down. If a sensor has had
  no completed read for 75 s (for example the sampler is stuck in a hung I²C call), its
  values turn `NaN` and its `up` 0; for the DHT22, 75 s after its last good read.
- If edge detection on the anemometer pin cannot be set up at start-up,
  `weather_anemometer_pulses_total` is not exported at all (absent, rather than a counter
  stuck at 0 that would look like a calm day).
- Rotations are not exported: with the unverified 40 edges per rotation
  (`PULSES_PER_ROTATION`), rotations per second are
  `rate(weather_anemometer_pulses_total[5m]) / 40`.

## Reference

### GPIO library: rpi-lgpio

The anemometer is read through the `RPi.GPIO` API, provided by
[`rpi-lgpio`](https://rpi-lgpio.readthedocs.io/) (on top of `lgpio` and the
`/dev/gpiochip*` character device). The original `RPi.GPIO` package is not used: its
edge detection fails on Raspberry Pi OS Bookworm 6.6+ kernels and it does not support
the Pi 5.

- **Permissions:** the user running the exporter must be in the `gpio` group
  (`sudo usermod -aG gpio <user>`, then log in again) to open `/dev/gpiochip*`.
- **Writable working directory:** `lgpio` creates a `.lgd-nfy<N>` notification pipe in
  the process's current directory when it is imported. Start the exporter from a
  directory that user can write to (under systemd, set `WorkingDirectory=` to one, for
  example a `StateDirectory=`); the default `/` is not writable and the import fails.
- **Python 3.13 and later** (Raspberry Pi OS Trixie): `lgpio` 0.2.2.0 only ships wheels
  for CPython 3.9–3.12, so pip builds it from source. That needs a C compiler, the Python
  headers and SWIG **older than 4.3** (4.3 dropped the `PyInt_*`/`PyString_*` macros its
  bindings use, so the build fails with Trixie's `swig` package). Build it first, in the
  virtualenv, statically linked (`PYPI=1` is `lgpio`'s own switch; no system `liblgpio`
  needed):

  ```sh
  sudo apt install build-essential python3-dev
  pip install setuptools wheel 'swig<4.3'
  PYPI=1 CFLAGS="-std=gnu17 -Wno-error=incompatible-pointer-types" \
    pip install --no-build-isolation lgpio==0.2.2.0
  pip install --require-hashes -r requirements.txt
  ```

  The `CFLAGS` let GCC 14 and later compile its C sources (they are written for older C
  defaults). On Python 3.12 and older a prebuilt wheel is used and none of this is needed.

### Upgrading an existing install from RPi.GPIO

`RPi.GPIO` and `rpi-lgpio` both install the `RPi` package and conflict, and pip does not
remove the old one on its own. In the exporter's existing virtualenv:

```sh
pip uninstall -y RPi.GPIO
pip install --require-hashes -r requirements.txt
```

### Updating dependencies

The top-level pins live in `requirements.in`. `requirements.txt` is generated from it: a
universal lock (every platform and Python 3.11+) with a SHA-256 hash for every package,
including the transitive ones. To change a version, edit `requirements.in`, run
`make lock` (needs [`uv`](https://docs.astral.sh/uv/)), and commit both files. Do not
edit `requirements.txt` by hand.
