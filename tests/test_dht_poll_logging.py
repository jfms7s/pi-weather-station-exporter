import logging

import pytest

import Weather_Station as ws


def good_read():
    return 21.5, 60.0


def failing_read():
    raise OSError(5, "Input/output error")


def broken_read():
    raise ValueError("unexpected sysfs content")


def run_polls(reads):
    """Run one poll per read function, carrying the failing flag between them like the
    poll loop does."""
    state = ws.DhtState()
    failing = False
    for read in reads:
        failing = ws.poll_dht_and_log(read, state, failing)
    return state, failing


def records_at_or_above(caplog, level):
    return [r for r in caplog.records if r.levelno >= level]


def test_dht_poll_interval_is_15_seconds():
    assert ws.DHT_POLL_INTERVAL_SECONDS == 15


def test_dht_successful_polls_log_nothing_above_debug(caplog):
    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        state, failing = run_polls([good_read] * 5)

    assert records_at_or_above(caplog, logging.INFO) == []
    assert not failing
    assert state.temperature == 21.5


def test_dht_failures_warn_once_and_recovery_logs_info(caplog):
    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        _, failing = run_polls([failing_read] * 3 + [good_read] + [failing_read])

    warnings = [r for r in caplog.records if r.levelno == logging.WARNING]
    infos = [r for r in caplog.records if r.levelno == logging.INFO]
    assert len(warnings) == 2
    assert len(infos) == 1
    assert "DHT22 recovered" in infos[0].getMessage()
    assert records_at_or_above(caplog, logging.ERROR) == []
    assert failing


def test_dht_expected_read_error_warns_without_traceback(caplog):
    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        run_polls([failing_read])

    (warning,) = records_at_or_above(caplog, logging.WARNING)
    assert warning.levelno == logging.WARNING
    assert not warning.exc_info
    assert "Input/output error" in warning.getMessage()


def test_dht_unexpected_error_warns_once_with_traceback(caplog):
    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        run_polls([broken_read] * 3)

    (warning,) = records_at_or_above(caplog, logging.WARNING)
    assert warning.levelno == logging.WARNING
    assert warning.exc_info


def test_dht_switching_failure_kind_mid_outage_does_not_log_again(caplog):
    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        run_polls([failing_read, broken_read, failing_read])

    assert len(records_at_or_above(caplog, logging.WARNING)) == 1


@pytest.mark.parametrize("reading", [(None, 60.0), (21.5, None)])
def test_dht_incomplete_read_neither_fails_nor_recovers(caplog, reading):
    # A read with a missing value records nothing; it does not start or end an outage.
    with caplog.at_level(logging.DEBUG, logger="weather_station"):
        state, failing = run_polls([lambda: reading])
        assert not failing
        assert state.last_success_monotonic is None
        _, failing = run_polls([failing_read, lambda: reading])

    assert failing
    assert len(records_at_or_above(caplog, logging.WARNING)) == 1
    assert [r for r in caplog.records if r.levelno == logging.INFO] == []
