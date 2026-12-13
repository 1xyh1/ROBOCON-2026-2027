import numpy as np
import pytest

from robocon_core.time_alignment import ImuScanCoverage, RealSenseFrameClock, SlidingAffineClockMapper


def test_recovers_clock_skew_from_lower_arrival_envelope():
    rng = np.random.default_rng(42)
    sensor = 50.0 + np.arange(360) / 30.0
    scale = 1.0 + 35e-6
    capture = 1_800_000_000.0 + scale * sensor
    transport = 0.004 + rng.exponential(0.0015, len(sensor))
    mapper = SlidingAffineClockMapper(
        window_samples=360,
        min_samples=60,
        min_span_s=1.0,
        fixed_offset_s=-0.004,
    )
    for sensor_time, arrival in zip(sensor, capture + transport, strict=True):
        fit = mapper.update(float(sensor_time), float(arrival))

    assert fit.valid
    assert fit.skew_ppm == pytest.approx(35.0, abs=30.0)
    assert mapper.map_to_host(float(sensor[-1])) == pytest.approx(
        float(capture[-1]), abs=0.0025
    )
    assert fit.delay_p95_s > fit.delay_p50_s


def test_clock_reset_discards_old_window_and_requires_warmup_again():
    mapper = SlidingAffineClockMapper(min_samples=4, min_span_s=0.2)
    for index in range(4):
        mapper.update(10.0 + index * 0.1, 100.0 + index * 0.1)
    assert mapper.fit.valid
    fit = mapper.update(0.1, 101.0)
    assert not fit.valid
    assert fit.sample_count == 1
    assert fit.reset_count == 1


def test_sdk_global_time_is_not_shifted_to_callback_arrival():
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    for index in range(300):
        capture = 1_800_000_000.0 + index / 30.0
        result = clock.update(capture, capture + 0.005, "global_time", "global_time", capture + 0.040)
    assert result.valid
    assert result.color_time_s == capture
    assert result.depth_time_s == capture + 0.005
    assert result.fit.delay_p50_s == pytest.approx(0.040, abs=1e-6)
    assert result.fit.offset_s == 0.0
    assert not clock.mapper.samples


def test_color_clock_preserves_capture_time_without_depth_and_rejects_regression():
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    result = clock.update_color(1000.0, "global_time", 1000.04)
    assert result.valid and result.color_time_s == 1000.0
    assert result.depth_time_s is None
    result = clock.update_color(999.99, "global_time", 1000.05)
    assert not result.valid and result.reason == "frame_clock_not_monotonic"


def test_color_clock_enforces_capture_age_and_provenance():
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    assert clock.update_color(1000.0, "global_time", 1000.30).reason == "frame_stamp_stale"
    assert clock.update_color(1000.06, "global_time", 1000.03).reason == "frame_stamp_in_future"
    assert clock.update_color(1001.0, "system_time", 1001.04).reason == "system_time_capture_not_verified"


def test_stable_hardware_arrival_fit_is_not_capture_synchronization():
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    for index in range(100):
        sensor = 10.0 + index / 30.0
        result = clock.update(sensor, sensor, "hardware_clock", "hardware_clock", 1000.0 + sensor + 0.040)
    assert result.fit.valid
    assert not result.valid
    assert result.reason == "hardware_offset_not_calibrated"


def test_calibrated_hardware_residual_offset_recovers_capture_time():
    clock = RealSenseFrameClock(
        SlidingAffineClockMapper(fixed_offset_s=-0.040), calibration_verified=True
    )
    for index in range(100):
        sensor = 10.0 + index / 30.0
        result = clock.update(sensor, sensor + 0.003, "hardware_clock", "hardware_clock", 1000.0 + sensor + 0.040)
    assert result.valid
    assert result.color_time_s == pytest.approx(1000.0 + sensor, abs=1e-7)
    assert result.depth_time_s == pytest.approx(1000.0 + sensor + 0.003, abs=1e-7)


def test_system_time_is_preserved_but_unverified_capture_is_not_ready():
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    result = clock.update(1000.0, 1000.0, "system_time", "system_time", 1000.04)
    assert result.color_time_s == 1000.0
    assert result.reason == "system_time_capture_not_verified"
    assert not result.valid


@pytest.mark.parametrize("receive,reason", [(1001.0, "frame_stamp_stale"), (999.9, "frame_stamp_in_future")])
def test_global_time_rejects_stale_or_future_measurements(receive, reason):
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    result = clock.update(1000.0, 1000.0, "global_time", "global_time", receive)
    assert not result.valid
    assert result.reason == reason


def test_camera_clock_rejects_mixed_domains_and_adjacent_frame_timestamps():
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    result = clock.update(1000.0, 1000.0, "global_time", "hardware_clock", 1000.04)
    assert result.reason == "clock_domain_mismatch"
    result = clock.update(1000.0, 1000.033, "global_time", "global_time", 1000.04)
    assert result.reason == "color_depth_delta"


def test_camera_clock_reset_invalidates_frame_and_disposes_fit():
    clock = RealSenseFrameClock(SlidingAffineClockMapper())
    assert clock.update(1000.0, 1000.0, "global_time", "global_time", 1000.04).valid
    result = clock.update(999.0, 999.0, "global_time", "global_time", 1000.04)
    assert not result.valid
    assert result.reason == "frame_clock_not_monotonic"
    assert result.fit.reset_count == 1


def test_imu_covers_normal_100ms_scan_even_when_latest_is_far_from_first_point():
    coverage = ImuScanCoverage()
    for stamp in np.arange(99.995, 100.111, 0.005):
        coverage.add(float(stamp))
    assert coverage.check(100.0, 100.099, 0.03) == "ok"


def test_imu_requires_complete_scan_and_accepts_late_out_of_order_sample():
    coverage = ImuScanCoverage()
    for stamp in (10.00, 10.01, 10.02, 10.04):
        coverage.add(stamp)
    assert coverage.check(10.0, 10.10, 0.03) == "imu_scan_end_uncovered"
    for stamp in (10.10, 10.09, 10.08, 10.07, 10.06):
        coverage.add(stamp)
    assert coverage.check(10.0, 10.10, 0.03) == "ok"


def test_imu_detects_hole_inside_scan_despite_matching_endpoints():
    coverage = ImuScanCoverage()
    for stamp in (10.0, 10.01, 10.09, 10.10):
        coverage.add(stamp)
    assert coverage.check(10.0, 10.10, 0.03) == "imu_scan_gap"
    assert coverage.check(9.99, 10.10, 0.03) == "imu_scan_start_uncovered"


@pytest.mark.parametrize("start,end,gap,reason", [
    (10.1, 10.0, 0.03, "imu_scan_range_inverted"),
    (10.0, float("nan"), 0.03, "imu_scan_range_invalid"),
    (10.0, 10.1, 0.0, "imu_scan_range_invalid"),
])
def test_imu_rejects_invalid_scan_interval(start, end, gap, reason):
    coverage = ImuScanCoverage()
    for stamp in (10.0, 10.05, 10.1):
        coverage.add(stamp)
    assert coverage.check(start, end, gap) == reason
