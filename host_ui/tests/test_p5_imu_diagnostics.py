import math

from lite2_sim.hardware.lite2_imu_ekf_input import gyro_sample, pose_covariance
from navigation_benchmark.p5_real_bag.p5_analyze import imu_metrics
from navigation_benchmark.acceptance.replay_real_data import _imu_diagnostics


def _sample(stamp, yaw, angular_z=0.1, orientation_valid=True):
    return {
        "stamp_s": stamp,
        "orientation_xyzw": [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)],
        "orientation_valid": orientation_valid,
        "angular_velocity_rad_s": [0.0, 0.0, angular_z],
        "angular_velocity_valid": True,
        "linear_acceleration_m_s2": [0.0, 0.0, 9.81],
    }


def test_bag_imu_metrics_integrate_gyro_and_unwrap_orientation():
    rows = [dict(topic="/imu/data", **_sample(10.0, 0.0)),
            dict(topic="/imu/data", **_sample(10.1, 0.1))]

    result = imu_metrics({"/imu/data": rows})["/imu/data"]

    assert result["sample_count"] == 2
    assert result["integrated_intervals"] == 1
    assert math.isclose(result["integrated_angular_z_deg"], math.degrees(0.01))
    assert math.isclose(result["orientation_yaw_drift_deg"], math.degrees(0.1))


def test_host_replay_deduplicates_latest_samples_and_skips_long_gap_integration():
    first = _sample(20.0, 0.0)
    second = _sample(22.0, 0.2)
    rows = [{"imu_samples": {"/imu/data": first}},
            {"imu_samples": {"/imu/data": first}},
            {"imu_samples": {"/imu/data": second}}]

    result = _imu_diagnostics(rows)["/imu/data"]

    assert result["sample_count"] == 2
    assert result["integrated_interval_count"] == 0
    assert result["integrated_angular_z_deg"] == 0.0
    assert math.isclose(result["orientation_yaw_drift_deg"], math.degrees(0.2))


def test_unavailable_imu_orientation_is_not_reported_as_zero_yaw_drift():
    samples = [_sample(30.0, 0.0, orientation_valid=False),
               _sample(31.0, 0.2, orientation_valid=False)]

    result = imu_metrics({"/imu/data": [dict(topic="/imu/data", **item)
                                         for item in samples]})["/imu/data"]

    assert result["orientation_sample_count"] == 0
    assert result["orientation_yaw_drift_deg"] is None


def test_ekf_input_requires_fresh_finite_gyro_and_nonzero_pose_uncertainty():
    report = {"received": 10., "angular": [0., 0., .1]}
    assert gyro_sample(report, 10.05) == (10., [0., 0., .1])
    assert gyro_sample(report, 10.5) is None
    assert gyro_sample(report, 9.9) is None
    assert gyro_sample(dict(report, angular=[0., 0., float("nan")]), 10.) is None
    normalized = pose_covariance([0.] * 36)
    assert all(normalized[axis * 7] > 0 for axis in range(6))
    assert pose_covariance(normalized) is normalized
