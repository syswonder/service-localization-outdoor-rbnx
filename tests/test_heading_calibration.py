import math

from localization_outdoor.heading_calibration import HeadingCalibration
from test_inputs import config


def test_stationary_noise_reversing_and_inaccurate_fixes_do_not_calibrate(tmp_path):
    settings = config()
    settings["run_dir"] = str(tmp_path)
    calibration = HeadingCalibration(settings)
    for index in range(60):
        calibration.observe([0.15 * math.sin(index), 0.12 * math.cos(index)], 0.05, 0.0, index, 3.0)
    assert calibration.pending_offset is None
    calibration.reset_segment()
    for index in range(60):
        calibration.observe([-0.2 * index, 0.0], 0.05, 0.0, 60 + index, 3.0)
    assert calibration.pending_offset is None
    calibration.reset_segment()
    for index in range(20):
        calibration.observe([0.15 * index, 0.0], 0.5, -0.4, 120 + index, 3.0)
    assert calibration.pending_offset is None
    assert not (tmp_path / "heading_calibration.json").exists()
