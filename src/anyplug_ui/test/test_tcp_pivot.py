import math

import numpy as np
import pytest

from anyplug_ui.tcp_pivot import fit, flange_from_status, project, stable_pose

OFFSET = np.array([146., 4., 175.])
PIVOT = np.array([560., 130., 170.])


def pose(axis, degrees, offset=OFFSET, pivot=PIVOT):
    T = np.eye(4)
    angle = math.radians(degrees)
    cosine, sine = math.cos(angle), math.sin(angle)
    i, j = (axis + 1) % 3, (axis + 2) % 3
    T[i, i] = T[j, j] = cosine
    T[i, j], T[j, i] = -sine, sine
    T[:3, 3] = pivot - T[:3, :3] @ offset
    return T


def test_holdout_is_never_used_for_fit():
    samples = [pose(0, 0), pose(0, 18), pose(1, -19), pose(1, 21), pose(0, -17)]
    check = pose(2, 14)
    assert not fit(samples)["reason"]
    result = fit(samples, check)
    assert not result["reason"]
    np.testing.assert_allclose(result["xyz_mm"], OFFSET, atol=1e-8)
    np.testing.assert_allclose(result["pivot_mm"], PIVOT, atol=1e-8)
    check[2, 3] += 4
    failed = fit(samples, check)
    assert failed["reason"]
    assert failed["check_mm"] == pytest.approx(4.)
    np.testing.assert_allclose(failed["xyz_mm"], OFFSET, atol=1e-8)


def test_degenerate_or_duplicate():
    samples = [pose(0, 0), pose(0, 18), pose(1, -19), pose(1, 21), pose(0, -17)]
    for group in (samples[:3], samples + [samples[1]],
                  [pose(2, i) for i in [0, 20, 45, 90]],
                  [pose(2, i) for i in [0, 20, 45, 90]] + [pose(0, 4)]):
        with pytest.raises(ValueError):
            fit(group)
    with pytest.raises(ValueError):
        fit(samples, samples[1])


def test_outlier_and_bad_transform():
    samples = [pose(0, 0), pose(0, 18), pose(1, -19), pose(1, 21), pose(0, -17)]
    check = pose(2, 14)
    samples[2][0, 3] += 10
    assert fit(samples, check)["reason"]
    samples[3][0, 0] = float("nan")
    with pytest.raises(ValueError):
        fit(samples)


def test_flange_units_age_and_stability():
    sample = pose(0, 18)
    metres = sample.copy()
    metres[:3, 3] /= 1000
    status = dict(sequence_active=False, motion_running=False, flange=dict(
        ok=True, source="/robot/feedback_arm_flange", frame="world", mode="free",
        received_at=10., T_base_flange=metres.tolist()))
    key, mode, stamp, converted = flange_from_status(status, 10.05)
    np.testing.assert_allclose(converted, sample)
    with pytest.raises(ValueError, match="expired"):
        flange_from_status(status, 11.)
    rows = [(key, mode, stamp + i * .125, converted.copy()) for i in range(5)]
    np.testing.assert_allclose(stable_pose(rows), converted, atol=1e-9)
    rows[-1][3][0, 3] += .5
    with pytest.raises(ValueError, match="moved"):
        stable_pose(rows)


def test_projection_uses_camera_in_flange_metres():
    T = np.eye(4)
    T[0, 3] = .1
    data = dict(camera_calibration=dict(image_width=640, image_height=400,
                                        camera_matrix=[[400, 0, 320], [0, 400, 200], [0, 0, 1]]),
                recommended_method="A", methods=dict(A=dict(T_tcp_camera=T)))
    np.testing.assert_allclose(project(data, [110, 0, 200], (640, 400)), [340, 200])
    with pytest.raises(ValueError, match="resolution"):
        project(data, [110, 0, 200], (1280, 800))


def _trim_sample(axis, degrees):
    return pose(axis, degrees, offset=np.array([140., 0., 180.]), pivot=np.array([500., 140., 200.]))


def test_trim_removes_outliers_and_keeps_holdout_independent():
    rows = [_trim_sample(axis, deg) for axis in (0, 1, 2) for deg in (-25, -12, 12, 25)]
    check = _trim_sample(0, 0)
    rows[1][0, 3] += 9
    rows[10][1, 3] -= 6
    before = np.stack(rows)
    original = fit(rows, trim=False)
    assert original["reason"]
    result = fit(rows, check)
    assert set(result["excluded_indices"]) == {1, 10}
    assert result["raw_rms_mm"] == original["rms_mm"]
    assert result["errors_mm"][1] == pytest.approx(9)
    assert result["errors_mm"][10] == pytest.approx(6)
    np.testing.assert_array_equal(before, np.stack(rows))
    np.testing.assert_allclose(result["xyz_mm"], [140, 0, 180], atol=1e-8)
    assert not result["reason"]
    check[2, 3] += 9
    invalid = fit(rows, check)
    assert invalid["xyz_mm"] == result["xyz_mm"]
    assert invalid["check_mm"] == pytest.approx(9)
    assert invalid["reason"]


def test_clean_and_short_sets_are_not_trimmed():
    rows = [_trim_sample(axis, deg) for axis in (0, 1, 2) for deg in (-25, -12, 12, 25)]
    assert not fit(rows)["excluded_indices"]
    rows[1][0, 3] += 8
    assert not fit(rows[:6])["excluded_indices"]


def test_loss_of_second_axis_keeps_original():
    rows = [_trim_sample(0, angle) for angle in range(-30, 31, 10)] + [_trim_sample(1, 30)]
    rows[-1][1, 3] += 12
    result = fit(rows)
    assert result["coverage_blocked"]
    assert not result["excluded_indices"]
    assert result["reason"]


def test_trim_budget_and_limits_do_not_change_fit():
    rows = [_trim_sample(axis, deg) for axis in (0, 1, 2) for deg in (-25, -12, 12, 25)]
    for i, T in enumerate(rows):
        T[:3, 3] += [(-1) ** i * 10, i * 3, i % 3 * 12]
    result = fit(rows)
    assert len(result["excluded_indices"]) <= 4
    kept = [result["errors_mm"][i] for i in result["kept_indices"]]
    assert result["max_mm"] == pytest.approx(max(kept))
    assert result["rms_mm"] == pytest.approx(np.sqrt(np.mean(np.square(kept))))
    assert result["worst_index"] in result["kept_indices"]
    relaxed = fit(rows, rms_limit_mm=6, max_limit_mm=8)
    for key in ("xyz_mm", "excluded_indices", "errors_mm", "rms_mm", "max_mm"):
        assert result[key] == relaxed[key]
    for bad in (0, -1, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            fit(rows, rms_limit_mm=bad)
        with pytest.raises(ValueError):
            fit(rows, max_limit_mm=bad)
