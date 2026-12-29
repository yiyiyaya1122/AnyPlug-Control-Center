from types import SimpleNamespace
import numpy as np
from anyplug_control.vision_diagnostics import VisionDiagnostics
from anyplug_control.control_laws import AxisVelocityEstimator
from anyplug_control.dpi_control_node import DpiControlNode


def test_observation_failures_and_zero_speed():
    n = SimpleNamespace(adapter=SimpleNamespace(now_s=lambda: 1.), latest_target=None,
                        history=AxisVelocityEstimator(), operation="DynamicFollow",
                        status=SimpleNamespace(state="following"))
    n._velocity_base = lambda: DpiControlNode._velocity_base(n)
    problem = lambda: DpiControlNode.target_problem(n, .40)
    assert problem().startswith("NO_OBSERVATION")
    n.latest_target = SimpleNamespace(stamp_s=.59, has_velocity=False)
    assert problem().startswith("OBSERVATION_TIMEOUT")
    n.latest_target.stamp_s = 1.05
    assert problem().startswith("INVALID_TIMESTAMP")
    n.latest_target.stamp_s = .99
    for t in (.97, .98, .99):
        n.history.update(t, np.ones(3))
    assert problem().startswith("VELOCITY_UNAVAILABLE")
    n.history.reset()
    for t in (.91, .95, .99):
        n.history.update(t, np.ones(3))
    assert not problem()
    d = VisionDiagnostics()
    d.record(1, .40)
    d.record(2, .90, "Upper slot pair is missing")
    d.record(3, .95)
    d.record(3, .96)
    assert d.counts(1., .30) == (1, 2)
    d.last_gap = 23.6
    report = d.describe(n)
    for expected in ["DynamicFollow", "10 ms", "1/2", "Upper slot pair is missing", "23.60 mm", "0.00 mm/s"]:
        assert expected in report
