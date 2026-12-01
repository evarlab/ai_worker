"""Native/reference equivalence without SDK connections or ROS commands."""
import math
import random

import pytest
from ffw_teleop import contactglove_mapping as mapping

native = pytest.importorskip('ffw_teleop._contactglove_core')


def test_native_and_reference_agree_for_calibrated_joint_envelopes():
    rng = random.Random(20261201)
    for _ in range(1000):
        values = [rng.uniform(-180.,180.) for _ in range(20)]
        gains = [rng.uniform(-2.,2.) for _ in range(15)]
        offsets = [rng.uniform(-1.,1.) for _ in range(15)]
        lower = [lo for lo,hi in mapping.URDF_FLEXION_LIMITS]
        upper = [hi for lo,hi in mapping.URDF_FLEXION_LIMITS]
        for clamp in (False,True):
            assert mapping.targets(values,gains,offsets,lower,upper,clamp) == pytest.approx(
                mapping._python_targets(values,gains,offsets,lower,upper,clamp),abs=1e-14)
            assert mapping.abduction_targets(values,gains[:5],offsets[:5],clamp) == pytest.approx(
                mapping._python_abduction_targets(values,gains[:5],offsets[:5],clamp),abs=1e-14)
        target = mapping.targets(values,gains,offsets,lower,upper)
        step = rng.uniform(0.,.1)
        assert mapping.slew(offsets,target,step) == pytest.approx(
            mapping._python_slew(offsets,target,step),abs=1e-14)


@pytest.mark.parametrize('invalid', [[], [0.]*19,[0.]*21,[math.nan]*20,[math.inf]*20])
def test_native_rejects_bad_ergonomics(invalid):
    with pytest.raises(ValueError):
        native.map_angles(invalid,[1.]*15,[0.]*15,mapping._flexion_indices,
                          mapping._flexion_lower,mapping._flexion_upper,True)


def test_native_refuses_out_of_bounds_source_index():
    with pytest.raises(ValueError):
        native.map_angles([0.]*20,[1.],[0.],[20],[0.],[1.],True)


def test_native_public_path_and_python_fallback(monkeypatch):
    expected = mapping._python_targets([20.]*20,[1.]*15,[.1]*15)
    assert mapping.targets([20.]*20,[1.]*15,[.1]*15) == pytest.approx(expected)
    monkeypatch.setattr(mapping,'_native_core',None)
    assert mapping.targets([20.]*20,[1.]*15,[.1]*15) == expected
    assert mapping.abduction_targets([20.]*20,[1.]*5,[.1]*5) == mapping._python_abduction_targets([20.]*20,[1.]*5,[.1]*5)
    assert mapping.slew([0.],[1.],.1) == [.1]
