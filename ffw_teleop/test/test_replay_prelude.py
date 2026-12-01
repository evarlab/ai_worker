import numpy as np
import pytest
from ffw_teleop.replay_prelude import prepend_reference


def test_reference_precedes_first_frame_and_recorded_motion_is_preserved():
    recorded=np.array([[.6,-.3],[.7,-.2],[.4,-.5]])
    times,positions,stages=prepend_reference([0.,.1,.2],recorded,[0.,0.],[.2,.1],[.16,.75])
    assert positions[0]==pytest.approx([0.,0.])
    ref_index=np.searchsorted(times,stages['to_reference_s'])
    assert positions[ref_index]==pytest.approx([.2,.1])
    start=stages['prefix_frames']-1
    assert positions[start:]==pytest.approx(recorded)
    assert times[start:]-times[start]==pytest.approx([0.,.1,.2])
    assert np.all(np.diff(times)>0)
    velocity=np.diff(positions[:start+1],axis=0)/np.diff(times[:start+1])[:,None]
    assert np.all(np.max(np.abs(velocity),axis=0)<=np.array([.16,.75])+1e-9)


@pytest.mark.parametrize('change',['nan','bad_time','zero_limit'])
def test_invalid_preview_input_is_rejected(change):
    times=[0.,1.];positions=[[0.],[1.]];limits=[.1]
    if change=='nan':positions[1][0]=float('nan')
    if change=='bad_time':times=[0.,0.]
    if change=='zero_limit':limits=[0.]
    with pytest.raises(ValueError):prepend_reference(times,positions,[0.],[.2],limits)
