import math
import pytest
from ffw_teleop.pinch_calibration import fit_joint, calibrate_profile, save_profile


def test_two_anchors_and_negative_input_direction():
    gain, offset = fit_joint(10, 50, .1, .7, 1)
    assert math.radians(10)*gain+offset == pytest.approx(.1)
    assert math.radians(50)*gain+offset == pytest.approx(.7)
    gain, offset = fit_joint(50, 10, .1, .7, 1)
    assert math.radians(10)*gain+offset == pytest.approx(.7)


def test_small_range_and_extreme_gain_rejected():
    with pytest.raises(ValueError): fit_joint(10, 10.5, 0, .4, 1)
    with pytest.raises(ValueError): fit_joint(0, 2, 0, 1, 1)
    assert fit_joint(10, 10, .2, .2, 1)[0] == 0  # unchanged joint held


def test_profile_limits_and_unrelated_fingers_preserved(tmp_path):
    p = dict(right_gains=[1.]*15, right_offsets=[0.]*15,
             right_lower=[0.]*15, right_upper=[.35]*15,
             include_abduction=False, controlled_fingers='all', auto_enable=True)
    samples = {'open':[0.]*20, 'pinch':[40.]*20}
    goals = {'open':[0.]*6, 'pinch':[.3]*6}
    result = calibrate_profile(p, 'right', samples, goals)
    assert result['right_gains'][6:] == [1.]*9
    assert p['right_offsets'] == [0.]*15
    assert not result['auto_enable'] and result['clamp_targets']
    for i in range(6):
        assert math.radians(40)*result['right_gains'][i]+result['right_offsets'][i] == pytest.approx(.3)
    goals['pinch'][0] = .5
    with pytest.raises(ValueError): calibrate_profile(p, 'right', samples, goals)
    path = tmp_path/'profile.yaml'
    path.write_text('original')
    backup = save_profile(path, {'contactglove_sharpa':{'ros__parameters':result}})
    assert backup.read_text() == 'original'
    assert 'ros__parameters' in path.read_text()


def test_lateral_calibration_and_left_right_independence():
    p = dict(left_gains=[1.]*15, left_offsets=[0.]*15,
             right_offsets=[.1]*15, include_abduction=True)
    result = calibrate_profile(p, 'left',
        {'open':[0.]*20, 'pinch':[40.]*20},
        {'open':[0.]*8, 'pinch':[.3]*6+[-.2,.2]})
    assert result['left_abduction_offsets'] == [0.]*5
    assert result['left_abduction_gains'][0]*math.radians(40) == pytest.approx(-.2)
    assert result['left_abduction_gains'][1]*math.radians(40) == pytest.approx(.2)
    assert result['left_abduction_gains'][2:] == [1.]*3
    assert result['right_offsets'] == [.1]*15


def test_sampling_rejects_stale_duplicate_and_moving_data(monkeypatch):
    from ffw_teleop import pinch_calibration as pc
    clock = [0.]
    monkeypatch.setattr(pc.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(pc.time, 'sleep', lambda dt: clock.__setitem__(0,clock[0]+dt))
    frame = dict(id='test', age=0., timestamp_ms=1, values=[20.]*20)
    def status(): return dict(enabled=False, raw={'left':frame})
    with pytest.raises(ValueError, match='20個未満'):
        pc.collect_pose(status, 'left','test')
    frame['age'] = 1
    with pytest.raises(ValueError, match='新鮮'):
        pc.collect_pose(status, 'left','test')
    frame['age'] = 0.
    def moving():
        frame['timestamp_ms'] += 1
        frame['values'] = [20. if frame['timestamp_ms']%2 else 40.]*20
        return status()
    with pytest.raises(ValueError, match='安定'):
        pc.collect_pose(moving,'left','test')
    def stable():
        frame['timestamp_ms'] += 1
        frame['values'] = [20.]*20
        return status()
    assert pc.collect_pose(stable,'left','test') == [20.]*20
    with pytest.raises(ValueError, match='再開'):
        pc.collect_pose(lambda:dict(enabled=True),'left','test')


@pytest.mark.parametrize('confirmation', ['save', 'cancel'])
def test_terminal_wizard_saves_only_on_request_and_never_enables(tmp_path, monkeypatch, confirmation):
    import json
    import yaml
    from types import SimpleNamespace
    rclpy = pytest.importorskip('rclpy')
    from ffw_teleop import pinch_calibration as pc
    profile = tmp_path/'profile.yaml'
    p = dict(hands='right', controlled_fingers='all', include_abduction=False,
             right_gains=[1.]*15, right_offsets=[0.]*15,
             right_lower=[0.]*15, right_upper=[.35]*15)
    profile.write_text(yaml.safe_dump({'contactglove_sharpa':{'ros__parameters':p}}))
    original = profile.read_bytes()
    calls = []
    class Client:
        def __init__(self, service): self.service = service
        def wait_for_service(self, **kwargs): return True
        def call_async(self, request):
            calls.append((self.service, request))
            state = dict(enabled=False, mapping_parameters=p,
                         raw={'right':dict(id='right-test')})
            response = SimpleNamespace(success=True, message=json.dumps(state))
            return SimpleNamespace(done=lambda:True, result=lambda:response)
    node = SimpleNamespace(create_client=lambda kind, service:Client(service),
                           destroy_client=lambda c:None, destroy_node=lambda:None)
    monkeypatch.setattr(rclpy, 'init', lambda:None)
    monkeypatch.setattr(rclpy, 'shutdown', lambda:None)
    monkeypatch.setattr(rclpy, 'create_node', lambda name:node)
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', lambda *a, **k:None)
    poses = iter([[0.]*20, [40.]*20])
    monkeypatch.setattr(pc, 'collect_pose', lambda *a:next(poses))
    answers = iter(['', '', *(['0']*6), '', *(['17']*6), confirmation])
    monkeypatch.setattr('builtins.input', lambda prompt:next(answers))
    assert pc.main(['--profile',str(profile),'--side','right']) == 0
    assert [request.data for service,request in calls if service.endswith('/enable')] == [False]
    if confirmation == 'cancel':
        assert profile.read_bytes() == original
        assert not list(tmp_path.glob('*.before-pinch-*'))
    else:
        result = yaml.safe_load(profile.read_text())['contactglove_sharpa']['ros__parameters']
        assert result['right_glove_id'] == 'right-test'
        assert not result['auto_enable']
        assert result['right_gains'][6:] == [1.]*9
        assert result['right_gains'][0]*math.radians(40)+result['right_offsets'][0] == pytest.approx(math.radians(17))
        assert list(tmp_path.glob('*.before-pinch-*'))[0].read_bytes() == original


def test_saved_coefficients_drive_existing_teleop_mapping():
    from ffw_teleop.contactglove_mapping import targets, abduction_targets
    samples = {'open':[10.]*20, 'pinch':[50.]*20}
    goals = {'open':[.05]*6+[-.1,.1], 'pinch':[.3]*6+[-.2,.2]}
    p = calibrate_profile(dict(include_abduction=True), 'right', samples, goals)
    for pose in ('open','pinch'):
        flex = targets(samples[pose],p['right_gains'],p['right_offsets'])
        lateral = abduction_targets(samples[pose],p['right_abduction_gains'],p['right_abduction_offsets'])
        assert flex[:6]+lateral[:2] == pytest.approx(goals[pose])


def test_pinch_priority_keeps_old_slope_for_stationary_or_sensitive_joint():
    gain,offset=fit_joint(12.,12.3,.1,.3,.8,pinch_priority=True)
    assert gain==.8
    assert math.radians(12.3)*gain+offset==pytest.approx(.3)
    gain,offset=fit_joint(0.,3.,0.,1.,1.,pinch_priority=True)
    assert gain==1.
    assert math.radians(3.)*gain+offset==pytest.approx(1.)


def test_pinch_priority_changes_only_thumb_index_and_reports_open_residual():
    p=dict(left_gains=[1.]*15,left_offsets=[0.]*15,include_abduction=True,
           left_abduction_gains=[1.]*5,left_abduction_offsets=[0.]*5)
    report=[]
    result=calibrate_profile(p,'left',{'open':[10.]*20,'pinch':[10.1]*20},
        {'open':[0.]*8,'pinch':[.3]*8},pinch_priority=True,report=report)
    assert len(report)==8
    assert result['left_gains']==[1.]*15
    assert result['left_offsets'][6:]==[0.]*9
    assert result['left_abduction_offsets'][2:]==[0.]*3
    assert math.radians(10.1)+result['left_offsets'][0]==pytest.approx(.3)


def test_one_pinch_anchor_preserves_every_gain_and_other_three_offsets():
    from ffw_teleop.pinch_calibration import calibrate_pinch
    p=dict(include_abduction=True,left_gains=[.8+i*.01 for i in range(15)],
        left_offsets=[.05]*15,left_abduction_gains=[.7,.9,1.1,1.2,1.3],left_abduction_offsets=[.02]*5)
    from ffw_teleop.contactglove_mapping import FLEXION,ABDUCTION
    goal={'left_'+name:.3 for name,_,_ in FLEXION+ABDUCTION};goal['left_thumb_CMC_AA']=-.1;goal['left_pinky_CMC']=.02
    limits={name:(-.35,1.2) for name in goal}
    result=calibrate_pinch(p,'left',[10.]*20,goal,limits)
    assert result['left_gains']==p['left_gains']
    assert result['left_abduction_gains']==p['left_abduction_gains']
    assert result['left_offsets'][6:]==p['left_offsets'][6:]
    assert result['left_abduction_offsets'][2:]==p['left_abduction_offsets'][2:]
    for i,(_,source,_) in enumerate(FLEXION[:6]):
        assert math.radians(10)*result['left_gains'][i]+result['left_offsets'][i]==pytest.approx(.3)
    assert result['left_fixed_thumb_only'] is True
    assert not result['auto_enable']
