import copy
import math
import time
import pytest
from ffw_teleop.contactglove_mapping import FLEXION, ABDUCTION
from ffw_teleop.pinch_gui import CalibrationSession, MotionGate, hand_model, FIXED


def xml(side):
    root=side+'_hand_C_MC'
    names=[x[0] for x in FLEXION+ABDUCTION]+list(FIXED)
    links=''.join(f'<link name="{side}_{n}_link"/>' for n in names)
    joints=''
    for n in names:
        low,high=(-.3491,.3491) if n.endswith('AA') else (0.,.2618) if n=='pinky_CMC' else (0.,1.2)
        joints+=f'<joint name="{side}_{n}" type="revolute"><parent link="{root}"/><child link="{side}_{n}_link"/><limit lower="{low}" upper="{high}"/><axis xyz="0 0 1"/></joint>'
    return f'<robot name="test"><link name="{root}"/>{links}{joints}</robot>'


class IO:
    def __init__(self):
        self.ok=True;self.published=[];self.acquired=False
        self.values={s:{n:0. for n in self.limits(s)} for s in ('left','right')}
    def model(self,side): return hand_model(xml(side),side)
    def limits(self,side): return {j['name']:[j['lower'],j['upper']] for j in self.model(side)['joints']}
    def measured(self,side): return dict(self.values[side])
    def check(self,side,now):
        if not self.ok:raise ValueError('fault/stale/competing command')
    def acquire(self):self.acquired=True
    def ensure_locked(self):assert self.acquired
    def publish(self,side,values,horizon):self.published.append((side,dict(values),horizon))


def test_model_exact_limits_and_reject_missing_hand():
    model=hand_model(xml('left'),'left')
    assert len(model['joints'])==22
    assert next(j for j in model['joints'] if j['name']=='left_thumb_CMC_AA')['lower']==-.3491
    with pytest.raises(ValueError):hand_model(xml('left'),'right')


def test_motion_starts_at_measured_and_is_slew_limited():
    io=IO();gate=MotionGate(io);now=time.monotonic()
    gate.arm('left',now)
    assert not io.published
    target={n:.1 for n in io.limits('left')};gate.set_target(target)
    gate.tick(now+1/30)
    assert all(v==pytest.approx(.005) for v in io.published[-1][1].values())
    assert io.published[-1][0]=='left'
    io.ok=False;count=len(io.published);gate.tick(now+2/30)
    assert gate.side is None and len(io.published)==count


def test_browser_loss_stops_and_holds_measured_not_goal():
    io=IO();gate=MotionGate(io);now=time.monotonic();gate.arm('left',now)
    gate.set_target({n:.1 for n in io.limits('left')})
    gate.tick(now+.7)
    assert gate.side is None
    assert set(io.published[-1][1].values())=={0.}
    assert '通信' in gate.reason


def test_bad_target_and_joint_feedback_tracking_error():
    io=IO();gate=MotionGate(io);now=time.monotonic();gate.arm('right',now)
    values=io.measured('right');values['right_thumb_CMC_AA']=float('nan')
    with pytest.raises(ValueError):gate.set_target(values)
    values['right_thumb_CMC_AA']=.4
    with pytest.raises(ValueError):gate.set_target(values)
    gate.command['right_thumb_IP']=.3;gate.tick(now+.02)
    assert gate.side is None and '追いつかない' in gate.reason


def test_robot_all_then_gloves_all_and_save(tmp_path,monkeypatch):
    import yaml
    io=IO();p=dict(hands='both',include_abduction=True,controlled_fingers='all',
                  left_gains=[1.]*15,right_gains=[1.]*15,left_offsets=[0.]*15,right_offsets=[0.]*15)
    path=tmp_path/'profile.yaml';path.write_text(yaml.safe_dump({'contactglove_sharpa':{'ros__parameters':p}}))
    original=path.read_bytes();session=CalibrationSession(path,('left','right'),io)
    session.prepare()
    with pytest.raises(ValueError):session.capture('left','open')
    with pytest.raises(ValueError):session.next_phase()
    for s in session.sides:
        for pose in ('open','pinch'):
            goals={n:0. for n in session.specs(s)}
            if pose=='pinch':
                for n in goals:
                    if ('_thumb_' in n or '_index_' in n) and not n.endswith('_CMC_AA'):goals[n]=.3
            goals[s+'_thumb_CMC_AA']=.12
            session.register_robot(s,pose,goals)
    session.next_phase()
    with pytest.raises(ValueError):session.register_robot('left','open',{})
    with pytest.raises(ValueError):session.save()
    io.status=lambda:dict(enabled=False,raw={s:dict(id=s+'-test') for s in session.sides})
    frames=iter([[0.]*20,[40.]*20,[0.]*20,[40.]*20])
    monkeypatch.setattr('ffw_teleop.pinch_gui.collect_pose',lambda *a:next(frames))
    for s in session.sides:
        for pose in ('open','pinch'):session.capture(s,pose)
    saved=session.save();assert session.phase=='saved'
    assert path.with_name(path.name).read_bytes()!=original
    assert open(saved['backup'],'rb').read()==original
    result=yaml.safe_load(path.read_text())['contactglove_sharpa']['ros__parameters']
    assert result['left_fixed_reference']==[.12,0.]
    assert result['left_gains'][6:]==[1.]*9
    assert math.radians(40)*result['right_gains'][0]==pytest.approx(.3)
    assert not io.published  # the entire preview/capture/save flow sends no motor commands


def test_preview_cache_auto_load_and_removes_device_configuration(tmp_path):
    from ffw_teleop.pinch_gui import cache_preview,load_preview
    import xml.etree.ElementTree as ET
    left=ET.fromstring(xml('left'));right=ET.fromstring(xml('right'))
    for item in right:left.append(item)
    ET.SubElement(left,'ros2_control',{'name':'private_device_configuration'})
    path=tmp_path/'preview.json'
    assert load_preview(cache=path)=={}
    cache_preview(ET.tostring(left,encoding='unicode'),{'left_thumb_IP':.2},'/model/assets',path)
    value=load_preview(cache=path)
    assert value['joints']['left_thumb_IP']==.2
    assert value['mesh_dir']=='/model/assets'
    assert 'ros2_control' not in value['urdf']
    assert 'private_device_configuration' not in value['urdf']
    path.write_text('broken')
    assert load_preview(cache=path)=={}
    with pytest.raises(ValueError):load_preview(path=path)


def test_measured_reference_load_preserves_pose_above_teleop_envelope(tmp_path):
    import json,yaml
    io=IO();path=tmp_path/'profile.yaml'
    path.write_text(yaml.safe_dump({'contactglove_sharpa':{'ros__parameters':dict(include_abduction=True)}}))
    session=CalibrationSession(path,('left','right'),io)
    left={n:0. for n in io.limits('left')};left['left_thumb_CMC_FE']=1.1
    right={n.replace('left_','right_',1):v for n,v in left.items()}
    references=tmp_path/'robot-poses.json'
    references.write_text(json.dumps(dict(schema='pinch_robot_poses_v1',poses={
        'left':dict(pinch=dict(positions=left,source='measured')),
        'right':dict(pinch=dict(positions=right,source='mirrored'))})))
    session.load_robot_poses(references)
    assert session.robots['left']['pinch']['left_thumb_CMC_FE']==1.1
    assert session.robots['right']['pinch']['right_thumb_CMC_FE']==1.1
    assert session.reference_sources['right']['pinch']=='mirrored'
    assert session.specs('left')['left_thumb_CMC_FE'][1]==.35
    adjusted=dict(left);adjusted['left_thumb_CMC_FE']=1.11
    session.register_robot('left','pinch',adjusted)
    assert session.robots['left']['pinch']['left_thumb_CMC_FE']==1.11
    assert session.specs('left')['left_thumb_CMC_FE'][1]==.35
    assert not io.published
    left['left_thumb_CMC_FE']=5.
    references.write_text(json.dumps(dict(schema='pinch_robot_poses_v1',poses={'left':dict(pinch=dict(positions=left))})))
    with pytest.raises(ValueError):session.load_robot_poses(references)


def test_mesh_resolution_preserves_package_side_and_rejects_ambiguity(tmp_path):
    from ffw_teleop.pinch_gui import resolve_mesh_file
    for side in ('left','right'):
        folder=tmp_path/side
        folder.mkdir()
        (folder/'tip.STL').write_bytes(side.encode())
    assert resolve_mesh_file('package://left_sharpa_wave/meshes/tip.STL',tmp_path).read_bytes()==b'left'
    assert resolve_mesh_file('package://right_sharpa_wave/meshes/tip.STL',tmp_path).read_bytes()==b'right'
    assert resolve_mesh_file('package://left_sharpa_wave/meshes/../../secret',tmp_path) is None
    # A missing left mesh must never silently select its right counterpart.
    (tmp_path/'left'/'tip.STL').unlink()
    assert resolve_mesh_file('package://left_sharpa_wave/meshes/tip.STL',tmp_path) is None


def test_exact_description_package_precedes_same_basename(tmp_path):
    from ffw_teleop.pinch_gui import resolve_mesh_file
    folder=tmp_path/'wave_01'/'left_sharpa_wave'/'meshes';folder.mkdir(parents=True)
    exact=folder/'tip.STL';exact.write_bytes(b'exact')
    other=tmp_path/'right';other.mkdir();(other/'tip.STL').write_bytes(b'wrong')
    assert resolve_mesh_file('package://left_sharpa_wave/meshes/tip.STL',tmp_path)==exact


def test_pinch_reference_capture_keeps_old_open_and_expands_only_required_limits(tmp_path,monkeypatch):
    import yaml,json
    io=IO();path=tmp_path/'profile.yaml'
    p=dict(include_abduction=True,left_gains=[1.]*15,left_offsets=[0.]*15,
           left_lower=[0.]*15,left_upper=[.35]*15,left_glove_id='test')
    path.write_text(yaml.safe_dump({'contactglove_sharpa':{'ros__parameters':p}}))
    session=CalibrationSession(path,('left',),io);session.prepare()
    goals={n:0. for n in session.specs('left')}
    for n in goals:
        if ('_thumb_' in n or '_index_' in n) and not n.endswith('CMC_AA'):goals[n]=.3
    goals['left_thumb_CMC_FE']=1.1;goals['left_thumb_CMC_AA']=.12
    session.register_robot('left','pinch',goals)
    session.next_with_existing_open()
    io.status=lambda:dict(enabled=False,raw={'left':dict(id='test')})
    frames=iter([[0.]*20,[40.]*20])
    monkeypatch.setattr('ffw_teleop.pinch_gui.collect_pose',lambda *a:next(frames))
    session.capture('left','open');session.capture('left','pinch')
    assert session.robots['left']['open']['left_thumb_CMC_FE']==0.
    assert session.robots['left']['open']['left_thumb_CMC_AA']==.12
    session.save()
    result=yaml.safe_load(path.read_text())['contactglove_sharpa']['ros__parameters']
    assert result['left_upper'][0]==1.1
    assert result['left_upper'][1:]==[.35]*14
    assert result['left_gains'][0]*math.radians(40)==pytest.approx(1.1)
    assert not result['auto_enable'] and not io.published


def test_single_pinch_capture_preview_checkpoint_and_save_never_commands_robot(tmp_path,monkeypatch):
    import yaml
    import ffw_teleop.pinch_gui as gui
    clock=[100.]
    monkeypatch.setattr(gui.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(gui.time,'sleep',lambda dt:clock.__setitem__(0,clock[0]+dt))
    p=dict(include_abduction=True,left_glove_id='test',left_gains=[.8]*15,left_offsets=[.02]*15,
           left_abduction_gains=[.7]*5,left_abduction_offsets=[.01]*5)
    path=tmp_path/'profile.yaml';path.write_text(yaml.safe_dump({'contactglove_sharpa':{'ros__parameters':p}}))
    io=IO();session=CalibrationSession(path,('left',),io);session.prepare()
    goal={n:.0 for n in io.limits('left')};goal['left_thumb_CMC_FE']=.8
    goal['left_thumb_CMC_AA']=.1;goal['left_index_PIP']=.3
    session.register_robot('left','pinch',goal)
    io.status=lambda:dict(enabled=False,raw={'left':dict(id='test',age=0.,timestamp_ms=int(clock[0]*1000),values=[12.]*20)})
    session.capture_pinch_only()
    assert session.preview_profile['left_gains']==p['left_gains']
    assert session.preview_profile['left_offsets'][6:]==p['left_offsets'][6:]
    assert session.checkpoint_path.exists()
    session.preview_following=True
    targets=session.preview_targets()['left']
    assert targets['left_thumb_CMC_FE']==pytest.approx(.8)
    assert targets['left_index_PIP']==pytest.approx(.3)
    assert not io.published
    restored=CalibrationSession(path,('left',),io)
    restored.robots=copy.deepcopy(session.robots)
    assert restored.restore_checkpoint()
    assert restored.preview_profile['left_gains']==p['left_gains']
    restored.save_pinch_only()
    saved=yaml.safe_load(path.read_text())['contactglove_sharpa']['ros__parameters']
    assert saved['left_gains']==p['left_gains'] and not saved['auto_enable']
    assert saved['left_fixed_thumb_only']
    assert not io.published
