"""Single-grasp offset calibration and finger-only 3D teleoperation preview."""
import copy
import json
import math
import hashlib
from pathlib import Path
import secrets
import threading
import time
import xml.etree.ElementTree as ET

from .contactglove_mapping import FLEXION, ABDUCTION, URDF_FLEXION_LIMITS, targets, abduction_targets, slew
from .pinch_calibration import joint_specs, calibrate_profile, collect_pose, save_profile, calibrate_pinch

FIXED = ('thumb_CMC_AA', 'pinky_CMC')
PREVIEW_CACHE = Path.home()/'.cache/ai_worker/pinch-preview.json'
ROBOT_POSES = Path.home()/'.config/ai_worker/pinch-robot-poses.json'

def synchronized(method):
    def locked(self, *args, **kwargs):
        with self.lock:return method(self, *args, **kwargs)
    return locked


def hand_model(xml, side):
    """Expose only the actual URDF hand tree; no invented dimensions."""
    root = ET.fromstring(xml)
    base = side+'_hand_C_MC'
    links = {link.get('name'):link for link in root.findall('link')}
    if base not in links:
        raise ValueError('SharpaハンドのURDFがありません: '+side)
    def vector(element, key, default):
        return [float(x) for x in (element.get(key,default) if element is not None else default).split()]
    joints, reached = [], {base}
    pending = list(root.findall('joint'))
    while pending:
        added = []
        for j in pending:
            parent,child = j.find('parent').get('link'),j.find('child').get('link')
            if parent not in reached: continue
            origin,axis,limit = j.find('origin'),j.find('axis'),j.find('limit')
            item = dict(name=j.get('name'),parent=parent,child=child,kind=j.get('type'),
                        xyz=vector(origin,'xyz','0 0 0'),rpy=vector(origin,'rpy','0 0 0'),
                        axis=vector(axis,'xyz','1 0 0'))
            if item['kind'] != 'fixed':
                if limit is None: raise ValueError('関節制限がありません: '+item['name'])
                item['lower'],item['upper'] = float(limit.get('lower')),float(limit.get('upper'))
                if not math.isfinite(item['lower']) or not math.isfinite(item['upper']) or item['lower']>item['upper']:
                    raise ValueError('関節制限が不正です')
            joints.append(item); reached.add(child); added.append(j)
        if not added: break
        pending = [j for j in pending if j not in added]
    if len([j for j in joints if j['kind']!='fixed']) != 22:
        raise ValueError('Sharpaの22関節モデルが必要です')
    visuals = []
    for name in reached:
        for v in links[name].findall('visual'):
            mesh = v.find('geometry/mesh')
            if mesh is None: continue
            o=v.find('origin')
            visuals.append(dict(link=name,file=mesh.get('filename'),scale=vector(mesh,'scale','1 1 1'),
                                xyz=vector(o,'xyz','0 0 0'),rpy=vector(o,'rpy','0 0 0')))
    return dict(root=base,joints=joints,visuals=visuals)


def resolve_mesh_file(filename, directory):
    """Resolve the named URDF package, never a basename from the other hand."""
    if not filename.startswith('package://') or not directory:return None
    parts=filename[len('package://'):].split('/')
    if len(parts)<2 or any(p in ('','..','.') for p in parts):return None
    package=parts[0];relative=Path(*parts[1:]);root=Path(directory)
    side={'left_sharpa_wave':'left','right_sharpa_wave':'right'}.get(package)
    if side is None:return None
    candidates=[root/package/relative,root/'wave_01'/package/relative]
    if root.name==package:candidates.append(root/relative)
    if root.name=='meshes' and root.parent.name==package:candidates.append(root/relative.name)
    # Menagerie keeps mirrored parts under explicit left/right directories.
    candidates.append(root/side/relative.name)
    if root.name==side:candidates.append(root/relative.name)
    return next((p for p in candidates if p.is_file()),None)


def cache_preview(xml, joints=None, mesh_dir=None, path=None):
    """Cache geometry only; cached data can never authorize hardware motion."""
    import os
    import tempfile
    path=Path(path or PREVIEW_CACHE)
    source=ET.fromstring(xml)
    clean=ET.Element('robot', {'name':'cached_sharpa_preview'})
    for item in source:
        if item.tag in ('link','joint'):clean.append(copy.deepcopy(item))
    value=dict(schema='pinch_preview_v1',urdf=ET.tostring(clean,encoding='unicode'),
               joints={n:float(v) for n,v in (joints or {}).items() if math.isfinite(v)})
    if mesh_dir:value['mesh_dir']=str(mesh_dir)
    path.parent.mkdir(parents=True,exist_ok=True)
    fd,temporary=tempfile.mkstemp(dir=path.parent,prefix='.pinch-preview-')
    try:
        with os.fdopen(fd,'w') as stream:json.dump(value,stream)
        os.replace(temporary,path)
    finally:
        if os.path.exists(temporary):os.unlink(temporary)
    return path


def load_preview(path=None, cache=None):
    selected=Path(path) if path else Path(cache or PREVIEW_CACHE)
    if not selected.exists():
        if path:raise ValueError('指定したモデルファイルがありません: '+str(selected))
        return {}
    try:
        value=json.loads(selected.read_text())
        if not isinstance(value.get('urdf'),str):raise ValueError('URDFがありません')
        for side in ('left','right'):hand_model(value['urdf'],side)
        return value
    except (ValueError,KeyError,TypeError,ET.ParseError) as error:
        if path:raise ValueError('プレビューモデルを読み込めません: '+str(error)) from error
        return {}


class MotionGate:
    """Bounded finger-only motion with a browser lease and fresh feedback."""
    def __init__(self, io):
        self.lock=threading.RLock()
        self.io=io;self.side=None;self.target={};self.command={};self.last=0.;self.heartbeat=0.;self.reason='実機操作OFF'

    @synchronized
    def arm(self, side, now):
        self.io.check(side,now)
        self.side=side
        self.command=self.io.measured(side)
        self.target=dict(self.command)
        self.last=self.heartbeat=now;self.reason='低速操作中'

    @synchronized
    def set_target(self, values):
        if self.side is None: raise ValueError('実機操作はOFFです')
        limits=self.io.limits(self.side)
        if set(values)!=set(limits) or not all(isinstance(v,(float,int)) and not isinstance(v,bool) and math.isfinite(v) and limits[n][0]<=v<=limits[n][1] for n,v in values.items()):
            raise ValueError('実機目標は22関節の制限内の値が必要です')
        self.target=dict(values)

    @synchronized
    def stop(self, reason='停止しました'):
        side=self.side;self.side=None;self.reason=reason
        if side is not None:
            try:
                self.io.check(side,time.monotonic())
                self.io.publish(side,self.io.measured(side),.12)
            except ValueError: pass

    @synchronized
    def tick(self, now):
        if self.side is None:return
        try:
            if now-self.heartbeat>.6:raise ValueError('画面の通信が切れたため停止しました')
            self.io.check(self.side,now)
            measured=self.io.measured(self.side)
            if any(abs(self.command[n]-measured[n])>.20 for n in self.command):
                raise ValueError('実測が指令に追いつかないため停止しました')
            dt=max(0.,min(now-self.last,1/30));self.last=now
            names=list(self.command)
            values=slew([self.command[n] for n in names],[self.target[n] for n in names],.15*dt)
            self.command=dict(zip(names,values))
            self.io.publish(self.side,self.command,.12)
        except ValueError as error:self.stop(str(error))


class CalibrationSession:
    def __init__(self, path, sides, io):
        import yaml
        self.path=Path(path).expanduser();self.original=self.path.read_bytes()
        self.document=yaml.safe_load(self.original)
        self.p=self.document['contactglove_sharpa']['ros__parameters']
        self.sides=sides;self.io=io;self.motion=MotionGate(io)
        self.lock=threading.RLock();self.phase='robot';self.prepared=False
        self.robots={s:{} for s in sides};self.gloves={s:{} for s in sides};self.ids={};self.saved=None
        self.targets={s:{} for s in sides}
        self.reference_sources={s:{} for s in sides}
        self.pose_path=None;self.keep_existing_open=False
        self.checkpoint_path=self.path.with_name(self.path.name+'.pinch-session.json')
        self.restored_capture=False;self.calibration_warnings=[]
        self.preview_profile=None;self.preview_following=False;self.capture_deadline=None;self.capture_cancel=False

    def load_robot_poses(self, path):
        path=Path(path).expanduser()
        self.pose_path=path
        if not path.exists():return
        document=json.loads(path.read_text())
        if document.get('schema')!='pinch_robot_poses_v1':raise ValueError('ロボット姿勢ファイルの形式が不正です')
        loaded={s:{} for s in self.sides};sources={s:{} for s in self.sides}
        for side in self.sides:
            limits=self.io.limits(side)
            for pose,record in document.get('poses',{}).get(side,{}).items():
                values=record['positions']
                if pose not in ('open','pinch') or set(values)!=set(limits) or not all(isinstance(v,(float,int)) and not isinstance(v,bool) and math.isfinite(v) and limits[n][0]<=v<=limits[n][1] for n,v in values.items()):
                    raise ValueError('登録済み姿勢が実機URDFの範囲外です: '+side)
                loaded[side][pose]=dict(values);sources[side][pose]=record.get('source','保存済み姿勢')
        self.robots=loaded;self.reference_sources=sources

    def checkpoint(self):
        """Persist samples before validation so failed saves never lose input."""
        import os,tempfile
        data=dict(schema='pinch_capture_v1',profile_sha256=hashlib.sha256(self.original).hexdigest(),
                  captured_pc_unix_s=time.time(),robots=self.robots,gloves=self.gloves,ids=self.ids,
                  reference_sources=self.reference_sources,keep_existing_open=self.keep_existing_open)
        path=self.checkpoint_path;path.parent.mkdir(parents=True,exist_ok=True)
        fd,temporary=tempfile.mkstemp(dir=path.parent,prefix='.pinch-session-')
        try:
            with os.fdopen(fd,'w') as stream:json.dump(data,stream,ensure_ascii=False,indent=2)
            os.replace(temporary,path)
        finally:
            if os.path.exists(temporary):os.unlink(temporary)

    def restore_checkpoint(self):
        if not self.checkpoint_path.exists():return False
        try:
            data=json.loads(self.checkpoint_path.read_text())
            if data.get('schema')!='pinch_capture_v1' or data.get('profile_sha256')!=hashlib.sha256(self.original).hexdigest():return False
            for side in self.sides:
                saved=data['robots'][side]
                # Do not overwrite a subsequently changed robot reference.
                if self.robots[side].get('pinch')!=saved.get('pinch'):return False
                limits=self.io.limits(side)
                for pose,values in saved.items():
                    if pose not in ('open','pinch') or set(values)!=set(limits) or not all(isinstance(v,(int,float)) and math.isfinite(v) and limits[n][0]<=v<=limits[n][1] for n,v in values.items()):return False
                for pose,values in data['gloves'][side].items():
                    if pose not in ('open','pinch') or len(values)!=20 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in values):return False
                wanted=self.p.get(side+'_glove_id','')
                if wanted and wanted!=data['ids'].get(side):return False
            self.robots={s:data['robots'][s] for s in self.sides}
            self.gloves={s:data['gloves'][s] for s in self.sides}
            self.ids={s:data['ids'][s] for s in self.sides if s in data['ids']}
            self.reference_sources={s:data['reference_sources'][s] for s in self.sides}
            self.keep_existing_open=data['keep_existing_open'];self.phase='glove';self.restored_capture=True
            if all('pinch' in self.gloves[s] for s in self.sides):
                profile=copy.deepcopy(self.p)
                for side in self.sides:
                    profile=calibrate_pinch(profile,side,self.gloves[side]['pinch'],self.robots[side]['pinch'],self.io.limits(side))
                    profile[side+'_glove_id']=self.ids[side]
                self.preview_profile=profile;self.phase='pinch_ready'
            return True
        except (OSError,ValueError,KeyError,TypeError):return False

    def prepare(self):
        self.io.acquire()
        self.prepared=True

    def specs(self, side):
        model=self.io.model(side)
        limits={j['name']:[j['lower'],j['upper']] for j in model['joints'] if j['kind']!='fixed'}
        # Never widen the existing software envelope for mapped joints.
        for i,(name,_,hard) in enumerate(FLEXION):
            n=side+'_'+name
            limits[n]=[max(limits[n][0],self.p.get(side+'_lower',[0.]*15)[i]),
                       min(limits[n][1],self.p.get(side+'_upper',[.35]*15)[i],URDF_FLEXION_LIMITS[i][1])]
        for name,_,hard in ABDUCTION:
            n=side+'_'+name;limits[n]=[max(limits[n][0],-hard),min(limits[n][1],hard)]
        return limits

    def register_robot(self, side, pose, values):
        if self.phase!='robot':raise ValueError('ロボット姿勢の設定フェーズではありません')
        # A reference may be inside the physical URDF range but outside the
        # conservative teleop envelope. Preserve it exactly for calibration;
        # motion and profile saving retain their separate limit checks.
        limits=self.io.limits(side)
        if set(values)!=set(limits) or not all(isinstance(v,(float,int)) and not isinstance(v,bool) and math.isfinite(v) and limits[n][0]<=v<=limits[n][1] for n,v in values.items()):
            raise ValueError('目標角度が関節制限外です')
        # CMC joints without glove inputs have a single shared reference.
        other='pinch' if pose=='open' else 'open'
        if other in self.robots[side]:
            for suffix in FIXED:
                self.robots[side][other][side+'_'+suffix]=values[side+'_'+suffix]
        self.robots[side][pose]=dict(values)
        self.reference_sources[side][pose]='スライダーで調整した基準姿勢'
        # The already-verified matching left/right Wave models use the same
        # semantic joint signs. Preserve an explicitly adjusted right pose.
        if side=='left' and 'right' in self.sides and '左右対称' in self.reference_sources['right'].get(pose,''):
            mirrored={'right_'+n[len('left_'):]:v for n,v in values.items()}
            rlimits=self.io.limits('right')
            if set(mirrored)==set(rlimits) and all(rlimits[n][0]<=v<=rlimits[n][1] for n,v in mirrored.items()):
                self.robots['right'][pose]=mirrored
                if other in self.robots['right']:
                    for suffix in FIXED:self.robots['right'][other]['right_'+suffix]=mirrored['right_'+suffix]
                self.reference_sources['right'][pose]='調整した左手からの左右対称姿勢（右手は未実測）'
        self.persist_robot_poses()
        self.gloves={s:{} for s in self.sides}

    def persist_robot_poses(self):
        if self.pose_path is None:return
        import os,tempfile,shutil
        path=self.pose_path
        previous=json.loads(path.read_text()) if path.exists() else dict(schema='pinch_robot_poses_v1',poses={})
        for side in self.sides:
            for pose,values in self.robots[side].items():
                record=previous['poses'].setdefault(side,{}).setdefault(pose,{})
                record.update(positions=values,source=self.reference_sources[side].get(pose,'画面で登録'),updated_pc_unix_s=time.time())
        path.parent.mkdir(parents=True,exist_ok=True)
        if path.exists():shutil.copy2(path,path.with_name(path.name+'.before-'+str(time.time_ns())))
        fd,temporary=tempfile.mkstemp(dir=path.parent,prefix='.pinch-poses-')
        try:
            with os.fdopen(fd,'w') as stream:json.dump(previous,stream,ensure_ascii=False,indent=2)
            os.replace(temporary,path)
        finally:
            if os.path.exists(temporary):os.unlink(temporary)

    def next_with_existing_open(self):
        if any('pinch' not in self.robots[s] for s in self.sides):
            raise ValueError('先に左右のピンチ姿勢を登録してください')
        self.motion.stop();self.keep_existing_open=True;self.phase='glove'

    def next_phase(self):
        if any(set(self.robots[s])!={'open','pinch'} for s in self.sides):
            raise ValueError('先に左右のロボット姿勢をすべて登録してください')
        self.motion.stop();self.phase='glove'

    def capture(self, side, pose):
        if self.phase!='glove' or not self.prepared:raise ValueError('先にロボット姿勢の設定を完了してください')
        self.io.ensure_locked()
        state=self.io.status()
        raw=state.get('raw',{}).get(side)
        if not raw:raise ValueError(side+': グローブが未受信です')
        wanted=self.p.get(side+'_glove_id','')
        if wanted and raw['id']!=wanted:raise ValueError('グローブIDが設定と違います')
        if side in self.ids and self.ids[side]!=raw['id']:raise ValueError('校正中に機器IDが変わりました')
        self.ids[side]=raw['id']
        self.gloves[side][pose]=collect_pose(self.io.status,side,raw['id'])
        if pose=='open' and self.keep_existing_open:
            values=self.gloves[side][pose]
            flex=targets(values,self.p.get(side+'_gains',[1.]*15),self.p.get(side+'_offsets',[0.]*15),
                         self.p.get(side+'_lower',[0.]*15),self.p.get(side+'_upper',[.35]*15))
            lateral=abduction_targets(values,self.p.get(side+'_abduction_gains',[1.]*5),self.p.get(side+'_abduction_offsets',[0.]*5))
            goal=dict(self.robots[side]['pinch'])
            for (name,_,_),value in zip(FLEXION+ABDUCTION,flex+lateral):goal[side+'_'+name]=value
            self.robots[side]['open']=goal
            self.reference_sources[side]['open']='取得した開いた手に対する既存の変換値を維持'
        self.checkpoint()


    def capture_pinch_only(self):
        self.io.ensure_locked()
        if any('pinch' not in self.robots[s] for s in self.sides):raise ValueError('左右の掴み姿勢を先に登録してください')
        self.motion.stop();self.preview_following=False
        self.capture_cancel=False;self.capture_deadline=time.monotonic()+3.
        try:
            while time.monotonic()<self.capture_deadline:
                if self.capture_cancel:raise ValueError('取得を中止しました')
                time.sleep(.05)
            collected={s:[] for s in self.sides};seen={s:set() for s in self.sides};identities={}
            end=time.monotonic()+2.
            while time.monotonic()<end:
                if self.capture_cancel:raise ValueError('取得を中止しました')
                self.io.ensure_locked();state=self.io.status()
                for side in self.sides:
                    raw=state.get('raw',{}).get(side)
                    if not raw or raw['age']>.3:raise ValueError(side+': グローブ入力が古い／未受信です')
                    wanted=self.p.get(side+'_glove_id','')
                    if wanted and raw['id']!=wanted:raise ValueError('グローブIDが違います')
                    if side in identities and identities[side]!=raw['id']:raise ValueError('取得中にグローブが変わりました')
                    identities[side]=raw['id']
                    if raw['timestamp_ms'] not in seen[side]:
                        v=raw['values']
                        if len(v)!=20 or not all(math.isfinite(x) for x in v):raise ValueError('指角度が不正です')
                        collected[side].append(list(v));seen[side].add(raw['timestamp_ms'])
                time.sleep(.03)
            import statistics
            samples={}
            for side,frames in collected.items():
                if len(frames)<20:raise ValueError('新規グローブ入力が20個未満です: '+side)
                if any(statistics.pstdev(v[i] for v in frames)>3 for i in range(8)):raise ValueError('親指・人差し指を静止して取得してください: '+side)
                samples[side]=[statistics.mean(v[i] for v in frames) for i in range(20)]
            self.gloves={s:dict(pinch=samples[s]) for s in self.sides};self.ids=identities
            self.checkpoint()
            profile=copy.deepcopy(self.p)
            for side in self.sides:
                profile=calibrate_pinch(profile,side,samples[side],self.robots[side]['pinch'],self.io.limits(side))
                profile[side+'_glove_id']=identities[side]
            self.preview_profile=profile;self.phase='pinch_ready'
        finally:self.capture_deadline=None

    def preview_targets(self):
        if not self.preview_following or self.preview_profile is None:return {}
        from .human_demo_robot import recorded_finger_targets
        state=self.io.status();result={}
        for side in self.sides:
            raw=state.get('raw',{}).get(side)
            if not raw or raw['age']>.3:raise ValueError(side+': グローブ入力待ち（モデル保持）')
            if raw['id']!=self.ids[side]:raise ValueError('取得時とグローブが違います')
            result[side]=recorded_finger_targets(raw['values'],self.preview_profile,side,
                self.robots[side]['pinch'],self.io.limits(side))
        return result

    def save_pinch_only(self):
        if self.preview_profile is None:raise ValueError('両手のピンチ姿勢を取得してください')
        self.checkpoint();self.io.ensure_locked()
        if self.path.read_bytes()!=self.original:raise ValueError('元の設定が他で変更されています')
        doc=copy.deepcopy(self.document);doc['contactglove_sharpa']['ros__parameters']=self.preview_profile
        backup=save_profile(self.path,doc);self.persist_robot_poses();self.saved=str(backup)
        return dict(path=str(self.path),backup=str(backup),warnings=[])

    def save(self):
        if self.phase!='glove' or any(set(self.gloves[s])!={'open','pinch'} for s in self.sides):
            raise ValueError('すべてのグローブ姿勢を取得してください')
        self.checkpoint()
        self.io.ensure_locked()
        if self.path.read_bytes()!=self.original:raise ValueError('設定が他で変更されています。上書きしません')
        p=copy.deepcopy(self.p)
        warnings=[]
        for side in self.sides:
            # Expand only calibrated thumb/index envelopes, exactly far enough
            # to contain the operator's registered poses, within live URDF.
            for i,(name,_,_) in enumerate(FLEXION[:6]):
                n=side+'_'+name
                lo,hi=self.io.limits(side)[n]
                mechanical_lo,mechanical_hi=URDF_FLEXION_LIMITS[i]
                lo=max(lo,mechanical_lo);hi=min(hi,mechanical_hi)
                endpoints=[self.robots[side][pose][n] for pose in ('open','pinch')]
                if not all(lo<=v<=hi for v in endpoints):raise ValueError('登録姿勢がURDF可動域外です: '+n)
                p.setdefault(side+'_lower',[0.]*15)[i]=min(p.get(side+'_lower',[0.]*15)[i],*endpoints)
                p.setdefault(side+'_upper',[.35]*15)[i]=max(p.get(side+'_upper',[.35]*15)[i],*endpoints)
            specs=joint_specs(p,side)
            goals={pose:[self.robots[side][pose][side+'_'+j[0]] for j in specs] for pose in ('open','pinch')}
            if all(abs(a-b)<1e-9 for a,b in zip(goals['open'],goals['pinch'])):
                raise ValueError('開く・ピンチの目標がすべて同じです')
            p=calibrate_profile(p,side,self.gloves[side],goals,pinch_priority=True,report=warnings)
            p[side+'_glove_id']=self.ids[side]
            p[side+'_fixed_reference_enabled']=True
            p[side+'_fixed_reference']=[self.robots[side]['open'][side+'_'+j] for j in FIXED]
        doc=copy.deepcopy(self.document);doc['contactglove_sharpa']['ros__parameters']=p
        backup=save_profile(self.path,doc)
        self.persist_robot_poses()
        self.calibration_warnings=warnings
        self.saved=str(backup)
        self.phase='saved'
        return dict(path=str(self.path),backup=str(backup),warnings=warnings)


class RosHandIO:
    def __init__(self, profile, preview_xml=None, preview_joints=None, mesh_dir=None):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
        from sensor_msgs.msg import JointState
        from diagnostic_msgs.msg import DiagnosticArray
        from std_msgs.msg import String, Bool
        from std_srvs.srv import Trigger, SetBool
        from trajectory_msgs.msg import JointTrajectory
        self.node=rclpy.create_node('pinch_slider_calibration')
        self.mutex=threading.RLock();self.profile=profile
        self.xml=preview_xml;self.live_model=False;self.feedback={};self.preview_joints=preview_joints or {}
        self.health={};self.arm_state=(False,-math.inf);self.cached=None;self.cached_at=-math.inf
        self.owns_lock=False;self.models={};self.meshes={};self.mesh_dir=mesh_dir;self.mesh_hashes={}
        self.publishers={s:self.node.create_publisher(JointTrajectory,f'/hand_{short}_controller/joint_trajectory',1)
                         for s,short in (('left','l'),('right','r'))}
        self.clients={name:self.node.create_client(kind,path) for name,kind,path in (
            ('status',Trigger,'/contactglove_sharpa/status'),
            ('calibration',SetBool,'/contactglove_sharpa/calibration'),
            ('arms',SetBool,'/sharpa_vr_bridge/enable'))}
        def joints(msg):
            with self.mutex:
                now=time.monotonic()
                for n,v in zip(msg.name,msg.position):
                    if math.isfinite(v):self.feedback[n]=(float(v),now)
        def description(msg):
            with self.mutex:
                if msg.data!=self.xml:self.models.clear()
                changed=msg.data!=self.xml
                self.xml=msg.data;self.live_model=True
                if changed:
                    try:cache_preview(msg.data,{n:v[0] for n,v in self.feedback.items()},self.mesh_dir)
                    except (OSError,ValueError,ET.ParseError) as error:self.node.get_logger().warning('モデルキャッシュ保存を省略: '+str(error))
        def diagnostics(msg):
            with self.mutex:
                for d in msg.status:
                    for s in ('left','right'):
                        if d.name!=f'sharpa_wave: {s} hand':continue
                        v={x.key:x.value for x in d.values}
                        level=int.from_bytes(d.level,'little') if isinstance(d.level,bytes) else int(d.level)
                        healthy=level==0 and d.message=='enabled' and v.get('ros2_control_active')=='true' and v.get('motors_enabled')=='true' and v.get('device_status') in ('0x0000','0x0030')
                        self.health[s]=(healthy,time.monotonic(),d.message)
        def arms(msg):
            with self.mutex:self.arm_state=(msg.data,time.monotonic())
        self.node.create_subscription(JointState,'/joint_states',joints,qos_profile_sensor_data)
        self.node.create_subscription(String,'/robot_description',description,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(DiagnosticArray,'/diagnostics',diagnostics,qos_profile_sensor_data)
        self.node.create_subscription(Bool,'/vr/active',arms,10)
        self.status_future=None;self.status_requested_at=0.
        def poll():
            if self.status_future is not None:
                if not self.status_future.done():
                    if time.monotonic()-self.status_requested_at<=.5:return
                    self.clients['status'].remove_pending_request(self.status_future)
                    self.status_future.cancel();self.status_future=None
                    return
                try:
                    result=json.loads(self.status_future.result().message)
                    with self.mutex:self.cached=result;self.cached_at=time.monotonic()
                except Exception:pass
                self.status_future=None
            if self.clients['status'].service_is_ready():
                self.status_future=self.clients['status'].call_async(Trigger.Request())
                self.status_requested_at=time.monotonic()
        self.node.create_timer(.05,poll)
        from rclpy.executors import SingleThreadedExecutor
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()

    def call(self, name, value):
        from std_srvs.srv import SetBool
        client=self.clients[name]
        if not client.wait_for_service(timeout_sec=2):
            raise ValueError('校正サービスがありません。contactglove-sharpa.serviceを再起動して最新版を読み込んでください')
        future=client.call_async(SetBool.Request(data=value));event=threading.Event()
        future.add_done_callback(lambda _:event.set())
        if not event.wait(3) or future.result() is None:raise ValueError('サービスの応答がありません')
        if not future.result().success:raise ValueError(future.result().message)

    def status(self):
        with self.mutex:
            age=time.monotonic()-self.cached_at
            if self.cached is None or age>.3:raise ValueError('グローブ変換サービスの応答が古い／未受信です')
            result=copy.deepcopy(self.cached)
            for raw in result.get('raw',{}).values():raw['age']+=age
            return result

    def ensure_locked(self):
        state=self.status()
        if not self.owns_lock or not state.get('calibration_locked') or state['enabled']:
            raise ValueError('指の校正ロックがありません。校正準備をやり直してください')
        if self.arm_state[0]:raise ValueError('腕の追従が再開されたため停止しました')

    def acquire(self):
        state=self.status()
        if state.get('calibration_locked') and not self.owns_lock:
            raise ValueError('別の校正がロック中です。先にその画面を終了してください')
        if self.clients['arms'].service_is_ready():self.call('arms',False)
        elif self.arm_state[0]:raise ValueError('腕の追従を停止できません')
        active=state['mapping_parameters']
        for key,value in active.items():
            if key.startswith(('left_','right_')) or key in ('include_abduction','controlled_fingers','hands'):
                if self.profile.get(key,value)!=value:raise ValueError('設定ファイルと起動中の変換が一致しません: '+key)
        if not state.get('calibration_locked'):self.owns_lock=False
        if not self.owns_lock:
            self.call('calibration',True);self.owns_lock=True
        # Wait for the normal status poll to observe the acquired lock.
        end=time.monotonic()+2
        while time.monotonic()<end:
            try:self.ensure_locked();return
            except ValueError:time.sleep(.05)
        raise ValueError('校正ロックを確認できません')

    def model(self, side):
        with self.mutex:
            if not self.xml:raise ValueError('ロボットのURDFを待っています。本体を起動するか --preview-state を指定してください')
            if side not in self.models:
                self.models[side]=hand_model(self.xml,side)
                for v in self.models[side]['visuals']:
                    path=self.resolve_mesh(v['file'])
                    if path:
                        if path not in self.mesh_hashes:self.mesh_hashes[path]=hashlib.sha256(path.read_bytes()).hexdigest()
                        key=self.mesh_hashes[path];self.meshes[key]=path;v['mesh_url']='/mesh/'+key
                self.models[side]['signature']=hashlib.sha256(json.dumps(self.models[side],sort_keys=True).encode()).hexdigest()[:16]
            return copy.deepcopy(self.models[side])

    def resolve_mesh(self, filename):
        # Package identity is part of the mesh key: left and right tips use
        # identical filenames but different local origins/geometry.
        if not filename.startswith('package://'):return None
        package,relative=filename[len('package://'):].split('/',1)
        if '..' in Path(relative).parts:return None
        try:
            from ament_index_python.packages import get_package_share_directory
            path=Path(get_package_share_directory(package))/relative
            if path.is_file():return path
        except (LookupError,ValueError):pass
        return resolve_mesh_file(filename,self.mesh_dir)

    def limits(self, side):
        return {j['name']:[j['lower'],j['upper']] for j in self.model(side)['joints'] if j['kind']!='fixed'}

    def measured(self, side):
        with self.mutex:return {n:self.feedback[n][0] for n in self.limits(side)}

    def check(self, side, now):
        self.ensure_locked()
        with self.mutex:
            if not self.live_model:raise ValueError('保存済みモデルでは実機を操作できません。live URDFが必要です')
            healthy,stamp,reason=self.health.get(side,(False,-math.inf,'診断未受信'))
            if not healthy or now-stamp>2.5:raise ValueError('ハンド診断: '+reason)
            for n,(lo,hi) in self.limits(side).items():
                if n not in self.feedback or now-self.feedback[n][1]>.3:raise ValueError('実測値が古い／未受信です: '+n)
                if not lo-.01<=self.feedback[n][0]<=hi+.01:raise ValueError('実測値が関節範囲外です: '+n)
            if self.node.count_publishers('/vr/active') and now-self.arm_state[1]>.3:raise ValueError('腕の追従状態が古いです')
            if self.publishers[side].get_subscription_count()!=1:raise ValueError('ハンドコントローラの受信先が1つではありません')
            writers=self.node.get_publishers_info_by_topic(self.publishers[side].topic_name)
            names=[w.node_name for w in writers]
            if any(n not in ('pinch_slider_calibration','contactglove_sharpa') for n in names) or names.count('pinch_slider_calibration')!=1 or names.count('contactglove_sharpa')>1:
                raise ValueError('別のハンド指令プログラムが起動中です')

    def publish(self, side, values, horizon):
        from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        names=list(values);ns=int(horizon*1e9)
        self.publishers[side].publish(JointTrajectory(joint_names=names,points=[JointTrajectoryPoint(
            positions=[values[n] for n in names],time_from_start=Duration(sec=ns//10**9,nanosec=ns%10**9))]))

    def close(self):
        if self.owns_lock:
            try:self.call('calibration',False)
            except ValueError:pass
        self.executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        self.node.destroy_node()


def main(args=None):
    import argparse
    import asyncio
    import signal
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from aiohttp import web
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',default='~/.config/ai_worker/contactglove_sharpa.yaml')
    parser.add_argument('--side',choices=('left','right','both'),default='both')
    parser.add_argument('--port',type=int,default=8450)
    parser.add_argument('--robot-poses',type=Path,default=ROBOT_POSES,help='実測などから登録したロボット姿勢JSON')
    parser.add_argument('--preview-state',type=Path,help='保存済みurdf/joints JSON。プレビュー専用、実機制御にはlive状態が必要')
    parser.add_argument('--mesh-dir',type=Path,help='URDFのSTLファイルを検索するディレクトリ')
    options=parser.parse_args(args)
    import yaml
    path=Path(options.profile).expanduser();p=yaml.safe_load(path.read_text())['contactglove_sharpa']['ros__parameters']
    preview=load_preview(options.preview_state)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    io=RosHandIO(p,preview.get('urdf'),preview.get('joints'),options.mesh_dir or preview.get('mesh_dir'))
    sides=('left','right') if options.side=='both' else (options.side,)
    session=CalibrationSession(path,sides,io)
    session.load_robot_poses(options.robot_poses)
    session.restore_checkpoint()
    if session.phase=='robot' and all('pinch' in session.robots[s] for s in sides):session.phase='glove'
    import os
    token=os.environ.get('AI_WORKER_PINCH_TOKEN') or secrets.token_urlsafe(24)
    asset=Path(__file__).parent/'mount_assets'/'vendor'
    busy=False
    action_lock=asyncio.Lock()
    async def state(request):
        try:
            result=dict(phase=session.phase,prepared=session.prepared,sides=sides,robots=session.robots,
                        captured={s:list(session.gloves[s]) for s in sides},saved=session.saved,reference_sources=session.reference_sources,
                        restored_capture=session.restored_capture,calibration_warnings=session.calibration_warnings,
                        preview_following=session.preview_following,pinch_ready=session.preview_profile is not None,
                        capture_seconds_left=max(0.,session.capture_deadline-time.monotonic()) if session.capture_deadline else None,
                        moving=session.motion.side,motion_reason=session.motion.reason,live_model=io.live_model)
            result['models']={s:io.model(s) for s in sides};result['limits']={s:session.specs(s) for s in sides};result['display_limits']={s:io.limits(s) for s in sides}
            result['outside_motion_limits']={s:{pose:[n for n,v in values.items() if not result['limits'][s][n][0]<=v<=result['limits'][s][n][1]] for pose,values in session.robots[s].items()} for s in sides}
            with io.mutex:
                result['measured']={n:v[0] for n,v in io.feedback.items()}
                result['preview_joints']=io.preview_joints
            try:
                status=io.status();result['prepared']=session.prepared and io.owns_lock and status.get('calibration_locked',False) and not status['enabled'];result['gloves']={s:dict(age=x['age']) for s,x in status.get('raw',{}).items()}
            except ValueError as error:
                result['prepared']=False;result['input_error']=str(error)
            try:result['preview_targets']=session.preview_targets()
            except ValueError as error:result['preview_error']=str(error);result['preview_targets']={}
            return web.json_response(result)
        except ValueError as error:return web.json_response(dict(error=str(error)),status=409)
    def action(body):
        nonlocal busy
        operation=body['action'];side=body.get('side');pose=body.get('pose')
        if operation=='heartbeat':
            session.motion.heartbeat=time.monotonic();return {}
        if operation=='stop':session.capture_cancel=True;session.preview_following=False;session.motion.stop();return {}
        if busy:raise ValueError('取得・保存処理中です')
        busy=True
        try:
            if operation in ('arm','goal','robot','capture') and side not in sides:raise ValueError('不正な左右指定')
            if operation in ('robot','capture') and pose not in ('open','pinch'):raise ValueError('不正な姿勢指定')
            if operation=='prepare':session.prepare()
            elif operation=='arm':
                if session.phase!='robot' or not session.prepared:raise ValueError('ロボット姿勢設定フェーズで校正準備をしてください')
                session.motion.stop();session.motion.arm(side,time.monotonic())
            elif operation=='goal':
                if session.phase!='robot':raise ValueError('現在はグローブ取得フェーズです')
                values=body['values'];limits=session.specs(side)
                if set(values)!=set(limits) or any(not isinstance(v,(float,int)) or isinstance(v,bool) or not math.isfinite(v) or not limits[n][0]<=v<=limits[n][1] for n,v in values.items()):raise ValueError('目標角度が範囲外です')
                if session.motion.side!=side:raise ValueError('別の手が選ばれています')
                session.motion.set_target(values)
            elif operation=='robot':session.register_robot(side,pose,body['values'])
            elif operation=='next':session.next_phase()
            elif operation=='next_existing_open':session.next_with_existing_open()
            elif operation=='back':
                session.motion.stop();session.phase='robot';session.gloves={s:{} for s in sides}
            elif operation=='capture':session.capture(side,pose)
            elif operation=='pinch_capture':session.capture_pinch_only()
            elif operation=='preview_start':
                if session.preview_profile is None:raise ValueError('先にピンチ姿勢を取得してください')
                session.motion.stop();session.preview_following=True
            elif operation=='preview_stop':session.preview_following=False
            elif operation=='save':return session.save_pinch_only()
            else:raise ValueError('不明な操作です')
            return {}
        finally:busy=False
    @web.middleware
    async def auth(request, handler):
        if request.path.startswith('/assets/') or request.path.startswith('/mesh/'):return await handler(request)
        supplied=request.headers.get('Authorization','').removeprefix('Bearer ') or request.query.get('token','')
        if not secrets.compare_digest(supplied,token):raise web.HTTPForbidden(text='認証エラー。端末のURLで開いてください')
        if request.method=='POST' and request.headers.get('Authorization')!='Bearer '+token:raise web.HTTPForbidden()
        return await handler(request)
    async def control(request):
        try:
            body=await request.json()
            # ROS callbacks continue on their dedicated executor during captures.
            if body.get('action') in ('heartbeat','stop'):
                result=await asyncio.to_thread(action,body)
            else:
                async with action_lock:
                    result=await asyncio.to_thread(action,body)
            return web.json_response(result)
        except (ValueError,KeyError,TypeError) as error:return web.json_response(dict(error=str(error)),status=409)
    async def preview(request):
        try:return web.json_response(dict(targets=session.preview_targets()))
        except ValueError as error:return web.json_response(dict(targets={},error=str(error)))
    async def index(request):return web.FileResponse(Path(__file__).with_name('pinch_editor.html'))
    async def mesh(request):
        path=io.meshes.get(request.match_info['key'])
        if path is None:raise web.HTTPNotFound()
        return web.FileResponse(path)
    async def servo(app):
        try:
            while True:
                session.motion.tick(time.monotonic());await asyncio.sleep(1/30)
        finally:session.motion.stop('画面を終了しました')
    async def startup(app):app['servo']=asyncio.create_task(servo(app))
    async def cleanup(app):
        app['servo'].cancel()
        try:await app['servo']
        except asyncio.CancelledError:pass
        await asyncio.to_thread(io.close)
        rclpy.shutdown()
    app=web.Application(middlewares=[auth],client_max_size=65536)
    app.router.add_get('/',index);app.router.add_get('/state',state);app.router.add_get('/preview',preview);app.router.add_post('/action',control)
    app.router.add_get('/mesh/{key}',mesh);app.router.add_static('/assets/',asset,show_index=False)
    app.on_startup.append(startup);app.on_cleanup.append(cleanup)
    print(f'スライダー校正: http://127.0.0.1:{options.port}/?token={token}',flush=True)
    print('ロボットの掴む姿勢に、グローブのピンチ姿勢を1回だけ位置合わせ。倍率は維持し、3Dハンドで確認できます。',flush=True)
    web.run_app(app,host='127.0.0.1',port=options.port,print=None)


if __name__=='__main__':main()
