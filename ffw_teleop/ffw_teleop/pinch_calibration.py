"""Terminal two-pose thumb/index calibration. Never publishes robot commands."""
import copy
import json
import math
import os
from pathlib import Path
import statistics
import tempfile
import time

from .contactglove_mapping import FLEXION, ABDUCTION, URDF_FLEXION_LIMITS


def fit_joint(open_deg, pinch_deg, open_rad, pinch_rad, old_gain, pinch_priority=False):
    if not all(math.isfinite(x) for x in (open_deg, pinch_deg, open_rad, pinch_rad, old_gain)):
        raise ValueError('校正値は有限値にしてください')
    delta = math.radians(pinch_deg-open_deg)
    if abs(pinch_rad-open_rad) < 1e-9:
        return 0., open_rad
    insufficient=abs(delta)<math.radians(2)
    gain=None if insufficient else (pinch_rad-open_rad)/delta
    if insufficient or abs(gain)>5:
        if pinch_priority:
            if abs(old_gain)>5:raise ValueError('既存の倍率が5倍を超えています')
            # Near-constant inputs do not identify a reliable slope. Keep the
            # existing slope, align the grasp anchor, and report open error.
            return old_gain,pinch_rad-math.radians(pinch_deg)*old_gain
        if insufficient:raise ValueError('2姿勢のグローブ角度差が2度未満です。取り直すか目標角度を同じにしてください')
        raise ValueError('倍率が5倍を超えます。姿勢・目標角度を確認してください')
    return gain, open_rad-math.radians(open_deg)*gain


def joint_specs(p, side):
    if p.get('controlled_fingers', 'all') != 'all':
        raise ValueError('親指を含む controlled_fingers: all が必要です')
    specs = [(name, source, 'gains', 'offsets', i,
              p.get(side+'_lower', [0.]*15)[i],
              p.get(side+'_upper', [.35]*15)[i])
             for i, (name, source, _) in enumerate(FLEXION[:6])]
    if p.get('include_abduction', False):
        specs += [(name, source, 'abduction_gains', 'abduction_offsets', i, -limit, limit)
                  for i, (name, source, limit) in enumerate(ABDUCTION[:2])]
    return specs


def calibrate_profile(p, side, samples, goals, pinch_priority=False, report=None):
    result = copy.deepcopy(p)
    specs = joint_specs(p, side)
    for pose in ('open', 'pinch'):
        if len(samples[pose]) != 20 or not all(math.isfinite(x) for x in samples[pose]):
            raise ValueError('20個のグローブ角度が必要です')
        if len(goals[pose]) != len(specs):
            raise ValueError('目標角度の数が一致しません')
    for j, (name, source, gains, offsets, i, lo, hi) in enumerate(specs):
        hard_lo, hard_hi = URDF_FLEXION_LIMITS[i] if gains == 'gains' else (-ABDUCTION[i][2], ABDUCTION[i][2])
        if not math.isfinite(lo) or not math.isfinite(hi) or not hard_lo <= lo <= hi <= hard_hi:
            raise ValueError(name+': 設定の関節制限が不正です')
        a, b = goals['open'][j], goals['pinch'][j]
        if not all(math.isfinite(x) and lo <= x <= hi for x in (a,b)):
            raise ValueError(f'{name}: 目標角度が設定範囲外です ({lo:.4f}～{hi:.4f} rad)')
        gain_key, offset_key = side+'_'+gains, side+'_'+offsets
        count = 15 if gains == 'gains' else 5
        result.setdefault(gain_key, [1.]*count)
        result.setdefault(offset_key, [0.]*count)
        gain, offset = fit_joint(samples['open'][source], samples['pinch'][source], a, b,
                                 result[gain_key][i],pinch_priority=pinch_priority)
        open_error=math.radians(samples['open'][source])*gain+offset-a
        if report is not None and abs(open_error)>1e-6:
            report.append(dict(side=side,joint=name,method='既存倍率を維持しピンチを基準に補正',
                               glove_delta_deg=samples['pinch'][source]-samples['open'][source],
                               open_error_deg=math.degrees(open_error)))
        result[gain_key][i], result[offset_key][i] = gain, offset
    result.update(auto_enable=False, clamp_targets=True)
    if not 0 < result.get('max_speed', .5) <= .5:
        result['max_speed'] = .5
    return result


def calibrate_pinch(p, side, values, goal, limits):
    """One grasp anchor: preserve every gain, adjust thumb/index offsets only."""
    if len(values)!=20 or not all(math.isfinite(v) for v in values):
        raise ValueError('20個の有効なグローブ角度が必要です')
    result=copy.deepcopy(p)
    for name,source,gains,offsets,i,_,_ in joint_specs(p,side):
        key=side+'_'+name
        value=goal[key];lo,hi=limits[key]
        hardlo,hardhi=URDF_FLEXION_LIMITS[i] if gains=='gains' else (-ABDUCTION[i][2],ABDUCTION[i][2])
        if not math.isfinite(value) or not max(lo,hardlo)<=value<=min(hi,hardhi):
            raise ValueError('掴み姿勢が機械的な可動域外です: '+key)
        count=15 if gains=='gains' else 5
        gain=result.setdefault(side+'_'+gains,[1.]*count)[i]
        result.setdefault(side+'_'+offsets,[0.]*count)[i]=value-math.radians(values[source])*gain
        if gains=='gains':
            result.setdefault(side+'_lower',[0.]*15)[i]=min(result.get(side+'_lower',[0.]*15)[i],value)
            result.setdefault(side+'_upper',[.35]*15)[i]=max(result.get(side+'_upper',[.35]*15)[i],value)
    fixed=goal[side+'_thumb_CMC_AA']
    lo,hi=limits[side+'_thumb_CMC_AA']
    if not math.isfinite(fixed) or not max(lo,-.3491)<=fixed<=min(hi,.3491):
        raise ValueError('親指CMC横振りの基準が可動域外です')
    references=list(result.get(side+'_fixed_reference',[0.,0.]))
    references[0]=fixed
    # Previously held pinky CMC remains uncommanded. If it was already fixed,
    # preserve that pre-existing behavior and value instead.
    if not result.get(side+'_fixed_reference_enabled',False):result[side+'_fixed_thumb_only']=True
    result[side+'_fixed_reference_enabled']=True;result[side+'_fixed_reference']=references
    result.update(auto_enable=False,clamp_targets=True)
    if not 0<result.get('max_speed',.5)<=.5:result['max_speed']=.5
    return result


def save_profile(path, document):
    """Atomic replacement; retain original bytes for rollback."""
    import yaml
    path = Path(path).expanduser()
    backup = path.with_name(path.name+'.before-pinch-'+str(time.time_ns()))
    backup.write_bytes(path.read_bytes())
    backup.chmod(0o600)
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix='.pinch-')
    try:
        with os.fdopen(fd, 'w') as stream:
            yaml.safe_dump(document, stream, sort_keys=False, allow_unicode=True)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary): os.unlink(temporary)
    return backup


def collect_pose(status, side, glove_id, seconds=2.):
    samples, seen = [], set()
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        state = status()
        if state['enabled']:
            raise ValueError('追従が再開されました。校正を中止します')
        raw = state.get('raw', {}).get(side)
        if not raw or raw['age'] > .3 or raw['id'] != glove_id:
            raise ValueError(side+': 新鮮なグローブ入力がありません／機器IDが変わりました')
        stamp = raw['timestamp_ms']
        if stamp not in seen:
            values = raw['values']
            if len(values) != 20 or not all(math.isfinite(v) for v in values):
                raise ValueError('グローブ入力が不正です')
            seen.add(stamp)
            samples.append(values)
        time.sleep(.03)
    if len(samples) < 20:
        raise ValueError('新規フレームが20個未満です。通信を確認してください')
    if any(statistics.pstdev(row[i] for row in samples) > 3. for i in (0,1,2,3,4,5,6,7)):
        raise ValueError('姿勢が安定していません。手を止めて取り直してください')
    return [statistics.mean(row[i] for row in samples) for i in range(20)]


def main(args=None):
    import argparse
    import yaml
    import rclpy
    from std_srvs.srv import Trigger, SetBool
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', default='~/.config/ai_worker/contactglove_sharpa.yaml')
    parser.add_argument('--side', choices=('left','right','both'), default='both')
    options = parser.parse_args(args)
    path = Path(options.profile).expanduser()
    original = path.read_bytes()
    document = yaml.safe_load(original)
    p = document['contactglove_sharpa']['ros__parameters']
    sides = ('left','right') if options.side == 'both' else (options.side,)
    rclpy.init()
    node = rclpy.create_node('calibrate_contactglove_pinch')
    def call(service, kind, request):
        client = node.create_client(kind, '/contactglove_sharpa/'+service)
        try:
            if not client.wait_for_service(timeout_sec=3.):
                raise ValueError(service+': サービスがありません。グローブ受信を起動してください')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
            if not future.done() or future.result() is None:
                raise ValueError(service+': 応答がありません')
            return future.result()
        finally:
            node.destroy_client(client)
    def status():
        return json.loads(call('status', Trigger, Trigger.Request()).message)
    try:
        print('腕の追従を停止してから使用してください。このツールは指の追従を停止し、ロボットを動かしません。')
        input('停止できたら Enter: ')
        disabled = call('enable', SetBool, SetBool.Request(data=False))
        if not disabled.success: raise ValueError(disabled.message)
        state = status()
        active = state['mapping_parameters']
        # Calibration must use the same envelope and mapping as the running node.
        for key, value in active.items():
            if (key.startswith(tuple(s+'_' for s in sides)) or key in ('include_abduction','controlled_fingers')) and p.get(key, value) != value:
                raise ValueError('起動中の設定とファイルが一致しません: '+key)
        for side in sides:
            if side not in state.get('raw', {}): raise ValueError(side+': 入力がありません')
            glove_id = state['raw'][side]['id']
            if not glove_id: raise ValueError('グローブIDが空です')
            expected = p.get(side+'_glove_id', '')
            if expected and expected != glove_id: raise ValueError('グローブIDが一致しません')
            specs = joint_specs(active, side)
            poses, goals = {}, {}
            for pose, label in (('open','手を開いた姿勢'),('pinch','親指と人差し指を軽く触れ合わせた姿勢')):
                input(f'{side}: {label}で静止し Enter（2秒取得）: ')
                poses[pose] = collect_pose(status, side, glove_id)
                print('ロボット側の目標角度を度数法で入力。Enterは現在の変換値。ここでは実機は動きません。')
                goals[pose] = []
                for name, source, gains, offsets, i, lo, hi in specs:
                    default = max(lo,min(hi, math.radians(poses[pose][source])*active[side+'_'+gains][i]+active[side+'_'+offsets][i]))
                    while True:
                        text = input(f'  {name} [{math.degrees(default):.2f}°] ({math.degrees(lo):.2f}～{math.degrees(hi):.2f}°): ')
                        try:
                            value = math.radians(float(text)) if text.strip() else default
                            if not math.isfinite(value) or not lo <= value <= hi: raise ValueError()
                            goals[pose].append(value)
                            break
                        except ValueError:
                            print('表示範囲内の数値を入力してください。')
            if all(abs(a-b) < 1e-9 for a,b in zip(goals['open'],goals['pinch'])):
                raise ValueError('全関節の目標が同じです。開いた姿勢とピンチ姿勢の目標を分けてください')
            print(side+': 登録する目標（度） 開いた姿勢 → ピンチ姿勢')
            for spec, a, b in zip(specs, goals['open'], goals['pinch']):
                print(f'  {spec[0]}: {math.degrees(a):.2f} → {math.degrees(b):.2f}')
            p = calibrate_profile({**active, **p}, side, poses, goals)
            p[side+'_glove_id'] = glove_id
            print(side+': 2姿勢を計算しました。中指・薬指・小指の変換は維持します。')
        print('保存しても追従は再開しません。目標角度の接触・干渉は実機未確認です。')
        if input('目標姿勢を確認し、保存する場合は save: ').strip() != 'save':
            print('保存しませんでした。指の追従は停止中です。'); return 0
        if status()['enabled']: raise ValueError('追従中のため保存を中止します')
        if path.read_bytes() != original: raise ValueError('設定ファイルが他で変更されました。保存を中止します')
        document['contactglove_sharpa']['ros__parameters'] = p
        backup = save_profile(path, document)
        print(f'保存: {path}\n元の設定: {backup}\n次回グローブ変換ノードの再起動時に適用します。まず指だけで低速確認してください。')
        return 0
    except (ValueError, KeyError) as error:
        print('校正中止: '+str(error)); return 1
    except (KeyboardInterrupt, EOFError):
        print('\n校正を中止しました。追従は再開しません。'); return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
