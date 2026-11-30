import asyncio
import io
import json
import time
from types import SimpleNamespace

import numpy as np

from ffw_teleop import quest_browser
from ffw_teleop.sharpa_vuer_publisher import WorldReferenceMixin
import pytest
from scipy.spatial.transform import Rotation


@pytest.mark.parametrize('axis', ['x', 'y', 'z'])
def test_float32_rotations_through_180_degrees_never_reset_to_identity(axis):
    p = WorldReferenceMixin()
    previous = None
    for angle in (179.7, 179.99, 180., 180.01, 180.3):
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_euler(axis, angle, degrees=True).as_matrix().astype(np.float32)
        matrix[:3, 3] = [.2, -.3, 1.2]
        xyz, quaternion = p.matrix_to_pose(matrix)
        rotation = Rotation.from_quat(quaternion)
        assert np.allclose(xyz, [.2, -.3, 1.2])
        assert np.degrees((rotation*Rotation.from_euler(axis, angle, degrees=True).inv()).magnitude()) < .00001
        if previous is not None:
            assert np.degrees((rotation*previous.inv()).magnitude()) < .31
        previous = rotation


def test_nonfinite_pose_is_rejected_instead_of_fabricating_identity():
    p = WorldReferenceMixin()
    matrix = np.eye(4)
    matrix[1, 2] = np.nan
    with pytest.raises(ValueError, match='finite'):
        p.matrix_to_pose(matrix)


def test_recorded_right_wrist_stop_was_a_conversion_flip_not_a_real_pose_jump():
    from pathlib import Path
    matrices = json.loads((Path(__file__).parent/'fixtures/quest_right_rotation_pi.json').read_text())
    assert 1+np.trace(matrices[1]) < 0  # rounded data which triggered the old identity fallback
    rotations = []
    p = WorldReferenceMixin()
    for orientation in matrices:
        matrix = np.eye(4)
        matrix[:3, :3] = orientation
        _, quaternion = p.matrix_to_pose(matrix)
        rotations.append(Rotation.from_quat(quaternion))
    assert all(np.degrees((b*a.inv()).magnitude()) < 1.
               for a, b in zip(rotations, rotations[1:]))


@pytest.mark.parametrize('hz', [30., 60., 90.])
def test_pose_cadence_does_not_halve_rate_due_to_submillisecond_arrival_jitter(hz):
    p = WorldReferenceMixin()
    p.pose_min_period = 1/hz
    count = sum(p._should_publish_pose_pair('left', 'right', 1000+i/hz+(.0003 if i%2 else 0.))
                for i in range(600))
    assert count >= 598  # 600 input frames should retain essentially the same rate


def test_pose_cadence_caps_faster_input_and_does_not_burst_after_a_pause():
    p = WorldReferenceMixin()
    p.pose_min_period = 1/30
    count = sum(p._should_publish_pose_pair('left', 'right', i/300) for i in range(300))
    assert 29 <= count <= 31
    assert p._should_publish_pose_pair('left', 'right', 5.)
    assert not p._should_publish_pose_pair('left', 'right', 5.)
    assert p._should_publish_pose_pair('elbow_l', 'elbow_r', 5.)


def test_browser_reuses_one_teleop_tab_and_preserves_other_pages(monkeypatch):
    pages = [dict(type='page', id='one', url=quest_browser.URL),
             dict(type='page', id='two', url='https://localhost:8012/'),
             dict(type='page', id='collector', url='https://localhost:8444/'),
             dict(type='page', id='unrelated', url='https://example.org/')]
    called = []
    def request(url, **kwargs):
        called.append(url)
        return io.BytesIO(b'OK')
    monkeypatch.setattr(quest_browser, 'urlopen', request)
    assert quest_browser.single_page('http://debug', pages)['id'] == 'one'
    assert called == ['http://debug/json/close/two', 'http://debug/json/activate/one']


def test_browser_creates_only_one_page_when_none_exist(monkeypatch):
    called = []
    def request(url, **kwargs):
        address = url.full_url if hasattr(url, 'full_url') else url
        called.append(address)
        return io.BytesIO(json.dumps({'id': 'new'}).encode())
    monkeypatch.setattr(quest_browser, 'urlopen', request)
    assert quest_browser.single_page('http://debug', [])['id'] == 'new'
    assert len(called) == 2 and '/json/new?' in called[0]


def test_input_never_reuses_a_missing_side_or_mixes_connections():
    from std_msgs.msg import String
    class Upstream:
        async def on_controller_move(self, event, session):
            self.accepted.append((session.CURRENT_WS_ID, event.value))
    class Publisher(WorldReferenceMixin, Upstream):
        pass
    p = Publisher()
    p.input_owner = None
    p.input_owner_seen = -float('inf')
    p.input_generation = 'process-one'
    p.accepted = []
    tokens = []
    p.session_pub = SimpleNamespace(publish=lambda msg: tokens.append(msg.data))
    p.recording = SimpleNamespace(record=lambda *a, **kw: None)
    p.get_logger = lambda: SimpleNamespace(info=lambda *a: None)
    matrix = np.eye(4).reshape(-1, order='F').tolist()
    valid = SimpleNamespace(value={'left': matrix, 'right': matrix})
    one, two = SimpleNamespace(CURRENT_WS_ID='one'), SimpleNamespace(CURRENT_WS_ID='two')
    asyncio.run(p.on_controller_move(valid, one))
    assert tokens == ['process-one:one'] and len(p.accepted) == 1
    asyncio.run(p.on_controller_move(valid, two))
    assert len(tokens) == 1 and len(p.accepted) == 1
    asyncio.run(p.on_controller_move(SimpleNamespace(value={'left': matrix}), one))
    assert tokens[-1] == '' and len(p.accepted) == 1
    assert not p.pending_controller_pose_frame
    p.input_owner_seen = time.monotonic()-1
    asyncio.run(p.on_controller_move(valid, two))
    assert tokens[-1] == 'process-one:two'
    assert p.accepted[-1][0] == 'two'
    bad = matrix.copy(); bad[0] = float('nan')
    assert not p.valid_controller_pair({'left': bad, 'right': matrix})
    reflected = np.eye(4); reflected[0, 0] = -1
    assert not p.valid_controller_pair({'left': matrix, 'right': reflected.reshape(-1).tolist()})
