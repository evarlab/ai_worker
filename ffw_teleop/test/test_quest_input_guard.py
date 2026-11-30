import copy

import pytest

from ffw_teleop.quest_input_guard import invalid_reason


def tracked_controllers():
    return dict(visibility='visible', viewer=True, sources=[dict(side=side,
        profiles=['meta-quest-touch-pro', 'generic-trigger-squeeze-thumbstick'],
        hand=False, grip=True, tracked=True, emulated=False, gamepad=True)
        for side in ('left', 'right')])


def test_only_live_physical_controllers_are_valid():
    state = tracked_controllers()
    assert invalid_reason(state) == ''
    hand = copy.deepcopy(state)
    hand['sources'][1]['hand'] = True
    hand['sources'][1]['profiles'] = ['oculus-hand', 'generic-hand']
    assert 'hand tracking' in invalid_reason(hand)
    # Some browsers can expose a hand profile without the hand-joint feature.
    hand['sources'][1]['hand'] = False
    assert 'hand tracking' in invalid_reason(hand)


@pytest.mark.parametrize('key,value', [('tracked', False), ('emulated', True),
                                      ('grip', False), ('gamepad', False)])
def test_lost_or_emulated_controller_poses_never_validate(key, value):
    state = tracked_controllers()
    state['sources'][0][key] = value
    assert invalid_reason(state)


def test_both_sides_headset_visibility_and_unique_device_are_required():
    state = tracked_controllers()
    for visibility in ('missing', 'hidden', 'frame-timeout'):
        assert invalid_reason(dict(state, visibility=visibility))
    # A self-tracked Pro controller need not be in the headset's camera view.
    # Initial heading is checked separately by the arm bridge before arming.
    assert invalid_reason(dict(state, viewer=False)) == ''
    assert invalid_reason(dict(state, visibility='visible-blurred')) == ''
    assert invalid_reason(dict(state, sources=state['sources'][:1]))
    assert invalid_reason(dict(state, sources=state['sources']*2))
    assert invalid_reason(None)
