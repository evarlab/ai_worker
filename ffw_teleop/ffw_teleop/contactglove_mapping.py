"""ContactGlove ergonomics (degrees) to conservative Sharpa flexion targets."""
import math
import os

try:
    if os.environ.get('FFW_CONTACTGLOVE_PYTHON_ONLY') == '1':
        raise ImportError('Python reference requested')
    from . import _contactglove_core as _native_core
except ImportError:
    _native_core = None

MAPPING_BACKEND = 'C++' if _native_core is not None else 'Python'

# SDK V2 ErgonomicsIndex order; tilt is deliberately not treated as abduction.
FLEXION = (
    ('thumb_CMC_FE', 0, 0.6), ('thumb_MCP_FE', 1, 1.0), ('thumb_IP', 2, 1.0),
    ('index_MCP_FE', 4, 1.2), ('index_PIP', 5, 1.2), ('index_DIP', 6, 1.0),
    ('middle_MCP_FE', 8, 1.2), ('middle_PIP', 9, 1.2), ('middle_DIP', 10, 1.0),
    ('ring_MCP_FE', 12, 1.2), ('ring_PIP', 13, 1.2), ('ring_DIP', 14, 1.0),
    ('pinky_MCP_FE', 16, 1.2), ('pinky_PIP', 17, 1.2), ('pinky_DIP', 18, 1.0),
)

# Mechanical limits of the official Wave URDF, in FLEXION order. The third
# FLEXION entry above remains the conservative default, not the hardware limit.
URDF_FLEXION_LIMITS = (
    (-.1745, 1.9199), (-.5236, 1.3963), (0., 1.7453),
    (-.17453293, 1.5708), (0., 1.7453), (0., 1.3963),
    (-.17453293, 1.5708), (0., 1.7453), (0., 1.3963),
    (-.17453293, 1.5708), (0., 1.7453), (0., 1.3963),
    (-.17453293, 1.5708), (0., 1.7453), (0., 1.3963),
)

# SDK V2 calls these MCP tilt angles. CMC abduction and pinky CMC remain held.
ABDUCTION = (
    ('thumb_MCP_AA', 3, 0.3491), ('index_MCP_AA', 7, 0.3491),
    ('middle_MCP_AA', 11, 0.3491), ('ring_MCP_AA', 15, 0.3491),
    ('pinky_MCP_AA', 19, 0.3491),
)


def targets(values, gains, offsets, lower=None, upper=None, clamp=True):
    if len(values) != 20 or not all(math.isfinite(x) for x in values):
        raise ValueError('Expected 20 finite ergonomics angles in degrees')
    lower = [0.0] * len(FLEXION) if lower is None else lower
    upper = [x[2] for x in FLEXION] if upper is None else upper
    return [max(lo, min(hi, math.radians(values[index]) * gain + offset)) if clamp
            else math.radians(values[index]) * gain + offset
            for (_, index, _), gain, offset, lo, hi in
            zip(FLEXION, gains, offsets, lower, upper)]


def slew(current, target, max_step):
    return [a + max(-max_step, min(max_step, b - a)) for a, b in zip(current, target)]


def abduction_targets(values, gains, offsets, clamp=True):
    if len(values) != 20 or not all(math.isfinite(x) for x in values):
        raise ValueError('Expected 20 finite ergonomics angles in degrees')
    result = [math.radians(values[i]) * gain + offset
              for (_, i, _), gain, offset in zip(ABDUCTION, gains, offsets)]
    return [max(-limit, min(limit, value)) for value, (_, _, limit) in zip(result, ABDUCTION)] \
        if clamp else result


# Keep the reference implementation for installs without a compiler and for
# numerical equivalence checks. Native code never receives device handles.
_python_targets, _python_slew, _python_abduction_targets = targets, slew, abduction_targets
_flexion_indices = tuple(index for _, index, _ in FLEXION)
_flexion_lower = (0.0,) * len(FLEXION)
_flexion_upper = tuple(limit for _, _, limit in FLEXION)
_abduction_indices = tuple(index for _, index, _ in ABDUCTION)
_abduction_lower = tuple(-limit for _, _, limit in ABDUCTION)
_abduction_upper = tuple(limit for _, _, limit in ABDUCTION)


def targets(values, gains, offsets, lower=None, upper=None, clamp=True):
    if _native_core is None:
        return _python_targets(values, gains, offsets, lower, upper, clamp)
    return _native_core.map_angles(values, gains, offsets, _flexion_indices,
        _flexion_lower if lower is None else lower,
        _flexion_upper if upper is None else upper, clamp)


def abduction_targets(values, gains, offsets, clamp=True):
    if _native_core is None:
        return _python_abduction_targets(values, gains, offsets, clamp)
    return _native_core.map_angles(values, gains, offsets, _abduction_indices,
                                   _abduction_lower, _abduction_upper, clamp)


def slew(current, target, max_step):
    if _native_core is None:
        return _python_slew(current, target, max_step)
    return _native_core.slew(current, target, max_step)


def ergonomics_frame(msg):
    """Adapt the official ROS bridge message to the same fields as SDK V2."""
    from types import SimpleNamespace
    values = [msg.thumb.cmc, msg.thumb.mcp, msg.thumb.ip, msg.thumb.tilt]
    for finger in (msg.index, msg.middle, msg.ring, msg.little):
        values.extend((finger.mcp, finger.pip, finger.dip, finger.tilt))
    return SimpleNamespace(id=msg.id, is_left=msg.is_left,
                           timestamp_ms=msg.generated_at_ms,
                           tracking_state=msg.tracking_state, values=values)
