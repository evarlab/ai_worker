"""Smooth preview initialization; pure arrays, with no ROS or device access."""
import math
import numpy as np


def prepend_reference(times, positions, initial, reference, speed_limits,
                      minimum_duration=3., hold_duration=.5, hz=50.):
    times, positions, initial, reference, limits = [np.asarray(v,dtype=float) for v in
        (times,positions,initial,reference,speed_limits)]
    if (times.ndim != 1 or len(times)<2 or positions.ndim != 2
            or positions.shape[0] != len(times) or initial.shape != positions.shape[1:]
            or reference.shape != initial.shape or limits.shape != initial.shape
            or not all(np.isfinite(v).all() for v in (times,positions,initial,reference,limits))
            or times[0] != 0 or np.any(np.diff(times)<=0) or np.any(limits<=0)
            or not all(math.isfinite(v) for v in (minimum_duration,hold_duration,hz))
            or minimum_duration<=0 or hold_duration<=0 or hz<=0):
        raise ValueError('Invalid replay initialization trajectory')
    ts=[0.];qs=[initial.copy()]
    def move(target):
        start=qs[-1]
        duration=max(minimum_duration,float(np.max(1.875*np.abs(target-start)/limits)))
        start_time=ts[-1]
        for fraction in np.linspace(0.,1.,max(2,math.ceil(duration*hz)+1))[1:]:
            blend=fraction**3*(10.+fraction*(-15.+6.*fraction))
            ts.append(start_time+duration*fraction);qs.append(start+(target-start)*blend)
        return duration
    to_reference=move(reference)
    ts.append(ts[-1]+hold_duration);qs.append(reference.copy())
    to_first=move(positions[0])
    record_start=ts[-1]
    result_times=np.concatenate((ts,record_start+times[1:]))
    result_positions=np.vstack((qs,positions[1:]))
    return result_times,result_positions,dict(to_reference_s=to_reference,
        reference_hold_s=hold_duration,to_first_frame_s=to_first,
        record_start_s=record_start,prefix_frames=len(ts))
