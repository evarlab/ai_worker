#!/usr/bin/env python3
"""Pure finger-calculation benchmark; no ROS publishers or SDK connections."""
import json
import statistics
import time
from ffw_teleop import contactglove_mapping as mapping


def main():
    if mapping.MAPPING_BACKEND != 'C++':
        raise SystemExit('Build first: cd ffw_teleop && /usr/bin/python3 setup.py build_ext --inplace')
    values = [float(i*4-20) for i in range(20)]
    gains, offsets = [1.]*15, [.1]*15
    lower = [lo for lo,hi in mapping.URDF_FLEXION_LIMITS]
    upper = [hi for lo,hi in mapping.URDF_FLEXION_LIMITS]
    current = [.2]*20
    iterations = 20000
    results = {}
    for label, functions in [
        ('python', (mapping._python_targets,mapping._python_abduction_targets,mapping._python_slew)),
        ('cpp', (mapping.targets,mapping.abduction_targets,mapping.slew))]:
        flex, abduct, slew = functions
        timings = []
        for _ in range(5):
            started = time.perf_counter()
            for i in range(iterations):
                target = flex(values,gains,offsets,lower,upper)
                target += abduct(values,gains[:5],offsets[:5])
                slew(current,target,.75/60.)
            timings.append((time.perf_counter()-started)*1e6/iterations)
        results[label+'_us_per_hand'] = statistics.median(timings)
    results['speedup'] = results['python_us_per_hand']/results['cpp_us_per_hand']
    results['scope'] = 'one hand: angle mapping + clamp + slew; excludes transport and actuators'
    print(json.dumps(results,indent=2))


if __name__ == '__main__':main()
