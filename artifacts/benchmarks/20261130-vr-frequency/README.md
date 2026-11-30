# VR frequency measurements — 2026-11-30

No physical robot motion was used in these tests. The actual Cyclo executable
ran with the 67-joint Sharpa model, synthetic feedback and small sinusoidal goals
in localhost-only ROS domain 143. Every command topic was under
`/frequency_bench/`.

| Version | Requested rate | Measured output, per arm | Node CPU, one-core basis |
|---|---:|---:|---:|
| Original | 30 Hz | 9.62 Hz | 95.9% |
| Original | 60 Hz | 10.00 Hz | 99.1% |
| Original | 100 Hz | 9.75 Hz | 98.1% |
| Optimized | 30 Hz | 30.25 Hz | 34.1% |
| Optimized | 60 Hz | 62.50 Hz | 65.7% |
| Optimized | 100 Hz | 97.36–97.49 Hz | 96.6% |
| **Selected** | **50 Hz** | **50.00 Hz** | **52.0%** |

The selected 50 Hz run produced 300 frames per arm in six seconds. P95 interval
was 20.89 ms or less, maximum 22.70 ms, with no gaps longer than two periods.
The source C++ timer rounds its period to integer milliseconds, explaining the
62.5 Hz result at a requested 60 Hz. A 50 Hz setting has an exact 20 ms period
and more compute margin than 100 Hz.

The mathematical comparison used 24 solves at eight nearby configurations.
Both formulations solved all cases. At tight comparison tolerances, maximum
joint-velocity difference was 5.20e-6 rad/s; maximum constraint residual was below
1.84e-9. Production tolerances were not tightened. At ordinary production
tolerances, approximate solutions can differ more (observed maximum 0.0342 rad/s).

The input cadence regression used 600 frames with alternating 0.3 ms arrival
jitter. The old limiter retained 301; the corrected limiter retained 600 at each
tested input rate of 30/60/90 Hz. **90 Hz Quest input is a requested setting,
not an achieved headset rate.** After charging, the current path delivered
30.3 Hz in a 15-second read-only test.

Current settings: Quest stream/publication target 90 Hz, goal update 100 Hz,
IK 50 Hz, existing trajectory horizons and speed/stop limits retained.
The existing Cyclo three-second startup alignment delay and eight-second
slow-start ramp are unchanged.

## Follow-up: input monitor stall

The first native-XR input monitor queried all XRSession objects once per second.
This caused repeated approximately 0.51–0.55 second gaps in controller events,
exceeding the unchanged 0.3 second VR watchdog. It now discovers the XRSession
once and reuses it; another heap query happens only after the session is gone.
A regression test checks that a live session is not repeatedly scanned.

`vr-stream-after-guard-fix.json` records the 15-second verification: both pose
streams and session heartbeat ran at 30.3 Hz, maximum gap 40.1 ms, no gap above
0.3 seconds, and all native-controller validation samples were valid. This test
did not enable robot following.
