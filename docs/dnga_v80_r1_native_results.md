# V8.0-R1 native results and brake-release regression references

The user ran native stock context and historical V6 audits on the OnePlus 3T. Active source checkout remained V7.2-R3 bfbe2bc. Both supplied JSON files were read and aggregated independently.

- Stock report SHA256: 4038f398ac77a509f4d5153b1d322f52d683965c5fbc4cd99c51c01f3ec12483
- Historical V6 report SHA256: 8c0216394a120be5608f4e1d3d3a6d5273e48b44cdc98d6c9777e28734249b17

## Stock context
22795 planner records, 22784 matched. Positive planner acceleration concurrent with active brake feedback proxy: 274 samples, 16 sampled episodes, 14 episodes without recorded pedal input, median observed span 0.80544414 s, maximum 1.622952395 s. Hybrid proxy only 105, friction only 16, both 153. These are sampled overlaps, not conflicting physical actuator commands.
Negative planner acceleration without corroborated lead proxy: 2652 samples, 368 episodes, 167 single-sample episodes, 2597 cruise-source, 2347 clear brake proxy, maximum observed span 13.792047598 s. Negative planner acceleration alone is not proof of unnecessary braking.
 
## Native historical V6 release references
Seven segments, 41486 carState records, 18 release edges, 13 complete continuous no-pedal windows. Native median peak acceleration 0.1771697402 m/s², maximum 1.8973273039 m/s², maximum peak RPM 3835. Three V6 windows exceed the previously native-verified stock maximum 0.9052314758 m/s² (44 complete no-pedal windows).
 
| Segment | Release monotonic ns | Peak acceleration m/s² | Peak RPM |
|---|---:|---:|---:|
| 27 | 1728972380484 | 1.8973273038864136 | 3835 |
| 29 | 1815533133212 | 1.0220433473587036 | 2943 |
| 33 | 2059988075723 | 0.9539411664009094 | 2524 |

These are native-confirmed observation references, not acceptance thresholds, calibrated feedback, or proof of cause. Recorded host sendcan transitions are not ECU acknowledgments. Different route conditions and selection of a revving archive limit comparative inference.

## Next step
Use the above three windows and ordinary release windows as offline regression references. Before proposing a vehicle dynamics model, extract synchronized traces of planned and measured acceleration, speed, engine RPM, pedal evidence, brake feedback and historical command observations around the releases. Compare timing with stock reference windows. The supplied JSON summarizes windows and does not contain full synchronized traces. No live controller, safety firmware, or HIL change was made. Physical HIL and independent safety verification remain outstanding.
