# V8.1-R1 — uploaded native trace comparison results

The user supplied v81_native_traces.json following the native extraction instructions. The uploaded bytes were read directly and compared with the retained limited-reader reference using the exact GitHub comparator (blob ca58ff3be9ef2b931be4e8970725af1daa45af99). Both inputs have SHA256 f1ab2b40d3e3738db15036d3f3b0082b8add473d16d730a5b1fb92108af7caff. This is exact file equality; independent native generation is assumed from the user's workflow, not independently attested by the comparison.

## Comparison
57/57 windows and 38062/38062 selected rows matched, including all reference fields and row multiplicities. Zero missing, extra or changed rows. Stock: 44 windows, 13072 carState, 2641 longitudinalPlan, 13060 can. V6: 13 windows, 3845 carState, 780 longitudinalPlan, 3896 can, 768 sendcan. These are selected rows, potentially overlapping windows, not unique physical events. Same-timestamp ordering is not independently validated by the comparator, although both input files are byte-identical.

## Recomputed experiments
Executed v80_release_trace.analyze on the uploaded traces using source blob 6607ce2f2f7cc1885ed9a73682b0efc593f84515. All shared result keys match the earlier R2 JSON exactly; earlier JSON has an extra decoder provenance field. 44/44 stock and 12/13 V6 windows accepted. V6 challenge MAE 0.4652176702 m/s²; median baseline MAE 0.4710138744; largest underprediction 1.5690106679. The planner-only predictor remains inadequate as a physical response model. Executed v80_feedback_audit.py (blob fe41eb920a7b565413e35b0efa5a5fb37b2cfa4e) on the upload; output matches R4 byte for byte. Raw proxy disagreement in 22/44 stock and 13/13 V6 windows. Positive plan with disagreement: 10 stock and 73 V6 samples. Agreement does not validate physical brake release.

Result SHA256: v81_r1_crosscheck.json dab2d173b00746bb35bfcc43e8707eb86f6682901674ae35ea0267be6fa5a673; v81_r1_forecast.json f75521c6b9e24e9838ba14c55621fca4032a5f7f16e8906150b7a5fa854162fd; v81_r1_feedback.json 19b581f510dd6e9a9a8076c5f843cb026f07119075f411d9a752b592cdbe3a0b.

## Remaining validation
Selected trace equality and reproducibility established; physical interpretation, independent signal calibration, representative closed-loop plant evaluation, holdout curve/stop-go coverage and safety enforcement are not established. Next offline task: evaluate descriptive response-model adequacy on independent routes without inferring control authority or tuning from the surge events. No runtime controller changes, firmware changes, HIL execution or road authorization.
