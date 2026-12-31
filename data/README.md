# Test record

The [assembled demo](../docs/images/platform-demo.mp4) shows the platform and MATLAB together. There are no raw sensor logs or measured pose datasets in this snapshot. Bench observations and numerical checks answer different questions.

| Evidence | Observation | Remaining question |
| --- | --- | --- |
| Unloaded servo tests | Direction checks passed after correcting the channel signs. | What signed pulse slope and center does each servo require? |
| Assembled test | Plate moved with visible play and an offset at neutral. | How repeatable is the return to center? |
| Live demo | The bench recording shows the assembled plate moving alongside the MATLAB command display. | How large is the measured tracking error? |
| Independent V7 calculation | At zero saved offset, all six model links closed for 13 poses. Nominal quick-mode pulse commands spanned 1475–1525 µs. | How closely do measured plate poses follow these commands? |

The calculation used V7 defaults in double precision. It evaluated zero plus the positive and negative unit displacement of each coordinate in turn, with all other coordinates zero. The unit was 1 mm for translation and 1° for rotation. The maximum absolute error in the computed 110.5 mm link distance was below 0.000001 mm. This residual describes numerical consistency only.

For the next physical test, record the geometry revision, saved neutral, six pulse widths, direction of approach and independently measured pose. Repeat approaches from opposite directions to separate a fixed offset from backlash. Keep original measurements in `raw/` and derived results in `processed/`.
