# Data

All files are the CSV logs written by the `ast_tracker` node, 50 Hz, one row per control step.
Columns are described in [`docs/02_implementation.md`](../docs/02_implementation.md#log-file-one-row-per-control-step-50-hz).
`x`, `y` are the **control point** (0.12 m ahead of the axle) in the odometry frame; line endings are LF.

## `gazebo/` (2026-10-23, simulation, real-time factor ≈ 0.72)

| file | scenario | controller |
|---|---|---|
| `circle_plain_st.csv` | nominal | ST |
| `circle_plain_ast.csv` | nominal | AST |
| `circle_paper_st.csv` | paper (+20 % model error, centre jump) | ST |
| `circle_paper_ast.csv` | paper | AST |

The four runs were recorded one after the other without resetting the world.

## `real/` (2026-11-18, real TurtleBot3 Burger)

The prefix `real_circle_` and the suffix `_HHMMSS` is the time of day at which the script was started
(the 5 s countdown and the time before pressing Enter come on top).

| file | scenario | controller | length | use |
|---|---|---|---|---|
| `real_circle_plain_st_full_093524.csv` | nominal | ST | 125.7 s | **reported** (nominal ST) |
| `real_circle_plain_ast_full_093926.csv` | nominal | AST | 125.7 s | **reported** (nominal AST); reference for the blower plot |
| `real_circle_paper_st_full_094231.csv` | paper | ST | 125.7 s | **reported** |
| `real_circle_paper_ast_full_094532.csv` | paper | AST | 125.7 s | **reported** |
| `real_circle_plain_ast_full_100539.csv` | nominal + leaf blower | AST | 125.7 s | **reported** (blower run, video `IMG_6450`) |
| `real_circle_plain_st_full_090453.csv` | nominal | ST | 125.7 s | repeat (variability only) |
| `real_circle_plain_st_full_090814.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_091416.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_092357.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_092725.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_093223.csv` | nominal | ST | 64 s | **incomplete** (stopped by hand), not used |
| `real_circle_plain_ast_dry_085711.csv` | nominal, dry run | AST | 114 s | first gentle test (0.08 rad/s, limit 0.15 m/s), stopped by hand, not used |
| `real_circle_plain_ast_dry_113315.csv` | nominal, dry run | AST | 216 s | gentle test, stopped by hand, not used |

*The reported ST nominal run (`093524`) is the last of the six complete ST nominal runs; the six together give the
run-to-run variability in [`docs/04_results.md`](../docs/04_results.md#43-how-repeatable-is-a-run).*

The logs were written by the version of the node **without** odometry glitch rejection
(see [`docs/02_implementation.md`](../docs/02_implementation.md#22-parameters-of-the-node)), so they contain the heading-wrap
glitches of the robot's odometry (about ±125 rad/s in `w` once per lap).
