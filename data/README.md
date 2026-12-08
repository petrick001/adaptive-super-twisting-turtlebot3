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
| `real_circle_plain_ast_full_100539.csv` | nominal + leaf blower | AST | 125.7 s | first blower run (AST only, 3 laps); its video was replaced by the one-lap runs below; still used for `fig14` |
| `real_circle_plain_st_full_090453.csv` | nominal | ST | 125.7 s | repeat (variability only) |
| `real_circle_plain_st_full_090814.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_091416.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_092357.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_092725.csv` | nominal | ST | 125.7 s | repeat |
| `real_circle_plain_st_full_093223.csv` | nominal | ST | 64 s | **incomplete** (stopped by hand), not used |
| `real_circle_plain_ast_dry_085711.csv` | nominal, dry run | AST | 114 s | first gentle test (0.08 rad/s, limit 0.15 m/s), stopped by hand, not used |
| `real_circle_plain_ast_dry_113315.csv` | nominal, dry run | AST | 216 s | gentle test, stopped by hand, not used |

## `real/` second session (2026-12-07): one-lap scenarios

The blower runs stop by themselves one lap after the robot has joined the circle (see `docs/02_implementation.md`). The jump and model
runs were recorded with the previous build of the node, which ran to its time limit (the jump AST run was stopped at 65.2 s), so their logs are
longer than one lap; the videos are cut at one lap. Footage: phone videos `IMG_1739`–`IMG_1754` (not in the repository).

| file | scenario | controller | length | use |
|---|---|---|---|---|
| `real_circle_jump_ast_full_142733.csv` | centre jump 0.28 m, 6 s | AST | 65.2 s | **reported** (video `IMG_1739`) |
| `real_circle_jump_st_full_143259.csv` | centre jump 0.28 m, 6 s | ST | 71.9 s | **reported** (video `IMG_1741`) |
| `real_circle_model_st_full_143546.csv` | model error (original injection) from 25 s | ST | 56.9 s | **reported** (video `IMG_1742`) |
| `real_circle_model_ast_full_143842.csv` | model error (original injection) from 25 s | AST | 56.9 s | **reported** (video `IMG_1743`) |
| `real_circle_blower_ast_full_161658.csv` | leaf blower (physical push) | AST | 53.9 s | **reported** (video `IMG_1752`) |
| `real_circle_blower_st_full_162531.csv` | leaf blower (physical push) | ST | 49.9 s | **reported** (video `IMG_1754`) |

*The reported ST nominal run (`093524`) is the last of the six complete ST nominal runs; the six together give the
run-to-run variability in [`docs/04_results.md`](../docs/04_results.md#43-how-repeatable-is-a-run).*

The logs were written by the version of the node **without** odometry glitch rejection
(see [`docs/02_implementation.md`](../docs/02_implementation.md#22-parameters-of-the-node)), so they contain the heading-wrap
glitches of the robot's odometry (about ±125 rad/s in `w` once per lap).
