# Media

## `videos/` and `gifs/`: one video per run

Every video shows footage of the run (left), a **live trajectory** relative to the circle centre (top right; trail = robot, red dot = reference point),
the **live tracking error** on a log scale (bottom left) and the run information (bottom right). Playback speed ×12 (×6 for the one-lap runs: centre jump, model error, leaf blower).
The GIFs are 800-px previews of the MP4 files (same names).

| file | what it shows | length | log | what to point out |
|---|---|---|---|---|
| `gazebo_circle_nominal_ST` | Gazebo, nominal scenario, Super-Twisting | 11.5 s | `data/gazebo/circle_plain_st.csv` | enters the circle from 0.5 m outside in 3.7 s; RMS 2.4 mm; command chatter 0.0043 |
| `gazebo_circle_nominal_AST` | Gazebo, nominal scenario, Adaptive ST | 11.5 s | `data/gazebo/circle_plain_ast.csv` | same entry; RMS 1.3 mm; chatter 27× smaller (0.00016); the gain decays to ≈ 0 |
| `gazebo_circle_paper_ST` | Gazebo, paper scenario, ST | 11.5 s | `data/gazebo/circle_paper_st.csv` | period 2 (+20 % model error) has no visible effect; after the centre jump (peak 287 mm) back to 2 mm in 3.6 s. The robot is hidden behind the terminal window for part of the run (noted on screen) |
| `gazebo_circle_paper_AST` | Gazebo, paper scenario, AST | 11.5 s | `data/gazebo/circle_paper_ast.csv` | same jump (285 mm) but settles at 19.5 mm RMS ≈ μ/λ = 20 mm: the price of the adaptation band; chatter 15× smaller than ST |
| `real_circle_nominal_ST` | real TurtleBot3, nominal, ST | 11.5 s | `data/real/real_circle_plain_st_full_093524.csv` | entry takes 12.5 s (3× slower than Gazebo); then 1–2 cm odometry error |
| `real_circle_nominal_AST` | real TurtleBot3, nominal, AST | 11.5 s | `data/real/real_circle_plain_ast_full_093926.csv` | similar accuracy; chatter 32 % lower than ST |
| `real_circle_paper_ST` | real TurtleBot3, paper scenario, ST | 11.5 s | `data/real/real_circle_paper_st_full_094231.csv` | jump peak 273 mm, recovered in 4.8 s |
| `real_circle_paper_AST` | real TurtleBot3, paper scenario, AST | 11.5 s | `data/real/real_circle_paper_ast_full_094532.csv` | jump peak 277 mm, recovered in 4.4 s; chatter equal to ST (0.0106 vs 0.0102) |
| `real_circle_jump_ST` | real TurtleBot3, ST, one lap, centre jump 0.28 m for 6 s | 9.1 s | `data/real/real_circle_jump_st_full_143259.csv` | peaks 274 mm at the jump and 266 mm at the return; below 30 mm again 4.3 s after the return |
| `real_circle_jump_AST` | real TurtleBot3, AST, one lap, centre jump 0.28 m for 6 s | 9.1 s | `data/real/real_circle_jump_ast_full_142733.csv` | peaks 278 mm / 271 mm; below 30 mm again 7.1 s after the return (the gain has to rise first) |
| `real_circle_model_ST` | real TurtleBot3, ST, one lap, model error (original injection) | 9.1 s | `data/real/real_circle_model_st_full_143546.csv` | from t = 25 s: peak 24 mm only, no visible effect |
| `real_circle_model_AST` | real TurtleBot3, AST, one lap, model error (original injection) | 9.2 s | `data/real/real_circle_model_ast_full_143842.csv` | from t = 25 s: peak 64 mm at 36 s, above 30 mm for 2.4 s |
| `real_circle_blower_ST` | real TurtleBot3, ST, one lap, pushed by a leaf blower | 8.1 s | `data/real/real_circle_blower_st_full_162531.csv` | blower at about 10–24 s and 28–30 s of run time; odometry error peaks at 267 mm (11.6 s), below 30 mm again after 26 s. The footage starts 7 s into the run. |
| `real_circle_blower_AST` | real TurtleBot3, AST, one lap, pushed by a leaf blower | 10.0 s | `data/real/real_circle_blower_ast_full_161658.csv` | blower at about 8–21 s and 26–29 s; peak 78 mm (14.5 s), below 30 mm again after 20 s. The two pushes differ: not a controlled comparison. |

Synchronisation of footage and logs: [`docs/03_experimental_protocol.md`](../docs/03_experimental_protocol.md#35-synchronising-footage-and-logs).
Videos are rendered by [`analysis/render_live_video.py`](../analysis/render_live_video.py) through [`analysis/make_videos.sh`](../analysis/make_videos.sh)
(the one-lap runs: [`analysis/make_videos_onelap.sh`](../analysis/make_videos_onelap.sh)).
The centre-jump and model-error runs were recorded with the previous build of the node: jump 0.28 m for 6 s, model error with the original
injection (which the controller largely cancels, see [`docs/02_implementation.md`](../docs/02_implementation.md#26-one-lap-scenarios-and-disturbances-december-2026)).

## `figures/`

| file | content |
|---|---|
| `fig01_block_diagram.png` | control architecture |
| `fig02_geometry.png` | start geometry, look-ahead point, reference jump |
| `fig03_scenario_timeline.png` | the three periods of a run |
| `fig04_trajectories_overlay.png` | ST and AST paths relative to the circle centre |
| `fig05_adaptation_sim_vs_real.png` | sliding variable vs. the band μ and the adaptive gain, simulation vs robot |
| `fig06_odometry_glitch.png` | heading-wrap glitch and velocity noise in the real odometry |
| `fig07_summary_bars.png` | RMS error and chatter, simulation vs robot |
| `fig10` – `fig14` | six-panel comparison of each experiment (Gazebo nominal/paper, real nominal/paper, the first AST-only leaf-blower run) |
