# Media

## `videos/` and `gifs/`: one video per run

Every video shows footage of the run (left), a **live trajectory** relative to the circle centre (top right; trail = robot, red dot = reference point),
the **live tracking error** on a log scale (bottom left) and the run information (bottom right). Playback speed ×12 (×10 for the blower run).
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
| `real_circle_nominal_AST_leafblower` | real TurtleBot3, AST, pushed by a leaf blower | 13.2 s | `data/real/real_circle_plain_ast_full_100539.csv` | two blower visits (orange bands); error peak 182 mm at about 86 s; back on the circle in about 5 s. |

Synchronisation of footage and logs: [`docs/03_experimental_protocol.md`](../docs/03_experimental_protocol.md#35-synchronising-footage-and-logs).
Videos are rendered by [`analysis/render_live_video.py`](../analysis/render_live_video.py) through [`analysis/make_videos.sh`](../analysis/make_videos.sh).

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
| `fig10` – `fig14` | six-panel comparison of each experiment (Gazebo nominal/paper, real nominal/paper, leaf blower) |
