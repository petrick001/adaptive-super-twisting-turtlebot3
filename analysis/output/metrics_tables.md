### Gazebo simulation

| run | RMS p1 [mm] | RMS p2 [mm] | RMS p3 [mm] | entry time [s] | jump peak [mm] | recovery [s] | chatter [m/s] |
|---|---|---|---|---|---|---|---|
| nominal ST | 2.4 | 2.5 | 2.3 | 3.7 | n/a | n/a | 0.0043 |
| nominal AST | 1.3 | 1.2 | 1.1 | 3.6 | n/a | n/a | 0.0002 |
| paper ST | 2.3 | 2.9 | 2.0 | 3.6 | 287 | 3.6 | 0.0038 |
| paper AST | 1.8 | 1.2 | 19.5 | 3.6 | 285 | n/a | 0.0003 |

| run | frac &#124;s&#124; > mu | mean alpha_1 | std v_cmd [m/s] | max error after 15 s [mm] | odometry glitches |
|---|---|---|---|---|---|
| nominal ST | 0.00 | 0.80 | 0.004 | 5 | 0 |
| nominal AST | 0.00 | 0.00 | 0.000 | 3 | 0 |
| paper ST | 0.02 | 0.80 | 0.011 | 287 | 0 |
| paper AST | 0.06 | 0.01 | 0.011 | 285 | 0 |

### Real TurtleBot3

| run | RMS p1 [mm] | RMS p2 [mm] | RMS p3 [mm] | entry time [s] | jump peak [mm] | recovery [s] | chatter [m/s] |
|---|---|---|---|---|---|---|---|
| nominal ST | 38.5 | 13.3 | 12.2 | 12.5 | n/a | n/a | 0.0133 |
| nominal AST | 30.5 | 12.9 | 11.5 | 13.2 | n/a | n/a | 0.0091 |
| paper ST | 74.0 | 16.2 | 18.5 | 14.5 | 273 | 4.8 | 0.0102 |
| paper AST | 28.2 | 17.3 | 20.2 | 12.7 | 277 | 4.4 | 0.0106 |
| nominal AST + leaf blower | 34.6 | 12.3 | 19.3 | 19.6 | n/a | n/a | 0.0097 |

| run | frac &#124;s&#124; > mu | mean alpha_1 | std v_cmd [m/s] | max error after 15 s [mm] | odometry glitches |
|---|---|---|---|---|---|
| nominal ST | 0.55 | 0.80 | 0.022 | 49 | 3 |
| nominal AST | 0.69 | 1.36 | 0.021 | 70 | 3 |
| paper ST | 0.50 | 0.80 | 0.019 | 273 | 3 |
| paper AST | 0.67 | 0.97 | 0.024 | 277 | 3 |
| nominal AST + leaf blower | 0.65 | 2.41 | 0.025 | 182 | 3 |

### Repeatability: 6 complete nominal ST runs on the real robot

| run | RMS p1 [mm] | RMS p2 [mm] | RMS p3 [mm] | entry time [s] | jump peak [mm] | recovery [s] | chatter [m/s] |
|---|---|---|---|---|---|---|---|
| 090453 | 41.2 | 14.6 | 14.9 | 18.1 | n/a | n/a | 0.0131 |
| 090814 | 36.6 | 12.2 | 13.1 | 11.5 | n/a | n/a | 0.0134 |
| 091416 | 33.2 | 13.1 | 11.9 | 11.2 | n/a | n/a | 0.0135 |
| 092357 | 37.8 | 15.5 | 15.7 | 12.0 | n/a | n/a | 0.0122 |
| 092725 | 35.5 | 16.3 | 16.4 | 11.8 | n/a | n/a | 0.0125 |
| 093524 | 38.5 | 13.3 | 12.2 | 12.5 | n/a | n/a | 0.0133 |

mean +/- std over these runs: RMS p1 37.14 +/- 2.7, RMS p2 14.15 +/- 1.6, RMS p3 14.03 +/- 1.9, entry time 12.85 +/- 2.6, chatter 0.01302 +/- 0.00054
