# 1. Theory: from the paper to the TurtleBot3

This document derives, step by step, the control law that is implemented in
[`ros2_ws/src/ast_tracker/ast_tracker/controller.py`](../ros2_ws/src/ast_tracker/ast_tracker/controller.py).
It follows Matraji et al. (2018) [[1]](#references) and states clearly where the TurtleBot3 implementation
differs from the paper (section 9).

All symbols are collected in the [notation table](#notation) at the end.

---

## 1. Problem statement

A mobile robot has to follow a reference path $P_r(t)\in\mathbb R^2$ that depends explicitly on time,
while

* its dynamic parameters (inertia, friction, motor and velocity-loop parameters) are only known approximately,
* external disturbances act on it.

The paper asks for a controller that

1. keeps the tracking error small despite parametric uncertainty and disturbances (robustness of sliding-mode control),
2. does **not** require the knowledge of the uncertainty bounds (adaptive gains), and
3. produces a smooth command signal, i.e. little *chattering*, because chattering makes the motors vibrate.

## 2. Robot model

### 2.1 Kinematics with a look-ahead point

The TurtleBot3 Burger is a differential-drive robot. Let $q=[x\ y\ \theta]^\top$ be the pose of the centre of the
wheel axle and $\eta=[v\ \omega]^\top$ the linear and angular velocity. The unicycle kinematics are

$$
\dot x = v\cos\theta,\qquad \dot y = v\sin\theta,\qquad \dot\theta=\omega .
$$

If the axle centre itself were controlled, the two outputs $x,y$ could not be controlled independently: the
robot cannot move sideways (non-holonomic constraint). We therefore control a **look-ahead point** $P$ at distance
$d>0$ in front of the axle:

$$
P=\begin{bmatrix}x+d\cos\theta\\ y+d\sin\theta\end{bmatrix},\qquad
\dot P = \underbrace{\begin{bmatrix}\cos\theta & -d\sin\theta\\ \sin\theta & d\cos\theta\end{bmatrix}}_{B(\theta)}
\begin{bmatrix}v\\ \omega\end{bmatrix}.
\tag{1}
$$

This is exactly the paper's kinematic model, Eq. (1), where the paper's $d$ is the distance between the instantaneous
centre of rotation and the centre of gravity of its skid-steered robot. The matrix $B(\theta)$ has
$\det B = d$, so it is invertible if and only if $d\neq 0$. With $d=0$ the decoupling used below does not exist.
We use $d=0.12$ m. A larger $d$ conditions the inverse better but makes the robot swing wider in curves.

### 2.2 Velocity dynamics

The TurtleBot3 accepts velocity commands $u=[v_r\ \omega_r]^\top$ on `/cmd_vel`. Its wheel motor controllers act
as velocity loops, which we model as one first-order lag per channel:

$$
\dot v=\frac{-v+v_r}{\tau_v},\qquad \dot\omega=\frac{-\omega+\omega_r}{\tau_\omega}
\quad\Longleftrightarrow\quad
\dot\eta = f(\eta)+\operatorname{diag}\!\Big(\frac1{\tau_v},\frac1{\tau_\omega}\Big)u,\quad
f(\eta)=\begin{bmatrix}-v/\tau_v\\-\omega/\tau_\omega\end{bmatrix}.
\tag{2}
$$

The paper's Eq. (2) has six parameters $c_1,\dots,c_6$ for a Pioneer 3AT. Setting $c_1=\tau_v,\ c_2=\tau_\omega,\
c_4=c_6=1,\ c_3=c_5=0$ gives (2). The two time constants are measured by a step response
(`identify_tau`, the time to reach 63.2 % of the final value).

## 3. Sliding variables and their derivative

The control objective is $P\to P_r$. As in the paper (Eq. 12), define for each axis the sliding variable

$$
s=\lambda\,(P-P_r)+\dot P-\dot P_r\in\mathbb R^2,\qquad\lambda>0 .
\tag{3}
$$

With $e=P-P_r$ this reads $\dot e=-\lambda e+s$: if $s\to 0$, the error decays exponentially with rate $\lambda$.
The relative degree of $s$ with respect to $u$ is one, because $u$ appears in $\dot s$.

Differentiating $\dot P=B\eta$ once more gives $\ddot P=\dot B\eta+B\dot\eta$ with

$$
h(\theta,\eta)=\dot B\eta=\begin{bmatrix}-v\omega\sin\theta-d\omega^2\cos\theta\\ \ \ v\omega\cos\theta-d\omega^2\sin\theta\end{bmatrix}.
$$

Hence

$$
\dot s=\Phi+G\,u,\qquad
\Phi=\lambda(\dot P-\dot P_r)+h(\theta,\eta)+B f(\eta)-\ddot P_r,\qquad
G=B\,\operatorname{diag}\!\Big(\frac1{\tau_v},\frac1{\tau_\omega}\Big).
\tag{4}
$$

This is the paper's Eq. (13). The paper writes the result with $\nu_r$ acting on $s_1$ and $\omega_r$ on $s_2$
(its Eq. 14). Equation (13) of the paper, however, contains both inputs in both equations, so we keep the full
$2\times 2$ matrix $G$ and invert it exactly. This is the only structural change in the control design
([section 9](#9-differences-with-respect-to-the-paper)).

The reference derivatives $\dot P_r,\ddot P_r$ are known analytically for the circle and the figure-eight
([section 7](#7-reference-trajectories)); the paper uses a robust exact differentiator instead.

## 4. Feedback linearisation with nominal parameters

The parameters $\tau_v,\tau_\omega$ are not known exactly. Let $\Phi_0,G_0$ be $\Phi,G$ computed with the nominal
values $\tau_{v0},\tau_{\omega0}$, and choose

$$
u=G_0^{-1}\,(w-\Phi_0)=\operatorname{diag}(\tau_{v0},\tau_{\omega0})\,B^{-1}(\theta)\,(w-\Phi_0),\qquad
B^{-1}=\begin{bmatrix}\cos\theta&\sin\theta\\-\sin\theta/d&\cos\theta/d\end{bmatrix}.
\tag{5}
$$

$w\in\mathbb R^2$ is a new, *virtual* input that will be produced by the sliding-mode algorithm. Substituting (5) into (4):

$$
\dot s = w+\underbrace{(\Phi-\Phi_0)+(GG_0^{-1}-I)(w-\Phi_0)}_{\text{uncertainty}} .
\tag{6}
$$

The uncertainty enters through the same channel as $w$ (it is *matched*), which is why a sliding-mode controller
can reject it. If the model error is a common scaling $\tau_0=\kappa\tau$, then $GG_0^{-1}=\kappa I$ and (6) becomes
$\dot s=\kappa w+\psi$ with a bounded $\psi$. This has the structure $\dot s=\hat\phi+\hat\gamma w$ of the paper's
Eqs. (18)–(19). In the *paper scenario* the experiment deliberately sets $\kappa=1.2$ in period 2, i.e. $\pm20\,\%$ is
the uncertainty range stated in the paper (Section 2.2).

## 5. Super-Twisting (ST)

Each component of $w$ is produced by the super-twisting algorithm (paper Eq. 8 and 17):

$$
w_i=-\alpha_i\,\lvert s_i\rvert^{1/2}\operatorname{sign}(s_i)+z_i,\qquad
\dot z_i=-\beta_i\operatorname{sign}(s_i),\qquad i=1,2.
\tag{7}
$$

The discontinuous $\operatorname{sign}$ acts inside the *derivative* of $z$, so $w$ and therefore the command $u$ are
continuous functions of time. This is why second-order sliding modes (SOSMC) produce less chattering than a
first-order sliding mode with $u=-K\operatorname{sign}(s)$. For constant gains satisfying (paper Eq. 9)

$$
\beta>\frac{C}{K_m},\qquad
\alpha^2\ \ge\ \frac{4C K_M(\beta+C)}{K_m^3(\beta-C)},
$$

where $C,K_m,K_M$ are bounds on the perturbation terms in $\ddot s$, both $s$ and $\dot s$ reach zero in finite time
[[2]](#references). These bounds are generally unknown, so the gains must be over-estimated; high gains cause
chattering. In the experiments the ST gains are the paper's: $\alpha=0.8,\ \beta=0.1$.

## 6. Adaptive Super-Twisting (AST)

The adaptive version (Shtessel, Taleb, Plestan [[3]](#references), paper Eq. 10) replaces the constants by dynamic gains:

$$
\dot\alpha=\begin{cases}\vartheta\,\operatorname{sign}\big(\lvert s\rvert-\mu\big), & \alpha>\alpha_m,\\[2pt] \kappa, & \alpha\le\alpha_m,\end{cases}
\qquad \beta=\varepsilon\,\alpha .
\tag{8}
$$

*Interpretation.* While $\lvert s\rvert>\mu$ the gain **grows** at rate $\vartheta$ until the sliding variable is
pulled into the band $\lvert s\rvert\le\mu$. Inside the band the gain **decays** at rate $\vartheta$ until it reaches
the floor $\alpha_m$, after which it is allowed to rise again at rate $\kappa$ (so the gain never stays at zero).
The gain therefore settles at the value that is "just sufficient", and **no knowledge of the uncertainty bounds is required**.
This is the claimed benefit of the paper: the ST needs over-estimated gains, the AST finds them.

Tuning in the experiments (paper values): $\vartheta=0.25,\ \alpha_m=0.001,\ \mu=0.02,\ \kappa=0.1,\ \varepsilon=0.2$.
The paper does not report $\lambda$ and $\alpha(0)$; we use $\lambda=1$ and $\alpha(0)=0.5$.

### 6.1 What the adaptation band means for the accuracy

From (3), $\dot e=-\lambda e+s$. If $\lvert s_i\rvert\le\mu$ for each axis, then in steady state

$$
\lvert e_i\rvert\ \le\ \frac{\mu}{\lambda}=\frac{0.02}{1}=20\ \text{mm},\qquad
\lVert e\rVert\le\sqrt2\,\frac{\mu}{\lambda}\approx 28\ \text{mm}.
\tag{9}
$$

The AST **trades accuracy for gain**: once $s$ is inside the band the gain decays and the controller stops
correcting small errors. This prediction is confirmed in simulation: after the reference jump the AST run settles at an RMS error of
19.5 mm ([results](04_results.md)), while the ST, which has no such band, returns to 2 mm. Reducing $\mu$ shrinks the
residual error (9) but requires a measurement of $s$ that is less noisy than $\mu$ (see section 6.2).

### 6.2 Measurement noise and the band

The measured $s$ contains the measured velocity $\dot P=B\eta$. If the noise of the measured sliding variable
is larger than $\mu$, then $\lvert s\rvert>\mu$ most of the time, the adaptation keeps **increasing** the gain, and the
mechanism that reduces chattering never engages. In the real-robot logs $\lvert s\rvert>\mu$ for 50–69 % of the
samples, against 0–6 % in simulation ([real-robot analysis](05_real_robot_analysis.md)).

## 7. Reference trajectories

Both trajectories are generated in a local frame anchored to the robot's pose at the start of the run:
$e_f$ is the unit vector in the initial heading, $e_l$ the unit vector to its left, and $P_0$ the control point at $t=0$.

**Circle (the paper's trajectory).** Radius $R=1$ m, angular rate $\omega_0=0.15$ rad/s (speed $R\omega_0=0.15$ m/s,
period $T=2\pi/\omega_0=41.9$ s):

$$
P_r(t)=c+R\big[\cos(\omega_0t+\varphi_0)\,e_f+\sin(\omega_0t+\varphi_0)\,e_l\big],\quad
c=P_0+(R+g)\,e_f,\quad g=0.5\ \text{m},\ \varphi_0=\pi .
$$

The reference starts at the point of the circle nearest to the robot, so the robot starts **0.5 m outside** the circle,
facing it, and has to drive onto the track. (In the paper the robot starts inside the circle, 0.2 m from the centre.)

**Figure-eight (the supervisor's plan, implemented and unit-tested, not run on the robot).**

$$
P_r(t)=c+A\sin(\omega_0t)\,e_1+b\sin(2\omega_0t)\,e_2,\qquad A=0.8\ \text{m},\ b=0.4\ \text{m},
$$

with the long axis $e_1$ perpendicular to the start heading and the crossing point $0.2$ m ahead of the robot.

**Test schedule.** One run lasts three periods, $3T=125.7$ s:

| period | time | *paper scenario* | *nominal scenario* |
|---|---|---|---|
| 1 | 0 – 41.9 s | nominal | nominal |
| 2 | 41.9 – 83.8 s | the controller uses $\tau_0=1.2\,\tau$ (**+20 % model error** in the feedback linearisation) | nominal |
| 3 | 83.8 – 125.7 s | the reference centre is shifted by $(-0.2,-0.2)$ m (**sudden 0.28 m error**) | nominal |

![schedule](../media/figures/fig03_scenario_timeline.png)

## 8. Discrete-time implementation

The loop runs at 50 Hz ($\Delta t=20$ ms; the paper uses 10 ms). One step of
[`SlidingController.compute`](../ros2_ws/src/ast_tracker/ast_tracker/controller.py):

1. $P=(x+d\cos\theta,\ y+d\sin\theta)$, $\dot P=B\eta$ from the measured $v,\omega$, and $s$ from (3).
2. $\Phi_0$ from (4) with the nominal $\tau$ (period 2 of the paper scenario: $\tau_0=1.2\tau$).
3. Adaptive gains: $\alpha_i\leftarrow\max\big(\alpha_i+\Delta t\,[\vartheta\operatorname{sign}(\lvert s_i\rvert-\mu)\ \text{or}\ \kappa],\,0\big)$, $\beta_i=\varepsilon\alpha_i$ (ST: constants).
4. $z_i\leftarrow\operatorname{clip}\big(z_i-\Delta t\,\beta_i\operatorname{sign}(s_i),\,\pm z_{max}\big)$ with $z_{max}=3$ (anti-windup), $w_i=-\alpha_i\sqrt{\lvert s_i\rvert}\operatorname{sign}(s_i)+z_i$.
5. $u=\operatorname{diag}(\tau_{v0},\tau_{\omega0})B^{-1}(w-\Phi_0)$, saturated to $\lvert v_r\rvert\le 0.22$ m/s, $\lvert\omega_r\rvert\le 2$ rad/s.

Forward Euler is used for the gain and integrator updates. The sign function is the ideal one (no boundary layer).

## 9. Differences with respect to the paper

| | Matraji et al. (2018) | this repository |
|---|---|---|
| robot | Pioneer 3AT, four wheels, skid-steered | TurtleBot3 Burger, differential drive |
| controlled point | $d$ = distance ICR to centre of gravity | look-ahead point at $d=0.12$ m in front of the axle |
| velocity dynamics | six parameters $c_1\dots c_6$ | first-order lags, $\tau_v,\tau_\omega$ measured by step response |
| decoupling | scalar form, Eq. (14) | exact $2\times2$ inversion of $G$ |
| reference derivatives | robust exact differentiator (Levant) | analytic derivatives of the reference |
| circle | $x_r=\cos0.25t,\ y_r=\sin0.25t$ (0.25 m/s) | $R=1$ m at $0.15$ m/s (the Burger's limit is 0.22 m/s) |
| start | inside the circle | **0.5 m outside** the circle |
| loop rate | 10 ms | 20 ms |
| validation | encoders and overhead camera (VASS image processing) | wheel odometry; overhead phone video was recorded but not calibrated or processed |
| experiments | 3 periods: nominal, parametric error, centre jump | the same three periods (*paper scenario*) plus a *nominal scenario* |

## Notation

| symbol | meaning |
|---|---|
| $x,y,\theta$ | pose of the axle centre |
| $v,\omega$ | linear / angular velocity (measured, odometry) |
| $v_r,\omega_r$ | commanded velocities (`/cmd_vel`) |
| $d$ | look-ahead distance (0.12 m) |
| $P,\ P_r$ | control point and reference point |
| $e=P-P_r$ | tracking error |
| $s,\ \lambda$ | sliding variable and its slope ($\lambda=1$) |
| $\tau_v,\tau_\omega$ | time constants of the velocity loops |
| $\Phi,G$ | drift and input matrix of $\dot s$ |
| $w$ | virtual input from the (A)ST algorithm |
| $\alpha,\beta,z$ | super-twisting gains and integrator state |
| $\vartheta,\mu,\alpha_m,\kappa,\varepsilon$ | adaptation parameters of the AST |

## References

1. I. Matraji, A. Al-Durra, A. Haryono, K. Al-Wahedi, M. Abou-Khousa, *Trajectory tracking control of Skid-Steered Mobile Robot based on adaptive Second Order Sliding Mode Control*, Control Engineering Practice 72 (2018) 167–176. DOI: 10.1016/j.conengprac.2017.11.009. (The paper is not redistributed here.)
2. A. Levant, *Sliding order and sliding accuracy in sliding mode control*, International Journal of Control 58(6) (1993) 1247–1263.
3. Y. Shtessel, M. Taleb, F. Plestan, *A novel adaptive-gain supertwisting sliding mode controller: Methodology and application*, Automatica 48(5) (2012) 759–769.
