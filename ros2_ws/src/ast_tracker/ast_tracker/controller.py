"""Pure-python core (no ROS): trajectories + (adaptive) super-twisting SOSMC.
Based on Matraji et al., Control Eng. Practice 72 (2018) 167-176, adapted to a
differential-drive TurtleBot3 (look-ahead control point, first-order velocity lag)."""
import math


def sign(x):
    return (x > 0) - (x < 0)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Trajectory:
    """kind='circle'  : paper trajectory x=cx+R cos(wt+phi), y=cy+R sin(wt+phi).
                        Robot starts OUTSIDE the circle, `gap` metres in front of it.
       kind='eight'   : professor's figure-eight (Gerono lemniscate).
                        Robot starts `offset` metres before the crossing point.
    Everything is anchored to the robot's initial pose (px0, py0, th0)."""

    def __init__(self, kind, px0, py0, th0, R=1.0, A=0.8, b=0.4, w=0.15,
                 gap=0.5, offset=0.2, jump=(-0.2, -0.2)):
        self.kind, self.R, self.A, self.b, self.w, self.jump = kind, R, A, b, w, jump
        f = (math.cos(th0), math.sin(th0))        # forward
        l = (-math.sin(th0), math.cos(th0))       # left
        if kind == 'circle':
            self.e1, self.e2 = f, l
            self.cx, self.cy = px0 + (R + gap) * f[0], py0 + (R + gap) * f[1]
            self.phase = math.pi                   # start at the point nearest the robot
        elif kind == 'eight':
            r = (-l[0], -l[1])                     # right
            self.e1, self.e2 = r, f                # long axis = lateral, short axis = forward
            self.cx, self.cy = px0 + offset * f[0], py0 + offset * f[1]
            self.phase = 0.0
        else:
            raise ValueError('kind must be circle or eight')

    @property
    def period(self):
        return 2 * math.pi / self.w

    def at(self, t, jumped=False):
        w = self.w
        if self.kind == 'circle':
            a = w * t + self.phase
            R = self.R
            X, Y = R * math.cos(a), R * math.sin(a)
            Xd, Yd = -R * w * math.sin(a), R * w * math.cos(a)
            Xdd, Ydd = -R * w * w * math.cos(a), -R * w * w * math.sin(a)
        else:
            A, b = self.A, self.b
            X, Y = A * math.sin(w * t), b * math.sin(2 * w * t)
            Xd, Yd = A * w * math.cos(w * t), 2 * b * w * math.cos(2 * w * t)
            Xdd, Ydd = -A * w * w * math.sin(w * t), -4 * b * w * w * math.sin(2 * w * t)
        (e1x, e1y), (e2x, e2y) = self.e1, self.e2
        xr = self.cx + X * e1x + Y * e2x
        yr = self.cy + X * e1y + Y * e2y
        if jumped:
            xr += self.jump[0]
            yr += self.jump[1]
        return (xr, yr,
                Xd * e1x + Yd * e2x, Xd * e1y + Yd * e2y,
                Xdd * e1x + Ydd * e2x, Xdd * e1y + Ydd * e2y)


class SlidingController:
    def __init__(self, mode='ast', d=0.12, lam=1.0, tau_v=0.15, tau_w=0.15,
                 st_alpha=0.8, st_beta=0.1,
                 alpha0=0.5, vartheta=0.25, alpha_min=0.001, mu=0.02, kappa=0.1, eps=0.2,
                 z_max=3.0, v_max=0.22, w_max=2.0):
        self.__dict__.update(locals())
        del self.__dict__['self']
        self.reset()

    def reset(self):
        self.alpha = [self.alpha0, self.alpha0]
        self.z = [0.0, 0.0]

    def control_point(self, x, y, th):
        return x + self.d * math.cos(th), y + self.d * math.sin(th)

    def _super_twisting(self, s, dt):
        out = []
        for i in range(2):
            if self.mode == 'st':
                a, b = self.st_alpha, self.st_beta
                self.alpha[i] = a
            else:  # adaptive gains, paper Eq. (10): beta = eps * alpha
                if self.alpha[i] > self.alpha_min:
                    da = self.vartheta * sign(abs(s[i]) - self.mu)
                else:
                    da = self.kappa
                self.alpha[i] = max(self.alpha[i] + da * dt, 0.0)
                a = self.alpha[i]
                b = self.eps * a
            self.z[i] = clamp(self.z[i] - b * sign(s[i]) * dt, -self.z_max, self.z_max)
            out.append(-a * math.sqrt(abs(s[i])) * sign(s[i]) + self.z[i])
        return out

    def compute(self, x, y, th, v, w, ref, dt, tau_scale=1.0, drift_scale=1.0):
        # tau_scale  : scales the model time constants in BOTH the drift term and the input gain
        #              (the loop then only sees a gain change on w: invisible, kept for the old runs)
        # drift_scale: scales the time constants only in the drift term Phi0 (a real model mismatch)
        d, lam = self.d, self.lam
        c, sn = math.cos(th), math.sin(th)
        px, py = x + d * c, y + d * sn
        pdx, pdy = v * c - d * w * sn, v * sn + d * w * c
        xr, yr, xrd, yrd, xrdd, yrdd = ref
        s = [lam * (px - xr) + pdx - xrd, lam * (py - yr) + pdy - yrd]   # Eq. (12)

        tv, tw = self.tau_v * tau_scale, self.tau_w * tau_scale          # nominal model used in FBL
        fv, fw = -v / (tv * drift_scale), -w / (tw * drift_scale)
        ax = c * fv - d * sn * fw - v * w * sn - d * w * w * c
        ay = sn * fv + d * c * fw + v * w * c - d * w * w * sn
        Phi = [lam * (pdx - xrd) + ax - xrdd, lam * (pdy - yrd) + ay - yrdd]

        wo = self._super_twisting(s, dt)
        r1, r2 = wo[0] - Phi[0], wo[1] - Phi[1]
        v_cmd = tv * (c * r1 + sn * r2)                 # u = diag(tau) B^-1 (w - Phi)
        w_cmd = tw * ((-sn * r1 + c * r2) / d)
        v_cmd = clamp(v_cmd, -self.v_max, self.v_max)
        w_cmd = clamp(w_cmd, -self.w_max, self.w_max)
        return v_cmd, w_cmd, s, list(self.alpha), (px, py)
