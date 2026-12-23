"""Zing/Ming balancing task in plain PyTorch: motor limits, observation frame, reward, payload. No simulator here, so
rl/test_mdp.py can check it anywhere, and PPO (env.py) and SuperMimic (train.py) optimise the same reward.

Conventions: body frame x forward, y left, z up, at the hip axis. g = gravity direction in the body frame (0,0,-1 upright).
"""

import math
import torch

DT = 0.01  # policy period, s (100 Hz)
SUBSTEPS = 2  # physics steps per policy step (200 Hz)
LEG, WHEEL_R, HALF_TRACK = 0.370, 0.0503, 0.1975
STALL, W_FREE = (
    2.0,
    200 * 22.2 / 18 * 2 * math.pi / 60,
)  # DDSM115: 2.0 Nm locked rotor, 200 rpm no-load at 18 V; 6 cells give 22.2 V
ARM_SPEED = 1.2  # rad/s slew of the arm target (the two STS3250 manage 3.9 unloaded)
PAD = (0.320, 0.0, 0.0)  # box centre in the yoke frame
MAX_TILT = math.radians(50)  # arms forward with 1 kg already needs about 20 deg of lean

# One observation frame: only what the real robot measures or already knows.
# gyro 3 | gravity 3 | command: speed, yaw rate, arm goal 3 | arm target now 1 | arm angle 1 | arm rate 1 | wheel speed 2 | last action 2
FRAME = 16
NOISE = [0.05] * 3 + [0.02] * 3 + [0.0] * 4 + [0.005, 0.05] + [0.15] * 2 + [0.0] * 2  # std, real units
SCALE = [0.25] * 3 + [1.0] * 3 + [1.0, 1.0, 1 / math.pi] + [1 / math.pi] * 2 + [0.5] + [1 / W_FREE] * 2 + [1.0] * 2
HISTORY = 5

# World-model / critic state: frame 16 | v_b 3 | hip height 1 | arm angle 1 | arm rate 1 | wheel speed 2 | w_b 3 | g 3 | action two steps back 2
STATE = FRAME + 16
I = dict(
    cmd=(6, 9),
    last=(14, 16),
    v=(16, 19),
    h=(19, 20),
    q=(20, 21),
    qd=(21, 22),
    wheel=(22, 24),
    w=(24, 27),
    g=(27, 30),
    last2=(30, 32),
)


def get(s, k):
    return s[:, I[k][0] : I[k][1]]


def frame(w_b, g, cmd, arm_target, q, qd, wheel, last):
    return torch.cat([w_b, g, cmd, arm_target, q, qd, wheel, last], -1) * torch.tensor(SCALE, device=g.device)


def noise_std(device="cpu"):
    return torch.tensor(NOISE, device=device) * torch.tensor(SCALE, device=device)


def wheel_torque(a, wheel_speed, strength=1.0, speed_scale=1.0):
    """Action in [-1, 1] -> torque inside the motor's torque-speed curve (braking torque is limited by stall only)."""
    x = wheel_speed / (W_FREE * speed_scale)
    hi, lo = STALL * (1 - x).clamp(0, 1), -STALL * (1 + x).clamp(0, 1)
    return torch.maximum(torch.minimum(a.clamp(-1, 1) * STALL, hi), lo) * strength


def heading_speed(v_b, w_b, g):
    """Axle speed along the robot's heading (horizontal), and yaw rate about the vertical."""
    up = -g
    ex = torch.zeros_like(g)
    ex[:, 0] = 1.0
    fwd = ex - (ex * up).sum(-1, keepdim=True) * up
    fwd = fwd / fwd.norm(dim=-1, keepdim=True).clamp(min=1e-3)
    r = torch.zeros_like(g)
    r[:, 2] = -LEG  # hip -> axle: pitching about the axle is not travel
    return ((v_b + torch.cross(w_b, r, dim=-1)) * fwd).sum(-1), (w_b * up).sum(-1)


def reward_terms(v_b, w_b, g, cmd, a, a_prev):
    """Per-second rates; multiply the sum by DT."""
    v, yaw = heading_speed(v_b, w_b, g)
    ev, ew = (v - cmd[:, 0]) ** 2, (yaw - cmd[:, 1]) ** 2
    return {
        "speed": torch.exp(-ev / 0.25**2) + 0.5 * torch.exp(-ev / 0.8**2),  # the wide term still pulls from far away
        "yaw": 0.75 * torch.exp(-ew / 0.4**2) + 0.25 * torch.exp(-ew / 1.5**2),
        "alive": 0.5 * torch.ones_like(v),
        "pitch_rate": -0.05 * w_b[:, 1] ** 2,
        "roll_rate": -0.05 * w_b[:, 0] ** 2,
        "torque": -0.05 * (a**2).sum(-1),
        "action_rate": -0.10 * ((a - a_prev) ** 2).sum(-1),
    }


MAX_RATE = 3.0


def fell(g):
    return -g[:, 2] < math.cos(MAX_TILT)


def rest_pitch(m_base, com_base, m_yoke, com_yoke, q):
    """Base pitch (about +Y) that puts the centre of mass over the axle, arm at angle q (0 forward, +90 deg up)."""
    c, s = q.cos(), q.sin()
    x = m_base * com_base[:, 0] + m_yoke * (c * com_yoke[:, 0] - s * com_yoke[:, 2])
    z = m_base * com_base[:, 2] + m_yoke * (s * com_yoke[:, 0] + c * com_yoke[:, 2])
    return -torch.atan2(x, z + (m_base + m_yoke) * LEG)


def add_payload(m, com, inertia, mp, rp):
    """Rigidly add a point mass mp at rp. m, mp (n,), com, rp (n, 3), inertia (n, 3, 3) about the com."""
    M = m + mp
    c = (m[:, None] * com + mp[:, None] * rp) / M[:, None]

    def shift(mass, d):
        return mass[:, None, None] * (
            (d * d).sum(-1)[:, None, None] * torch.eye(3, device=d.device) - d[:, :, None] * d[:, None, :]
        )

    return M, c, inertia + shift(m, com - c) + shift(mp, rp - c)


class ZingMDP:
    """The interface Chhaya's SuperMimic world model expects (supermimic/eth.py): integrate, reward, term_logit."""

    def __init__(self, phys=None, device="cpu"):
        self.max_step_reward = MAX_RATE * DT
        self.c = (SUBSTEPS + 1) / (2 * SUBSTEPS)  # mean weight of the new velocity over the substeps

    def integrate(self, s, s2):
        """Arm angle, hip height and gravity direction follow from the predicted velocities, so they can't drift apart."""
        mid = lambda k: get(s, k) + self.c * (get(s2, k) - get(s, k))
        g = get(s, "g")
        out = s2.clone()
        g2 = g - DT * torch.cross(mid("w"), g, dim=-1)
        for k, x in (
            ("q", get(s, "q") + DT * mid("qd")),
            ("g", g2 / g2.norm(dim=-1, keepdim=True).clamp(min=1e-6)),
            ("h", get(s, "h") - DT * (g * mid("v")).sum(-1, keepdim=True)),
        ):
            out[:, I[k][0] : I[k][1]] = x
        return out

    def reward(self, s, a, s2):
        return (
            sum(
                reward_terms(
                    get(s2, "v"), get(s2, "w"), get(s2, "g"), get(s2, "cmd"), a.clamp(-1, 1), get(s, "last")
                ).values()
            )
            * DT
        )

    def term_logit(self, s2):
        return (math.cos(MAX_TILT) + get(s2, "g")[:, 2]) / 0.03


def mirror_tables(device="cpu"):
    """Left-right mirror of a frame and of the action: (frame perm, frame sign, action perm, action sign)."""
    t = lambda x, d: torch.tensor(x, device=device, dtype=d)
    return (
        t(list(range(12)) + [13, 12, 15, 14], torch.long),
        t([-1, 1, -1, 1, -1, 1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1], torch.float32),
        t([1, 0], torch.long),
        t([1, 1], torch.float32),
    )
