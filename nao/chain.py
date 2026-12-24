"""Command -> joint chain: DCM interpolation, constant delay d, geared DC motor.

  tau = clip(kp*(delayed_target - q), +-tmax) - kd*dq        (kd is mostly back-EMF), dry friction: frictionloss in MuJoCo
"""
import numpy as np


def dcm_setpoint(t_cmd, cmd, lead, t_out):
    """Setpoint inside the DCM at times t_out when ("ClearAll", cmd[k], t_cmd[k]+lead) was sent at t_cmd[k]."""
    s = np.empty_like(cmd); s[0] = cmd[0]
    for k in range(1, len(cmd)):
        f = min((t_cmd[k] - t_cmd[k - 1]) / lead, 1.0); s[k] = s[k - 1] + f * (cmd[k - 1] - s[k - 1])
    i = np.clip(np.searchsorted(t_cmd, t_out, side="right") - 1, 0, len(cmd) - 1)
    f = np.clip((t_out - t_cmd[i]) / lead, 0, 1)
    return s[i] + (f[:, None] if cmd.ndim > 1 else f) * (cmd[i] - s[i])
