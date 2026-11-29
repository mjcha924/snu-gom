"""Scripted shoulder swing for the v2 arms: each arm swings with the opposite foot.

Not a policy action. The arms (about 13 g each) are too light to matter much for
balance, so this is for a natural-looking gait; see docs/v2/V2_CHANGES.md.
"""

import torch

from .gait import gait_targets

SWING_FRACTION = 0.35  # must match gait.gait_targets


def peak_rate_per_radian(period):
    """Peak |d(normalized foot x)/dt| of the gait profile (smoothstep swing), per unit amplitude."""
    return 2 * 1.5 / (SWING_FRACTION * period)


def effective_amplitude(amplitude, period, velocity_limit, margin=0.9):
    """Amplitude, reduced if needed so the swing stays under margin x the joint velocity limit."""
    return min(amplitude, margin * velocity_limit / peak_rate_per_radian(period))


def arm_swing_targets(phase, speed, period, amplitude, forward_signs):
    """Shoulder offsets (left, right) from neutral, in radians.

    The left arm follows the right foot's fore-aft target and the right arm the left
    foot's, so each arm is forward while the same-side leg is back. forward_signs[i]
    is the sign of the shoulder angle that moves arm i forward. Zero when not walking.
    """
    _, _, horizontal = gait_targets(phase, speed, period, 0.0)
    half_excursion = (speed * period * (1 - SWING_FRACTION) / 2).clamp_min(1e-9)[:, None]
    normalized = (horizontal[:, [1, 0]] / half_excursion).clamp(-1, 1)
    signs = torch.as_tensor(forward_signs, device=phase.device, dtype=phase.dtype)
    return amplitude * normalized * signs
