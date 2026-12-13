"""Moods: the face the eyes hold until told otherwise.

Each entry lists only what differs from neutral (see EyeShape for what the
numbers mean). Plain keys apply to both eyes; a "left"/"right" sub-dict to
one eye. Lid slant is measured outward, so one entry mirrors correctly
between the two eyes on its own.

Adding a mood is one line here -- its --<name> CLI flag and its socket
command appear automatically. A mood's gaze is where the eyes REST: idle
glances wander around it rather than replacing it.
"""

from qbi.eyes.eye_shape import EyeShape, apply, pair

MOODS = {
    "neutral": {},
    # Pupil lifted clear of the lower lid, or the lid bites it in half.
    "happy": {"lid_bottom": 0.55, "gaze_y": 0.8},
    "sad": {"lid_top": 0.25, "lid_slant": 0.5, "gaze_y": -0.5},
    "angry": {"lid_top": 0.3, "lid_slant": -0.55, "pupil": 0.85},
    "surprised": {"open": 1.12, "width": 1.12, "pupil": 0.65},
    "sleepy": {"lid_top": 0.55, "gaze_y": -0.4},
    "suspicious": {"lid_top": 0.35, "lid_bottom": 0.2, "gaze_x": 0.6},
    # One eye wide, one squinting: the only mood that differs per eye.
    "confused": {"gaze_y": 0.4,
                 "left": {"open": 1.1, "width": 1.05},
                 "right": {"lid_top": 0.35, "lid_slant": -0.3}},
}


def mood_eyes(name):
    """{"left": EyeShape, "right": EyeShape} for a mood."""
    return apply(pair(EyeShape()), MOODS[name])
