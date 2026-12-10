"""Unit tests for muscle drop detection (`muscle._detect_dropped_muscle_frames`)."""

import numpy as np

from spotlight.postprocessing.muscle import _detect_dropped_muscle_frames

PERIOD_US = 15_000  # ~66 Hz muscle frame rate
NUM_FRAMES = 100
GAP_AT = 50


def _grid(num_frames: int = NUM_FRAMES) -> np.ndarray:
    return np.arange(num_frames) * PERIOD_US


def test_no_gap():
    slots, num_dropped = _detect_dropped_muscle_frames(_grid(), _grid())
    assert num_dropped == 0
    np.testing.assert_array_equal(slots, np.arange(NUM_FRAMES))


def test_dropped_frame_shifts_later_slots():
    # The muscle camera misses one exposure; the behavior groups continue.
    muscle_times = np.delete(_grid(NUM_FRAMES + 1), GAP_AT)
    behavior_group_times = _grid(NUM_FRAMES + 1)
    slots, num_dropped = _detect_dropped_muscle_frames(
        muscle_times, behavior_group_times
    )
    assert num_dropped == 1
    np.testing.assert_array_equal(slots[:GAP_AT], np.arange(GAP_AT))
    np.testing.assert_array_equal(slots[GAP_AT:], np.arange(GAP_AT, NUM_FRAMES) + 1)


def test_resync_gap_is_not_a_drop():
    # A re-sync pauses both cameras for an extra period without losing frames.
    times = _grid()
    times[GAP_AT:] += PERIOD_US
    slots, num_dropped = _detect_dropped_muscle_frames(times, times)
    assert num_dropped == 0
    np.testing.assert_array_equal(slots, np.arange(NUM_FRAMES))
