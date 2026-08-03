from pathlib import Path
import sys
import unittest

DEPLOY = Path(__file__).resolve().parents[1] / "deploy_maixcam2_v15"
sys.path.insert(0, str(DEPLOY))
from control_core import MultiBallTracker, TargetTracker


class Box:
    def __init__(self, x, y, w, h, score):
        self.x, self.y, self.w, self.h = x, y, w, h
        self.score = score


class TrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = TargetTracker()

    def update(self, boxes):
        return self.tracker.update(boxes, 640, 480)

    def test_four_frames_are_required(self):
        box = Box(100, 100, 20, 20, 0.8)
        for _ in range(3):
            self.assertFalse(self.update([box])[1])
        self.assertTrue(self.update([box])[1])

    def test_one_miss_stops_output_but_keeps_track_memory(self):
        box = Box(100, 100, 20, 20, 0.8)
        for _ in range(4):
            state = self.update([box])
        self.assertTrue(state[1])
        self.assertFalse(self.update([])[1])
        self.assertTrue(self.tracker.locked)
        self.assertTrue(self.update([box])[1])

    def test_three_misses_clear_track_memory(self):
        box = Box(100, 100, 20, 20, 0.8)
        for _ in range(4):
            self.update([box])
        for _ in range(2):
            self.assertFalse(self.update([])[1])
            self.assertTrue(self.tracker.locked)
        self.assertFalse(self.update([])[1])
        self.assertFalse(self.tracker.locked)
        for _ in range(3):
            self.assertFalse(self.update([box])[1])
        self.assertTrue(self.update([box])[1])

    def test_locked_track_uses_lower_hold_threshold(self):
        strong = Box(100, 100, 20, 20, 0.8)
        hold = Box(102, 101, 20, 20, 0.55)
        for _ in range(4):
            self.update([strong])
        self.assertTrue(self.update([hold])[1])

    def test_low_confidence_never_locks(self):
        box = Box(100, 100, 20, 20, 0.599)
        for _ in range(12):
            self.assertFalse(self.update([box])[1])

    def test_thin_keyboard_like_box_is_rejected(self):
        box = Box(100, 100, 35, 6, 0.99)
        for _ in range(12):
            self.assertFalse(self.update([box])[1])

    def test_jump_requires_four_fresh_frames(self):
        first = Box(100, 100, 20, 20, 0.8)
        jumped = Box(400, 300, 20, 20, 0.9)
        for _ in range(4):
            state = self.update([first])
        self.assertTrue(state[1])
        for _ in range(3):
            self.assertFalse(self.update([jumped])[1])
        self.assertFalse(self.tracker.locked)
        for _ in range(3):
            self.assertFalse(self.update([jumped])[1])
        self.assertTrue(self.update([jumped])[1])

    def test_verified_center_is_smoothed(self):
        first = Box(100, 100, 20, 20, 0.8)
        moved = Box(104, 100, 20, 20, 0.8)
        for _ in range(4):
            state = self.update([first])
        self.assertEqual(state[2], (110.0, 110.0))
        state = self.update([moved])
        self.assertTrue(state[1])
        self.assertAlmostEqual(state[2][0], 111.8)


class MultiBallTrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = MultiBallTracker()

    def update(self, boxes):
        return self.tracker.update(boxes, 640, 480)

    def test_two_hits_are_required_for_display(self):
        box = Box(100, 100, 20, 20, 0.8)
        self.assertEqual(self.update([box]), [])
        self.assertEqual(len(self.update([box])), 1)

    def test_one_display_miss_is_bridged(self):
        box = Box(100, 100, 20, 20, 0.8)
        self.update([box])
        self.update([box])
        self.assertEqual(len(self.update([])), 1)
        self.assertEqual(self.update([]), [])

    def test_multiple_balls_remain_separate(self):
        boxes = [Box(100, 100, 20, 20, 0.8),
                 Box(300, 200, 16, 16, 0.75)]
        self.update(boxes)
        visible = self.update(boxes)
        self.assertEqual(len(visible), 2)


if __name__ == "__main__":
    unittest.main()
