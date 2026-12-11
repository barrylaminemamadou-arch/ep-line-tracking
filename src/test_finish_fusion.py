"""离线终点选道验收：不连接小车，使用合成车道、黑字和已知位置。"""
import unittest
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from config import FINISH_GUIDE
from finish_fusion import FinishFusion, Odometry


class FinishTest(unittest.TestCase):
    def setUp(self):
        self.guide = FinishFusion(FINISH_GUIDE)
        self.blue = np.zeros((360, 640), np.uint8)
        self.road = self.image(120, 520)
        self.split = self.image(120, 320, 520)
        self.right = self.image(320, 520)

    def image(self, *xs):
        image = self.blue.copy()
        for x in xs:
            image[:, x-2:x+3] = 255
        return image

    def bgr(self, dark_box=None):
        image = np.full((360, 640, 3), 180, np.uint8)
        if dark_box is not None:
            x0, y0, x1, y1 = dark_box
            image[y0:y1, x0:x1] = 0
        return image

    def frame(self, s, mask=None, now=1.0, route=True, straight=True,
              valid=True, bounds=(120, 520), yaw=179, x=None, bgr=None):
        pose = dict(s=s, x=s if x is None else x, y=0, yaw=yaw, valid=valid)
        return self.guide.step(route, straight, pose, self.road if mask is None else mask,
                               self.blue, bounds, 420, now, frame=bgr)

    def prepare(self):
        self.frame(3.)
        return self.frame(3.35)

    def lock(self):
        self.prepare()
        for i in range(8):
            result = self.frame(3.37+i*.02, self.right, now=1.1+i*.08,
                                yaw=-179, bounds=(320, 520))
        self.assertEqual(self.guide.state, 'LOCK')
        return result

    def test_start_and_other_junction(self):
        for distance in (0., 4.):
            self.assertIsNone(self.frame(distance, self.split, route=False)['target'])
        self.assertEqual(self.guide.state, 'NORMAL')

    def test_return_requires_straight_and_position(self):
        self.frame(3., straight=False)
        self.assertEqual(self.guide.state, 'RETURN')
        self.frame(3.)
        self.frame(3.5, x=3.02)
        self.assertEqual(self.guide.state, 'RETURN')

    def test_prepare_uses_measured_lane_not_short_divider(self):
        result = self.prepare()
        self.assertIsNone(result['estimated'])
        self.assertEqual(result['visual']['finish_center'], 320)
        short = self.road.copy()
        short[160:184, 318:323] = 255
        result = self.frame(3.4, short)
        self.assertEqual(result['visual']['finish_center'], 320)

    def test_two_boundaries_lock_without_divider(self):
        result = self.lock()
        self.assertEqual(result['visual']['finish_center'], 420)
        self.assertFalse(result['visual']['divider_detected'])

    def test_right_lane_locked_with_single_boundary(self):
        self.assertEqual(self.lock()['visual']['finish_center'], 420)
        result = self.frame(3.6, self.image(520), now=2, bounds=(None, None))
        self.assertGreater(result['target'], 320)
        self.assertFalse(result['stop'])

    def test_occlusion_holds_then_fails_safe(self):
        self.lock()
        for t, expected in ((2., 'LOCK'), (4., 'FAIL_SAFE')):
            result = self.frame(3.65, self.blue, now=t, bounds=(None, None))
            self.assertTrue(result['stop'])
            self.assertEqual(self.guide.state, expected)

    def test_drift_does_not_change_visual_target(self):
        self.lock()
        result = self.frame(3.7, self.right, x=3.4, now=2, bounds=(320, 520))
        self.assertEqual(result['visual']['finish_center'], 420)
        self.assertFalse(result['stop'])

    def test_stop_latches_after_terminal_gate(self):
        self.lock()
        terminal = self.right.copy()
        terminal[305:309, 330:515] = 255
        for i in range(5):
            self.assertFalse(self.frame(3.5, terminal, now=2+i*.05,
                                        bounds=(320, 520))['stop'])
        for i in range(4):
            result = self.frame(3.7+i*.03, terminal, now=2.5+i*.1,
                                bounds=(320, 520))
        self.assertTrue(result['stop'])
        self.assertEqual(self.guide.state, 'STOP')
        self.assertTrue(self.frame(3.9, self.road, route=False)['stop'])

    def test_distant_terminal_text_never_starts_approach(self):
        self.lock()
        distant = self.bgr((380, 150, 460, 180))
        for i in range(8):
            result = self.frame(3.8, self.right, now=2+i*.05,
                                bounds=(320, 520), bgr=distant)
            self.assertFalse(result['stop'])
            self.assertFalse(result['terminal_approach'])
        self.assertIsNone(self.guide.terminal_start)

    def test_terminal_text_only_slows_and_near_yellow_line_stops(self):
        self.lock()
        near = self.bgr((380, 290, 460, 320))
        for i in range(4):
            result = self.frame(3.8, self.right, now=2+i*.05,
                                bounds=(320, 520), bgr=near)
        self.assertFalse(result['stop'])
        self.assertTrue(result['terminal_approach'])
        self.assertAlmostEqual(self.guide.terminal_start, .8)
        # 超过旧固定补偿 0.12 m 仍不能因黑字停车，只保持低速接近。
        result = self.frame(3.95, self.right, now=3,
                            bounds=(320, 520), bgr=near)
        self.assertFalse(result['stop'])
        self.assertTrue(result['terminal_approach'])
        self.assertAlmostEqual(result['speed'], .05)
        terminal = self.right.copy()
        terminal[305:309, 330:515] = 255
        for i in range(4):
            result = self.frame(3.98+i*.02, terminal, now=3.2+i*.05,
                                bounds=(320, 520), bgr=near)
        self.assertTrue(result['stop'])
        self.assertEqual(result['reason'], 'terminal_line')
        self.assertEqual(result['terminal'], 'yellow_line')
        self.assertEqual(self.guide.state, 'STOP')

    def test_text_confirmations_do_not_count_toward_yellow_stop(self):
        self.lock()
        near = self.bgr((380, 290, 460, 320))
        for i in range(3):
            self.frame(3.8, self.right, now=2+i*.05,
                       bounds=(320, 520), bgr=near)
        self.assertIsNone(self.guide.terminal_start)
        terminal = self.right.copy()
        terminal[305:309, 330:515] = 255
        for i in range(3):
            result = self.frame(3.85+i*.02, terminal, now=3+i*.05,
                                bounds=(320, 520), bgr=near)
            self.assertFalse(result['stop'])
        self.assertIsNone(self.guide.terminal_start)
        result = self.frame(3.93, terminal, now=4,
                            bounds=(320, 520), bgr=near)
        self.assertTrue(result['stop'])
        self.assertEqual(result['reason'], 'terminal_line')

    def test_bottom_car_dark_pixels_do_not_confirm_terminal(self):
        self.lock()
        bottom_car = self.bgr((360, 346, 480, 360))
        for i in range(8):
            result = self.frame(3.8, self.right, now=2+i*.05,
                                bounds=(320, 520), bgr=bottom_car)
            self.assertFalse(result['terminal_approach'])
            self.assertFalse(result['stop'])
        self.assertIsNone(self.guide.terminal_start)

    def test_invalid_odom_stops(self):
        self.prepare()
        self.assertTrue(self.frame(3.4, valid=False)['stop'])
        self.assertEqual(self.guide.state, 'FAIL_SAFE')

    def test_approach_bend_does_not_trigger_fixed_heading_stop(self):
        self.frame(3., yaw=-158.47)
        for i in range(1, 15):
            result = self.frame(3. + .039*i, now=1+i*.4, yaw=-158.47+2.16*i)
            self.assertFalse(result['stop'])
        self.assertEqual(self.guide.state, 'LOCK')
        self.assertAlmostEqual(result['visual']['finish_center'], 320)

    def test_yaw_alone_does_not_change_stage_and_missing_corridor_still_stops(self):
        self.frame(3., yaw=-158.47)
        self.assertFalse(self.frame(3., yaw=-128.39)['stop'])
        self.assertEqual(self.guide.state, 'RETURN')
        result = self.frame(3.24, yaw=None, bounds=(None, 520))
        self.assertTrue(result['stop'])
        self.assertEqual(result['reason'], 'waiting_for_lane')

    def test_actual_odom_jump_timeout_and_wrap(self):
        odom = Odometry(FINISH_GUIDE)
        odom.position((0, 0, 0), 1.)
        odom.position((.03, .04, 0), 1.1)
        self.assertTrue(odom.snapshot(None, 1.1)['valid'])
        self.assertAlmostEqual(odom.snapshot(179, 1.1)['s'], .05)
        self.assertEqual(odom.snapshot(-179, 1.2)['yaw_unwrapped'], 181)
        self.assertFalse(odom.snapshot(-179, 2.)['valid'])
        odom.position((4, 0, 0), 2.1)
        self.assertFalse(odom.snapshot(179, 2.1)['valid'])

    def test_isolated_position_spike_is_rejected_but_real_jump_fails(self):
        odom = Odometry(FINISH_GUIDE)
        odom.position((0, 0, 0), 1.)
        odom.position((.01, 0, 0), 1.1)
        odom.position((.20, 0, 0), 1.2)  # 孤立毛刺，不能覆盖可信位置或永久锁停
        odom.position((.02, 0, 0), 1.3)
        snapshot = odom.snapshot(0, 1.3)
        self.assertTrue(snapshot['valid'])
        self.assertFalse(odom.broken)
        self.assertAlmostEqual(snapshot['s'], .02)
        self.assertAlmostEqual(snapshot['x'], .02)

        sustained = Odometry(FINISH_GUIDE)
        sustained.position((0, 0, 0), 1.)
        sustained.position((.01, 0, 0), 1.1)
        sustained.position((.20, 0, 0), 1.2)
        sustained.position((.21, 0, 0), 1.3)  # 与跳变候选连续，确认真实异常
        snapshot = sustained.snapshot(0, 1.3)
        self.assertTrue(sustained.broken)
        self.assertFalse(snapshot['valid'])
        self.assertEqual(snapshot['fault'], 'position_jump')

    def test_lock_cruise_and_terminal_approach_have_separate_speeds(self):
        result = self.lock()
        self.assertAlmostEqual(result['speed'], .08)
        near = self.bgr((380, 290, 460, 320))
        for i in range(4):
            result = self.frame(3.8, self.right, now=2+i*.05,
                                bounds=(320, 520), bgr=near)
        self.assertTrue(result['terminal_approach'])
        self.assertAlmostEqual(result['speed'], .05)
        result = self.frame(3.85, self.right, now=3,
                            bounds=(320, 520), bgr=near)
        self.assertFalse(result['stop'])
        self.assertAlmostEqual(result['speed'], .05)


if __name__ == '__main__':
    unittest.main()
