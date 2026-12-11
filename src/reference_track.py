# -*- coding: utf-8 -*-
"""Reference-style direct yellow-boundary tracking.

Adapted from the user-supplied ``import time.docx`` AdvancedYellowTracker.
The vision output is deliberately simple: direct two-line centers, or a
single line plus learned lane width; 70% current frame + 30% history.
There is no far-heading preview, outside-line weighting, or bend-exit patch.

Existing blue-background rejection is retained as a safety filter.  The module
only reads the frame/TrackCenter and never writes the chassis or gimbal.
"""
import cv2
import numpy as np

import vision_track as vt


class ReferenceYellowTracker(object):
    def __init__(self, params, prefer_right=False):
        self.p = params
        # Default behavior remains the reference program's widest valid pair.
        # The return-finish fork may explicitly select the right-hand full lane.
        self.prefer_right = bool(prefer_right)
        self.last_cx = float(params.get("ref_x", 320.0))
        # A reset means that the old lane history is no longer comparable.  The
        # next non-empty observation must establish a fresh reference directly;
        # otherwise reset-to-320 plus the jump guard can fabricate err=0 forever.
        self._accept_next = False
        # Calibrated values from the reference program, stored at 640 px width.
        self.lane_w_top = 340.0
        self.lane_w_bot = 540.0

    def reset(self):
        self.last_cx = float(self.p.get("ref_x", 320.0))
        self._accept_next = True

    def hold_for_gimbal(self, tc):
        """Keep the last road center while a stopped black-line mission moves the camera.

        The raised/targeting view is not a road observation.  Feeding it into the
        lane history can move ``last_cx`` far away; the next valid road then differs
        by more than 40% of the image width and the ordinary jump guard silently
        freezes that bad history forever.  During LIFT/HOLD/RESTORE the chassis is
        stopped and BlackLinePause only needs measured pitch, not a new road fit.
        """
        center = int(round(self.last_cx))
        ref_x = float(self.p.get("ref_x", 320.0))
        err = int(round(center - ref_x))
        # Keep the main-loop validity contract explicit: this is a deliberate
        # short camera-transition hold, not a newly measured road center.
        tc.center = center
        tc.held = False
        tc.rows_used = []
        return {
            "valid": True,
            "lost": False,
            "center": center,
            "err": err,
            "err_unit": (center - ref_x) / 320.0,
            "head_px": 0.0,
            "curv_px": 0.0,
            "outside_shift": 0.0,
            "lane_w": self.expected_width(0.5),
            "n_rows": 0,
            "n_mirror": 0,
            "both_cnt": 0,
            "only_left": 0,
            "only_right": 0,
            "near_wall_px": 0.0,
            "near_wall_rows": 0,
            "corner_dir": None,
            "veto_all": False,
            "src": "reference_gimbal_wait",
            "left_pts": [],
            "right_pts": [],
            "center_pts": [],
        }

    @staticmethod
    def _blue_ratio(row_blue, start, end):
        if row_blue is None:
            return 0.0
        start = max(0, int(start))
        end = min(len(row_blue) - 1, int(end))
        if end < start:
            return 1.0
        seg = row_blue[start:end + 1]
        if not seg.size:
            return 1.0
        parts = np.array_split(seg, 3) if seg.size >= 6 else [seg]
        return float(np.median([float(x.mean()) for x in parts if x.size]))

    def update(self, frame, tc):
        h, w = frame.shape[:2]
        roi_top = int(h * 0.45)
        roi_bot = int(h * 0.95)
        rh = roi_bot - roi_top
        mask = tc.mask_raw if tc.mask_raw is not None else vt.build_mask(frame, self.p)
        blue = tc.blue
        if blue is None:
            blue = vt.build_blue_mask(frame, self.p)
        blue_veto = float(self.p.get("blue_veto", 1.01))
        scale = float(w) / 640.0
        wall_width = 160.0 * scale
        ref_x = float(self.p.get("ref_x", w / 2.0))

        left_pts, right_pts, center_pts = [], [], []
        center_xs = []
        rows_debug = []
        both_cnt = only_left = only_right = 0
        wall_detected = False
        blue_rejected = False
        # Raw near-field thickness is diagnostic evidence only.  A long segment
        # can be a diagonal bend edge rather than a transverse wall (confirmed
        # by the 2026-12-03 third-corner false trigger), so it must not directly
        # request a pivot.  The actual corner still uses wall_width, both_cnt
        # and single-edge direction below.
        near_wall_px = 0.0
        near_wall_rows = 0

        for ratio in np.linspace(0.90, 0.12, 15):
            r = int(rh * ratio)
            full_y = r + roi_top
            exp_w = (self.lane_w_top +
                     (self.lane_w_bot - self.lane_w_top) * ratio) * scale
            row = mask[full_y, :]
            padded = np.concatenate(([0], row > 0, [0])).astype(np.int8)
            diffs = np.diff(padded)
            starts = np.where(diffs == 1)[0]
            ends = np.where(diffs == -1)[0]
            line_xs = []
            for start, end in zip(starts, ends):
                seg_w = end - start
                if ratio >= 0.45 and seg_w >= 4 * scale:
                    near_wall_px = max(near_wall_px, seg_w / scale)
                    near_wall_rows += int(seg_w >= 80 * scale)
                if ratio >= 0.45 and seg_w >= wall_width:
                    wall_detected = True
                elif 4 * scale <= seg_w < wall_width:
                    line_xs.append((start + end) / 2.0)
            if not line_xs:
                continue

            blue_row = None if blue is None else blue[full_y]
            best_pair = None
            best_rank = None
            for i in range(len(line_xs)):
                for j in range(i + 1, len(line_xs)):
                    lx, rx = line_xs[i], line_xs[j]
                    pair_w = rx - lx
                    if not (0.45 * exp_w <= pair_w <= 1.25 * exp_w):
                        continue
                    if self._blue_ratio(blue_row, lx, rx) > blue_veto:
                        blue_rejected = True
                        continue
                    center_x = (lx + rx) / 2.0
                    rank = center_x if self.prefer_right else pair_w
                    if best_rank is None or rank > best_rank:
                        best_rank = rank
                        best_pair = (lx, rx, pair_w, center_x)

            if best_pair is not None:
                lx, rx, pair_w, cx = best_pair
                both_cnt += 1
                left_pts.append((int(lx), full_y))
                right_pts.append((int(rx), full_y))
                center_xs.append(cx)
                center_pts.append((int(cx), full_y))
                rows_debug.append((full_y, int(round(cx)), (int(lx), int(rx))))
                # Keep calibrated widths fixed.  During replay, adapting to a
                # wrong pair lets a fork shrink the learned width, after which
                # one-line reconstruction locks onto the same wrong branch.
                continue

            # A hairpin boundary can cross both the camera axis and the old
            # target.  Test the road on BOTH sides instead of guessing its side
            # from either x reference; continuity only breaks a two-way tie.
            best_single = None
            best_err = float("inf")
            for x in line_xs:
                for is_left in (True, False):
                    cand_cx = x + exp_w / 2.0 if is_left else x - exp_w / 2.0
                    gap = (x, x + exp_w) if is_left else (x - exp_w, x)
                    if max(gap[0], 0) >= min(gap[1], w - 1):
                        continue             # reconstructed lane entirely off image
                    if self._blue_ratio(blue_row, gap[0], gap[1]) > blue_veto:
                        blue_rejected = True
                        continue
                    distance = abs(cand_cx - self.last_cx)
                    if distance < best_err:
                        best_err = distance
                        best_single = (x, cand_cx, is_left)
            if best_single is not None:
                x, cand_cx, is_left = best_single
                if is_left:
                    only_left += 1
                    left_pts.append((int(x), full_y))
                else:
                    only_right += 1
                    right_pts.append((int(x), full_y))
                center_xs.append(cand_cx)
                center_pts.append((int(cand_cx), full_y))
                rows_debug.append((full_y, int(round(cand_cx)), None))

        corner_dir = None
        if wall_detected and both_cnt <= 4:
            if only_left > only_right:
                corner_dir = "RIGHT"
            elif only_right > only_left:
                corner_dir = "LEFT"

        lost = not bool(center_xs)
        if center_xs:
            final_cx = float(np.median(center_xs))
            if self._accept_next:
                # Consume the one-shot bypass only on a real observation.  Empty
                # frames keep it armed; subsequent frames use normal smoothing.
                self.last_cx = final_cx
                self._accept_next = False
            elif abs(final_cx - self.last_cx) < w * 0.40:
                self.last_cx = 0.7 * final_cx + 0.3 * self.last_cx
            tc.raw = int(round(final_cx))
        center = int(round(self.last_cx))
        err = int(round((center - ref_x) * 640.0 / float(w)))

        # Keep the shared HUD and mask preview aligned with the exact points
        # used by this controller, not the legacy tracker's points.
        tc.band = (roi_top, roi_bot)
        tc.mask = mask
        tc.rows_used = rows_debug
        tc.held = lost
        if not lost:
            tc.center = center

        return {
            "valid": not lost,
            "lost": lost,
            "center": None if lost else center,
            "err": None if lost else err,
            "err_unit": (center - ref_x) / max(1.0, w / 2.0),
            "head_px": 0.0,
            "curv_px": 0.0,
            "outside_shift": 0.0,
            "lane_w": self.expected_width(0.5) * scale,
            "n_rows": len(center_xs),
            "n_mirror": only_left + only_right,
            "both_cnt": both_cnt,
            "only_left": only_left,
            "only_right": only_right,
            "near_wall_px": near_wall_px,
            "near_wall_rows": near_wall_rows,
            "corner_dir": corner_dir,
            "veto_all": bool(blue_rejected and lost),
            "src": "reference",
            "left_pts": left_pts,
            "right_pts": right_pts,
            "center_pts": center_pts,
        }

    def expected_width(self, ratio):
        return self.lane_w_top + (self.lane_w_bot - self.lane_w_top) * ratio
