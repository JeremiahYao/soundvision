"""The tracker's defences against a real camera's boxes, which jump in size for
a frame, wobble and flicker (docs/messy_camera_progress.md, step 4)."""
import pytest

from soundvision.tracker import Track, Tracker, fit_slope, median_slope, steady_line
from soundvision.types import Detection

DT = 1 / 15


def _det(box):
    return Detection(box, 0.9, 0)


def test_steady_line_ignores_boxes_that_jumped():
    pts = [(k * DT, 2.0 - 0.1 * k) for k in range(8)]          # a straight line, slope -1.5
    pts[2] = (pts[2][0], 3.2)                                    # two wild ones
    pts[6] = (pts[6][0], 0.9)
    slope, _ = steady_line(pts)
    assert slope == pytest.approx(-1.5, abs=1e-6)
    assert fit_slope(pts) != pytest.approx(-1.5, abs=0.2)       # an ordinary line is thrown out


def test_steady_line_needs_three_points_that_agree():
    assert steady_line([(0.0, 1.0), (DT, 1.1)]) is None
    # three of five on one line: that line, whatever the other two say
    slope, c = steady_line([(0.0, 1.0), (DT, 3.0), (2 * DT, 1.0), (3 * DT, 3.0), (4 * DT, 1.0)])
    assert slope == pytest.approx(0.0) and c == pytest.approx(1.0)


def test_median_slope_is_moved_less_than_least_squares():
    pts = [(k * DT, 4.0 - 1.2 * k * DT) for k in range(12)]     # closing at 1.2 m/s
    pts[3] = (pts[3][0], pts[3][1] + 1.2)                       # bottom edge jumped up: far
    pts[11] = (pts[11][0], pts[11][1] - 0.9)                    # and down: near
    assert -median_slope(pts) == pytest.approx(1.2, abs=0.3)
    assert -fit_slope(pts) > 1.6


def _track_with_sizes(sizes, foot=None):
    tr = Track(1, _det((0, 0, 10, 10)), 0.0)
    for k, h in enumerate(sizes):
        f = None if foot is None else foot[k]
        tr.add_size(k * DT, h, f)
    return tr


def test_a_box_whose_top_jumped_is_left_out_of_the_size():
    # Someone standing 2.2 m ahead: their bottom edge stays put, but the top
    # jumps on the third box; an ordinary fit said contact in 0.76 s.
    tr = _track_with_sizes([214, 216, 252, 215], foot=[2.2] * 4)
    assert [round(h) for _, h in tr.steady_sizes()] == [214, 216, 215]
    assert tr.size_ttc_now() > 10.0                             # not coming
    # without distances nothing can tell, and all are kept
    tr = _track_with_sizes([214, 216, 252, 215])
    assert len(tr.steady_sizes()) == 4


def test_a_real_approach_keeps_all_its_boxes():
    feet = [2.4 - 1.8 * k * DT for k in range(6)]               # walking at the user, 1.8 m/s
    tr = _track_with_sizes([462 / f for f in feet], foot=feet)  # height x distance stays 462
    assert len(tr.steady_sizes()) == 6
    assert tr.size_ttc_now() == pytest.approx(feet[-1] / 1.8, rel=0.02)
    assert tr.size_closing_speed(feet[-1]) == pytest.approx(1.8, rel=0.02)


def _approach(tr, dists, t0=0.0):
    out = []
    for k, d in enumerate(dists):
        out.append(tr.add_position(t0 + k * DT, d, 0.0)[0])
    return out


def test_the_smoothed_distance_does_not_lag_a_steady_approach():
    tr = Track(1, _det((0, 0, 10, 10)), 0.0)
    dists = [3.0 - 0.8 * k * DT for k in range(10)]
    sm = _approach(tr, dists)
    assert sm[-1] == pytest.approx(dists[-1], abs=0.01)        # it was a frame (5 cm) behind


def test_one_much_further_distance_is_left_out_but_not_two():
    tr = Track(1, _det((0, 0, 10, 10)), 0.0)
    sm = _approach(tr, [2.0, 2.0, 2.0, 2.0, 3.0])              # a bottom edge jumped up
    assert sm[-1] == pytest.approx(2.0, abs=0.01)
    sm = _approach(tr, [3.0], t0=5 * DT)                       # still there: it is further
    assert sm[-1] > 2.3
    tr = Track(2, _det((0, 0, 10, 10)), 0.0)
    sm = _approach(tr, [2.0, 2.0, 2.0, 2.0, 1.3])              # closer: always taken
    assert sm[-1] < 1.8


def test_a_track_survives_a_box_whose_top_jumped():
    trk = Tracker()
    trk.update([_det((100, 200, 160, 400))], 0.0)
    trk.update([_det((101, 201, 161, 401))], DT)
    # the detector finds a different top: the box is a third as high, little overlap
    seen = trk.update([_det((100, 330, 160, 400))], 2 * DT)
    assert [t.id for t in seen] == [1]
    # then both edges off for a frame: matched to the box before the jumped one
    seen = trk.update([_det((102, 0, 158, 310))], 3 * DT)
    assert [t.id for t in seen] == [1]
