"""RGB-Dの滞留回復と、次回pollにまたがる時刻照合を検証する。"""

from datetime import timedelta

from depthai_driver.rgbd_pairing import RgbdPairing


class Frame:
    def __init__(self, milliseconds):
        self.milliseconds = milliseconds

    def getTimestampDevice(self):
        return timedelta(milliseconds=self.milliseconds)


def test_rgbd_retains_four_rgb_frames_in_one_poll():
    pairing = RgbdPairing(50_000_000, 10)
    rgb = [Frame(ms) for ms in (10, 110, 210, 310)]
    depth = [Frame(ms) for ms in range(0, 351, 50)]

    pairs, skipped = pairing.add(rgb, depth)

    assert skipped == 0
    assert [color for color, _ in pairs] == rgb
    assert [frame.milliseconds for _, frame in pairs] == [0, 100, 200, 300]


def test_rgb_waits_for_depth_and_cannot_reuse_it():
    pairing = RgbdPairing(50_000_000, 10)
    rgb, old_depth, nearest = Frame(90), Frame(50), Frame(100)

    assert pairing.add([rgb], [old_depth]) == ([], 0)
    assert pairing.add([], [nearest]) == ([(rgb, nearest)], 0)
    assert pairing.add([Frame(110)], []) == ([], 0)
    pairs, skipped = pairing.add([], [Frame(200)])
    assert pairs == []
    assert skipped == 1


def test_depth_outage_bounds_pending_rgb():
    pairing = RgbdPairing(50_000_000, 2)
    colors = [Frame(ms) for ms in (10, 110, 210)]
    assert pairing.add(colors, []) == ([], 1)
    depth = [Frame(ms) for ms in (100, 150, 200, 250)]
    pairs, skipped = pairing.add([], depth)
    assert skipped == 0
    assert [color for color, _ in pairs] == colors[1:]
