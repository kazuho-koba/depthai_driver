"""RGBとdepthを単調なデバイス撮影時刻で対応付ける。"""

from collections import deque

from depthai_driver.clock_mapping import timedelta_ns


class RgbdPairing:
    """撮影時刻順の入力から、RGBごとに未使用のdepthを最大1枚選ぶ。"""

    def __init__(self, max_skew_ns, queue_size):
        self.max_skew_ns = max_skew_ns
        self.queue_size = queue_size
        self.colors = deque()
        self.depths = deque()

    def add(self, colors, depths):
        """新着画像を照合し、成立したペアと破棄したRGBの数を返す。"""
        self.colors.extend((timedelta_ns(f.getTimestampDevice()), f) for f in colors)
        self.depths.extend((timedelta_ns(f.getTimestampDevice()), f) for f in depths)
        pairs = []
        skipped_color = 0
        while self.colors and self.depths:
            color_ns, color = self.colors[0]
            # 古すぎるdepthは、後続のRGBにも対応しない。
            while self.depths and self.depths[0][0] < color_ns - self.max_skew_ns:
                self.depths.popleft()
            # RGB以降のdepthが届けば、前後の候補を比較できる。
            if not self.depths or self.depths[-1][0] < color_ns:
                break

            self.colors.popleft()
            # 時刻順なので、後続候補が遠くなった時点で最も近いdepthが確定する。
            while len(self.depths) > 1 and (
                abs(self.depths[1][0] - color_ns) < abs(self.depths[0][0] - color_ns)
            ):
                self.depths.popleft()
            if abs(self.depths[0][0] - color_ns) <= self.max_skew_ns:
                pairs.append((color, self.depths.popleft()[1]))
            else:
                skipped_color += 1

        # 片側の停止中も未照合の履歴を制限する。大きな遅延で破棄したRGBは診断に残す。
        while len(self.colors) > self.queue_size:
            self.colors.popleft()
            skipped_color += 1
        while len(self.depths) > self.queue_size:
            self.depths.popleft()
        return pairs, skipped_color
