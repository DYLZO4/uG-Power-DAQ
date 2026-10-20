"""Run against an unchanged historian checkout: python test_historian_compat.py PATH_TO_HISTORIAN.

Checks the DAQ2 v2 contract with the new continuous-scan periods and offsets. The firmware's
hardware build independently checks the C header offsets/size; test_daq.c checks scan reduction.
"""
from pathlib import Path
import struct
import sys
import unittest

import numpy as np

historian = Path(__file__).resolve().parents[3] / "uG-Historian"
if __name__ == "__main__" and len(sys.argv) > 1 and not sys.argv[1].startswith("-"):
    historian = Path(sys.argv.pop(1)).resolve()


class HistorianCompatibility(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not (historian / "daq2-ingest" / "daq2.py").is_file():
            raise unittest.SkipTest("provide the historian checkout path to test compatibility")
        sys.path.insert(0, str(historian / "daq2-ingest"))
        import daq2
        cls.decoder = daq2

    def test_continuous_packets(self):
        daq2 = self.decoder
        tai_offset = 37_000_000_000
        first_tai = 1_790_000_000_000_000_000 + tai_offset
        for channels, ranks, accumulation, mode in ((6, 2, 26, 0), (8, 3, 17, 2)):
            with self.subTest(channels=channels):
                frame_ticks = ranks * accumulation * 64
                flags = 3 | (32 | 64 | 128 if channels == 8 else 0)
                ids = [i if i < channels else 255 for i in range(8)]
                offsets = [0, 0, 0, 640, 640, 640, 1280 if channels == 8 else 0,
                           1280 if channels == 8 else 0]
                # Eight-input voltages have already had VN subtracted by the MCU.
                row = [230, 230, 230, 10, 10, 10, 5, 1][:channels]
                values = np.tile(row, (64, 1)).astype("<f4")
                header = struct.pack(
                    "<IHHQQQQHHIIIIIHBBIHH8B8IIII",
                    0x32514144, 2, 128, 0, 0, first_tai, frame_ticks * 10 * 2**32,
                    ranks * accumulation, 64, flags, 1, 520, 1, 1_562_500,
                    channels, ranks, mode, 64, accumulation, 0, *ids, *offsets,
                    frame_ticks, 0, 0)
                self.assertEqual(len(header), 128)
                packet = daq2.decode(header + values.tobytes())
                np.testing.assert_array_equal(packet.values, values)
                times = packet.frame_times(tai_offset)
                np.testing.assert_array_equal(np.diff(times), np.full(63, frame_ticks * 10))
                lines = daq2.raw_lines(packet, "node_test", tai_offset, integer=True)
                self.assertEqual(len(lines), ranks * 64)
                self.assertIn("a=230000i,b=230000i,c=230000i", lines[0])
                self.assertTrue(lines[64].endswith(f" {times[0] + 640}"))
                if channels == 8:
                    self.assertTrue(lines[128].startswith("neutral,node_id=node_test v=5000i,i=1000i"))
                    self.assertTrue(lines[128].endswith(f" {times[0] + 1280}"))
                aggregator = daq2.SecondAggregator("node_test")
                self.assertEqual(aggregator.add(packet, tai_offset), [])
                power = next(line for line in aggregator.flush() if line.startswith("power,"))
                self.assertIn("p_a=2300.000", power)
                self.assertIn("p_total=6900.000", power)


if __name__ == "__main__":
    unittest.main()
