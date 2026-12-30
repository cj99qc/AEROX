from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from aerox_core.evidence.crossing_score import score


class CrossingScoreTests(unittest.TestCase):
    def test_between_sample_crossing_and_capture_errors(self):
        header = "elapsed_s,drone_id,world_east_m,world_north_m,world_up_m,action\n"
        first = "0,px4_1,-3,0,1,CLEAR\n0,px4_2,3,0,1,YIELD_HOLD\n"
        second = "0.2,px4_1,3,0,1,CLEAR\n0.2,px4_2,-3,0,1,CLEAR\n"
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "trace.csv"
            path.write_text(header + first + second)
            self.assertEqual(score(path)["minimum_linear_interpolation_m"], 0)
            for invalid in ("", first, first + first, second + first,
                            first + second.replace("0.2", "1.0"),
                            first + second.replace("-3", "nan")):
                path.write_text(header + invalid)
                with self.assertRaises(ValueError):
                    score(path)
