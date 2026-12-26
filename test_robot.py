import unittest
from robot import *

class Tests(unittest.TestCase):
    def setUp(self):self.o=Odometry()
    def test_frame_roundtrip(self):
        f=Frame(1,-120,120,400,7800);self.assertEqual(f,decode(encode(f)))
    def test_crc_rejects(self):
        p=bytearray(encode(Frame(1,1,1,400,7800)));p[5]^=1
        with self.assertRaises(ValueError):decode(p)
    def test_short_frame(self):
        with self.assertRaises(ValueError):decode(b"RT")
    def test_forward(self):
        r=self.o.update(encode(Frame(1,360,360,700,7800)))
        self.assertAlmostEqual(r["x_m"],2*math.pi*.0325);self.assertAlmostEqual(r["y_m"],0)
    def test_reverse(self):
        r=self.o.update(encode(Frame(1,-360,-360,700,7800)))
        self.assertLess(r["x_m"],0)
    def test_in_place_rotation(self):
        r=self.o.update(encode(Frame(1,-248,248,700,7800)))
        self.assertAlmostEqual(r["x_m"],0);self.assertAlmostEqual(r["heading_deg"],89.5556,places=3)
    def test_arc(self):
        r=self.o.update(encode(Frame(1,180,360,700,7800)))
        self.assertGreater(r["x_m"],0);self.assertGreater(r["y_m"],0);self.assertGreater(r["heading_deg"],0)
    def test_gap_and_duplicate(self):
        self.o.update(encode(Frame(1,0,0,700,7800)))
        for seq in (1,3):
            with self.assertRaises(ValueError):self.o.update(encode(Frame(seq,0,0,700,7800)))
    def test_flags(self):
        r=self.o.update(encode(Frame(1,0,0,150,7000)))
        self.assertEqual(r["flags"],"NEAR_OBSTACLE;LOW_BATTERY")
    def test_invalid_geometry_and_reading(self):
        with self.assertRaises(ValueError):Odometry(track=0)
        with self.assertRaises(ValueError):self.o.update(encode(Frame(1,0,0,6000,8000)))

if __name__=="__main__":unittest.main()
