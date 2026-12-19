import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from br_sim_driver import ramp_stairs, terrain  # noqa: E402

Y90 = math.pi / 2


def test_flat_lane_beside_ramp_and_stairs_is_ground():
    # Lajur awal BR biru (x=4.35) harus tetap di lantai, tidak ikut naik
    # karena footprint menyentuh ramp/tangga di x 3..4.
    for y in (-3.0, -2.5, -1.5, -0.8, 0.0, 1.0, 2.5, 3.3):
        assert terrain(4.35, y, math.pi / 2) == 0.0
    assert terrain(-4.35, -1.5, math.pi / 2) == 0.0


def test_ramp_height_tracks_higher_axle_without_old_lookahead():
    # Mengikuti roda yang lebih tinggi di ramp (offset roda 0.18 m), bukan
    # look-ahead footprint 0.41 m yang dulu mengangkat berlebih.
    for y in (2.5, 2.0, 1.0, 0.0, -0.4, -0.8):
        h = terrain(3.5, y, Y90)
        expected = ramp_stairs(y - 0.18)
        assert abs(h - expected) < 1e-9
        assert abs(h - ramp_stairs(y)) <= 0.031


def test_stairs_landing_l1_and_l2():
    assert terrain(3.5, -2.55, Y90) == 0.30  # roda depan sudah di undakan berikutnya
    assert terrain(3.5, -1.30, Y90) == 0.60
    assert terrain(2.20, -1.15, Y90) == 0.60
    assert terrain(1.78, 0.0, math.pi) == 0.60
    assert terrain(1.26, 0.0, math.pi) == 0.90
    assert terrain(4.50, -1.30, Y90) == 0.0


def test_wheel_overlap_at_l1_edge_lifts_before_collision():
    # Pusat di ramp/landing dekat bibir L1 (x=3): roda sudah di atas L1
    # sehingga tinggi harus >= 0.6 agar tidak menabrak dinding L1.
    assert terrain(3.26, -0.77, Y90) >= 0.6


def test_terrain_symmetric_for_red_and_blue():
    for y in (3.3, 2.0, 0.5, -0.5, -1.15):
        assert terrain(3.5, y, Y90) == terrain(-3.5, y, Y90)
    assert terrain(1.26, 0.0, math.pi) == terrain(-1.26, 0.0, 0.0) == 0.9
