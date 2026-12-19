import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from tr_controller import (  # noqa: E402
    TrController, can_stand, in_field, q_mul, q_pitch, q_yaw, terrain,
)

Y90 = math.pi / 2


def _rot(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    # q * (0, v) * conj(q)
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def test_tr_terrain_lane_and_ramp():
    # Lajur ground di samping ramp/tangga tetap rata meski ada lookahead capit.
    for y in (-3.0, -1.0, 0.0, 2.0, 4.0):
        assert terrain(4.6, y, Y90) == 0.0
        assert terrain(-4.6, y, Y90) == 0.0
    # Ramp dan platform L1 mengikuti ketinggian medan.
    assert terrain(3.5, -1.3, Y90) == 0.6
    assert terrain(3.5, 2.0, Y90) > 0.1
    assert terrain(3.5, -2.4, Y90) > 0.2


def test_sky_team_color_top_orientation():
    # Sky lokal: setengah merah di -x, biru di +x. Setelah flip tim, sumbu
    # warna tim harus menunjuk +z (atas) untuk semua yaw robot.
    for yaw in (0.0, Y90, math.pi, -Y90):
        q_blue = q_mul(q_yaw(yaw), q_pitch(-math.pi / 2))
        bx, by, bz = _rot(q_blue, (1.0, 0.0, 0.0))
        assert bz > 0.999
        q_red = q_mul(q_yaw(yaw), q_pitch(math.pi / 2))
        rx, ry, rz = _rot(q_red, (-1.0, 0.0, 0.0))
        assert rz > 0.999


def test_earth_columns_pair_bottom_top():
    dummy = object.__new__(TrController)
    dummy.objs = {
        "earth_biru_1": (4.96, 4.96, 0.176, 0.0),
        "earth_biru_2": (4.96, 4.96, 0.527, 0.0),
        "earth_biru_3": (5.32, 5.32, 0.176, 0.0),
        "earth_biru_4": (5.32, 5.32, 0.527, 0.0),
        "earth_merah_1": (-4.96, 4.96, 0.176, 0.0),
    }
    cols = TrController._earth_columns(dummy, "biru")
    assert len(cols) == 2
    for col in cols:
        bottom, top = col["ids"]
        assert dummy.objs[bottom][2] < dummy.objs[top][2]


def test_tr_area_bounds_and_no_wall_climb():
    # Tidak boleh keluar lapangan 11x11 m (proyeksi badan tetap di dalam pagar).
    assert in_field(5.15, -5.15, Y90)
    assert not in_field(5.30, -5.15, Y90)
    assert not in_field(-5.30, 0.0, Y90)
    # TR hanya boleh di ground / jalur akses Transfer Area, bukan L1/L2 lain.
    assert can_stand(4.60, -1.30, Y90)       # ground lane timur
    assert not can_stand(4.00, -1.30, Y90)   # badan menabrak sisi strip tinggi
    assert not can_stand(2.50, 0.00, Y90)    # tengah L1 terlarang
    assert not can_stand(0.00, 3.20, Y90)    # badan menembus dinding utara L1
    assert can_stand(0.00, 4.00, Y90)        # ground area pilar Mustika
    assert can_stand(3.50, 2.80, Y90)        # mulut ramp
    assert can_stand(3.50, -1.30, Y90)       # Transfer Area
    # Dari ground di samping strip tinggi, terrain tidak ikut terangkat.
    assert terrain(4.40, -1.30, Y90) == 0.0
    assert abs(terrain(3.50, -1.30, Y90) - 0.60) < 1e-9
