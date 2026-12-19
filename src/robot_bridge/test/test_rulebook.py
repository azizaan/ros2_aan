from robot_bridge.rulebook import RulebookScorer


def test_transfer_points_once_per_block_and_team():
    s = RulebookScorer()
    assert s.record_transfer("e1", "red", kind="earth")
    assert not s.record_transfer("e1", "red")
    assert s.record_transfer("s1", "blue", kind="sky")
    assert not s.record_transfer("s1", "blue")
    score = s.score()
    assert score["red"]["transfer"] == 5
    assert score["blue"]["transfer"] == 5
    assert score["red"]["total"] == 5
    assert score["blue"]["total"] == 5
    assert s.winner() is None


def test_complete_tower_and_sanctuary_and_mustika():
    s = RulebookScorer()
    # Tower 1 L1 exclusive: Earth 10 + 20, Sky 40 = 70
    s.place_earth("e1", "red", spot="L1-A", level=1, layer=1)
    s.place_earth("e2", "red", spot="L1-A", level=1, layer=2)
    s.place_sky("s1", spot="L1-A", level=1, top_color="red")
    assert s.complete_tower_count("red") == 1
    assert not s.sanctuary_fulfilled("red")
    # Tower 2 L2 shared: Earth 20 + 40, Sky 80 = 140
    s.place_earth("e3", "red", spot="L2-S", level=2, layer=1, shared=True)
    s.place_earth("e4", "red", spot="L2-S", level=2, layer=2, shared=True)
    s.place_sky("s2", spot="L2-S", level=2, top_color="red", shared=True)
    assert s.complete_tower_count("red") == 2
    assert s.sanctuary_fulfilled("red")
    assert not s.sanctuary_fulfilled("blue")
    assert s.enshrine_mustika("red")
    assert not s.enshrine_mustika("red")  # only first Mustika valid
    score = s.score("red")
    assert score["earth"] == 90
    assert score["sky"] == 120
    assert score["mustika"] == 250
    assert score["total"] == 460
    assert score["l2_blocks"] == 3 and score["l1_blocks"] == 3
    assert s.winner() == "red"


def test_shared_requirement_for_sanctuary_and_latch():
    s = RulebookScorer()
    for spot in ("A", "B"):
        s.place_earth(f"{spot}1", "red", spot=spot, level=1, layer=1)
        s.place_earth(f"{spot}2", "red", spot=spot, level=1, layer=2)
        s.place_sky(f"{spot}s", spot=spot, level=1, top_color="red")
    # Dua menara L1 eksklusif (tidak shared) belum memenuhi Sanctuary.
    assert not s.sanctuary_fulfilled("red")
    # Tambahkan menara shared ketiga -> latch permanen.
    s.place_earth("C1", "red", spot="C", level=1, layer=1, shared=True)
    s.place_earth("C2", "red", spot="C", level=1, layer=2, shared=True)
    s.place_sky("Cs", spot="C", level=1, top_color="red", shared=True)
    assert s.sanctuary_fulfilled("red")
    s.remove_block("Cs")
    assert s.sanctuary_fulfilled("red")


def test_sky_flip_color_and_none_keeps_last_team():
    s = RulebookScorer()
    s.place_earth("e1", "blue", spot="S", level=2, layer=1, shared=True)
    s.place_earth("e2", "red", spot="S", level=2, layer=2, shared=True)
    s.place_sky("s1", spot="S", level=2, top_color="red", shared=True)
    sc = s.score()
    # Earth milik penempat masing-masing, Sky milik merah.
    assert sc["red"]["earth"] == 40 and sc["red"]["sky"] == 80
    assert sc["blue"]["earth"] == 20 and sc["blue"]["sky"] == 0
    # Biru flip Sky -> poin Sky pindah ke biru; Earth tetap milik masing-masing.
    s.flip_sky("s1", "blue")
    sc = s.score()
    assert sc["red"]["sky"] == 0 and sc["blue"]["sky"] == 80
    assert sc["red"]["earth"] == 40 and sc["blue"]["earth"] == 20
    # Tidak ada warna tim di atas: poin tetap pada tim terakhir (biru).
    s.flip_sky("s1", None)
    assert s.score("blue")["sky"] == 80
    assert s.complete_tower_count("blue") == 0


def test_held_object_excluded_at_end_and_mustika_requires_sanctuary():
    s = RulebookScorer()
    s.record_transfer("e1", "red", kind="earth")
    s.place_earth("e1", "red", spot="A", level=1, layer=1)
    s.mark_held_at_end("e1")
    sc = s.score("red")
    assert sc["transfer"] == 5
    assert sc["earth"] == 0
    assert not s.enshrine_mustika("red")
    # Tanpa sanctuary, Mustika tidak valid.
    s2 = RulebookScorer()
    assert not s2.enshrine_mustika("blue")
    assert s2.score("blue")["mustika"] == 0


def test_tie_breakers():
    s = RulebookScorer()
    # Skor sama-sama 0, tidak ada mustika/sky/L2/L1 -> draw.
    assert s.winner() is None
    # Blue punya satu Earth L1 (10), red juga 10, tapi red punya satu earth L2?
    s.place_earth("r1", "red", spot="R", level=1, layer=1)
    s.place_earth("b1", "blue", spot="B", level=1, layer=1)
    assert s.score()["red"]["total"] == 10 == s.score()["blue"]["total"]
    assert s.winner() is None
    # Tambah Earth L2 shared hanya untuk blue -> total beda.
    s.place_earth("b2", "blue", spot="BS", level=2, layer=1, shared=True)
    assert s.winner() == "blue"


def test_sequence_validation():
    s = RulebookScorer()
    try:
        s.place_earth("e1", "red", spot="A", level=1, layer=2)
        assert False, "layer 2 tanpa layer 1 harus error"
    except ValueError:
        pass
    s.place_earth("e1", "red", spot="A", level=1, layer=1)
    try:
        s.place_sky("s1", spot="A", level=1, top_color="red")
        assert False, "sky tanpa 2 earth harus error"
    except ValueError:
        pass
