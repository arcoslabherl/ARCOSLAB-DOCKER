from television_teleop.timing import TimingStats


def test_take_gives_count_mean_max_and_resets():
    s = TimingStats()
    for v in (0.010, 0.020, 0.060):
        s.add(v)
    assert s.take() == (3, 0.030, 0.060)
    assert s.take() == (0, 0.0, 0.0)
