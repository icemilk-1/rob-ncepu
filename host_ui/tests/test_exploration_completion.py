from host_ui.app.exploration_completion import CompletionEvidence


def test_cached_frames_and_control_ticks_cannot_complete():
    evidence = CompletionEvidence()
    for now in range(30):
        assert not evidence.observe(now, "room", 100)
    assert evidence.updates == 1


def test_three_new_frames_need_ten_seconds_and_same_map():
    evidence = CompletionEvidence()
    assert not evidence.observe(0, "room", 100)
    assert not evidence.observe(1, "room", 101)
    assert not evidence.observe(2, "room", 102)
    assert evidence.observe(10, "room", 102)
    assert not evidence.observe(11, "another room", 103)
    assert evidence.updates == 1


def test_invalid_or_regressed_source_time_cannot_prove_completion():
    evidence = CompletionEvidence()
    for stamp in (None, float("nan"), float("inf"), -1, 0):
        assert not evidence.observe(0, "room", stamp)
    assert not evidence.observe(1, "room", 100)
    assert not evidence.observe(2, "room", 101)
    assert not evidence.observe(12, "room", 99)
    assert evidence.updates == 0
    assert not evidence.observe(13, "room", 100)


def test_invalid_last_frame_discards_previously_accumulated_evidence():
    for stamp in (None, float("nan"), float("inf"), 0, True):
        evidence = CompletionEvidence()
        for now in range(3):
            assert not evidence.observe(now, "room", 100 + now)
        assert not evidence.observe(10, "room", stamp)
        assert evidence.updates == 0
