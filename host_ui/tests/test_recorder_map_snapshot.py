from host_ui.app.recorder import Recorder
from host_ui.app.types import GridMap


def test_recording_saves_unique_content_addressed_maps(tmp_path):
    recorder = Recorder(tmp_path)
    session = recorder.start()
    grid = GridMap(3, 2, 0.1, (-0.1, -0.1, 0.2))

    first = recorder.write_map_snapshot(grid)
    duplicate = recorder.write_map_snapshot(grid)
    assert first == duplicate
    assert (session / first["path"]).is_file()

    grid.set(1, 1, 100)
    changed = recorder.write_map_snapshot(grid)
    assert changed["sha256"] != first["sha256"]
    assert (session / changed["path"]).is_file()
    assert len(list((session / "maps").glob("*.json"))) == 2
    recorder.stop()
