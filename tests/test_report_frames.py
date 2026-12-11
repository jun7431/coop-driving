"""scripts/report_frames.py: frame list validation, frame choice and crop."""
import json
import sys
from pathlib import Path

import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import report_frames  # noqa: E402
import report_gifs  # noqa: E402

GOOD = {"png": "a", "gif": "case/before.gif", "time": 1.0}


def write(tmp_path, entries):
    path = tmp_path / "list.json"
    path.write_text(json.dumps(entries))
    return path


def test_shipped_list_is_valid_and_uses_the_case_gifs():
    entries = report_frames.load_list(report_frames.DEFAULT_LIST)
    cases = report_gifs.load_list(Path(report_gifs.__file__).resolve().parent / "report_case_gifs.json")
    made = {f"{c['name']}/{side}.gif" for c in cases for side in report_gifs.SIDES}
    assert {e["gif"] for e in entries} <= made


@pytest.mark.parametrize("entries", [
    [],
    [{"png": "a", "gif": "x.gif"}],
    [GOOD | {"extra": 1}],
    [GOOD | {"png": "a/b"}],
    [GOOD, GOOD],
    [GOOD | {"gif": "/abs/x.gif"}],
    [GOOD | {"gif": "../x.gif"}],
    [GOOD | {"time": -0.1}],
    [GOOD | {"time": "1.0"}],
    [GOOD | {"time": True}],
])
def test_invalid_lists_are_rejected(tmp_path, entries):
    with pytest.raises(ValueError):
        report_frames.load_list(write(tmp_path, entries))


@pytest.mark.parametrize("time, index", [(0.0, 0), (1.2, 12), (1.4, 14), (1.8, 18), (4.0, 40)])
def test_frame_index_is_the_planning_cycle(time, index):
    assert report_frames.frame_index(time, 0.1) == index


def make_gif(path, n, height):
    frames = [Image.new("RGB", (8, height), (20 * i, 0, 0)) for i in range(n)]
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=100)


def test_frame_is_chosen_and_cut_to_the_top(tmp_path):
    gif = tmp_path / "x.gif"
    make_gif(gif, 5, report_frames.CROP_HEIGHT_PX + 50)
    target = tmp_path / "out" / "a.png"
    report_frames.write_frame(gif, 3, target)
    image = Image.open(target)
    assert image.size == (8, report_frames.CROP_HEIGHT_PX)
    assert image.getpixel((0, 0)) == (60, 0, 0)


def test_missing_frame_or_short_gif_is_rejected(tmp_path):
    gif = tmp_path / "x.gif"
    make_gif(gif, 3, report_frames.CROP_HEIGHT_PX + 50)
    with pytest.raises(ValueError):
        report_frames.write_frame(gif, 3, tmp_path / "a.png")
    short = tmp_path / "short.gif"
    make_gif(short, 3, report_frames.CROP_HEIGHT_PX - 1)
    with pytest.raises(ValueError):
        report_frames.write_frame(short, 0, tmp_path / "b.png")
