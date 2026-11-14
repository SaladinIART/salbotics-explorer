"""CP-P10: the shareable build manual page covers every stage, cable and picture and stays self-contained."""
import importlib.util
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("make_page", ROOT / "product" / "rover" / "manual" / "make_page.py")
M = importlib.util.module_from_spec(spec)
spec.loader.exec_module(M)
PAGE = M.page()


def test_every_stage_and_cable_is_on_the_page():
    for st, name in M.HB.STAGES.items():
        assert f'id="stage-{st}"' in PAGE and M.E(name) in PAGE
        assert st in M.STAGE_PICS
    for c in M.W.cables():
        assert f"<span class=tag>{M.E(c['tag'])}</span>" in PAGE, c["tag"]


def test_pictures_are_embedded_and_all_step_pictures_used():
    used = {p for pics in M.STAGE_PICS.values() for p in pics}
    step_pics = {p.name for p in (ROOT / "product" / "rover" / "manual" / "img").glob("*.png")} - {
        "line_pack.png", "forklift_pack.png", "steering_bogie.png", "offroad_axle.png",
        "offroad_robot.png"}  # packs have their own chapters
    assert used == step_pics
    assert PAGE.count("data:image/png;base64,") == len([p for pics in M.STAGE_PICS.values() for p in pics])


def test_page_is_self_contained():
    urls = set(re.findall(r'https?://[^"\s)]+', PAGE))
    assert all(u.startswith(("https://fonts.googleapis.com", "https://fonts.gstatic.com")) for u in urls), urls
    assert "<title>Salbotics Robot Build Manual</title>" in PAGE
    assert not re.search(r"rover|torquelab", re.sub(r"product/rover/[\w./]+", "", PAGE), re.I)
