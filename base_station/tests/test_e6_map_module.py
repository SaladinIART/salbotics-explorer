"""CP-L6 (D-049): the lidar module's electronics (product/rover/e6_map_module.py) against its page, the e-stop and the base robot's lists."""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = ROOT / "product" / "rover"
sys.path.insert(0, str(R))
import e6_estop as E  # noqa: E402
import e6_map_module as MM  # noqa: E402

DOC = (R / "E6_MAP_PACK.md").read_text(encoding="utf-8")


def test_the_ratings_pass_are_current_and_match_the_page():
    b = MM.build()
    assert b == json.loads(MM.OUT.read_text(encoding="utf-8")), "run python product/rover/e6_map_module.py"
    assert b["checks"]["all_ok"] and len(b["checks"]["rows"]) == 7
    for r in b["checks"]["rows"]:
        cells = [c.strip() for c in next(x for x in DOC.splitlines() if x.startswith(f"| {r['check']} |")).strip("|").split("|")]
        assert (float(cells[1].split()[0]), float(cells[2].split()[0])) == (r["have"], r["need"]), r["check"]
    s = b["sums"]
    assert f"{s['avg_pack_w']} W, {s['avg_pack_a']} A" in DOC and f"{s['run_h_with']} h instead of {s['run_h_without']} h" in DOC
    assert f"{s['wifi_bytes_per_s'] / 1000:.0f} kB and {s['wifi_packets_per_s']} packets a second" in DOC


def test_it_hangs_before_the_estop_relay_and_off_the_coil_circuit():
    wiring = MM.__doc__.split("\n\n")[2]
    assert "main switch (20 A DC) --+-- K1 contact 30-87" in wiring and "+-- FM 1 A -- plug" in wiring
    module = wiring[wiring.index("FM 1 A"):]
    assert "node A" not in module and "node B" not in module and "87" not in module
    assert "node A -- K2 NO contact -- node B" in E.__doc__                     # the e-stop circuit is the one of D-042
    assert MM.FM_A[0] == E.F2_A[0]                                              # one spare fuse for both


def test_every_number_says_where_it_comes_from():
    for part in (MM.LIDAR, MM.BOARD, MM.REG, MM.D1, MM.WIFI):
        for v in part.values():
            assert isinstance(v, str) or re.match(r"Supplier-published|Assumption|Design|Owner|Calculated|feeding", v[1]), v


def test_the_base_robot_knows_nothing_of_it():
    for f in ("rover2_bom.csv", "e6_cables.csv", "e6_io_list.json", "e6_harness.json"):
        text = (R / f).read_text(encoding="utf-8")
        assert not re.search(r"D500|XIAO|D24V10F5|lidar", text, re.I), f
