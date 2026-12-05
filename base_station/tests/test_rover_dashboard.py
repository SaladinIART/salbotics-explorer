"""CP-P7 (D-023): the phone dashboard page must match the firmware: embedded copy current, works offline, sends
only commands the robot accepts from a phone, reads only telemetry keys the robot sends, drives fast enough to
beat the 300 ms link-loss stop."""
import importlib.util
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
WEB = ROOT / "firmware" / "web"
SRC = ROOT / "firmware" / "lib" / "rover_core" / "src"
HTML = (WEB / "dashboard.html").read_text(encoding="utf-8")
JS = re.search(r"<script>(.*)</script>", HTML, re.S).group(1)
CONSOLE = (SRC / "rover_console.h").read_text(encoding="utf-8")
WEBH = (SRC / "rover_web.h").read_text(encoding="utf-8")
MAIN = (ROOT / "firmware" / "lib" / "SalboticsRobot" / "src" / "SalboticsRobot.cpp").read_text(encoding="utf-8")
CONFIG = (SRC / "rover_config.h").read_text(encoding="utf-8")

spec = importlib.util.spec_from_file_location("embed", WEB / "embed.py")
EMBED = importlib.util.module_from_spec(spec)
spec.loader.exec_module(EMBED)


def test_embedded_copy_is_current():
    assert EMBED.OUT.read_text(encoding="utf-8") == EMBED.header(HTML)
    assert len(HTML.encode("utf-8")) < 20_500          # one small page: loads fast over the robot's hotspot (CP-V8a: +Reset)


def test_page_works_without_internet():
    # The phone is on the robot's hotspot: no CDN, no web fonts, no external links.
    assert not re.search(r"https?://", HTML)          # the only address is the robot's own ws:// + location.host
    assert "<script src" not in HTML and "<link" not in HTML


def sent_words():
    lines = re.findall(r'send\("([a-z]+)', JS) + re.findall(r'data-cmd="([a-z]+)', HTML)
    for pair in re.findall(r'send\(\w+ \? "([a-z]+)" : "([a-z]+)"\)', JS):   # send(you ? "release" : "take")
        lines += list(pair)
    return set(lines)


def test_page_sends_only_commands_a_phone_may_use():
    words = sent_words()
    assert {"rc", "stop", "take", "release", "go", "turn", "square", "home", "obst", "spid", "lpid", "lgo",
            "fork", "fhome", "job"} <= words
    allowed_cmds = set(re.findall(r"case Cmd::(k\w+):", WEBH.split("inline bool web_allowed")[1].split("default:")[0]))
    word_to_cmd = {"rc": "kRemote", "stop": "kStop", "go": "kGo", "turn": "kTurn", "square": "kSquare",
                   "home": "kHome", "obst": "kObstacle", "spid": "kSpeedPid", "lpid": "kLinePid", "lgo": "kLineGo",
                   "fork": "kFork", "fhome": "kForkHome", "job": "kJob", "reset": "kReset", "setup": "kSetup"}
    for w in words - {"take", "release"}:
        assert f'!strcmp(w, "{w}")' in CONSOLE, w                    # the console parser knows it
        assert word_to_cmd[w] in allowed_cmds, w                       # and a phone may send it
    assert '!strcmp(m.line, "take")' in MAIN and '!strcmp(m.line, "release")' in MAIN


def test_page_reads_only_keys_the_robot_sends():
    keys = set(re.findall(r"\bd\.(\w+)", JS))
    sent = set(re.findall(r'\\"(\w+)\\":', WEBH))
    assert keys <= sent, keys - sent


def test_drive_lines_beat_the_link_loss_stop():
    every_ms = int(re.search(r'send\("rc " \+ drive\[0\] \+ " " \+ drive\[1\]\), (\d+)\)', JS).group(1))
    hold_ms = int(re.search(r"kRemoteHoldMs = (\d+);", CONFIG).group(1))
    assert every_ms * 3 <= hold_ms                       # 2 lost frames in a row still do not stop the robot
    assert 'send("stop")' in JS.split("pad.onpointerup")[1]   # letting go stops at once


def test_any_phone_can_stop():
    assert "// any phone may stop the robot" in JS
    body = MAIN.split("void handle_phone(")[1].split("\n}\n")[0]
    assert body.index("Cmd::kStop") < body.index("may_drive")   # STOP is handled before the driver check


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_page_script_runs_on_telemetry():
    r = subprocess.run(["node", str(WEB / "smoke_test.js")], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    assert "dashboard smoke OK" in r.stdout


def const(name):
    return float(re.search(r"\b" + name + r"\s*=\s*([\d.]+)f?;", CONFIG).group(1))



def test_forklift_card_matches_the_lift():
    """CP-F2: presets and slider inside the lift's range; Carry is high enough to ramp stops; card only with a forklift."""
    top, raised, travel = const("kLiftMaxTargetMm"), const("kForkRaisedMm"), const("kLiftTopMm")
    presets = {b: float(mm) for mm, b in re.findall(r'data-fork="(\d+)">(\w+)<', HTML)}
    assert presets == {"Down": 0.0, "Carry": 20.0, "Top": top}
    assert presets["Carry"] > raised                     # carrying with a load: stops ramp down (FORKLIFT.md rule 1)
    assert presets["Carry"] == const("kCarryMm")         # CP-F5: above Carry the speed cap starts
    assert re.search(rf'id="fmm" min="0" max="{top:.0f}"', HTML)
    assert f"L.h / {travel:.0f} * 100" in JS               # the bar is the full travel
    assert '$("fmm").onchange = () => send("fork "' in JS  # one target on release, not a stream of commands
    assert '<div class="card" id="fk" hidden>' in HTML       # hidden until telemetry shows a lift or a bogie
    assert '"strim' not in JS                               # servo trim stays on the console
    assert '"service' not in JS                             # service mode stays on the console (CP-F6)


def test_job_controls_match_the_firmware():
    """CP-F8: the Auto job's buttons send the console's job words, its fields use the job's limits."""
    console = (SRC / "rover_console.h").read_text(encoding="utf-8")
    subs = set(re.findall(r'data-job="(\w+)"', HTML))
    assert subs == {"pause", "resume", "take", "stop"}
    assert '{"pause", "resume", "stop", "take"}' in console
    for name, lo, hi in (("ja", 10, 100), ("jt", -180, 180), ("jd", 0, 100)):
        assert re.search(rf'id="{name}" min="{lo}" max="{hi}"', HTML), name
    for name, default in (("ja", "kJobApproachCm"), ("jt", "kJobTurnDeg"), ("jd", "kJobDropCm")):
        assert re.search(rf'id="{name}" [^>]*value="{const(default):.0f}"', HTML), name
    job_h = (SRC / "rover_job.h").read_text(encoding="utf-8")
    for st in ("warning", "running", "paused", "retriable", "taken over"):    # the page's active states are the job's
        assert f'"{st}"' in job_h and f'"{st}"' in JS, st
