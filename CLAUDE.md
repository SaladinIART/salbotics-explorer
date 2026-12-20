# Claude Code notes for Salbotics Explorer

Follow [AGENTS.md](AGENTS.md); it is the single source of rules for every agent here.

- Plan and next step: `product/rover/PLAN.md`
- Python checks: `cd base_station && python -m pytest -q`
- Firmware host tests on Windows: put `firmware/tools/zigcc` first on PATH, then `python -m platformio test -d firmware -e native`
- FreeCAD headless: `"C:/Tools/FreeCAD 1.1/bin/python.exe"`
- Generated CAD outputs stay in `cad/rover/out/` (not in git; rebuilt by the scripts, milestone copies on GitHub Releases)
