# Host tests on Windows without gcc

`pio test -e native` needs a desktop C/C++ compiler. CI (Ubuntu) has gcc; on Windows these wrappers point
PlatformIO's `gcc` / `g++` / `ar` / `ranlib` at Zig's clang (CP-P6, owner approved `pip install ziglang`).

PowerShell, from the repo root:

    python -m pip install --user ziglang
    $env:PATH = "$PWD\firmware\tools\zigcc;$env:PATH"
    & "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" test -d firmware -e native

The first run builds Zig's cache (a few minutes); later runs take about 1-2 minutes for all tests.
