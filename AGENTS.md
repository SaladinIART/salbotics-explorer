# Agent instructions: Salbotics Explorer (Explorer 6 + Gecko)

Applies to Codex, Claude Code and any other coding agent working in this repository. This repo is **public**.

## Working rules

1. **One checkpoint per run.** Complete only the next CP in `product/rover/PLAN.md`, then stop and report against its acceptance criteria. Continue only on the owner's explicit go.
2. **Commit every completed CP** with a message that names the CP and decision, e.g. `CP-V3c (D-043): ...`.
3. **Evidence labels** on every number (`docs/EVIDENCE.md`). Keep failed results; never change pass criteria after seeing results without a logged decision.
4. **Decisions:** new entries in `docs/DECISIONS.md` take the next free D-number (next: D-045; numbers are shared with another repository, so ask the owner before numbering).
5. **Safety layers:** firmware safety can only restrict higher layers. Never add a code path that bypasses the e-stop, watchdog or limits (D-042).
6. **Licenses:** reuse only MIT / Apache / BSD / CC-BY code or data, recorded in `references/THIRD_PARTY.md`. No GPL/AGPL or unlicensed code.
7. **Public repo:** no prices for sale, budgets, supplier quotes, orders, customer data, personal details or secrets. They are kept outside this repository. `firmware/src/secrets.h` is git-ignored; never commit it.
8. **Generated CAD** (`cad/rover/out/*.FCStd`, `*.step`, `product/rover/pcb/*.step`, `product/site/model.js`) is never committed; attach milestone copies to a GitHub Release.
9. Frame: X forward, Y left, Z up; millimetres in CAD; SI units in code and data.
