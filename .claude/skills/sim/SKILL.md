---
name: sim
description: Run the software-in-the-loop tremor simulation (synthetic Parkinson's patient -> firmware Controller -> motor model) and report tip-tremor reduction per head pose. Use after changing filters, Stabilizer, Controller, kinematics or the head table.
---
1. Run `.venv/bin/python sim/run_sim.py` (optional `--scenario spoon|cup|spoon_tilted`, `--f0 <Hz>`, `--amp <deg>`).
2. Also run one off-nominal patient: `--f0 7 --amp 2` and `--f0 4 --amp 5`.
3. Report a table: scenario, rigid mm rms, stabilised mm rms, % reduction, voluntary dB.
4. Read at least one PNG in sim/out/ and check it visually: the blue (stabilised) trace must follow the slow motion of the red trace without the 4-7 Hz ripple, and the joints must not sit at their limits all the time.
5. Pass criteria: reduction better than -10 dB; voluntary passthrough within 1 dB for non-level-hold heads. If they fail, say so plainly; do not tune the plant model to hide it.
6. If you add a scenario, add it to SCENARIOS in sim/run_sim.py and to the result table in CLAUDE.md section 2.
