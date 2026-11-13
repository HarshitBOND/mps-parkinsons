---
name: test
description: Run the MPS Parkinsons native unit tests (filters, calibrator, head ID, kinematics, state machine) on the Mac. Use after any change in lib/mps_core.
---
1. Run `.venv/bin/pio test -e native` from the repo root.
2. Report the summary line (N test cases: M succeeded). For each failure, show the test name, the assertion and the likely cause in lib/mps_core.
3. If you changed behaviour on purpose, update the test with a one-line comment explaining why. Never loosen a tolerance just to make a test pass.
