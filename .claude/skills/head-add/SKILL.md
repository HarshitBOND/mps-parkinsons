---
name: head-add
description: Add a new detachable head type (e.g. bowl spoon, key holder) - pick its ID resistor, set mass/CoM/limits/default pose, check motor torque, update tests and docs.
---
Ask for (or estimate): head name, total mass incl. payload (kg), unbalanced CoM offset from the joint-3 axis (m), whether it should stay level (liquids), default pose (deg per joint).
1. Pick a free E24 resistor between 1k and 47k that is >= 12 % away (ratio) from every value already in kTable (lib/mps_core/src/HeadId.cpp), and keep its ADC voltage below 3.0 V: V = 3.3*R/(R+10k).
2. Add the HeadType enum value (HeadId.h) and the kTable row. The voltage limit must be <= 5 V (SVPWM on an empty 3S pack).
3. Torque check: m*9.81*com must be < 0.6 * 0.068*Vlimit/R_phase. If it fails, tell the user the head must be balanced (CoM nearer the axis / counterweight) or made lighter. Never just raise the voltage limit.
4. Large bends go on joint 3 (q3); joint 2 must stay away from +/-90 deg (gimbal lock).
5. Run /test (the table tests cover every row automatically) and /sim if the head is unusual.
6. Add the row to the resistor tables in CLAUDE.md section 4 and hardware/WIRING.md.
