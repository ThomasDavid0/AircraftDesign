---
state: ready
code: none
next: "Agent: propose a J-based propeller model (APC data or QPROP) and a Kv/Rm/I0 motor model; user decides before it is built"
updated: 2026-12-07
---

# Propulsion model: real propeller data and a motor model

`EmpiricalPropeller` is `T·V / 0.6`, so diameter and pitch have no effect and every
power figure scales with 1/0.51 (performance_pipeline_review.md §2.1). This is the
largest uncertainty in power. `LookupPropeller` exists but has no data. Use
J-based Ct/Cp data (APC publishes it) or QPROP for the actual prop at altitude Re,
and add a motor model so the rpm the prop needs can be checked. The MACE0 powered
flights (see [drag-build-up.md](../plans/drag-build-up.md)) give a check on η.
