---
state: needs-decision
code: none
next: "User: confirm the props and motors MACE0 flies and the ones MACE2 would use (make, model, or Kv/Rm/I0)"
updated: 2026-12-07
---

# Propulsion hardware for MACE0 and MACE2

The [propulsion model](../plans/propulsion-model.md) is being built with placeholder
hardware: APC Thin Electric props of the named sizes and catalogue motors. To replace
them, it needs:

- MACE0: the two 12×6 props (make and model) and the motors (model, or Kv, Rm, I0),
  plus the ESC and pack. This is needed before the model can be checked against the
  powered flights (overall η about 0.47).
- MACE2: whether the 16×10 and 21×12 are particular props (APC E, folding, Mejzlik),
  and which motors.

Once the hardware is known, revisit the MACE0 efficiency gap (0.47 flown, 0.65 modelled with
the preliminary model; [propulsion-model.md](../plans/propulsion-model.md), "The MACE0 gap"):
rerun the powered windows with the DC motor model, then decide between leaving the warning,
an installed-efficiency calibration (about 0.73) or a wider band. The user chose to leave it
for now (2026-12-07).

Update 2026-12-26: the gap no longer waits for this. About half of it is the props being lightly loaded, the electronics and part-load motors,
and the rest can be fitted to the flights ([mace0-performance-gap.md](../plans/mace0-performance-gap.md)).
The hardware would still replace the assumed motors there.
