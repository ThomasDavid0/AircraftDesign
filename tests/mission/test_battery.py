import numpy as np
import pandas as pd
from pytest import approx

from acdesign.mission.battery import Battery, fit_resistance

PACK = Battery(4, 6.6, 0.04, reserve=0.2)


def test_voltage_and_energy_of_a_4s_pack():
    assert PACK.open_circuit(1.0) == approx(16.8)
    assert PACK.voltage(1.0, 10) == approx(16.8 - 0.4)
    assert 6.6 * 4 * 3.6 < PACK.energy < 6.6 * 4 * 3.9
    assert PACK.energy_between(0, 1) == approx(PACK.energy, rel=1e-3)
    assert PACK.soc_from_voltage(PACK.open_circuit(0.55)) == approx(0.55, abs=1e-3)


def test_current_for_a_power_and_the_limit():
    I, ok = PACK.current(np.array([150.0, 1e5]), 0.8)
    assert ok.tolist() == [True, False]
    assert PACK.voltage(0.8, I[0]) * I[0] == approx(150)


def test_discharge_and_charge_steps():
    r = PACK.step(0.8, 150.0, 60.0)
    assert r["energy"] == approx(150 / 60) and r["spilled"] == 0
    assert r["soc"] == approx(0.8 - r["current"] * 60 / 3600 / 6.6)
    c = PACK.step(0.8, -100.0, 60.0)
    assert c["current"] < 0 and c["soc"] > 0.8 and c["energy"] == approx(-100 / 60)


def test_a_full_pack_spills_the_solar_power():
    c = PACK.step(0.9999, -100.0, 60.0)
    assert c["soc"] == approx(1.0)
    assert 0 < -c["energy"] < 100 / 60
    assert c["spilled"] == approx(100 + c["energy"] * 60, rel=1e-6)


def test_fit_resistance():
    rng = np.random.default_rng(0)
    t = np.arange(0, 600, 0.1)
    current = 10 + 8 * np.sin(t / 3)
    soc = 0.9 - t / 6000
    s = pd.DataFrame(dict(t=t, current=current, voltage=PACK.voltage(soc, current) + rng.normal(0, 0.02, len(t))))
    r = fit_resistance(s)
    assert r["resistance"] == approx(0.04, rel=0.05) and r["n"] == 10
