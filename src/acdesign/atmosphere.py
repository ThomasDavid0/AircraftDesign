import numpy as np
import pandas as pd
from importlib.resources import files



class Atmosphere:
    atm = pd.read_csv(files('acdesign.data') / 'atmosphere.csv').astype(float).set_index("h")
    R = 287.058
    GAMMA = 1.4

    def __init__(self, T , p, v, k, c):
        """T in K, p in Pa, v kinematic viscosity in 1e-5 m^2/s (as in the table)."""
        self.T = T
        self.p = p
        self.v = v
        self.k = k
        self.c = c
        self.rho = self.p / (Atmosphere.R * self.T)
        self.mu = self.v * 1e-5 * self.rho  # dynamic viscosity, Pa s
    
    @staticmethod
    def alt(h):
        try:
            row=Atmosphere.atm.loc[h]
        except KeyError:
            atm = Atmosphere.atm
            h_tab = atm.index.to_numpy(float)
            if not h_tab.min() <= h <= h_tab.max():
                raise ValueError(f"altitude {h} m is outside the atmosphere table ({h_tab.min():.0f}-{h_tab.max():.0f} m)") from None
            row = pd.Series({c: np.interp(h, h_tab, atm[c].to_numpy(float)) for c in atm.columns})
        return Atmosphere(row["T"], row.p * 1e5, row.v, row.k, row.c)



# Vectorised ISA troposphere (below 11 km), for turning logged static pressure
# into air density without the table lookup above.
ISA_T0 = 288.15  # K
ISA_P0 = 101325.0  # Pa
ISA_RHO0 = 1.225  # kg/m^3
ISA_LAPSE = 0.0065  # K/m
_ISA_EXP = Atmosphere.R * ISA_LAPSE / 9.80665  # 0.190263


def pressure_altitude(p):
    """ISA pressure altitude (m) of a static pressure (Pa), troposphere only."""
    return ISA_T0 / ISA_LAPSE * (1 - (np.asarray(p, float) / ISA_P0) ** _ISA_EXP)


def isa_temperature(h):
    """ISA temperature (K) at a geopotential height (m), troposphere only."""
    return ISA_T0 - ISA_LAPSE * np.asarray(h, float)


def sutherland_viscosity(T):
    """Dynamic viscosity of air (Pa s) at temperature T (K), Sutherland's law."""
    T = np.asarray(T, float)
    return 1.716e-5 * (T / 273.15) ** 1.5 * (273.15 + 110.4) / (T + 110.4)
