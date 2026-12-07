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
            temp = pd.concat([Atmosphere.atm, pd.DataFrame(index=[h], columns=Atmosphere.atm.columns)])
            row = temp.interpolate(method="values", axis=0).loc[h]       
        return Atmosphere(row["T"], row.p * 1e5, row.v, row.k, row.c)

