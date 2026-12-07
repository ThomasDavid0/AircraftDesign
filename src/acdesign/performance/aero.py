from collections.abc import Callable
from dataclasses import dataclass
from functools import cached_property
from typing import Literal

import numpy as np
import numpy.typing as npt
import pandas as pd

from acdesign.airfoils.polar import UIUCPolar
from acdesign.atmosphere import Atmosphere


@dataclass
class FuseAero:
    """
    Fuselage drag and lift estimate.
    Uses Schlichting's flat plate drag estimate, Raymer's form factor,
    and the inclined cylinder crossflow principle.
    """
    length: float
    diameter: float
    ff: float = 1.2  
    setting_angle: float = np.radians(2) # alpha at which the fuselage is aligned with the flow  
    cdc: float = 1.2  # Crossflow drag coefficient for a cylinder

    @cached_property
    def swet(self):
        return self.length * np.pi * self.diameter 

    @cached_property
    def s_front(self):
        return 0.25 * np.pi * (self.diameter ** 2) 

    @cached_property
    def s_plan(self):
        return self.length * self.diameter  

    @staticmethod
    def raymers_form_factor(length: float, diameter: float, setting_angle: float=np.radians(2), cdc:float=1.2):
        return FuseAero(
            length=length,
            diameter=diameter,
            ff = 1 + 60 * (diameter / length) ** 3 + 0.0025 * (length / diameter),
            setting_angle=setting_angle,
            cdc=cdc
        )

    def __call__(self, atm: Atmosphere, v: npt.ArrayLike, alpha: npt.ArrayLike = 0):
        v = np.atleast_1d(v)
        alpha = np.atleast_1d(alpha)
        
        alpha = alpha - self.setting_angle
                
        re = (atm.rho * v * self.length) / atm.mu
          
        # 1. Skin friction (Schlichting) & Form Factor
        cf = 0.455 / (np.log10(re) ** 2.58)
        cd0 = cf * self.ff

        # 2. Inclined cylinder aerodynamic coefficients (Allen-Perkins / Slender Body)
        # Potential flow lift + viscous crossflow lift
        # Normalized by wetted area S to match your reference system
        cl_potential = (2 * alpha * self.s_front) / self.swet
        # crossflow normal force ~ sin(a)|sin(a)|: lift keeps the sign of alpha, drag is positive
        cl_crossflow = (self.cdc * np.sin(alpha) * np.abs(np.sin(alpha)) * np.cos(alpha) * self.s_plan) / self.swet
        cl = cl_potential + cl_crossflow


        cd = cd0 + (self.cdc * np.abs(np.sin(alpha)) ** 3 * self.s_plan) / self.swet

        vol = self.s_front * self.length
        cm = (2 * alpha * vol) / (self.swet * self.length)
       
        results = pd.DataFrame().assign(
            fs_v=v,
            alpha=alpha,
            re=re,
            S=self.swet,
            c=self.length,
            Cl=cl,
            Cd0=cd0,
            Cd=cd,
            Cm=cm,
        )

        q_inf = 0.5 * atm.rho * v ** 2  # Dynamic pressure        
        return results.assign(
            lift=q_inf * results.S * results.Cl,
            drag=q_inf * results.S * results.Cd,
            moment=q_inf * results.S * results.c * results.Cm,
        )

# New wing aero
# wing made up of number of wingincrements , each one has a chord and a polar
# assume the spanwise load distribution,
# run all the polars
# sum the forces


@dataclass
class WingAero:
    b: float
    S: float
    polars: list[UIUCPolar]
    rib_locs: list[float]
    spanchord: Callable[[npt.ArrayLike], npt.ArrayLike] = lambda yb: np.ones_like(
        yb
    )  # spanwise chord distribution

    @property
    def smc(self):
        return self.S / self.b

    @property
    def AR(self):
        return self.b / self.smc

    def get_cl(self, atm: Atmosphere, v: float, lift: float):
        return 2 * lift / (atm.rho * v**2 * self.S)

    def get_lift(self, atm: Atmosphere, v: float, cl: float):
        return 0.5 * atm.rho * v**2 * self.S * cl

    def __call__(
        self,
        atm: Atmosphere,
        v: npt.ArrayLike,
        lift: npt.ArrayLike,
        spanload=lambda yb: np.sqrt(1 - yb**2),  # spanwise lift distribution
        spanvel=lambda yb: np.ones_like(yb),  # spanwise velocity distribution
        n=50,
        invert=False,
        e: float = 1,  # spanloading efficiency, see WingAero.e_howe for an estimate
        mode: Literal["grid", "oto"] = "grid",
    ) -> pd.DataFrame:
        """
        One result row per (v, lift) pair, in input order: the pairs are v[i], lift[i]
        in "oto" mode, and every combination (v varying fastest) in "grid" mode.
        """
        v = np.atleast_1d(v)
        lift = np.atleast_1d(lift)
        assert v.ndim == 1 and lift.ndim == 1
        if mode == "oto":
            assert v.shape == lift.shape 
        else:
            v, lift = np.meshgrid(v, lift)
            v, lift = v.flatten(), lift.flatten()

        fac = -1 if invert else 1

        ylocs = np.linspace(0, 1, n+1)[:-1] + 0.5/n

        sload = spanload(ylocs)
        sload = sload / np.mean(sload)
        schord = self.spanchord(ylocs)
        schord = schord / np.mean(schord)
        svel = spanvel(ylocs)
        svel = svel / np.mean(svel)

        # one row per (input case, strip); cases keep the order they were given in
        ncase = len(v)
        _idf = pd.DataFrame(
            dict(
                case=np.repeat(np.arange(ncase), n),
                wing_l=np.repeat(lift, n),
                fs_v=np.repeat(v, n),
                yloc=np.tile(ylocs, ncase),
                sload=np.tile(sload, ncase),
                schord=np.tile(schord, ncase),
                svel=np.tile(svel, ncase),
            )
        )
        _idf = _idf.assign(
            local_lift=fac * _idf.wing_l * _idf.sload / n,
            v=_idf.fs_v * _idf.svel,
        )
        _idf = _idf.assign(
            local_cl=2
            * _idf.local_lift * n
            / (atm.rho * _idf.v**2 * self.S * _idf.schord),
            re=atm.rho * _idf.v * self.smc * _idf.schord / atm.mu,
        )

        panel_results = []

        for i, p in enumerate(self.polars):
            _pdf = _idf.loc[
                (_idf.yloc >= self.rib_locs[i]) & (_idf.yloc < self.rib_locs[i + 1])
            ]

            _pdf = _pdf.assign(
                cd0=p.cl_to_cd.oto(_pdf.re, _pdf.local_cl),
                cm=p.cl_to_cm.oto(_pdf.re, _pdf.local_cl),
            )

            _pdf = _pdf.assign(
                gcl=_pdf.svel**2 * _pdf.schord * _pdf.local_cl,
                gcd0=_pdf.svel**2 * _pdf.schord * _pdf.cd0,
                gcm=_pdf.svel**2 * _pdf.schord**2 * _pdf.cm,
            )

            panel_results.append(_pdf)

        k = 1 / (np.pi * e * self.AR)

        results = (
            pd.concat(panel_results)
            .groupby("case", sort=True)
            .agg(
                wing_l=("wing_l", "first"),
                fs_v=("fs_v", "first"),
                Cl=("gcl", "mean"),
                Cd0=("gcd0", "mean"),
                Cm=("gcm", "mean"),
            )
            .reset_index(drop=True)
        )

        results = results.assign(
            k=k,
            Cl=results.Cl * fac,
            Cm=results.Cm * fac,
            Cd=results.Cd0 + k * results.Cl**2,
        )

        return results.assign(
            lift=0.5 * atm.rho * results.fs_v**2 * self.S * results.Cl,
            drag=0.5 * atm.rho * results.fs_v**2 * self.S * results.Cd,
            moment=0.5 * atm.rho * results.fs_v**2 * self.S * self.smc * results.Cm,
        )

    def minimize(self, fun: Callable[[pd.Series], float], atm: Atmosphere, lift: npt.ArrayLike, bounds=(5,30), tol=0.1, n=10):
        """get the velocity for minimum drag at a given lift"""
        lift = np.atleast_1d(lift)
        if len(lift) > 1:
            return pd.concat(
                [self.minimize(fun, atm, l, bounds, tol, n) for l in lift], axis=1
            ).T

        step = bounds[1] - bounds[0]
        while step > tol:
            res = self(atm, np.linspace(bounds[0], bounds[1], n), lift, mode="grid")
            
            _res = res.apply(fun, axis=1)
            idx = _res.idxmin()
            bounds = (res.fs_v[max(idx-1, 0)], res.fs_v[min(idx+1, len(res)-1)])
            step = bounds[1] - bounds[0]
        return res.assign(minVal= _res).iloc[idx]
       

    @staticmethod
    def e_howe(
        M,  # mach number
        lam,  # taper ratio
        sw,  # 1/4 chord sweep, radians
        Ne,  # number of engines on the wing
        toc,  # thickness to chord ratio
        A,  # effective aspect ratio
    ):
        """calculation of oswald efficiency factor according to Howe 2000,
        ref https://www.fzt.haw-hamburg.de/pers/Scholz/HOOU/AircraftDesign_13_Drag.pdf
        """

        def f(lam):
            return 0.005 * (1 + 1.5 * (lam - 0.6) ** 2)

        _a = 1 + 0.12 * M**6
        _b = (0.142 + f(lam) * A * (10 * toc) * 0.33) / np.cos(sw) * 2
        _c = 0.1 * (3 * Ne + 1) / (4 + A) ** 0.8
        return 1 / (_a * (1 + _b + _c))
