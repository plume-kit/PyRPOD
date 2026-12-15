"""
Single entry point to the gas-surface interaction models: wall loads from
the model and coefficients named in a `wall` mapping (see
pyrpod.plume.gas_surface.materials.surface_interaction_params).
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from pyrpod.plume.gas_surface.cll import (
    get_cll_heat_transfer,
    get_cll_pressure,
    get_cll_shear_pressure,
)
from pyrpod.plume.gas_surface.maxwell import (
    Scalar,
    get_maxwellian_heat_transfer,
    get_maxwellian_pressure,
    get_maxwellian_shear_pressure,
)


def get_surface_loads(rho_inf: float, U: float, S: float, theta: Scalar,
                      T: float, T_w: float, R: float, gamma: float,
                      wall: Mapping[str, Any]) -> tuple[float, float, float]:
    '''
        Pressure, shear and heat flux on a surface element from the
        gas-surface interaction model named by wall["model"].

        Parameters
        ----------
        rho_inf, U, S, theta, T, T_w, R, gamma :
                as in the individual model functions
        wall : Mapping
                "Maxwellian" with "sigma", or
                "CLL" with kernel coefficients "alpha_n", "alpha_t",
                "alpha_r" (alpha_t already converted from the user's sigma_t
                by surface_interaction_params)

        Returns
        -------
        tuple of float
            (pressure N / m^2, signed shear N / m^2, heat flux W / m^2)
    '''
    model = wall["model"]
    if model == "Maxwellian":
        sigma = wall["sigma"]
        return (get_maxwellian_pressure(rho_inf, U, S, sigma, theta, T, T_w),
                get_maxwellian_shear_pressure(rho_inf, U, S, sigma, theta),
                get_maxwellian_heat_transfer(rho_inf, S, sigma, theta, T,
                                             T_w, R, gamma))
    if model == "CLL":
        alpha_n, alpha_t = wall["alpha_n"], wall["alpha_t"]
        return (float(get_cll_pressure(rho_inf, U, S, alpha_n, theta, T,
                                       T_w)),
                get_cll_shear_pressure(rho_inf, U, S, alpha_t, theta),
                get_cll_heat_transfer(rho_inf, S, alpha_n, alpha_t,
                                      wall["alpha_r"], theta, T, T_w, R,
                                      gamma))
    raise ValueError(f"unknown gas-surface interaction model {model!r}; "
                     "expected 'Maxwellian' or 'CLL'")
