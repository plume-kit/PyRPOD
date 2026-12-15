"""
Maxwell gas-surface interaction model [Shen 2005, Sec. 3.2]: a fraction sigma
of incident molecules is re-emitted diffusely at the wall temperature
(kernel Eq. 3.8), the rest specularly (kernel Eq. 3.5). Free-molecular wall
loads from Shen Sec. 4.2-4.3: pressure Eq. 4.19, shear Eq. 4.20, heat
transfer Eq. 4.45'.

Shen, C., Rarefied Gas Dynamics: Fundamentals, Simulations and Micro Flows,
Springer, 2005.
"""

from __future__ import annotations

from typing import Any, TypeAlias

import numpy as np
from scipy.special import erf

Scalar: TypeAlias = "float | np.floating[Any]"


def get_maxwellian_pressure(rho_inf: float, U: float, S: float,
                            sigma: float, theta: Scalar, T: float,
                            T_w: float) -> float:
    '''
        Rarefied Gas Dynamics - Shen - eq. 4.19
        Gas-surface interaction model for pressure based on Maxwell's model.
        Assumes that the pressure experienced on the surface is a function of the wall temperature.
        Sigma is the fraction of reflections which are diffusive as opposed to specular.

        Parameters
        ----------
        rho_inf : float
                macroscopic density of the flowfield (kg / m^3)
        U : float
                gas velocity relative to the surface element (m / s)
        S : float
                speed ratio of the gas relative to the surface element
        sigma : float
                [0, 1], portion of molecules reflected diffusely
        theta : float
                plume centerline off-angle of current position (rad)
        T : float
                temperature of the oncoming gas flow (K)
        Tw : float
                temperature of the surface element.
                diffuse reflections correspond to temperature Tr,
                assumed to be the wall temperature, Tw (K)
        
        Returns
        -------
        float
            the pressure exerted on the surface element (N / m^2)
    '''

    p1 = ((2 - sigma) * (S * np.cos(theta)) / (np.sqrt(np.pi))) + ((sigma * np.sqrt(T_w)) / (2 * np.sqrt(T)))
    p1 *= np.exp(- (S * np.cos(theta)) ** 2)
    p2 = (2 - sigma) * ((S * np.cos(theta)) ** 2 + 0.5)
    p2 += (S * np.cos(theta) * (sigma / 2) * np.sqrt(np.pi * T_w / T))
    p2 *= 1 + erf(S * np.cos(theta))
    p = p1 + p2 
    p *= (rho_inf * U ** 2) / (2 * S ** 2)
    return p

def get_maxwellian_shear_pressure(rho_inf: float, U: float, S: float,
                                  sigma: float, theta: Scalar) -> float:
    '''
        Rarefied Gas Dynamics - Shen - eq. 4.20
        Gas-surface interaction model for shear pressure based on Maxwell's model.
        Sigma is the fraction of reflections which are diffusive as opposed to specular.

        Parameters
        ----------
        rho_inf : float
                macroscopic density of the flowfield (kg / m^3)
        U : float
                gas velocity relative to the surface element (m / s)
        S : float
                speed ratio of the gas relative to the surface element
        sigma : float
                [0, 1], portion of molecules reflected diffusely
        theta : float
                plume centerline off-angle of current position (rad)
        
        Returns
        -------
        float
            the shear pressure exerted on the surface element (N / m^2)
    '''

    tau1 = np.exp(- (S * np.cos(theta)) ** 2)
    tau2 = np.sqrt(np.pi) * S * np.cos(theta)
    tau2 *= (1 + erf(S * np.cos(theta)))
    tau = tau1 + tau2
    tau *= -(sigma * rho_inf * np.sin(theta) * U ** 2) / (2 * np.sqrt(np.pi) * S)
    return tau

def get_maxwellian_heat_transfer(rho_inf: float, S: float, sigma: float,
                                 theta: Scalar, T: float, T_r: float,
                                 R: float, gamma: float) -> float:
    '''
        Rarefied Gas Dynamics - Shen - eq. 4.45'
        Gas-surface interaction model for heat transfer based on Maxwell's model.
        Assumes the heat flux experienced on the surface is a function of the wall temperature.
        Sigma is the fraction of reflections which are diffusive as opposed to specular.

        Parameters
        ----------
        rho_inf : float
                macroscopic density of the flowfield (kg / m^3)
        S : float
                speed ratio of the gas relative to the surface element
        sigma : float
                [0, 1], portion of molecules reflected diffusely
        theta : float
                plume centerline off-angle of current position (rad)
        T : float
                temperature of the oncoming gas flow (K)
        Tr : float
                temperature of the surface element.
                diffuse reflections correspond to temperature Tr,
                assumed to be the wall temperature, Tw (K)
        R : float
                specific gas constant (J / kg * K)
        gamma : float
                ratio of specific heat capacities
        
        Returns
        -------
        float
            the pressure exerted on the surface element (N / m^2)
    '''
    q = (S ** 2) + (gamma / (gamma - 1)) - (((gamma + 1) * T_r) / (2 * (gamma - 1) * T))
    q *= np.exp(- (S * np.cos(theta)) ** 2) + (np.sqrt(np.pi) * (S * np.cos(theta)) * (1 + erf(S * np.cos(theta))))
    q -= 0.5 * np.exp(- (S * np.cos(theta)) ** 2)
    q *= sigma * rho_inf * R * T * np.sqrt(R * T / (2 * np.pi))
    return q
