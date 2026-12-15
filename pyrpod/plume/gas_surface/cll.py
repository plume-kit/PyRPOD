"""
Cercignani-Lampis-Lord (CLL) gas-surface interaction model [Shen 2005,
Sec. 3.4]: independent scattering kernels for the normal velocity component
(Eq. 3.44, coefficient alpha_n) and each tangential component (Eqs. 3.33 /
3.39, coefficient alpha_t), with Lord's extension to internal energy
(Eq. 3.56, coefficient alpha_r). Free-molecular wall loads follow Shen
Sec. 4.2-4.3 (p = p_i + p_r, Eq. 4.12; tau = tau_i - tau_r, Eq. 4.13;
q = q_i - q_r, Eq. 3.21) for a drifting Maxwellian incident on a stationary
wall.

Kernel coefficients: alpha_n, alpha_t and alpha_r are ENERGY accommodation
coefficients, as in Shen Eqs. 3.39, 3.44, 3.56 and in Lord's DSMC papers.
Every function in this module takes alpha_t.

User input is sigma_t, NOT alpha_t. Config files and surface_materials.csv
give sigma_t, Shen's tangential reflection coefficient (Eq. 3.33), which is
the tangential MOMENTUM accommodation coefficient (Eq. 3.37) that most papers
report. The two are different numbers:
    alpha_t = sigma_t (2 - sigma_t)        (Eq. 3.38)
    1 - sigma_t = sqrt(1 - alpha_t)        (Eq. 3.38')
They agree only at 0 and 1; in between alpha_t > sigma_t (sigma_t = 0.1 is
alpha_t = 0.19). The conversion happens in one place:
pyrpod.plume.gas_surface.materials.surface_interaction_params, through
tangential_energy_accommodation() below.

Shen, C., Rarefied Gas Dynamics: Fundamentals, Simulations and Micro Flows,
Springer, 2005.
"""

from __future__ import annotations

from typing import TypeAlias

import numpy as np
from numpy.typing import NDArray
from scipy.special import ive

from pyrpod.plume.gas_surface.maxwell import (
    Scalar,
    get_maxwellian_shear_pressure,
)

FloatOrArray: TypeAlias = "float | NDArray[np.float64]"

_GL_NODES, _GL_WEIGHTS = np.polynomial.legendre.leggauss(64)
_MAXWELLIAN_TAIL = 8.0


def _incident_normal_quadrature(
    s_n: FloatOrArray,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    '''
        Gauss-Legendre nodes and weights for moments of the normal velocity
        of molecules arriving at a surface from a drifting Maxwellian, i.e.
        the integrals over u > 0 behind the incident number flux N_i
        (Shen Eq. 4.5), normal momentum flux p_i (Eq. 4.9) and normal
        translational energy flux (part of Eq. 4.33).

        The 1D Maxwellian exp(-(x - s_n)^2) / sqrt(pi) is integrated over
        x > 0 only, truncated where its tail falls below exp(-64). The
        integrand is smooth on that interval, so 64 nodes reach machine
        precision for any s_n.

        Parameters
        ----------
        s_n : float or ndarray
                normal speed ratio of the oncoming gas, S * cos(theta)

        Returns
        -------
        x : ndarray
                normal velocity nodes in units of sqrt(2RT), shape s_n.shape + (64,)
        w : ndarray
                weights with the 1D Maxwellian density folded in, same shape as x
    '''
    s_n = np.asarray(s_n, dtype=float)[..., np.newaxis]
    lower = np.clip(-s_n, -_MAXWELLIAN_TAIL, _MAXWELLIAN_TAIL)
    half_width = 0.5 * (_MAXWELLIAN_TAIL - lower)
    t = half_width * _GL_NODES + (lower + half_width)
    weights = half_width * _GL_WEIGHTS * np.exp(-t ** 2) / np.sqrt(np.pi)
    return np.maximum(s_n + t, 0.0), weights


def _cll_mean_reflected_normal_speed(x: NDArray[np.float64],
                                     alpha_n: float) -> NDArray[np.float64]:
    '''
        Mean normal speed of molecules re-emitted by the CLL normal kernel
        R(u_i, u_r) of Shen Eq. 3.44 for a given incident normal speed u_i.

        Eq. 3.44 is a Rice distribution with location sqrt(1 - alpha_n) u_i
        and scale sqrt(alpha_n / 2) (the polar construction of Eqs.
        3.51-3.54), so its mean is sqrt(pi alpha_n) / 2 * L_1/2(-z) with
        z = (1 - alpha_n) u_i^2 / alpha_n, written here with exponentially
        scaled Bessel functions. Shen's u_r-bar = sqrt(1 - alpha_n) u_i
        (Eq. 3.53) is the pole of that construction, not this mean: at
        alpha_n = 1 it is 0, while the diffuse mean is sqrt(pi) / 2.

        Parameters
        ----------
        x : ndarray
                incident normal speed in units of the wall thermal speed sqrt(2RT_w)
        alpha_n : float
                [0, 1], CLL normal energy accommodation coefficient

        Returns
        -------
        ndarray
            mean re-emitted normal speed in units of sqrt(2RT_w)
    '''
    if alpha_n == 0.0:
        return x
    z = (1 - alpha_n) * x ** 2 / alpha_n
    return 0.5 * np.sqrt(np.pi * alpha_n) * (
        (1 + z) * ive(0, z / 2) + z * ive(1, z / 2))


def _check_accommodation(name: str, alpha: float) -> None:
    if not 0.0 <= alpha <= 1.0:
        raise ValueError(f"{name} must lie in [0, 1], got {alpha}")


def tangential_energy_accommodation(sigma_t: float) -> float:
    '''
        CLL kernel tangential energy accommodation coefficient alpha_t from
        the tangential momentum accommodation coefficient sigma_t:
        alpha_t = sigma_t (2 - sigma_t) (Shen Eq. 3.38).

        Parameters
        ----------
        sigma_t : float
                [0, 1], tangential momentum accommodation coefficient
                (Shen Eqs. 3.33, 3.37), the user-facing input

        Returns
        -------
        float
            alpha_t, the tangential energy accommodation coefficient of the
            CLL kernel (Shen Eq. 3.39)
    '''
    _check_accommodation("sigma_t", sigma_t)
    return sigma_t * (2 - sigma_t)


def get_cll_pressure(rho_inf: float, U: float, S: float, alpha_n: float,
                     theta: Scalar, T: float, T_w: float) -> FloatOrArray:
    '''
        Gas-surface interaction model for pressure based on the
        Cercignani-Lampis-Lord (CLL) scattering kernel.
        p = p_i + p_r (Shen Eq. 4.12): p_i is the incident normal momentum
        flux (Eq. 4.9) and p_r the re-emitted one, the incident normal flux
        weighted by the mean re-emitted normal speed of kernel Eq. 3.44.
        p_r has no closed form under CLL and is integrated over the incident
        normal speed. Reduces exactly to the Maxwell model (Eq. 4.19,
        get_maxwellian_pressure) with sigma = alpha_n at alpha_n = 0 and 1.

        Parameters
        ----------
        rho_inf : float
                macroscopic density of the flowfield (kg / m^3)
        U : float
                gas velocity relative to the surface element (m / s)
        S : float
                speed ratio of the gas relative to the surface element
        alpha_n : float
                [0, 1], CLL normal energy accommodation coefficient
        theta : float
                angle between the local flow direction and the surface normal (rad)
        T : float
                temperature of the oncoming gas flow (K)
        T_w : float
                temperature of the surface element (K)

        Returns
        -------
        float or ndarray
            the pressure exerted on the surface element (N / m^2)
    '''
    _check_accommodation("alpha_n", alpha_n)
    thermal_speed = U / S
    wall_speed_ratio = np.sqrt(T_w / T)
    x, w = _incident_normal_quadrature(S * np.cos(theta))
    reflected = wall_speed_ratio * _cll_mean_reflected_normal_speed(
        x / wall_speed_ratio, alpha_n)
    momentum = np.sum(w * x * (x + reflected), axis=-1)
    return rho_inf * thermal_speed ** 2 * momentum


def get_cll_shear_pressure(rho_inf: float, U: float, S: float, alpha_t: float,
                           theta: Scalar) -> float:
    '''
        Gas-surface interaction model for shear pressure based on the
        Cercignani-Lampis-Lord (CLL) scattering kernel.
        The tangential kernel (Shen Eq. 3.33) re-emits molecules with mean
        tangential velocity (1 - sigma_t) v_i (Eq. 3.36), so sigma_t is the
        tangential momentum accommodation coefficient (Eq. 3.37) and
        tau = sigma_t tau_i (Eqs. 4.13, 4.15). This is the Maxwell shear
        (Eq. 4.20) with sigma_t = 1 - sqrt(1 - alpha_t) (Eq. 3.38') in place
        of sigma: the kernel's own mean re-emitted velocity, not a second
        input conversion.

        Parameters
        ----------
        rho_inf : float
                macroscopic density of the flowfield (kg / m^3)
        U : float
                gas velocity relative to the surface element (m / s)
        S : float
                speed ratio of the gas relative to the surface element
        alpha_t : float
                [0, 1], CLL kernel tangential ENERGY accommodation coefficient
                (Shen Eq. 3.39); from a user's sigma_t via
                tangential_energy_accommodation (Eq. 3.38)
        theta : float
                angle between the local flow direction and the surface normal (rad)

        Returns
        -------
        float
            the shear pressure exerted on the surface element (N / m^2),
            signed as get_maxwellian_shear_pressure
    '''
    _check_accommodation("alpha_t", alpha_t)
    sigma_t = 1 - np.sqrt(1 - alpha_t)
    return get_maxwellian_shear_pressure(rho_inf, U, S, sigma_t, theta)


def get_cll_heat_transfer(rho_inf: float, S: float, alpha_n: float,
                          alpha_t: float, alpha_r: float, theta: Scalar,
                          T: float, T_w: float, R: float,
                          gamma: float) -> float:
    '''
        Gas-surface interaction model for heat transfer based on the
        Cercignani-Lampis-Lord (CLL) scattering kernel.
        q = q_i - q_r (Shen Eq. 3.21), with each energy mode accommodated by
        its own coefficient. For a kernel of the form of Eq. 3.44 / 3.56 the
        mean re-emitted energy is alpha E_w + (1 - alpha) E_i, so each mode
        contributes alpha (q_i,mode - q_w,mode):
        normal translational (alpha_n, Eq. 3.44), tangential translational
        (alpha_t, Eq. 3.39) and internal (alpha_r, Eq. 3.56 with Lord's
        rotational extension, p. 150). Incident fluxes follow Eqs. 4.33 and
        4.41, fully accommodated ones Eqs. 4.42-4.43, and the internal degrees
        of freedom zeta come from gamma (Eq. 4.40). Internal energy, including
        any vibrational part in an effective gamma, is treated as continuous;
        Shen's discrete vibrational kernel (Eqs. 3.58-3.65) is not used.
        With alpha_n = alpha_t = alpha_r = sigma this equals the Maxwell model
        (Eq. 4.45', get_maxwellian_heat_transfer).

        Parameters
        ----------
        rho_inf : float
                macroscopic density of the flowfield (kg / m^3)
        S : float
                speed ratio of the gas relative to the surface element
        alpha_n : float
                [0, 1], CLL normal energy accommodation coefficient
        alpha_t : float
                [0, 1], CLL kernel tangential ENERGY accommodation coefficient
                (Shen Eq. 3.39); from a user's sigma_t via
                tangential_energy_accommodation (Eq. 3.38)
        alpha_r : float
                [0, 1], internal (rotational) energy accommodation coefficient
        theta : float
                angle between the local flow direction and the surface normal (rad)
        T : float
                temperature of the oncoming gas flow (K)
        T_w : float
                temperature of the surface element (K)
        R : float
                specific gas constant (J / kg * K)
        gamma : float
                ratio of specific heat capacities

        Returns
        -------
        float
            the heat flux into the surface element (W / m^2)
    '''
    for name, alpha in (("alpha_n", alpha_n), ("alpha_t", alpha_t),
                        ("alpha_r", alpha_r)):
        _check_accommodation(name, alpha)
    thermal_speed = np.sqrt(2 * R * T)
    tangential_speed = S * np.sin(theta) * thermal_speed
    internal_dof = (5 - 3 * gamma) / (gamma - 1)

    x, w = _incident_normal_quadrature(S * np.cos(theta))
    flux = np.sum(w * x, axis=-1)
    normal_energy = 0.5 * thermal_speed ** 2 * np.sum(w * x ** 3, axis=-1)
    tangential_energy = 0.5 * (tangential_speed ** 2 + thermal_speed ** 2) * flux

    q = alpha_n * (normal_energy - R * T_w * flux)
    q += alpha_t * (tangential_energy - R * T_w * flux)
    q += alpha_r * 0.5 * internal_dof * R * (T - T_w) * flux
    return rho_inf * thermal_speed * q
