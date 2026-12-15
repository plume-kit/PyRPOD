# ========================
# PyRPOD: tests/plume/plume_verification_test_41.py
# ========================
# Verification of the Cercignani-Lampis-Lord (CLL) gas-surface interaction
# model in pyrpod/plume/gas_surface/cll.py against Shen, Rarefied Gas
# Dynamics (2005):
#   - specular (alpha = 0) and diffuse (alpha = 1) limits reproduce the
#     Maxwell model (Eqs. 4.19, 4.20, 4.45') to machine precision,
#   - the user input sigma_t (momentum coefficient) converts to the kernel's
#     energy coefficient alpha_t = sigma_t (2 - sigma_t) (Eq. 3.38),
#   - heat flux with alpha_n = alpha_t = alpha_r = sigma equals Maxwell,
#   - an equilibrium gas at the wall temperature is preserved, as the
#     reciprocity principle requires (Eqs. 3.24, 3.35, 3.40),
#   - intermediate coefficients agree with Monte Carlo sampling of the
#     kernels by Shen's DSMC construction (Eqs. 3.51-3.54).

import numpy as np
import pytest
from scipy.special import erf

from pyrpod.plume.gas_surface.cll import (
    get_cll_heat_transfer,
    get_cll_pressure,
    get_cll_shear_pressure,
    tangential_energy_accommodation,
)
from pyrpod.plume.gas_surface.interaction import get_surface_loads
from pyrpod.plume.gas_surface.maxwell import (
    get_maxwellian_heat_transfer,
    get_maxwellian_pressure,
    get_maxwellian_shear_pressure,
)

pytestmark = [pytest.mark.plume, pytest.mark.verification]

R_ARGON = 208.13
RHO = 1.0e-6
T_GAS = 200.0
T_WALL = 300.0
RTOL_EXACT = 1e-12
RTOL_MONTE_CARLO = 5e-3

SPEED_RATIOS = [0.5, 2.0, 6.0, 15.0]
INCIDENCES = [0.0, 0.3, 1.0, 1.4]


def thermal_speed(T):
    return np.sqrt(2 * R_ARGON * T)


def bulk_speed(S, T=T_GAS):
    return S * thermal_speed(T)


@pytest.mark.parametrize("S", SPEED_RATIOS)
@pytest.mark.parametrize("theta", INCIDENCES)
@pytest.mark.parametrize("alpha", [0.0, 1.0])
def test_pressure_limits_match_maxwell(S, theta, alpha):
    U = bulk_speed(S)
    cll = get_cll_pressure(RHO, U, S, alpha, theta, T_GAS, T_WALL)
    maxwell = get_maxwellian_pressure(RHO, U, S, alpha, theta, T_GAS, T_WALL)
    assert cll == pytest.approx(maxwell, rel=RTOL_EXACT, abs=1e-300)


@pytest.mark.parametrize("S", SPEED_RATIOS)
@pytest.mark.parametrize("theta", INCIDENCES)
@pytest.mark.parametrize("alpha", [0.0, 1.0])
def test_shear_limits_match_maxwell(S, theta, alpha):
    U = bulk_speed(S)
    cll = get_cll_shear_pressure(RHO, U, S, alpha, theta)
    maxwell = get_maxwellian_shear_pressure(RHO, U, S, alpha, theta)
    assert cll == pytest.approx(maxwell, rel=RTOL_EXACT, abs=1e-300)


@pytest.mark.parametrize("gamma", [5.0 / 3.0, 1.4])
@pytest.mark.parametrize("S", SPEED_RATIOS)
@pytest.mark.parametrize("theta", INCIDENCES)
@pytest.mark.parametrize("sigma", [0.0, 0.3, 0.8, 1.0])
def test_heat_flux_equal_coefficients_match_maxwell(gamma, S, theta, sigma):
    cll = get_cll_heat_transfer(RHO, S, sigma, sigma, sigma, theta, T_GAS,
                                T_WALL, R_ARGON, gamma)
    maxwell = get_maxwellian_heat_transfer(RHO, S, sigma, theta, T_GAS,
                                           T_WALL, R_ARGON, gamma)
    assert cll == pytest.approx(maxwell, rel=RTOL_EXACT, abs=1e-300)


@pytest.mark.parametrize("alpha", [0.1, 0.5, 0.9])
def test_equilibrium_gas_at_wall_temperature_is_preserved(alpha):
    S = 1e-9
    U = bulk_speed(S, T_WALL)
    pressure = get_cll_pressure(RHO, U, S, alpha, 0.4, T_WALL, T_WALL)
    heat = get_cll_heat_transfer(RHO, S, alpha, alpha, alpha, 0.4, T_WALL,
                                 T_WALL, R_ARGON, 1.4)
    assert pressure == pytest.approx(RHO * R_ARGON * T_WALL, rel=1e-8)
    assert abs(heat) < 1e-8 * RHO * thermal_speed(T_WALL) ** 3


def sample_incident_normal_speeds(rng, s_n, n):
    """Normal speeds (units of sqrt(2RT)) of molecules crossing a plane,
    drawn from x * exp(-(x - s_n)^2) on x > 0 by rejection."""
    samples = []
    count = 0
    while count < n:
        x = rng.normal(s_n, np.sqrt(0.5), 4 * n)
        x = x[x > 0]
        x = x[rng.random(x.size) < x / x.max()]
        samples.append(x)
        count += x.size
    return np.concatenate(samples)[:n]


def monte_carlo_cll_loads(S, theta, alpha_n, alpha_t, n=2_000_000, seed=0):
    """Pressure and shear magnitude, in units of rho * 2RT, sampled from the
    CLL kernels by Shen's polar construction: the re-emitted velocity sits
    at radius r about the pole sqrt(1 - alpha) * incident, with r^2 / alpha
    exponentially distributed and a uniform angle (Eqs. 3.51-3.54), i.e. a
    Gaussian of variance alpha / 2 per component."""
    rng = np.random.default_rng(seed)
    s_n = S * np.cos(theta)
    wall_ratio = np.sqrt(T_WALL / T_GAS)

    x_in = sample_incident_normal_speeds(rng, s_n, n)
    noise = rng.normal(0.0, np.sqrt(alpha_n / 2), (2, n))
    x_out = wall_ratio * np.hypot(
        np.sqrt(1 - alpha_n) * x_in / wall_ratio + noise[0], noise[1])

    t_in = S * np.sin(theta) + rng.normal(0.0, np.sqrt(0.5), n)
    t_out = (np.sqrt(1 - alpha_t) * t_in
             + wall_ratio * rng.normal(0.0, np.sqrt(alpha_t / 2), n))

    flux = np.exp(-s_n ** 2) / (2 * np.sqrt(np.pi)) + s_n * (1 + erf(s_n)) / 2
    return flux * np.mean(x_in + x_out), flux * np.mean(t_in - t_out)


@pytest.mark.parametrize("S,theta,alpha_n,alpha_t", [
    (2.0, 0.3, 0.5, 0.5),
    (0.5, 1.0, 0.2, 0.7),
    (4.0, 0.0, 0.8, 0.3),
    (3.0, 1.2, 0.6, 0.9),
])
def test_intermediate_coefficients_match_monte_carlo(S, theta, alpha_n,
                                                     alpha_t):
    scale = RHO * thermal_speed(T_GAS) ** 2
    U = bulk_speed(S)
    pressure_mc, shear_mc = monte_carlo_cll_loads(S, theta, alpha_n, alpha_t)

    pressure = get_cll_pressure(RHO, U, S, alpha_n, theta, T_GAS, T_WALL)
    shear = get_cll_shear_pressure(RHO, U, S, alpha_t, theta)

    assert pressure / scale == pytest.approx(pressure_mc,
                                             rel=RTOL_MONTE_CARLO)
    if theta != 0.0:
        assert abs(shear) / scale == pytest.approx(shear_mc,
                                                   rel=RTOL_MONTE_CARLO)


@pytest.mark.parametrize("S", SPEED_RATIOS)
def test_flow_leaving_the_surface_gives_vanishing_loads(S):
    """Incidence past 90 deg: only the thermal tail reaches the wall.

    Not compared with Maxwell, whose 1 + erf(S cos(theta)) cancels
    catastrophically once S cos(theta) is strongly negative."""
    theta = 2.0
    U = bulk_speed(S)
    front = get_cll_pressure(RHO, U, S, 0.5, 0.0, T_GAS, T_WALL)
    back = get_cll_pressure(RHO, U, S, 0.5, theta, T_GAS, T_WALL)
    heat = get_cll_heat_transfer(RHO, S, 0.5, 0.5, 0.5, theta, T_GAS,
                                 T_WALL, R_ARGON, 1.4)
    assert 0.0 <= back < front
    assert np.isfinite(heat)


@pytest.mark.parametrize("sigma_t,alpha_t", [
    (0.0, 0.0), (0.1, 0.19), (0.5, 0.75), (1.0, 1.0)])
def test_sigma_t_converts_to_kernel_alpha_t(sigma_t, alpha_t):
    converted = tangential_energy_accommodation(sigma_t)
    assert converted == pytest.approx(alpha_t, rel=RTOL_EXACT)
    assert 1 - sigma_t == pytest.approx(np.sqrt(1 - converted),
                                        rel=RTOL_EXACT, abs=1e-15)


def test_accepts_arrays():
    S = np.array([0.5, 2.0, 6.0])
    theta = np.array([0.0, 0.5, 1.2])
    U = bulk_speed(S)
    vectorized = get_cll_pressure(RHO, U, S, 0.4, theta, T_GAS, T_WALL)
    scalar = [get_cll_pressure(RHO, u, s, 0.4, t, T_GAS, T_WALL)
              for u, s, t in zip(U, S, theta)]
    np.testing.assert_allclose(vectorized, scalar, rtol=RTOL_EXACT)


@pytest.mark.parametrize("bad", [-0.1, 1.5])
def test_rejects_coefficients_outside_unit_interval(bad):
    with pytest.raises(ValueError):
        get_cll_pressure(RHO, bulk_speed(2.0), 2.0, bad, 0.3, T_GAS, T_WALL)
    with pytest.raises(ValueError):
        get_cll_shear_pressure(RHO, bulk_speed(2.0), 2.0, bad, 0.3)
    with pytest.raises(ValueError):
        get_cll_heat_transfer(RHO, 2.0, 0.5, 0.5, bad, 0.3, T_GAS, T_WALL,
                              R_ARGON, 1.4)


def test_surface_loads_dispatch():
    S, theta = 2.0, 0.6
    U = bulk_speed(S)
    args = (RHO, U, S, theta, T_GAS, T_WALL, R_ARGON, 1.4)
    maxwell = get_surface_loads(*args, {"model": "Maxwellian", "sigma": 1.0})
    cll = get_surface_loads(*args, {"model": "CLL", "alpha_n": 1.0,
                                    "alpha_t": 1.0, "alpha_r": 1.0})
    np.testing.assert_allclose(cll, maxwell, rtol=RTOL_EXACT)
    with pytest.raises(ValueError):
        get_surface_loads(*args, {"model": "Lambertian"})


def test_maxwell_formulas_still_importable_from_legacy_module():
    from pyrpod.plume import RarefiedPlumeGasKinetics as legacy
    assert legacy.get_maxwellian_pressure is get_maxwellian_pressure
    assert legacy.get_maxwellian_shear_pressure is get_maxwellian_shear_pressure
    assert legacy.get_maxwellian_heat_transfer is get_maxwellian_heat_transfer
