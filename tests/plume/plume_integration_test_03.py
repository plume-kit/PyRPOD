# ========================
# PyRPOD: tests/plume/plume_integration_test_03.py
# ========================
# The CLL gas-surface interaction model selected through config.ini runs
# through the strike pipeline (vectorized and scalar paths) on
# case/rpod/multi_thrusters_square. With every accommodation coefficient at 1
# it must reproduce the fully diffuse Maxwell run face by face; at
# intermediate coefficients both paths must agree and differ from Maxwell.
# Coefficients may come from a named row of surface_materials.csv (case-local
# table first, then data/surface/), with raw [tv] values taking precedence.

import numpy as np
import pytest

from pyrpod.mission import MissionEnvironment
from pyrpod.plume.gas_surface.materials import surface_interaction_params
from pyrpod.plume.PlumeStrikeCalculator import (
    _compute_plume_strikes_scalar,
    compute_plume_strikes,
)
from pyrpod.rpod import JetFiringHistory
from pyrpod.vehicle import TargetVehicle, VisitingVehicle

pytestmark = [pytest.mark.plume, pytest.mark.integration]

CASE_DIR = '../case/rpod/multi_thrusters_square/'
LOAD_KEYS = ("pressures", "shear_stress", "heat_flux_rate", "heat_flux_load")
RTOL = 1e-12


@pytest.fixture(scope="module")
def case():
    jfh = JetFiringHistory.JetFiringHistory(CASE_DIR)
    jfh.read_jfh()
    tv = TargetVehicle.TargetVehicle(CASE_DIR)
    tv.set_stl()
    vv = VisitingVehicle.VisitingVehicle(CASE_DIR)
    vv.set_thruster_config()
    vv.set_thruster_metrics()
    return jfh, tv, vv


def environment(model, **coefficients):
    me = MissionEnvironment.MissionEnvironment(CASE_DIR)
    me.config['pm']['surface_interaction'] = model
    for key, value in coefficients.items():
        me.config['tv'][key] = str(value)
    return me


def run_all_firings(case, me, strike_function):
    jfh, tv, vv = case
    target = tv.mesh
    normals = target.get_unit_normals()
    totals = {key: np.zeros(len(target.vectors)) for key in LOAD_KEYS}
    for step in jfh.JFH:
        jfh_step = {
            'thrusters': step['thrusters'],
            'xyz': np.array(step['xyz']),
            'dcm': np.array(step['dcm']),
            't': float(step['t']),
        }
        result = strike_function(target, normals, vv, jfh_step, me)
        for key in LOAD_KEYS:
            totals[key] += result[key]
    return totals


def test_fully_accommodating_cll_matches_diffuse_maxwell(case):
    maxwell = run_all_firings(case, environment('Maxwellian', sigma=1.0),
                              compute_plume_strikes)
    cll = run_all_firings(case, environment('CLL',
                                            surface_material='diffuse'),
                          compute_plume_strikes)
    assert maxwell["pressures"].max() > 0
    for key in LOAD_KEYS:
        np.testing.assert_allclose(cll[key], maxwell[key], rtol=RTOL,
                                   atol=0, err_msg=key)


def test_partial_accommodation_vectorized_matches_scalar(case):
    me = environment('CLL', alpha_n=0.6, sigma_t=0.4, alpha_r=0.5)
    vectorized = run_all_firings(case, me, compute_plume_strikes)
    scalar = run_all_firings(case, me, _compute_plume_strikes_scalar)
    maxwell = run_all_firings(case, environment('Maxwellian', sigma=1.0),
                              compute_plume_strikes)
    for key in LOAD_KEYS:
        np.testing.assert_allclose(vectorized[key], scalar[key], rtol=RTOL,
                                   atol=0, err_msg=key)
    assert not np.allclose(vectorized["pressures"], maxwell["pressures"])


def test_sigma_t_scales_shear_exactly_and_leaves_pressure_unchanged(case):
    # sigma_t is the tangential momentum accommodation (Shen Eq. 3.33), so
    # through the whole pipeline tau = sigma_t * tau_diffuse, while the
    # normal-direction loads do not depend on it. This also pins the
    # sigma_t -> alpha_t -> sigma_t round trip: feeding sigma_t to the kernel
    # as if it were alpha_t would give 1 - sqrt(0.5) = 0.29, not 0.5.
    full = run_all_firings(case, environment('CLL', alpha_n=1.0, sigma_t=1.0,
                                             alpha_r=1.0),
                           compute_plume_strikes)
    half = run_all_firings(case, environment('CLL', alpha_n=1.0, sigma_t=0.5,
                                             alpha_r=1.0),
                           compute_plume_strikes)
    assert full["shear_stress"].max() > 0
    np.testing.assert_allclose(half["shear_stress"],
                               0.5 * full["shear_stress"], rtol=RTOL, atol=0)
    np.testing.assert_allclose(half["pressures"], full["pressures"],
                               rtol=RTOL, atol=0)


def test_missing_surface_interaction_defaults_to_maxwellian():
    me = MissionEnvironment.MissionEnvironment(CASE_DIR)
    me.config.remove_option('pm', 'surface_interaction')
    wall = surface_interaction_params(me.config, CASE_DIR)
    assert wall == {'model': 'Maxwellian', 'sigma': 1.0}


def test_raw_coefficients_override_the_material_table():
    me = environment('CLL', surface_material='specular', alpha_n=0.7)
    wall = surface_interaction_params(me.config, CASE_DIR)
    assert (wall['alpha_n'], wall['sigma_t'], wall['alpha_r']) == \
        (0.7, 0.0, 0.0)


def test_case_local_material_table_takes_precedence(tmp_path):
    (tmp_path / 'surface').mkdir()
    (tmp_path / 'surface' / 'surface_materials.csv').write_text(
        "name,sigma,alpha_n,sigma_t,alpha_r,source\n"
        "diffuse,0.9,0.8,0.7,0.6,case override\n")
    me = environment('CLL', surface_material='diffuse')
    wall = surface_interaction_params(me.config, f"{tmp_path}/")
    assert (wall['alpha_n'], wall['sigma_t'], wall['alpha_r']) == \
        (0.8, 0.7, 0.6)


def test_example_material_leaves_unsourced_coefficients_blank():
    me = environment('CLL', surface_material='argon_platinum_1081K')
    with pytest.raises(ValueError, match='alpha_r'):
        surface_interaction_params(me.config, CASE_DIR)
    me.config['tv']['alpha_r'] = '1.0'
    wall = surface_interaction_params(me.config, CASE_DIR)
    assert (wall['alpha_n'], wall['sigma_t']) == (0.3, 0.1)
    assert wall['alpha_t'] == pytest.approx(0.19)


def test_unknown_material_is_rejected():
    me = environment('CLL', surface_material='unobtainium')
    with pytest.raises(ValueError, match='unobtainium'):
        surface_interaction_params(me.config, CASE_DIR)


def test_cll_requires_its_coefficients():
    me = environment('CLL', alpha_n=0.5, sigma_t=0.5)
    with pytest.raises(ValueError, match='alpha_r'):
        surface_interaction_params(me.config, CASE_DIR)


def test_cll_rejects_alpha_t_and_points_to_sigma_t():
    me = environment('CLL', alpha_n=0.5, alpha_t=0.5, alpha_r=0.5)
    with pytest.raises(ValueError, match='sigma_t'):
        surface_interaction_params(me.config, CASE_DIR)


@pytest.mark.parametrize("key,value", [
    ('alpha_n', 1.2), ('sigma_t', -0.1), ('alpha_r', 2.0), ('alpha_n', 'high'),
])
def test_cll_coefficients_outside_unit_interval_are_rejected(key, value):
    coefficients = {'alpha_n': 0.5, 'sigma_t': 0.5, 'alpha_r': 0.5}
    coefficients[key] = value
    me = environment('CLL', **coefficients)
    with pytest.raises(ValueError, match=f"\\[tv\\] {key}"):
        surface_interaction_params(me.config, CASE_DIR)


def test_maxwell_sigma_outside_unit_interval_is_rejected():
    me = environment('Maxwellian', sigma=1.5)
    with pytest.raises(ValueError, match=r"\[tv\] sigma"):
        surface_interaction_params(me.config, CASE_DIR)


def test_material_table_coefficients_outside_unit_interval_are_rejected(
        tmp_path):
    (tmp_path / 'surface').mkdir()
    (tmp_path / 'surface' / 'surface_materials.csv').write_text(
        "name,sigma,alpha_n,sigma_t,alpha_r,source\n"
        "bad,1.0,1.3,0.5,0.5,typo\n")
    me = environment('CLL', surface_material='bad')
    with pytest.raises(ValueError, match="alpha_n of surface material 'bad'"):
        surface_interaction_params(me.config, f"{tmp_path}/")


def test_unknown_model_is_rejected():
    with pytest.raises(ValueError):
        surface_interaction_params(environment('Lambertian').config,
                                   CASE_DIR)
