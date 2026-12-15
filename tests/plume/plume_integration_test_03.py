# ========================
# PyRPOD: tests/plume/plume_integration_test_03.py
# ========================
# The CLL gas-surface interaction model selected through config.ini runs
# through the strike pipeline (vectorized and scalar paths) on
# case/rpod/multi_thrusters_square. With every accommodation coefficient at 1
# it must reproduce the fully diffuse Maxwell run face by face; at
# intermediate coefficients both paths must agree and differ from Maxwell.

import numpy as np
import pytest

from pyrpod.mission import MissionEnvironment
from pyrpod.plume.PlumeStrikeCalculator import (
    _compute_plume_strikes_scalar,
    compute_plume_strikes,
    surface_interaction_params,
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
    cll = run_all_firings(
        case, environment('CLL', alpha_n=1.0, alpha_t=1.0, alpha_r=1.0),
        compute_plume_strikes)
    assert maxwell["pressures"].max() > 0
    for key in LOAD_KEYS:
        np.testing.assert_allclose(cll[key], maxwell[key], rtol=RTOL,
                                   atol=0, err_msg=key)


def test_partial_accommodation_vectorized_matches_scalar(case):
    me = environment('CLL', alpha_n=0.6, alpha_t=0.4, alpha_r=0.5)
    vectorized = run_all_firings(case, me, compute_plume_strikes)
    scalar = run_all_firings(case, me, _compute_plume_strikes_scalar)
    maxwell = run_all_firings(case, environment('Maxwellian', sigma=1.0),
                              compute_plume_strikes)
    for key in LOAD_KEYS:
        np.testing.assert_allclose(vectorized[key], scalar[key], rtol=RTOL,
                                   atol=0, err_msg=key)
    assert not np.allclose(vectorized["pressures"], maxwell["pressures"])


def test_missing_surface_interaction_defaults_to_maxwellian():
    me = MissionEnvironment.MissionEnvironment(CASE_DIR)
    me.config.remove_option('pm', 'surface_interaction')
    assert surface_interaction_params(me.config)['model'] == 'Maxwellian'


def test_cll_requires_its_coefficients():
    me = environment('CLL', alpha_n=0.5, alpha_t=0.5)
    with pytest.raises(KeyError):
        surface_interaction_params(me.config)


def test_unknown_model_is_rejected():
    with pytest.raises(ValueError):
        surface_interaction_params(environment('Lambertian').config)
