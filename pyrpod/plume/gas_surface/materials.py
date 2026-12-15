"""
Gas-surface interaction inputs: the model named in [pm] surface_interaction
and its coefficients, taken from a named row of surface_materials.csv and/or
set directly in [tv].

Inputs per model:
    Maxwellian  sigma     diffuse fraction (Shen Sec. 3.2)
    CLL         alpha_n   normal energy accommodation (Shen Eq. 3.44)
                sigma_t   tangential MOMENTUM accommodation (Shen Eqs. 3.33,
                          3.37). This is not the CLL kernel's tangential
                          energy coefficient alpha_t. surface_interaction_params
                          converts it, here and nowhere else, as
                          alpha_t = sigma_t (2 - sigma_t) (Shen Eq. 3.38).
                alpha_r   internal energy accommodation (Shen Eq. 3.56)
"""

from __future__ import annotations

import csv
import math
from typing import Any, Dict

from pyrpod.plume.gas_surface.cll import tangential_energy_accommodation
from pyrpod.util.io.fs import resolve_asset_path

SURFACE_MATERIALS_FILE = 'surface_materials.csv'
SURFACE_COEFFICIENTS = {
    'Maxwellian': ('sigma',),
    'CLL': ('alpha_n', 'sigma_t', 'alpha_r'),
}
CLL_TANGENTIAL_NOTE = (
    "CLL takes the tangential MOMENTUM accommodation coefficient sigma_t "
    "(Shen Eqs. 3.33, 3.37), not the kernel's energy coefficient alpha_t; "
    "convert with 1 - sigma_t = sqrt(1 - alpha_t) (Shen Eq. 3.38')"
)


def load_surface_material(case_dir: str, name: str) -> Dict[str, float]:
    """Gas-surface interaction coefficients of one named surface material.

    Reads surface_materials.csv from the case's surface/ folder, falling back
    to the shared data/surface/ table. Each row holds sigma (Maxwell) and
    alpha_n, sigma_t, alpha_r (CLL; sigma_t is the tangential momentum
    coefficient, see the module docstring), with the source of the values.
    A blank cell means the source gives no value; it is left out of the
    result.
    """
    path = resolve_asset_path(case_dir, 'surface', SURFACE_MATERIALS_FILE)
    with open(path, newline='') as handle:
        for row in csv.DictReader(handle):
            if row['name'] == name:
                return {key: float(row[key])
                        for key in ('sigma', 'alpha_n', 'sigma_t', 'alpha_r')
                        if row[key]}
    raise KeyError(f"surface material {name!r} not found in {path}")


def surface_interaction_params(config: Any, case_dir: str) -> Dict[str, Any]:
    """Read the gas-surface interaction model and its coefficients.

    [pm] surface_interaction selects the model and defaults to Maxwellian
    when absent. Coefficients come from the [tv] surface_material row of
    surface_materials.csv, and any coefficient given directly in [tv]
    (sigma for Maxwellian; alpha_n, sigma_t, alpha_r for CLL) overrides it.
    A CLL case that sets alpha_t is rejected with the sigma_t conversion.
    For CLL the result carries the kernel coefficients alpha_n, alpha_t,
    alpha_r used by pyrpod.plume.gas_surface.cll, plus the user's sigma_t
    for reporting. Under CLL, sigma is NaN: SimplifiedGasKinetics still stores a sigma, and
    NaN keeps any accidental Maxwell evaluation from passing silently.
    """
    model = config['pm'].get('surface_interaction', 'Maxwellian')
    if model not in SURFACE_COEFFICIENTS:
        raise ValueError(f"[pm] surface_interaction must be one of "
                         f"{sorted(SURFACE_COEFFICIENTS)}, got {model!r}")
    surface = config['tv']
    if model == 'CLL' and 'alpha_t' in surface:
        raise KeyError(f"[tv] alpha_t is not a CLL input. {CLL_TANGENTIAL_NOTE}")
    values: Dict[str, float] = {}
    if 'surface_material' in surface:
        values = load_surface_material(case_dir, surface['surface_material'])

    wall: Dict[str, Any] = {'model': model, 'sigma': math.nan}
    for key in SURFACE_COEFFICIENTS[model]:
        if key in surface:
            wall[key] = float(surface[key])
        elif key in values:
            wall[key] = values[key]
        else:
            note = f" {CLL_TANGENTIAL_NOTE}" if key == 'sigma_t' else ""
            raise KeyError(f"[tv] {key} is required for {model} unless "
                           "[tv] surface_material names a row of "
                           f"{SURFACE_MATERIALS_FILE}.{note}")
    if model == 'CLL':
        wall['alpha_t'] = tangential_energy_accommodation(wall['sigma_t'])
    return wall
