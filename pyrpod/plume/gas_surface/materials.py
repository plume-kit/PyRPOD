"""
Gas-surface interaction inputs: the model named in [pm] surface_interaction
and its coefficients, taken from a named row of surface_materials.csv and/or
set directly in [tv].
"""

from __future__ import annotations

import csv
import math
from typing import Any, Dict

from pyrpod.util.io.fs import resolve_asset_path

SURFACE_MATERIALS_FILE = 'surface_materials.csv'
SURFACE_COEFFICIENTS = {
    'Maxwellian': ('sigma',),
    'CLL': ('alpha_n', 'alpha_t', 'alpha_r'),
}


def load_surface_material(case_dir: str, name: str) -> Dict[str, float]:
    """Gas-surface interaction coefficients of one named surface material.

    Reads surface_materials.csv from the case's surface/ folder, falling back
    to the shared data/surface/ table. Each row holds sigma (Maxwell) and
    alpha_n, alpha_t, alpha_r (CLL), with the source of the values. A blank
    cell means the source gives no value; it is left out of the result.
    """
    path = resolve_asset_path(case_dir, 'surface', SURFACE_MATERIALS_FILE)
    with open(path, newline='') as handle:
        for row in csv.DictReader(handle):
            if row['name'] == name:
                return {key: float(row[key])
                        for key in ('sigma', 'alpha_n', 'alpha_t', 'alpha_r')
                        if row[key]}
    raise KeyError(f"surface material {name!r} not found in {path}")


def surface_interaction_params(config: Any, case_dir: str) -> Dict[str, Any]:
    """Read the gas-surface interaction model and its coefficients.

    [pm] surface_interaction selects the model and defaults to Maxwellian
    when absent. Coefficients come from the [tv] surface_material row of
    surface_materials.csv, and any coefficient given directly in [tv]
    (sigma for Maxwellian; alpha_n, alpha_t, alpha_r for CLL) overrides it.
    Under CLL, sigma is NaN: SimplifiedGasKinetics still stores a sigma, and
    NaN keeps any accidental Maxwell evaluation from passing silently.
    """
    model = config['pm'].get('surface_interaction', 'Maxwellian')
    if model not in SURFACE_COEFFICIENTS:
        raise ValueError(f"[pm] surface_interaction must be one of "
                         f"{sorted(SURFACE_COEFFICIENTS)}, got {model!r}")
    surface = config['tv']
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
            raise KeyError(f"[tv] {key} is required for {model} unless "
                           "[tv] surface_material names a row of "
                           f"{SURFACE_MATERIALS_FILE}")
    return wall
