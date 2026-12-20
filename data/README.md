# Data Directory

This folder contains shared data files, flight plans, STL models, and thruster configuration data used across cases.

## Subdirectories
- `flight_plan/`: Contains CSV files with different flight plans (to be deleted?).
- `jfh/`: Jet Firing History files in `.A` format.
- `stl/`: Contains STL models for objects like cylinders, plates, and the ISS.
- `surface/`: `surface_materials.csv`, gas-surface interaction coefficients per surface material (`sigma` for Maxwellian; `alpha_n`, `sigma_t`, `alpha_r` for CLL) with the source of each row. Blank cells mean the source gives no value.
  - **CLL tangential coefficient:** the `sigma_t` column is the tangential *momentum* accommodation coefficient (Shen Eqs. 3.33, 3.37), the value most papers report. It is **not** the CLL kernel's tangential *energy* coefficient `alpha_t`; the code converts with `alpha_t = sigma_t (2 - sigma_t)` (Shen Eq. 3.38). They agree only at 0 and 1 (e.g. `sigma_t = 0.1` is `alpha_t = 0.19`). `alpha_t` is rejected as an input. A case selects a row with `[tv] surface_material`; coefficients set directly in `[tv]` override the row, and a case-local `surface/surface_materials.csv` overrides this table.
- `tcd/`: Thruster Configuration Data files.

## Usage
These files are referenced in cases and modules in `pyrpod/` and `cases/`. You can add new data here if needed for custom simulations.

## Adding New Data
To add new data:
1. Place the file in the relevant subfolder.
2. Update any relevant case or module configurations to reference the new file.