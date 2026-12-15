# Data Directory

This folder contains shared data files, flight plans, STL models, and thruster configuration data used across cases.

## Subdirectories
- `flight_plan/`: Contains CSV files with different flight plans (to be deleted?).
- `jfh/`: Jet Firing History files in `.A` format.
- `stl/`: Contains STL models for objects like cylinders, plates, and the ISS.
- `surface/`: `surface_materials.csv`, gas-surface interaction coefficients per surface material (`sigma` for Maxwellian; `alpha_n`, `alpha_t`, `alpha_r` for CLL) with the source of each row. A case selects a row with `[tv] surface_material`; coefficients set directly in `[tv]` override the row, and a case-local `surface/surface_materials.csv` overrides this table.
- `tcd/`: Thruster Configuration Data files.

## Usage
These files are referenced in cases and modules in `pyrpod/` and `cases/`. You can add new data here if needed for custom simulations.

## Adding New Data
To add new data:
1. Place the file in the relevant subfolder.
2. Update any relevant case or module configurations to reference the new file.