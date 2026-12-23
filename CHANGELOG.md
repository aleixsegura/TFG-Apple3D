# Changelog

Stages are described in [docs/AUTORIA.md](docs/AUTORIA.md).

## Unreleased: stage 2, AI-assisted

### Added
- `python/apple3d/`: corrected georeferencing (full rotation, continuous heading, per-point time, sensor latencies), optional GICP refinement, LAZ output with CRS.
- Automatic tree segmentation, the eight geometric features, canopy volume and an experimental skeleton per tree.
- Direct light model per tree.
- `web/`: WebGPU viewer on the real terrain. In English (default), Spanish and Catalan.
- Tests for all of the above.

### Changed
- The viewer shows only the measured row. The scanning vehicle, its route, the surroundings and the SIGPAC parcel are gone, and the menus are redesigned.
- Trees are drawn with 5.5 million points at 1 cm and their own shade, and still images at full resolution. The measurements do not change.
- The ground uses the 2024 orthophoto, the year of the scan, with added detail: grass or soil from the infrared band, relief from the own scan and CC0 textures. It can be turned off. Only the ground within 40 m of the row is drawn.

### Removed
- The Gaussian splats page. It drew the same LiDAR points without adding information; see [docs/GEMELO_DIGITAL.md](docs/GEMELO_DIGITAL.md).

### Fixed
- A shed no longer appears as a cone in the terrain.
- Training stakes, grass and loose clumps no longer count as part of the trees. The maximum height error drops from 8.8 % to 3.7 %.
- GNSS files with `lat, lon` columns placed the cloud thousands of kilometres away. The order is now detected in Python and C++ (the C++ reader was tested on its own; the full CUDA program was not built).
- The integration test had stored that wrong position as its reference.

### Known issues
- Tree heights are less accurate than in the thesis. See [docs/HALLAZGOS.md](docs/HALLAZGOS.md).
- The left/right reflection remains in `python/src` and `c++`, kept as the thesis baseline.

## September 2026: stage 2, AI-assisted
- Fixed blocking bugs, added a command line, reused the PROJ transformer and added the pytest suite.

## v1.0-tfg: stage 1, without AI (2025)
- Bachelor's thesis as submitted: Python and C++/CUDA pipelines and accuracy analysis.
