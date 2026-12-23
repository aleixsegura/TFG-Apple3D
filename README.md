# TFG (Treball de Fi de Grau) - 3D Point Cloud reconstruction of Apple trees using LiDAR, IMU and RTK-GNSS data

## Project Description

This project focuses on the reconstruction of 3D point clouds of apple tree rows using data acquired from a LiDAR sensor, an Inertial Measurement Unit (IMU), and a Real-Time Kinematic Global Navigation Satellite System (RTK-GNSS). The primary objective is to generate accurate and georeferenced 3D models of orchard environments to support applications in precision agriculture, such as canopy estimation and crop monitoring.

The system is designed for researchers, engineers, and practitioners working in agricultural technology and environmental monitoring. It addresses the challenge of fusing heterogeneous sensor data to produce precise spatial representations, especially in outdoor environments where traditional mapping methods are less effective.

By integrating LiDAR point clouds with orientation data from the IMU and positioning data from RTK-GNSS, the project implements a pipeline that the result is a georeferenced 3D reconstruction of apple trees.


## Two stages: with and without AI

| Stage | What it contains | AI |
|---|---|---|
| **1. Bachelor's thesis (2025)**, tag [`v1.0-tfg`](https://github.com/aleixsegura/TFG-Apple3D/tree/v1.0-tfg) | `python/src/`, `c++/`: the pipeline, the CUDA version and the accuracy analysis | **Made without AI** |
| **2. Extension (since September 2026)** | `python/apple3d/`, `python/tests/`, `web/`: corrected geometry, automatic trees and the web viewer, plus fixes to the thesis code | **AI-assisted** |

- [docs/AUTORIA.md](docs/AUTORIA.md): who did what in each stage (Spanish).
- [docs/HALLAZGOS.md](docs/HALLAZGOS.md): errors found and before/after figures, including what got worse (Spanish).
- [docs/GEMELO_DIGITAL.md](docs/GEMELO_DIGITAL.md): digital twin and the 3D AI tools explored (Spanish).
- [CHANGELOG.md](CHANGELOG.md)

The rest of this README describes stage 1, except the next section.

## Stage 2: corrected clouds, trees and web viewer

The commands run from the project root. The data goes in `data/<sensor>/<track>/`, for example `data/ouster/go/`; the reference features file (`Viametris.txt`) is not public.

```bash
pip install -r python/requirements-apple3d.txt
export PYTHONPATH=python

# 1. Corrected cloud, refined by registration, as LAZ in EPSG:25831
python -m apple3d.reconstruct ouster go --refine --step 2 --range 1 4 --laz

# 2. Individual trees and their features
python -m apple3d.trees results/apple3d/ouster_go_refined.npz --reference Viametris.txt

# 3. Orthophoto and terrain, then the viewer data
python -m apple3d.site.download
python -m apple3d.site.export_web

# 4. Viewer at http://localhost:8770
npm --prefix web install
npm --prefix web run dev
```

On an M4 Mac the first step takes about 6 minutes, or 20 seconds without `--refine`. The viewer is in English, Spanish and Catalan (menu, or `?lang=es`, `?lang=ca`). It needs a browser with WebGPU, and falls back to WebGL 2.

Axes: LiDAR x forward, y left, z up; world east, north, up. Heading is clockwise from north.

The generated data is not in the repository. `web/vercel.json` is ready for a deployment, but nothing is published: that needs permission from the data owners. Vercel builds from git would also lack `web/public/data/`, so deploy a local build that includes it.

Orthophoto, infrared and terrain (from aerial LiDAR): © ICGC (CC BY 4.0). Ground textures (CC0): [Poly Haven](https://polyhaven.com/a/brown_mud_dry), [ambientCG](https://ambientcg.com/a/Grass004).


## Data samples

The GNSS, IMU, and LiDAR data read by the main program were exported using the script [read_rosbag.py](python/src/read_rosbag.py).

To allow users to experiment with sample data, three files — `gnss_go.txt`, `imu_go.txt`, and `lidar_go.txt` — are available at the following link:

👉 [Download sample data (Dropbox)](https://www.dropbox.com/scl/fo/ybj3vl4eu7f0qm2v1rbvs/ALlHGTBi_BUeOnjpmA3d150?rlkey=yycn443kjopfqss8zi0wdi993&st=tejejo7t&dl=0)

While the GNSS and IMU files contain the full set of sensed data, the LiDAR file includes only a sample, representing approximately 20% of the total points captured.


## Cloning the project

To clone the project, run the following command:

```bash
git clone https://github.com/aleixsegura/TFG-Apple3D
```

## Directory Structure

By default, both programs expect the sensor data to live under `<lidar_model>/<track_type>/` relative to the project root, and write their output under `results/`. Place the downloaded sample data files (gnss_go.txt, imu_go.txt, lidar_go.txt) inside the `ouster/go/` directory:

```text
TFG-Apple3D/
└── ouster/
    └── go/
        ├── gnss_go.txt
        ├── imu_go.txt
        └── lidar_go.txt
```

Both programs accept `--data-dir` and `--out-dir` to point at different locations, and both programs create their output directory automatically, so this layout (and the `results/` directory) is only needed if you run with the defaults. See the sections below for details.

## Python (main) version

The Python version of the program was implemented using Python 3.12.3 in a WSL Ubuntu 24.04.2 LTS environment. 

### Installing Dependencies

After cloning the project, the next step is to create a virtual environment. To do so, run:

```bash
python3 -m venv .env
```

After that activate the virtual environment and install the dependencies contained in [requirements.txt](python/requirements.txt):

```bash
source .env/bin/activate
pip install -r requirements.txt
```

### Running the Program

The program can be run from any directory:

```bash
python3 python/src/main.py ouster go
```

By default, it looks for the sensor data at `../../<lidar_model>/<track_type>/` (relative to `python/src/`) and writes the output point clouds under `../../results/python/pointcloud/<lidar_model>/<track_type>/`. Both locations can be overridden with `--data-dir` and `--out-dir`:

```bash
python3 python/src/main.py ouster go --data-dir /path/to/sensor/data --out-dir /path/to/output
```

The output directory is created automatically if it doesn't exist. The resulting `.txt` point cloud files are ready to be loaded into point cloud visualization and manipulation software such as CloudCompare.

### Running the Tests

Install the development dependencies (adds `pytest` on top of `requirements.txt`) and run the suite from the `python/` directory:

```bash
cd python
pip install -r requirements-dev.txt
pytest
```

The tests cover GNSS→UTM conversion, IMU-based rotation, temporal interpolation, and LiDAR frame segmentation, plus an integration test that runs the full pipeline over a small versioned data subset (`python/tests/data/`) and compares the output against a reference point cloud.


## C++ Version
The C++ version of the program was implemented using C++17 in a WSL Ubuntu 24.04.2 LTS environment. It consists of CUDA-accelerated (and also CPU-accelerated) code to preprocess and transform LiDAR point clouds using GNSS and IMU data. It is built using CMake and requires a C++17-compatible compiler and a CUDA-capable GPU (tested on NVIDIA RTX 3070, Compute Capability 8.6).

### Installing Dependencies

To compile the C++ version, you must have the following installed:

- **CMake ≥ 3.10**
- **CUDA Toolkit** (compatible with your GPU)
- **A C++17 compiler** (e.g., `g++` ≥ 7 or `clang`)
- **PROJ library** (for coordinate transformations)

On Ubuntu/Debian, you can install the required system packages with:

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config libproj-dev
```

To install CUDA, you can follow this tutorial:

👉 [CUDA Installation Tutorial by Aleksandar Haber, PhD](https://www.youtube.com/watch?v=sNhUK9IvR5E&ab_channel=AleksandarHaberPhD)

> **Note:** Depending on your GPU model, you may need to modify the CUDA architecture setting in `CMakeLists.txt` (the `CMAKE_CUDA_ARCHITECTURES` variable) and choose the appropriate CUDA Toolkit version to install.    
> Make sure to verify your GPU's Compute Capability and install the compatible CUDA version accordingly.


### Running the program

1. **Create a build directory and navigate into it:**

```bash
mkdir build
cd build
```

2. **Run CMake to configure the project:**

```bash
cmake ..
```

3. **Build the executable:**

```bash
make
```

4. **Run the program:**

The program can be run from any directory, e.g. from `c++/build/`:

```bash
./main ouster go
```

By default, it looks for the sensor data at `../../<lidar_model>/<track_type>/` (relative to `c++/build/`) and writes the output point clouds to `../../results/c++/pointcloud/`. Both locations can be overridden with `--data-dir` and `--out-dir`:

```bash
./main ouster go --data-dir /path/to/sensor/data --out-dir /path/to/output
```

The output directory is created automatically if it doesn't exist. The resulting `.txt` point cloud files are ready to be loaded into point cloud visualization and manipulation software such as CloudCompare.

## Results

### Point clouds

After loading the point clouds in to CloudCompare the visualization should look like this:

<img src="https://www.dropbox.com/scl/fi/08ljtygfmabvccx10fxuj/ouster_go.png?rlkey=qf77oyrq3df9qw5pb5o3mia3p&st=d2b4azmr&raw=1" alt="OUSTGOPCL" width="400"/>


### Metrics

The tree's geometrical characteristics computed were:

- **AmpleMax:** Refers to the maximum width of the tree.
- **Ample95:** Refers to the width up to the 95th percentile of the tree. That is, points farther away (in width) from the main group of tree points are not considered.
- **AltMax:** Refers to the maximum height of the tree.
- **Alt95:** Refers to the height up to the 95th percentile of the tree. That is, points farther away (in height) from the main group of tree points are not considered.
- **S Chull:** Refers to the cross-sectional area of the convex hull of the points in the section.
- **S AmpleMax:** Refers to the cross-sectional area measured using the maximum height and maximum width.
- **S Ample95:** (column `S_Ample90` in the files) Refers to the cross-sectional area measured using the real distribution of points up to the 95th percentile of the tree. That is, points farther away (in width) from the main group of points are not considered.
- **S reticula005:** Refers to the cross-sectional area calculated using a 5cm × 5cm grid. It sums the area of those cells containing points.


The computed metrics with respect to the *ground truth* are: **MAE**, **MAPE**, **RMSE**, and **R²**.

<img src="https://www.dropbox.com/scl/fi/mxsaao2lxiybq0ythwxte/metriques_ouster.png?rlkey=522uf3hmdj0w64e7vdfc3lcry&st=s76umyim&raw=1" alt="GEOMCHARS" width="300"/>

### Python vs C++

After computing the execution times of the two versions, the results are the following:

<img src="https://www.dropbox.com/scl/fi/s74urbdywemv6je2rtgqv/tempstotal.png?rlkey=n86wk27ujbqz62p0dak7s8akf&st=jxk2hsoc&raw=1" alt="TOTALTIME" width="300"/>

<img src="https://www.dropbox.com/scl/fi/wejdwy56wxf9h4fzi6alp/tempsfases.png?rlkey=i39qy7hdydq10sbyo9t1wy9d7&st=a3zc58xl&raw=1" alt="PHASESTIME" width="300"/>

## Instituional Research

DIGIFRUIT is the research project TED2021-131871B-I00 funded by the Ministerio de Ciencia e Innovación within the 2021 call for strategic projects aimed at the Ecological and Digital Transition of the Plan Estatal de Investigación Científica, Técnica y de Innovación 2021-2023 (MCIN/AEI/ 10.13039/501100011033 and ERDF UE).

<img src="https://www.grap.udl.cat/export/sites/Grap/ca/.galleries/logos/LogoMICIN.png" alt="DIGIFRUIT" width="200"/>

