# CLAUDE.md

## What this is

Pagor (Qiao, Yu, Yin, Shen, "Pyramid Semantic Graph-based Global Point Cloud Registration with Low Overlap",
IROS 2023): global (initial-guess-free) registration of two LiDAR scans using per-point semantic labels.
Semantic objects (cars, trunks, buildings; clustered with DCVC) are modelled as Gaussians; correspondences
are checked for pairwise consistency with a Wasserstein-distance metric at several noise thresholds (the
"pyramid" of graphs); a maximum clique is found in each graph with CLIPPER; each clique gives a pose
candidate (GNC-TLS via GTSAM), and the best candidate is selected by geometric verification. C++17, ROS 1
(catkin) only for building and `ros::package::getPath`; no ROS nodes or topics. The labels come from
SalsaNext predictions released by the authors; no network is run here.

## Layout

- `CMakeLists.txt`, `package.xml` - top-level catkin package `pagor`; builds `kitti_bm` from
  `examples/kitti_bm.cpp` + `src/kitti_benchmark.cpp` and adds the two subdirectories below.
- `pagor/` - library `pagor`: `src/clipper.cpp` (pyramid graph + CLIPPER clique solver),
  `src/invariants/` (euclidean / Wasserstein, strict and relaxed), `include/estimator/` (GTSAM point-to-point
  factor, GNC solver). Its own `package.xml` is also named `pagor`, but catkin stops at the top-level one.
- `Thirdparty/segregator/` - Segregator (ICRA 2023 baseline) with TEASER++ (bundled `teaser/`, `pmc/`), FPFH,
  semantic clustering and the `Segregator` registrator class used by the benchmark
  (`src/registrator/Segregator*.cpp`; `solver: clipper` selects Pagor, `solver: teaser` the Segregator baseline).
- `include/kitti_loader.h` - reads the split files, `poses.txt` + `calib.txt` (Tr) of sequences 00/05/06/07/08
  (all five are always loaded), scan path `<dataset_path>/SS/velodyne/NNNNNN.bin`, label path
  `<dataset_path>/SS<label_dir>NNNNNN.label`.
- `configs/pagor.yaml`, `configs/segregator.yaml` - dataset paths and all method parameters.
- `data_split/kitti/kittiSS_{3to5,8to10,10to15}.txt` - pair lists (easy/medium/hard); the benchmark only
  runs `hard` (10-15 m, 48026 pairs, paper Table III).

## Build / run (upstream)

```bash
mkdir -p catkin_ws/src && cd catkin_ws/src && git clone https://github.com/HKUST-Aerial-Robotics/Pagor.git
cd .. && catkin_make
source devel/setup.bash && cd src/Pagor
../../devel/lib/pagor/kitti_bm pagor.yaml [downsample]   # config name is relative to configs/
```

`downsample` N keeps every N-th pair of each split file. Success = RE < 5 deg and TE < 2 m; `s_v` is the
selected pose, `s` (the "upper bound") whether any candidate succeeds. glog writes to `<package>/Log`.

## Docker (replication)

- `Dockerfile` (`ros:noetic-ros-base-focal`): apt PCL 1.10 / glog / yaml-cpp / TBB / pcl_ros, GTSAM 4.1.1
  from source (needs `GncOptimizer`, not in the 4.0 PPA), `catkin_make` in `/catkin_ws`, runs as user `pagor`.
- `docker/run_demo.sh` (default CMD): writes a temporary copy of `configs/$CONFIG` with
  `dataset_path=$DATA_DIR` (default `/data`) and a split folder with only `$SEQS`, runs `kitti_bm` with
  `$DOWNSAMPLE` (default 100), saves the log to `$OUT_DIR` and calls `docker/summarize.py`, which prints
  per-sequence success / upper bound and `[demo] RESULT: PASS|FAIL` (all pairs ran and overall success
  >= `$MIN_SUCC`, default 0.5).
- `docker/fetch_kitti_frames.py` (host, `pip install remotezip`): fetches only the velodyne scans the split
  files need from KITTI's S3 zip with HTTP range requests.
- Data layout: unzip the authors' `kitti_labels.zip` (README OneDrive link, 107 MB) and add the scans:
  `<data>/SS/{velodyne,labels_salsanext,calib.txt,poses.txt}` with `<data>` = `kitti_labels/dataset/sequences`.

```bash
docker build --progress=plain -t osrr/hkust-aerial-robotics__pagor:demo .
python3 docker/fetch_kitti_frames.py <data> --seqs 00 05 06 07 08 --downsample 100
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data osrr/hkust-aerial-robotics__pagor:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e CONFIG=segregator.yaml -v <data>:/data osrr/hkust-aerial-robotics__pagor:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__pagor:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__pagor:demo osrr/hkust-aerial-robotics__pagor:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
