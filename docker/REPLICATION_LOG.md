---
venue: RAL
year: 2022
repo: lukasvst__dm-vio
url: https://github.com/lukasvst/dm-vio
commit: e306328
paper: "DM-VIO: Delayed Marginalization Visual-Inertial Odometry"
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/eval_euroc.py, docker/fetch_euroc.sh, docker/remote_zip.py
base_image: ubuntu:20.04
gpu_required: "no"
data: downloaded EuRoC MAV ASL MH_01_easy, MH_03_medium, V2_02_medium (range-extracted from the ETH Research Collection, about 6.3 GB extracted) + V1_02_medium hard-linked from an earlier replication
demo: dmvio_dataset headless (nogui=1) on EuRoC MH_01/MH_03/V1_02/V2_02, 3 runs each, non-realtime (preset=0) and realtime (preset=1); RMSE ATE with the authors' dm-vio-python-tools evaluate_run (SE(3) alignment with the estimated scale) vs paper Table I
run_command: docker build --progress=plain --build-arg JOBS=3 -t osrr/lukasvst__dm-vio:demo . && docker/fetch_euroc.sh <data> && docker run --rm --cpus=3 --name osrr_dmvio -v <data>:/data:ro -v <out>:/out -e ITERS=3 osrr/lukasvst__dm-vio:demo
result: success
result_detail: "median RMSE ATE (m), realtime preset=1: MH_01 0.083, MH_03 0.098, V1_02 0.041, V2_02 0.050 (paper 0.065/0.097/0.045/0.050); non-realtime: 0.070/0.098/0.052/0.048; 3 of 34 runs segfaulted (nondeterministic); realtime factor 0.93 incl. preload, 2.2-2.5x non-realtime on 3 CPUs (load 12-18); RESULT: PASS"
fixes: none to upstream code; download_euroc.py robotics.ethz.ch URLs dead -> ASL zips range-extracted from ETH Research Collection; EuRoC preparation (times/camera/imu files) written outside the read-only dataset and passed with tsFile/imuFile/calib
image_size: 6.1 GB
build_minutes: 17
work_minutes: 95
date: "2026-12-07"
---

## Summary

DM-VIO (von Stumberg & Cremers, RA-L 2022) builds unmodified on Ubuntu 20.04 with GTSAM 4.2a6 (the version the README pins) and Pangolin v0.6. It runs headless (`nogui=1`) on EuRoC. I followed the authors' protocol from `dm-vio-python-tools`: the DSO start/end frames, `configs/euroc.yaml`, and their `trajectory_evaluation` (SE(3) alignment of the trajectory scaled by DM-VIO's own estimated scale, median over runs).

On four EuRoC sequences with 3 runs each, the realtime-mode (`preset=1`, as in the paper's Table I) medians are:

| Sequence | Measured RMSE ATE (m) | Paper (m) |
|---|---|---|
| MH_01 | 0.083 | 0.065 |
| MH_03 | 0.098 | 0.097 |
| V1_02 | 0.041 | 0.045 |
| V2_02 | 0.050 | 0.050 |

The non-realtime results (`preset=0`) are 0.070 / 0.098 / 0.052 / 0.048 m. Scale errors are 0.1-1.6% (the paper reports 0.2-1.3%).

The paper reports medians of 10 runs; here there are only 3, so medians are noisier. 3 of the 34 runs made in total crashed with SIGSEGV. The crash is nondeterministic, during the IMU-initialization or PGBA phase or mid-sequence, and it did not reproduce in 8 runs under gdb. The authors' evaluation counts such runs as failed (ATE = inf).

## Repository

- C++14 CMake project. It contains DSO (`src/dso`) plus `src/IMU`, `src/GTSAMIntegration` (delayed marginalization, FEJ values, Sim(3)/pose transformations), `src/IMUInitialization` (coarse IMU init, PGBA, state machine) and `src/live` (RealSense T265).
- Executable: `dmvio_dataset`. It is only built when both OpenCV and Pangolin are found, so Pangolin is needed even when running headless.
- `configs/` has the IMU noise yamls for EuRoC, TUM-VI and 4Seasons and the TUM-VI and 4Seasons calibrations. There are no EuRoC calibration files: the companion repo `dm-vio-python-tools` writes `camera.txt`, `times.txt` and `imu.txt` per sequence, and the EuRoC T_cam_imu is the compiled-in default.
- Dependencies pinned by the README: GTSAM tag `4.2a6` ("newer gtsam versions might not work"). For the exact realtime timings of the paper, the README recommends commit `a738529af9754c7a085903f90ae8559bbaa82e75`, which it says is 2-3% faster on keyframe operations. Pangolin should be v0.6.
- There was no Dockerfile upstream.
- The paper (arXiv 2201.04114) gives EuRoC results in Table I: RMSE ATE with SE(3) alignment, median of 10 runs, realtime mode on a MacBook Pro 2013 (i7 at 2.3 GHz). The DM-VIO row is MH1-5 0.065/0.044/0.097/0.102/0.096, V11-13 0.048/0.045/0.069, V21-23 0.029/0.050/0.114, average 0.069.

## Steps

1. Read the README, CMakeLists and `main_dmvio_dataset.cpp`. Cloned `dm-vio-python-tools` (commit `4d26603`) to learn how the EuRoC runs are prepared:
   - files used: `files=./data calib=./camera.txt mode=1` + `settingsFile=euroc.yaml`
   - start/end frames: `[950,800,410,445,460,22,115,250,26,100,115]` / `[3600,3000,2600,1925,2200,2800,1600,2020,2130,2230,1880]`
   - evaluation: `evaluate_run`

   Its `download_euroc.py` still points at the dead `robotics.ethz.ch/~asl-datasets` server.
2. Wrote the `Dockerfile` on `ubuntu:20.04`:
   - apt dependencies
   - GTSAM 4.2a6 built from source with the README's cmake flags, with tests, examples and unstable disabled, TBB on, `-j3` (402 s)
   - Pangolin v0.6 without examples, tools or python (164 s)
   - `dm-vio-python-tools` pinned at `4d26603`
   - DM-VIO itself, RelWithDebInfo as upstream (257 s; only deprecation warnings)

   The first build succeeded, about 17 min in total. The image is 6.1 GB.
3. Data: I reused the EuRoC range-extraction helper from the msckf_vio replication (`docker/fetch_euroc.sh` + `docker/remote_zip.py`). It pulls each per-sequence ASL zip out of the ETH Research Collection environment zip with HTTP range requests.
   - MH_01_easy, MH_03_medium and V2_02_medium were downloaded, about 15 min in total.
   - V1_02_medium was hard-linked from an earlier replication's scratch copy.
4. `docker/run_demo.sh` does the same per-sequence preparation as `download_euroc.py`, but into `/out/.../prep`, so the dataset can be mounted read-only; the files are passed with `tsFile=`/`imuFile=`/`calib=`. It then runs `dmvio_dataset` `ITERS` times per sequence with `nogui=1 quiet=1 useimu=1 preset=$PRESET` and the DSO start/end frames, timing each run with `/usr/bin/time`. Finally, `docker/eval_euroc.py` calls the authors' `evaluate_run(run_folder, Dataset.euroc, ITERS)` and prints the per-run and median RMSE, the paper value, the gt-scale RMSE and the scale error. PASS means every evaluated sequence has a finite median of at most 3x the paper value.
5. First test: V1_02, 1 run, non-realtime: 0.048 m (paper 0.045). A 3-sequence x 3-run test followed. MH_01 run 0 segfaulted after 5.6 s, during the repeated PGBA re-initialization. The script now reports crashes explicitly, and the timing parser handles the "Command terminated by signal 11" line from `time`.
6. Final runs. I rebuilt the image with the final scripts, then ran all 4 sequences x 3 runs with `preset=0`, then again with `preset=1` (realtime, the paper setting). Every container used `--cpus=3`. There was 1 crash in each set of 12 runs (V1_02 run 2 non-realtime; MH_01 run 0 realtime).
7. Tried to catch the crash with gdb: 8 consecutive MH_01 runs, all without a crash. It is a timing-dependent race, most likely between the threads, and was not investigated further.

## Result

Non-realtime (`preset=0`, 3 CPUs; host load average 15.9 at start, 14.6 at end):

```
[demo] sequences: MH_01_easy MH_03_medium V1_02_medium V2_02_medium  iters=3 preset=0 nproc=3 extra=''
[demo] MH_01_easy run 1: exit=0 frames=2650 52.49 s wall, 101.89 s user, 10.65 s sys, 217180 KB maxrss -> 50.5 fps, realtime factor 2.52 (camera 20 Hz) ; poses=2644
[demo] V1_02_medium run 2 CRASHED (exit 139, Command terminated by signal 11); counted as failed run (ATE=inf)
[demo] V2_02_medium run 2: exit=0 frames=2130 59.37 s wall, 133.97 s user, 10.90 s sys, 212820 KB maxrss -> 35.9 fps, realtime factor 1.79 (camera 20 Hz) ; poses=2123
[demo] RMSE ATE [m] (SE(3) align, DM-VIO estimated scale); gt-scale = Sim(3)-style with gt scale
[demo] sequence         runs                           median    paper gt-scale scErr%
[demo] MH_01_easy       0.070 0.081 0.056               0.070    0.065    0.043   1.63
[demo] MH_03_medium     0.098 0.096 0.112               0.098    0.097    0.098   0.37
[demo] V1_02_medium     0.039 0.052 inf                 0.052    0.045    0.046   1.31
[demo] V2_02_medium     0.054 0.047 0.048               0.048    0.050    0.047   0.23
[demo] evaluated 4 sequences
[demo] RESULT: PASS
```

Realtime (`preset=1`, paper setting, 3 CPUs; host load average 12-14):

```
[demo] MH_01_easy run 0 CRASHED (exit 139, Command terminated by signal 11); counted as failed run (ATE=inf)
[demo] MH_01_easy run 1: exit=0 frames=2650 142.91 s wall, 100.87 s user, 11.95 s sys, 3336204 KB maxrss -> 18.5 fps, realtime factor 0.93 (camera 20 Hz) ; poses=2644
[demo] V1_02_medium run 0: exit=0 frames=1485 80.72 s wall, 115.50 s user, 9.17 s sys, 1935656 KB maxrss -> 18.4 fps, realtime factor 0.92 (camera 20 Hz) ; poses=1478
[demo] sequence         runs                           median    paper gt-scale scErr%
[demo] MH_01_easy       inf 0.083 0.061                 0.083    0.065    0.068   1.40
[demo] MH_03_medium     0.113 0.098 0.096               0.098    0.097    0.097   0.35
[demo] V1_02_medium     0.049 0.041 0.038               0.041    0.045    0.036   1.15
[demo] V2_02_medium     0.042 0.050 0.064               0.050    0.050    0.050   0.10
[demo] evaluated 4 sequences
[demo] RESULT: PASS
```

Timing:
- **Realtime mode:** the wall time includes preloading all images (2-3.3 GB RSS), so the system keeps 20 Hz. Nearly every frame was tracked: in V1_02 there were 1476 coarse-tracking calls for 1485 frames.
- **Paper's runtime evaluation:** tracking 10.34 ms per frame, keyframe processing 53.67 ms, delayed-marginalization overhead 0.44 ms.
- **Measured (`timings.txt`, V1_02 realtime run, load average about 13):**
  - `FullSystem::trackNewCoarse` 2.2 ms mean
  - `FullSystemOptimize` 34.9 ms mean per keyframe
  - `DelayedMarginalization` 0.74 ms mean

  This uses a modern CPU instead of a 2013 MacBook.
- **Non-realtime mode:** 32-50 fps, i.e. 1.6-2.5x real time, with about 2 cores busy (user time about 2x wall).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/lukasvst__dm-vio.git
cd lukasvst__dm-vio
docker build --progress=plain --build-arg JOBS=3 -t osrr/lukasvst__dm-vio:demo .
docker/fetch_euroc.sh <data> MH_01_easy MH_03_medium V1_02_medium V2_02_medium   # needs python3 on the host
mkdir -p <out>
# non-realtime (preset=0), 3 runs per sequence
docker run --rm --cpus=3 --name osrr_dmvio -v <data>:/data:ro -v <out>:/out -e ITERS=3 osrr/lukasvst__dm-vio:demo
# realtime mode as in the paper (use a fresh <out2>)
docker run --rm --cpus=3 --name osrr_dmvio -v <data>:/data:ro -v <out2>:/out -e ITERS=3 -e PRESET=1 osrr/lukasvst__dm-vio:demo
```

Other variables:
- `SEQS="..."` restricts the sequences. By default, every EuRoC sequence under `<data>/EuRoC` is used.
- `EXTRA_ARGS="..."` passes more DM-VIO arguments, e.g. `nomt=1` for single-threaded runs.
- `<out>/dmvioresult-euroc` has the layout of `run_dmvio.py` (`results/`, `mav_<SEQ>_<i>/`, `runoutputs/`), so the authors' `create_python_evaluation_file.py`, `results_table` and plot functions also work on it.

## Limitations / notes

- **Number of runs:** 3 runs per sequence instead of the paper's 10 (time box, busy host), on 4 of the 11 EuRoC sequences. TUM-VI and 4Seasons were not run, to keep downloads modest.
- **Hardware and GTSAM version:** realtime results depend on the machine. These runs used 3 CPU shares of a loaded 16-core host, not the paper's 2013 MacBook. The GTSAM version is 4.2a6, not the older commit `a738529` that the README recommends for exact realtime timings.
- **Segfaults:** 3 of 34 runs in total crashed with SIGSEGV, nondeterministically:
  - MH_01 twice, early during the PGBA re-initialization
  - V1_02 once, mid-sequence

  The crash was not reproducible under gdb (8 clean runs). The upstream code was not changed. With 3 runs, a crash makes the median the worse of the two remaining runs (MH_01 realtime: 0.083 instead of about 0.07).
- **Pangolin and GPU:** Pangolin is linked but never opened (`nogui=1`). The program is CPU-only, with no GPU code.
- **Host CPU limits:** DM-VIO's DSO thread pool and GTSAM/TBB may create more threads than 3, but `--cpus=3` caps the CPU quota. `OMP_NUM_THREADS=3` is set in the image.
