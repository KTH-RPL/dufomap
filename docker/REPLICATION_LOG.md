---
venue: RAL
year: 2024
repo: kth-rpl__dufomap
url: https://github.com/kth-rpl/dufomap
commit: 9e239dd
paper: "DUFOMap: Efficient Dynamic Awareness Mapping"
languages: C++, Python
ros: none
upstream_docker: "Dockerfile works (development shell: it clones main but does not build or run; the build command of the README then works inside it)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/compare.py, docker/demo/python_map.py
base_image: ubuntu:20.04
gpu_required: "no"
data: "downloaded, Zenodo record 8160051 of the authors: KITTI 00 (385 MB) by default; Argoverse 2 (1.3 GB), semi-indoor (621 MB), KITTI 05 (864 MB)"
demo: "cleans the map of each sequence with dufomap_run and the authors' config, scores it with the authors' DynamicMap_Benchmark tools and compares SA, DA, AA with Table I"
run_command: docker build -t dufomap:demo -f docker/Dockerfile.demo . && docker run --rm dufomap:demo
result: success
result_detail: "Table I, DUFOMap row equal to all printed digits on the 3 sequences with public data (SA/DA/AA: KITTI 00 97.96/98.72/98.34, Argoverse 2 96.67/88.90/92.70, semi-indoor 99.64/83.00/90.94); online row within 0.03; ablation Table IV equal; KITTI 05 AA 97.05 vs 96.92 on the project page; KITTI 01 not run (data not in the record)"
fixes: "cmake from pip (Ubuntu 20.04 has 3.16, 3.17 needed); ufomap submodule cloned at its recorded commit; benchmark tool export_eval_pcd compiled directly instead of with its CMake file; three path/list lines of evaluate_all.py read from the environment"
image_size: 3.6 GB
build_minutes: 3
work_minutes: 100
date: "2026-12-29"
---

## Summary

DUFOMap removes the points of moving objects from a LiDAR map: a voxel that was fully observed as empty at least
once can only hold dynamic points. The released code, the released settings (one set for all sensors) and the data
and evaluation tools published by the authors give **exactly the numbers of Table I** for the three sequences whose
data is public. The online variant (DUFOMap\*) and the ablation study (Table IV) are reproduced too.

## Repository

- `src/dufomap.cpp`: the program `dufomap_run`. The algorithm is in the submodule `ufomap` (`fcb20f4`).
- `assets/config.toml`: voxel 0.1 m, `d_s` 0.2 m, `d_p` 1, as in Section IV-C of the paper.
- `main.py`: example for the PyPI package `dufomap`, whose sources are in Kin-Zhang/dufomap.
- Evaluation: https://github.com/KTH-RPL/DynamicMap_Benchmark (`8b60f36` used here).

## Steps

1. **Criterion**, written before the first scored run: SA, DA and AA each within 1.0 percentage point of Table I
   (row "DUFOMap (Ours)") on KITTI 00, Argoverse 2 and semi-indoor. KITTI 05 is an extra, compared with the table of
   the project page, because the paper does not list it. It was not changed. The online row, the ablation and the
   Python package were declared informative; the demo later applies the same 1.0 point to the online row.
2. **Upstream Dockerfile**: builds in 1.6 minutes without changes. In the container the README's
   `cmake -B build -D CMAKE_CXX_COMPILER=g++-10 && cmake --build build` works.
3. **Demo image**: `docker/Dockerfile.demo` builds the program, the authors' `export_eval_pcd` (transfers the
   cleaned map to the ground-truth points, 0.05 m) and uses their `evaluate_all.py` for the scores. No part of the
   metric is ours.
4. **Versions**. Four builds give the same map of KITTI 00 (15,987,036 points; the three C++ maps have identical
   coordinates): main `9e239dd`; the commit "config file exactly we run in paper" (`f7abec5`); the main branch of
   Kin-Zhang/dufomap (the repository used by the benchmark); and the PyPI package 1.1.1 with `d_p` = 1, which has
   the same scores and counts. The later `min_range = 0.2` filter changes nothing on this sequence.
5. **Online row**. The repository has no online program (issues #8, #23: "do the scan query inside").
   `docker/demo/python_map.py` asks for each scan just after its integration, with `segment()` of the PyPI package,
   version 1.1.2 or newer. (The first runs used a small patch of `src/dufomap.cpp`; the scores are the same. The patch was removed at the request of the authors.)
6. **Issues and branches read.** Several reports of too much removed ground are about the users' own data
   (for example a missing `VIEWPOINT`, #15). Issue #18: on the complete KITTI 00 the scores fall; the paper uses 141 scans.
   The branch `style/core` is an older state with the library inside the repository.

## Result

Offline, `assets/config.toml`, two runs of every sequence with identical scores:

| Sequence | Scans | SA ours / paper | DA ours / paper | AA ours / paper |
| --- | --- | --- | --- | --- |
| KITTI 00 | 141 | 97.96 / 97.96 | 98.72 / 98.72 | 98.34 / 98.34 |
| Argoverse 2 | 575 | 96.67 / 96.67 | 88.90 / 88.90 | 92.70 / 92.70 |
| Semi-indoor | 960 | 99.64 / 99.64 | 83.00 / 83.00 | 90.94 / 90.94 |
| KITTI 05 (project page, not in the paper) | 321 | 97.30 / 97.08 | 96.80 / 96.77 | 97.05 / 96.92 |
| KITTI 01 | 101 | not run / 98.09 | not run / 94.20 | not run / 96.12 |

Online (DUFOMap\*), two runs with identical scores:

| Sequence | SA ours / paper | DA ours / paper | AA ours / paper |
| --- | --- | --- | --- |
| KITTI 00 | 98.34 / 98.37 | 92.37 / 92.37 | 95.31 / 95.31 |
| Argoverse 2 | 98.66 / 98.66 | 73.98 / 73.98 | 85.43 / 85.43 |
| Semi-indoor | 99.94 / 99.94 | 54.76 / 54.76 | 73.98 / 73.98 |

Ablation, Table IV (KITTI 00), one run:

| Setting | SA ours / paper | DA ours / paper | AA ours / paper |
| --- | --- | --- | --- |
| without d_s, d_p, v = 0.1 | 14.89 / 14.89 | 99.99 / 99.99 | 38.58 / 38.58 |
| d_s = 0.2, v = 0.1 | 30.29 / 30.29 | 99.99 / 99.99 | 55.03 / 55.03 |
| d_p = 1, v = 0.1 | 91.89 / 91.89 | 98.97 / 98.97 | 95.37 / 95.37 |
| d_s = 0.2, d_p = 1, v = 0.2 | 92.97 / 92.97 | 98.24 / 98.24 | 95.57 / 95.57 |

Output of the default run (it downloads KITTI 00):

```
[demo] 00: download from Zenodo record 8160051
/data/00.zip: OK
[demo] 00: offline, 141 scans
[LOG]: Finished! ^v^.. Clean output map with 15987036 points save in "/work/00/dufomap_output.pcd"
Evaluation results in seq 00
| Methods   |   # static |   # dynamics |   SA [%] ↑ |   DA [%] ↑ |   AA [%] ↑ |   HA [%] ↑ |
|-----------+------------+--------------+------------+------------+------------+------------|
| dufomap   |   16915846 |       446384 |    97.9635 |    98.7196 |    98.3408 |    98.3401 |
Time cost: 0.89s
[demo] 00: SA 97.96 DA 98.72 AA 98.34 | published 97.96 98.72 98.34 | within 1.0 point
[demo] RESULT: PASS
```

**Run time** (relative statement only: 3 CPUs of an i7-11700KF here, a complete i9-12900KF in the paper). Mean time
to integrate a scan: KITTI 00 0.094 s, Argoverse 2 0.281 s, semi-indoor 0.038 s, KITTI 05 0.093 s. The paper gives
0.019 s for semi-indoor (Table II), so half the speed on these CPUs; as in the paper, ray casting takes most of the
time and the 16-channel sequence is the fastest.

## Observations for the authors

- **`main.py` uses `d_p` = 2** (`dufomap(0.1, 0.2, 2, ...)  # ... same with paper`), but the paper and
  `assets/config.toml` have 1. Effect of `d_p` = 2 with the C++ program:

  | Sequence | SA d_p 1 / 2 | DA d_p 1 / 2 | AA d_p 1 / 2 |
  | --- | --- | --- | --- |
  | KITTI 00 | 97.96 / 99.89 | 98.72 / 96.63 | 98.34 / 98.25 |
  | Argoverse 2 | 96.67 / 98.64 | 88.90 / 64.95 | 92.70 / 80.04 |
  | Semi-indoor | 99.64 / 99.99 | 83.00 / 62.48 | 90.94 / 79.04 |

  On KITTI 00 the two are nearly equal, on the sparser sensors `d_p` = 2 leaves many more dynamic points. On KITTI 00
  the package gives the same scores as the C++ program for both values. The higher value may be meant for users with
  less exact poses; only the comment is then wrong.
- **`segment()` of the PyPI package 1.1.1 is not repeatable with several threads.** Three calls for the same scan on
  the same map disagree in 136 of the 141 scans of KITTI 00, and some dynamic points are missed: DA was between 89.3
  and 90.8 in four online runs, against 92.37 with `num_threads=1`, which equals the paper and the C++ program. In one
  online run on semi-indoor DA was 29.8 against 54.8. The offline map (`outputMap`)
  is not affected. The source of the binding was not found in the public repositories. The cause was found later: see "Test of this branch".
- **README download command**: `wget https://zenodo.org/... -p data` should be `-P data`. With `-p` the file goes to
  a folder named after the host, `data` is taken as a second address, and the next command does not find
  `data/00.zip`.
- Without TBB nothing is removed (`misses.hpp:187`: "TODO: Implement"; reported in issue #2; run later, see "Test of this branch"). The
  CMake file only prints a message; Kin-Zhang/dufomap has the missing code.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/kth-rpl__dufomap.git
cd kth-rpl__dufomap
docker build -t dufomap:demo -f docker/Dockerfile.demo .
docker run --rm dufomap:demo                      # KITTI 00: 385 MB download, then about 1 minute

mkdir -p <data> <work> && chmod 777 <data> <work>    # absolute paths
docker run --rm --memory=24g -v <data>:/data -v <work>:/work -e SEQS="00 av2 semindoor 05" dufomap:demo
docker run --rm --memory=24g -v <data>:/data -v <work>:/work -e MODE=online -e SEQS="00 av2 semindoor" dufomap:demo
```

All four sequences need a 3.2 GB download, about 12 GB of disk and, on 3 CPUs, about 13 minutes. For the ablation,
mount a changed copy of `assets/config.toml` and give its path in `CONFIG`.

## Limitations / notes

- The KITTI and Argoverse 2 scans come from datasets with non-commercial licences (CC BY-NC-SA); the Zenodo record itself is
  marked CC BY 4.0. The demo downloads them from Zenodo; no data is in the repository or in the image.
- KITTI 01 (fourth column of Table I) is not in the authors' Zenodo record; it needs the KITTI scans, which are
  distributed after a registration. Not attempted.
- The rows of the other methods (Removert, ERASOR, OctoMap, Dynablox) and Table III (other poses) were not run.
- KITTI 05 differs by up to 0.22 points from the project page. The cause is not known (a different version of the
  data or of the code?).
- Containers ran with `--cpus=3 --memory=24g`, builds with 3 jobs, no GPU. The program started 128 threads on this
  host (`num_threads = 0` means 8 per logical CPU).

## Reviewer note (2026-12-29)

- Ran `dufomap_run` again in the image on KITTI 00 and semi-indoor and scored the maps with a separate script (nearest neighbour within 0.05 m, own
  reading of the labels, no benchmark code): 97.96 / 98.72 / 98.34 and 99.64 / 83.00 / 90.94, equal to Table I.
- Read Table I in the arXiv version: the values used here are right. KITTI 01 is the only sequence of the table that was not run.
- Argoverse 2, KITTI 05, the online row and Table IV were checked in the run logs or taken from the replication report, not computed again.

## Test of this branch

2026-12-30, same computer as the first runs, 3 CPUs, 24 GB, no GPU.

**`main.py` as released, and with `d_p` = 1** (`--voxel_map False`, package 1.1.1, other settings unchanged, so only points within
50 m are integrated; one run each):

| Sequence | SA d_p 1 / 2 | DA d_p 1 / 2 | AA d_p 1 / 2 |
| --- | --- | --- | --- |
| KITTI 00 | 97.98 / 99.89 | 98.70 / 96.03 | 98.34 / 97.94 |
| Argoverse 2 | 96.84 / 98.68 | 85.73 / 60.15 | 91.12 / 77.04 |
| Semi-indoor | 99.64 / 99.99 | 81.24 / 59.77 | 89.97 / 77.30 |

The 50 m limit is the likely reason why DA for `d_p` = 1 is below that of the C++ program on the last two (not tested separately). The paper uses `d_p` = 2 only in
the drawing of Fig. 4 and says 1 for all experiments; in the issues the authors propose both 1 and 2 for data of users.

**Cause of the missed points in `segment()`**

- The binding returns `List[bool]`, and the machine code of the TBB loop in `segmentPoints` (wheel for Python 3.10) reads a 64-bit
  word, changes one bit and writes the word back, without a lock or an atomic instruction. This is how `std::vector<bool>` works:
  64 neighbouring labels share a word, so a thread can erase the label that another one has just written.
- Every tenth scan of KITTI 00, three calls for each, two runs: 775 and 1243 of 358,917 dynamic labels were missed, and no static
  point was labelled dynamic. With the query points 64 positions apart (the gaps filled with a point that was never seen) 31 and 37 were missed.
- Same loop added to a copy of the C++ program, all 141 scans, 1,151,612 dynamic labels: `std::vector<bool>` missed 3124 (130 scans
  affected), `std::vector<std::uint8_t>`, filled in the same loop, missed 0. So the map query is right and only the storage of the labels fails.
- If an object with `num_threads=1` was created first in the same process, a second one with several threads made no errors in one test.

**Without TBB** (`-D CMAKE_DISABLE_FIND_PACKAGE_TBB=ON`): the program builds and ends normally, and the output has all 17,362,230
input points of KITTI 00: nothing is removed.

**Demo from a fresh clone of this branch** (image built without cache): the default command, with the download, ended with `PASS`
and the same scores as above. The four offline sequences (KITTI 05 included) and the three online sequences also gave the same
scores as in the tables of "Result", to two decimals. Only this log was changed after the build.

## Changes after the review of the authors

2026-12-30, same computer, no GPU.

- `docker/demo/online.patch` was removed, and `MODE=online` now runs `docker/demo/python_map.py`. No file of the authors is changed in the image.
- The authors corrected `segment()` in `dufomap` 1.1.2 (`std::vector<uint8_t>` for the labels). The image now has 1.1.2 and the script uses all threads.
  On all 141 scans of KITTI 00, three calls of `segment()` with 16 threads for each scan, compared with an object with one thread in the same process:
  0 of 423 calls differ with 1.1.2 (1,151,612 dynamic labels), and 401 of 423 differ with 1.1.1.
- Scores with the new files (SA / DA / AA): online KITTI 00 98.34 / 92.37 / 95.31, Argoverse 2 98.66 / 73.98 / 85.43, semi-indoor 99.94 / 54.76 / 73.98;
  offline KITTI 00, Argoverse 2, semi-indoor and KITTI 05 as in the table of "Result". All are equal to the earlier scores to two decimals. The offline runs of the last three
  sequences were made with 1.1.1 in the image; the offline program does not use the package.
- Answers of the authors: `d_p = 2` in `main.py` was left from the processing of data for another project, and the paper uses 1; KITTI 01 has the frames 150 to 250 (101 scans);
  the difference in KITTI 05 may come from another pose source or an older version of the code or data.
