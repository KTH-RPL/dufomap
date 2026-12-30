#!/usr/bin/env bash
# Clean the map of each sequence with the settings of the paper, score it with
# the authors' benchmark tools and compare the scores with the published ones.
#   SEQS    sequences: 00 av2 semindoor 05 (default: 00)
#   MODE    offline (default): dufomap_run
#           online (DUFOMap* in the paper): the Python package, see python_map.py
#   CONFIG  configuration file, only for offline (default: assets/config.toml)
set -euo pipefail

SEQS="${SEQS:-00}"
DATA="${DATA:-/data}"
WORK="${WORK:-/work}"
CONFIG="${CONFIG:-/opt/dufomap/assets/config.toml}"
MODE="${MODE:-offline}"
case "$MODE" in
  offline | online) ;;
  *) echo "MODE must be offline or online"; exit 2 ;;
esac
MIN_DIS=0.05 # half a voxel, value of the benchmark

declare -A MD5=(
  [00]=87f856c4dd1ad05d0ffd4171f92780a0
  [05]=6bed4fc1e19b7d3e3b08ed6da03ed664
  [av2]=98005cb45457720a4361ef84b83eab39
  [semindoor]=1f15b15fc0e8d649e176e3f8f95d05c7
)

for seq in $SEQS; do
  if [ ! -f "$DATA/$seq/gt_cloud.pcd" ]; then
    echo "[demo] $seq: download from Zenodo record 8160051"
    curl -sSfL --retry 5 -C - -o "$DATA/$seq.zip" \
      "https://zenodo.org/records/8160051/files/$seq.zip"
    echo "${MD5[$seq]}  $DATA/$seq.zip" | md5sum -c -
    unzip -q -o "$DATA/$seq.zip" -d "$DATA"
  fi
  # Outputs are written beside the input, so work in a folder of links.
  mkdir -p "$WORK/$seq"
  ln -sfn "$DATA/$seq/pcd" "$WORK/$seq/pcd"
  ln -sfn "$DATA/$seq/gt_cloud.pcd" "$WORK/$seq/gt_cloud.pcd"
  echo "[demo] $seq: $MODE, $(find "$DATA/$seq/pcd" -name '*.pcd' | wc -l) scans"
  if [ "$MODE" = online ]; then
    program=(python3 /opt/demo/python_map.py "$WORK/$seq" "$WORK/$seq/dufomap_output.pcd" online)
  else
    program=(/opt/dufomap/build/dufomap_run "$WORK/$seq" "$CONFIG")
  fi
  "${program[@]}" > "$WORK/$seq/run.log" 2>&1 \
    || { tail -n 20 "$WORK/$seq/run.log"; exit 1; }
  grep -aE 'Finished!|^\[python\]' "$WORK/$seq/run.log"
  export_eval_pcd "$WORK/$seq" dufomap_output.pcd "$MIN_DIS" > "$WORK/$seq/export.log" 2>&1
done

RESULT_FOLDER="$WORK" ALGOS="dufomap" EVAL_SEQS="$SEQS" \
  python3 /opt/benchmark/scripts/py/eval/evaluate_all.py | tee "$WORK/scores.txt"
python3 /opt/demo/compare.py "$WORK/scores.txt" "$MODE"
