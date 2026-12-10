#!/bin/bash
# Headless DM-VIO demo on EuRoC (ASL format) mounted at /data/EuRoC/<SEQ>/mav0.
# Mirrors dm-vio-python-tools (download_euroc.py preparation + run_dmvio.py arguments: files=./data
# calib=./camera.txt mode=1 settingsFile=euroc.yaml, DSO start/end frames) and evaluates the RMSE ATE
# with the authors' trajectory_evaluation (SE(3) alignment using DM-VIO's own estimated scale).
# Env: SEQS, ITERS (3), PRESET (0 non-realtime | 1 realtime), EXTRA_ARGS, OUT (/out).
set -u
DATA=${DATA:-/data/EuRoC}; OUT=${OUT:-/out}; ITERS=${ITERS:-3}; PRESET=${PRESET:-0}; EXTRA_ARGS=${EXTRA_ARGS:-}
TOOLS=/opt/dm-vio-python-tools; BIN=/dm-vio/build/bin/dmvio_dataset
ALL="MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult V1_01_easy V1_02_medium V1_03_difficult V2_01_easy V2_02_medium V2_03_difficult"
STARTS=(950 800 410 445 460 22 115 250 26 100 115); ENDS=(3600 3000 2600 1925 2200 2800 1600 2020 2130 2230 1880)
if [ -z "${SEQS:-}" ]; then SEQS=""; for s in $ALL; do [ -d "$DATA/$s/mav0/cam0/data" ] && SEQS="$SEQS $s"; done; fi
[ -z "$SEQS" ] && { echo "[demo] no EuRoC sequence under $DATA"; echo "[demo] RESULT: FAIL"; exit 1; }
RUN=$OUT/dmvioresult-euroc; mkdir -p $RUN/results $RUN/setup $RUN/prep $RUN/runoutputs
echo "[demo] sequences:$SEQS  iters=$ITERS preset=$PRESET nproc=$(nproc) extra='$EXTRA_ARGS'"
i=0; for s in $ALL; do IDX[$i]=$s; i=$((i+1)); done
for S in $SEQS; do
  k=-1; for j in "${!IDX[@]}"; do [ "${IDX[$j]}" = "$S" ] && k=$j; done
  P=$RUN/prep/$S; mkdir -p $P
  # Same preparation as download_euroc.py, written outside the (read-only) dataset folder.
  cp $TOOLS/groundtruth_files/euroc/timesFiles/mav_$S.txt $P/times.txt
  printf "458.654 457.296 367.215 248.375 -0.28340811 0.07395907 0.00019359 1.76187114e-05\n752 480\ncrop\n640 480\n" > $P/camera.txt
  grep -v '^#' $DATA/$S/mav0/imu0/data.csv | tr ',' ' ' > $P/imu.txt
  for it in $(seq 0 $((ITERS-1))); do
    R=$RUN/mav_${S}_$it; mkdir -p $R
    t0=$(date +%s.%N)
    /usr/bin/time -f "%e s wall, %U s user, %S s sys, %M KB maxrss" -o $R/time.txt \
      $BIN files=$DATA/$S/mav0/cam0/data calib=$P/camera.txt tsFile=$P/times.txt imuFile=$P/imu.txt mode=1 \
        preset=$PRESET nogui=1 useimu=1 quiet=1 settingsFile=/dm-vio/configs/euroc.yaml \
        resultsPrefix=$R/ start=${STARTS[$k]} end=${ENDS[$k]} $EXTRA_ARGS > $RUN/runoutputs/mav_${S}_${it}_runoutput.txt 2>&1
    rc=$?
    cp $R/result.txt $RUN/results/mav_${S}_$it.txt 2>/dev/null
    nf=$(( ${ENDS[$k]} - ${STARTS[$k]} )); wall=$(tail -1 $R/time.txt | cut -d' ' -f1); [ $rc -ne 0 ] && echo "[demo] $S run $it CRASHED (exit $rc, $(head -1 $R/time.txt)); counted as failed run (ATE=inf)"
    echo "[demo] $S run $it: exit=$rc frames=$nf $(tail -1 $R/time.txt) -> $(python3 -c "print('%.1f fps, realtime factor %.2f (camera 20 Hz)'%($nf/$wall, $nf/20.0/$wall))") ; poses=$(wc -l < $R/result.txt 2>/dev/null || echo 0)"
  done
done
cd $TOOLS && python3 /dm-vio/docker/eval_euroc.py $RUN $ITERS 2>&1 | grep -v -E "Skipping because does not exist|it/s]"; exit ${PIPESTATUS[0]}
