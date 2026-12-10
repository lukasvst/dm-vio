"""Evaluate DM-VIO EuRoC runs with the authors' dm-vio-python-tools (evaluate_run) and compare to paper Table I."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, '/opt/dm-vio-python-tools')
from trajectory_evaluation.evaluate import evaluate_run, Dataset

PAPER = dict(MH_01_easy=0.065, MH_02_easy=0.044, MH_03_medium=0.097, MH_04_difficult=0.102, MH_05_difficult=0.096,
             V1_01_easy=0.048, V1_02_medium=0.045, V1_03_difficult=0.069, V2_01_easy=0.029, V2_02_medium=0.050,
             V2_03_difficult=0.114)
run, iters = Path(sys.argv[1]), int(sys.argv[2])
res, res_gt = evaluate_run(run, Dataset.euroc, iters, 'replication', always_reevaluate=True)
ok = True; n = 0
print('[demo] RMSE ATE [m] (SE(3) align, DM-VIO estimated scale); gt-scale = Sim(3)-style with gt scale')
print('[demo] %-16s %-28s %8s %8s %8s %6s' % ('sequence', 'runs', 'median', 'paper', 'gt-scale', 'scErr%'))
for j, name in enumerate(res.folder_names):
    errs = res.errors[:, j]
    if not np.isfinite(errs).any() and not (run / 'results' / ('%s_0.txt' % name)).exists():
        continue
    n += 1
    med = np.median(errs)
    seq = name.replace('mav_', '')
    print('[demo] %-16s %-28s %8.3f %8.3f %8.3f %6.2f' % (seq, ' '.join('%.3f' % e for e in errs), med,
          PAPER[seq], np.median(res_gt.errors[:, j]), res.median_scale_errors[j]))
    if not np.isfinite(med) or med > 3 * PAPER[seq]:
        ok = False
print('[demo] evaluated %d sequences' % n)
print('[demo] RESULT: %s' % ('PASS' if ok and n > 0 else 'FAIL'))
sys.exit(0 if ok and n > 0 else 1)
