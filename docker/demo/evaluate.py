#!/usr/bin/env python3
"""Evaluate an iG-LIO run on NCLT.

  evaluate.py <lio_odom.txt> <groundtruth_<date>.csv> <node.log> [--max-ate M]

lio_odom.txt is the TUM trajectory iG-LIO writes to <pkg>/result/; the ground truth is NCLT's
utime,x,y,z,roll,pitch,yaw CSV. Poses are associated by nearest time stamp (<= 20 ms), aligned with a
SE(3) Umeyama fit (as in the paper's Table III, "verified via the SE(3) alignment") and the APE RMSE of
the translation part is reported. Timing and feature counts are parsed from the node's glog output.
Prints "[demo] RESULT: PASS" if the run covered the bag and the ATE RMSE is <= --max-ate (default 2 m).
"""
import argparse
import re

import numpy as np


def umeyama_se3(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    cov = (dst - mu_d).T @ (src - mu_s) / len(src)
    u, _, vt = np.linalg.svd(cov)
    s = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s[2, 2] = -1
    rot = u @ s @ vt
    return rot, mu_d - rot @ mu_s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('traj')
    ap.add_argument('gt')
    ap.add_argument('log')
    ap.add_argument('--max-ate', type=float, default=2.0)
    a = ap.parse_args()

    est = np.loadtxt(a.traj, ndmin=2)
    gt = np.genfromtxt(a.gt, delimiter=',')
    gt = gt[np.all(np.isfinite(gt), axis=1)]
    gt_t = gt[:, 0] * 1e-6
    idx = np.clip(np.searchsorted(gt_t, est[:, 0]), 1, len(gt_t) - 1)
    idx = np.where(np.abs(gt_t[idx - 1] - est[:, 0]) < np.abs(gt_t[idx] - est[:, 0]), idx - 1, idx)
    ok = np.abs(gt_t[idx] - est[:, 0]) <= 0.02
    p_est, p_gt = est[ok, 1:4], gt[idx[ok], 1:4]
    rot, trans = umeyama_se3(p_est, p_gt)
    err = np.linalg.norm(p_est @ rot.T + trans - p_gt, axis=1)
    rmse = float(np.sqrt(np.mean(err ** 2)))
    gt_len = float(np.linalg.norm(np.diff(p_gt, axis=0), axis=1).sum())
    est_len = float(np.linalg.norm(np.diff(est[:, 1:4], axis=0), axis=1).sum())

    txt = open(a.log, errors='replace').read()
    feats = [int(x) for x in re.findall(r'curr_feat_num: (\d+)', txt)]
    frames = re.findall(r'lidar_frame_count: (\d+)', txt)
    times = dict(re.findall(r'> \[ (.+?) \] average time usage: ([0-9.eE+-]+) ms', txt))

    print('[eval] poses written     : %d (%.1f s of trajectory)' % (len(est), est[-1, 0] - est[0, 0]))
    print('[eval] matched to GT     : %d (|dt| <= 20 ms)' % ok.sum())
    print('[eval] GT path length    : %.1f m (estimate %.1f m)' % (gt_len, est_len))
    print('[eval] ATE RMSE (SE3)    : %.3f m  (mean %.3f, max %.3f m) = %.2f %% of path'
          % (rmse, err.mean(), err.max(), 100 * rmse / max(gt_len, 1e-9)))
    if frames:
        print('[eval] LiDAR frames      : %s' % frames[-1])
    if feats:
        print('[eval] effective features: mean %.1f per scan' % np.mean(feats))
    for k, v in times.items():
        print('[eval] time %-28s: %.3f ms' % (k, float(v)))
    ok_run = len(est) > 100 and rmse <= a.max_ate
    print('[demo] RESULT: %s' % ('PASS' if ok_run else 'FAIL'))
    return 0 if ok_run else 1


if __name__ == '__main__':
    raise SystemExit(main())
