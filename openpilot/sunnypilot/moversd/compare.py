#!/usr/bin/env python3
"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The car's live moversd log against the same code run offline on the recorded footage, frame by frame:
 - how many frames the car processed and dropped, and how long each took on the car
 - sprite agreement (in our path and overall), live vs recorded
 - raw clips: the uncompressed band crops against the decoded recording of the same frames, and crossness from each
usage: compare.py <live dir (log/, raw/)> <offline dir (log/)> [<segment dir with ecamera.hevc, fcamera.hevc> <ego.npz>]
"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from movers import CameraMovers  # noqa: E402
from blockmatch import CPUMatcher  # noqa: E402

IN_PATH = lambda s: (s[:, 7] < 30) & (np.abs(s[:, 8]) < 2.5) & (s[:, 9] >= 0.4) & (s[:, 10] >= 0.08)  # noqa: E731


def load(d):
  F, S = [], []
  for f in sorted(glob.glob(os.path.join(d, 'log', '*.npz')), key=lambda f: int(os.path.basename(f).split('_')[0])):
    z = np.load(f); F.append(z['frames'][:, :5]); S.append(z['sprites'][:, :11])  # the columns all versions have
  return (np.concatenate(F) if F else np.zeros((0, 5))), (np.concatenate(S) if S else np.zeros((0, 12)))


def match_frames(lf, of, tol=25e6):
  """(live row, offline row) pairs of the same frame"""
  by_id = {}
  for j, (fid, t) in enumerate(of[:, :2]):
    by_id.setdefault(int(fid), []).append((t, j))
  pairs = []
  for i, (fid, t) in enumerate(lf[:, :2]):
    for t2, j in by_id.get(int(fid), []):
      if abs(t2 - t) < tol:
        pairs.append((i, j))
        break
  return pairs


def by_frame(F, S):
  """frame row -> its sprites (logs are in frame order, sprites in the order of their frames)"""
  out = {i: [] for i in range(len(F))}
  fids, fi = F[:, 0].astype(np.int64), 0
  for r in S:
    while fi < len(fids) and fids[fi] != int(r[0]):
      fi += 1
    if fi < len(fids):
      out[fi].append(r)
  return {i: np.array(v).reshape(-1, S.shape[1]) for i, v in out.items()}


def iou(a, b):
  lt = np.maximum(a[:, None, :2], b[None, :, :2]); rb = np.minimum(a[:, None, 2:], b[None, :, 2:])
  inter = (rb - lt).clip(0).prod(-1)
  return inter / ((a[:, 2:] - a[:, :2]).prod(1)[:, None] + (b[:, 2:] - b[:, :2]).prod(1)[None] - inter + 1e-9)


def main(live_dir, off_dir, seg_dir=None, ego_path=None):
  lf, ls = load(live_dir); of, os_ = load(off_dir)
  out = {}
  ids = lf[:, 0].astype(np.int64)
  gaps = np.diff(ids)  # in log order; a drop back marks a new drive
  gaps = gaps[(gaps > 1) & (gaps < 100)]
  out['live'] = dict(frames=len(ids), dropped=int((gaps - 1).sum()), stalls=int(len(gaps)), longest_stall_frames=int(gaps.max() - 1) if len(gaps) else 0,
                     ms_median=float(np.median(lf[:, 2])) if len(lf) else None, ms_p90=float(np.percentile(lf[:, 2], 90)) if len(lf) else None,
                     ms_max=float(lf[:, 2].max()) if len(lf) else None)
  # a frame is (frame id, start-of-frame time): ids restart with every drive, and the log's time differs by a few ms
  pairs = match_frames(lf, of)
  out['frames in both'] = len(pairs)
  L, O = by_frame(lf, ls), by_frame(of, os_)
  agree = dict(live_in_path=0, offline_in_path=0, matched=0)
  for i, j in pairs:
    a, b = L[i], O[j]
    a, b = a[IN_PATH(a)], b[IN_PATH(b)]
    agree['live_in_path'] += len(a); agree['offline_in_path'] += len(b)
    if len(a) and len(b):
      agree['matched'] += int((iou(a[:, 2:6], b[:, 2:6]).max(1) >= 0.3).sum())
  out['in-path sprites'] = agree
  out['sprites per frame'] = dict(live=float(len(ls) / max(len(lf), 1)), offline=float(len(os_) / max(len(of), 1)))
  # raw clips vs the recording
  if seg_dir and ego_path:
    from offline import frames
    ego = np.load(ego_path); fid_to_idx = {int(f): i for i, f in enumerate(ego['frame_id'])}
    clips = sorted(glob.glob(os.path.join(live_dir, 'raw', '*.npz')))
    rows = []
    for c in clips:
      z = np.load(c); cids = z['frame_id']
      idx = [fid_to_idx.get(int(f)) for f in cids]
      if any(i is None for i in idx): continue
      want = set(idx); dec = {}
      for cam, name in ((0, 'ecamera.hevc'), (1, 'fcamera.hevc')):
        m = CameraMovers('wide' if cam == 0 else 'road', ego['rpy'], float(ego['height']), lambda w, h: CPUMatcher())
        for i, y in enumerate(frames(os.path.join(seg_dir, name))):
          if i in want: dec[(cam, i)] = m.crop(y)
          if i > max(want): break
      for k, (f, i) in enumerate(zip(cids, idx)):
        for cam, key in ((0, 'wide'), (1, 'road')):
          raw = z[key][k].astype(np.float32); rec = dec[(cam, i)].astype(np.float32)
          rows.append((cam, float(np.abs(raw - rec).mean()), float(np.percentile(np.abs(raw - rec), 99))))
    if rows:
      r = np.array(rows)
      out['raw vs recording (grey levels)'] = {('wide' if c == 0 else 'road'): dict(mean_abs=float(r[r[:, 0] == c, 1].mean()), p99=float(r[r[:, 0] == c, 2].mean()))
                                              for c in (0, 1) if (r[:, 0] == c).any()}
  print(json.dumps(out, indent=1))


if __name__ == '__main__':
  main(*sys.argv[1:])
