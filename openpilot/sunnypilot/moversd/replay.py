#!/usr/bin/env python3
"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

moversd's sprites again, from its own logs: the crossness fields it logged (what the block matching found, before any
threshold) and the motion and calibration it used, through the same sprites_from_field(). Gives exactly the car's
sprites, so anything after the block matching can be changed and re-scored on every frame of every drive, with no
video. usage: replay.py <log dir> [<out dir>]  (no out dir: check that the replay reproduces the logged sprites)
"""
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from movers import CameraMovers  # noqa: E402


def chunks(log_dir):
  for f in sorted(glob.glob(os.path.join(log_dir, '*.npz')), key=lambda f: int(os.path.basename(f).split('_')[0])):
    z = np.load(f)
    if 'field_wide' in z.files and z['frames'].shape[1] >= 13:
      yield f, z


def replay(log_dir):
  """per chunk: (file, frames, logged sprites, replayed sprites) -- sprites as rows (frame_id, cam, ...)"""
  cams, calib, last = None, None, None
  for f, z in chunks(log_dir):
    F = z['frames']; rows = []
    for i, fr in enumerate(F):
      fid = int(fr[0]); c = (tuple(fr[9:12]), float(fr[12]))
      if cams is None or (last is not None and not 0 < fid - last < 100):  # first chunk, or a new drive: start afresh
        cams = {0: CameraMovers('wide', np.array(c[0]), c[1], lambda w, h: None), 1: CameraMovers('road', np.array(c[0]), c[1], lambda w, h: None)}
        calib = c
      elif c != calib:
        for m in cams.values():
          m.set_calibration(np.array(c[0]), c[1])
        calib = c
      last = fid
      for cam, m in cams.items():
        name = 'wide' if cam == 0 else 'road'
        for s in m.sprites_from_field(z[f'field_{name}'][i], fr[5:8], float(fr[8])):
          rows.append((fid, cam, *s))
    yield f, F, z['sprites'], np.array(rows, np.float64).reshape(-1, 12)


if __name__ == '__main__':
  log_dir = sys.argv[1]
  out = sys.argv[2] if len(sys.argv) > 2 else None
  if out:
    os.makedirs(out, exist_ok=True)
  n_logged = n_same = 0
  for f, F, logged, rep in replay(log_dir):
    if out:
      np.savez(os.path.join(out, os.path.basename(f)), frames=F, sprites=rep)
    else:
      n_logged += len(logged)
      same = len(logged) == len(rep) and np.allclose(np.nan_to_num(logged, nan=-9), np.nan_to_num(rep, nan=-9), rtol=1e-6, atol=1e-4)
      n_same += len(logged) if same else 0
      print(os.path.basename(f), 'logged', len(logged), 'replayed', len(rep), 'identical' if same else 'DIFFERENT')
  if not out:
    print(f'{n_same}/{n_logged} logged sprites reproduced exactly')
