#!/usr/bin/env python3
"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

moversd on recorded footage: the same CameraMovers and Recorder as on the car, fed from the recorded (HEVC) videos and
the logged motion and calibration, keyed by the same frame ids, so the car's live output can be compared frame by frame.
usage: offline.py <wide ecamera.hevc> <road fcamera.hevc> <ego.npz: frame_id, t, ang, speed, rpy, height> <out dir> [max frames]
"""
import os
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from movers import CameraMovers, W, H  # noqa: E402
from blockmatch import CPUMatcher  # noqa: E402
from recorder import Recorder  # noqa: E402


def frames(path):
  p = subprocess.Popen(['ffmpeg', '-v', 'error', '-i', path, '-f', 'rawvideo', '-pix_fmt', 'gray', '-'], stdout=subprocess.PIPE, bufsize=W * H * 2)
  while True:
    b = p.stdout.read(W * H)
    if len(b) < W * H:
      break
    yield np.frombuffer(b, np.uint8).reshape(H, W)


def main(wide_path, road_path, ego_path, out, max_frames=10 ** 9):
  ego = np.load(ego_path)
  m = lambda w, h: CPUMatcher()  # noqa: E731  identical results to the car's DSP kernel
  cams = {0: CameraMovers('wide', ego['rpy'], float(ego['height']), m), 1: CameraMovers('road', ego['rpy'], float(ego['height']), m)}
  rec = Recorder(out, raw=False)
  for i, (yw, yr) in enumerate(zip(frames(wide_path), frames(road_path))):
    if i >= min(len(ego['frame_id']), max_frames):
      break
    t0 = time.monotonic()
    sw, _ = cams[0].update(yw, ego['ang'][i], speed=float(ego['speed'][i]))
    sr, _ = cams[1].update(yr, ego['ang'][i], speed=float(ego['speed'][i]))
    rec.add(int(ego['frame_id'][i]), int(ego['t'][i]), (time.monotonic() - t0) * 1e3, {0: sw, 1: sr}, None,
            (cams[0].field, cams[1].field), (*ego['ang'][i], float(ego['speed'][i]), *ego['rpy'], float(ego['height'])))
  rec.flush(wait=True)


if __name__ == '__main__':
  main(*sys.argv[1:5], *[int(a) for a in sys.argv[5:6]])
