"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

What moversd saw, for offline validation: every processed frame (frame id, time, processing time, sprites) in one-minute
chunks, and short raw (uncompressed) clips of the band crops around movers in our path, under a hard storage cap.
"""
import os
import random
import shutil
import time
from collections import deque

import numpy as np

CHUNK = 1200  # frames per log file (a minute at 20 Hz)
RING = 30  # frames of raw before a trigger (1.5 s), and as many after
CLIP_GAP = 10.0  # s between clips
RANDOM_CLIP = 300.0  # s: also a clip now and then without a trigger, as a baseline
RAW_CAP = 1.5e9  # bytes of raw clips, total
MIN_FREE = 5e9  # bytes free on the disk below which no raw clips are written
IN_PATH = dict(max_z=30.0, half_w=2.5, min_h=0.4, min_a=0.08)


def in_path(s):
  """s: (x0, y0, x1, y1, sign, Z, X, height m, area m2)"""
  return s[5] < IN_PATH['max_z'] and abs(s[6]) < IN_PATH['half_w'] and s[7] >= IN_PATH['min_h'] and s[8] >= IN_PATH['min_a']


class Recorder:
  def __init__(self, root, raw=True):
    self.root, self.raw = root, raw
    self.log_dir, self.raw_dir = os.path.join(root, 'log'), os.path.join(root, 'raw')
    os.makedirs(self.log_dir, exist_ok=True); os.makedirs(self.raw_dir, exist_ok=True)
    self.rows, self.frames = [], []
    self.ring = deque(maxlen=RING)
    self.collect = None  # frames still to add to the clip being recorded
    self.last_clip = 0.0
    self.next_random = time.monotonic() + RANDOM_CLIP * random.random()

  def _raw_bytes(self):
    return sum(os.path.getsize(os.path.join(self.raw_dir, f)) for f in os.listdir(self.raw_dir))

  def add(self, frame_id, t_sof, ms, sprites_by_cam, crops=None):
    """sprites_by_cam: {0: wide sprites, 1: road sprites}; crops: (wide band, road band) uint8 for raw clips"""
    self.frames.append((frame_id, t_sof, ms, len(sprites_by_cam.get(0, [])), len(sprites_by_cam.get(1, []))))
    trigger = False
    for cam, ss in sprites_by_cam.items():
      for s in ss:
        self.rows.append((frame_id, cam, *s))
        trigger |= in_path(s)
    if len(self.frames) >= CHUNK:
      self.flush()
    if not self.raw or crops is None:
      return
    now = time.monotonic()
    self.ring.append((frame_id, crops[0], crops[1]))
    if self.collect is not None:
      self.collect[1].append((frame_id, crops[0], crops[1]))
      if len(self.collect[1]) >= RING:
        self._save_clip(*self.collect); self.collect = None
    elif (trigger and now - self.last_clip > CLIP_GAP) or now > self.next_random:
      self.collect = ('trigger' if trigger else 'random', list(self.ring))
      self.last_clip = now; self.next_random = now + RANDOM_CLIP

  def _save_clip(self, kind, frames):
    try:
      if shutil.disk_usage(self.root).free < MIN_FREE or self._raw_bytes() > RAW_CAP:
        return
      ids = np.array([f[0] for f in frames]); wide = np.stack([f[1] for f in frames]); road = np.stack([f[2] for f in frames])
      np.savez(os.path.join(self.raw_dir, f'{kind}_{ids[0]}.npz'), frame_id=ids, wide=wide, road=road)
    except Exception:
      pass

  def flush(self):
    if not self.frames:
      return
    f = np.array(self.frames, np.float64)
    r = np.array(self.rows, np.float64).reshape(-1, 11)
    path = os.path.join(self.log_dir, f'{int(time.time())}_{int(f[0, 0])}.npz')
    np.savez(path, frames=f, sprites=r)  # frames: frame_id, t_sof, ms, n_wide, n_road; sprites: frame_id, cam, box(4), sign, Z, X, h, area
    self.frames, self.rows = [], []
