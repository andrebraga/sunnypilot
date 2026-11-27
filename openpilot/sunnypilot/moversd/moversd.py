#!/usr/bin/env python3
"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

moversd: passive. Reads both road cameras' uncompressed frames and our own motion and calibration, finds movers cutting
across our track (movers.py) and only records them (recorder.py) for offline validation against the recorded footage.
It publishes nothing; no other process reads anything from it.
Block matching runs on the compute DSP (blockmatch.py); the rest on core 6, with the OpenCV venv at /data/detbench/venv.
Enabled by the file /data/movers/ENABLE.
"""
import os
import signal
import sys
import time

import numpy as np
from concurrent.futures import ThreadPoolExecutor

from openpilot.cereal import messaging
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from movers import CameraMovers  # noqa: E402
from blockmatch import DSPMatcher  # noqa: E402
from recorder import Recorder  # noqa: E402

ROOT = '/data/movers'
CORE = 6


def luma(buf):
  """The Y plane: rows of `stride` bytes, padded below `height` up to `uv_offset` (2048 x 1216 for 1928 x 1208)"""
  y = np.asarray(buf.data[:buf.uv_offset])
  return y.reshape(-1, buf.stride)[:buf.height, :buf.width]


def main():
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # the manager stops us with SIGTERM: keep the last chunk
  try:
    os.sched_setaffinity(0, {CORE})
  except Exception:
    pass
  sm = messaging.SubMaster(['deviceMotion', 'extrinsicsCalibration'])
  road = VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  wide = VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_WIDE_ROAD, True)
  while not road.connect(False):
    time.sleep(0.1)
  while not wide.connect(False):
    time.sleep(0.1)
  rec = Recorder(ROOT)
  pool = ThreadPoolExecutor(2)  # both cameras at once: the DSP calls and most numpy/OpenCV work release the GIL
  cams = None
  rpy, height = np.zeros(3), 1.26
  try:
    while True:
      br = road.recv()
      bw = wide.recv()
      if br is None or bw is None:
        continue
      # the cameras are synced: same frame id. Catch up whichever is behind
      for _ in range(3):
        if wide.frame_id < road.frame_id:
          bw = wide.recv()
        elif road.frame_id < wide.frame_id:
          br = road.recv()
        else:
          break
      if br is None or bw is None or road.frame_id != wide.frame_id:
        continue
      sm.update(0)
      if sm.seen['extrinsicsCalibration']:
        c = sm['extrinsicsCalibration']
        new = np.array(list(c.rpyCalib)) if len(c.rpyCalib) == 3 else rpy
        h = float(c.height[0]) if len(c.height) else height
        if cams is not None and (np.abs(new - rpy).max() > 2e-3 or abs(h - height) > 0.02):
          for m in cams.values():
            m.set_calibration(new, h)
        rpy, height = new, h
      if cams is None:
        cams = {0: CameraMovers('wide', rpy, height, DSPMatcher), 1: CameraMovers('road', rpy, height, DSPMatcher)}
      a = sm['deviceMotion'].angularVelocityDevice
      ang = (a.x, a.y, a.z)
      v = sm['deviceMotion'].velocityDevice
      speed = (v.x ** 2 + v.y ** 2 + v.z ** 2) ** 0.5
      t0 = time.monotonic()
      fw = pool.submit(cams[0].update, luma(bw), ang, 0.05, speed)
      fr = pool.submit(cams[1].update, luma(br), ang, 0.05, speed)
      (sw, cw), (sr, cr) = fw.result(), fr.result()
      ms = (time.monotonic() - t0) * 1e3
      rec.add(road.frame_id, road.timestamp_sof, ms, {0: sw, 1: sr}, (cw, cr), (cams[0].field, cams[1].field), (*ang, speed, *rpy, height))
  finally:
    rec.flush(wait=True)


if __name__ == '__main__':
  main()
