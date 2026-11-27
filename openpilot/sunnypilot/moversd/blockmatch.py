"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Block matching: for each 8x8 block of the current frame, the integer shift d (within +-R of a centre shift) such that
cur(p) ~ prev(p + d), by the smallest sum of absolute differences, and the SADs one pixel either side of it.
Two implementations with identical results: the compute DSP (HVX kernel dsp/bm.c, loaded through tinygrad's FastRPC
runtime) on the car, and numpy for offline validation on recorded footage.
Frames are uint8, padded by MARGIN on every side; width a multiple of 128, height a multiple of 8.
"""
import ctypes
import os
import subprocess
import sys

import numpy as np

MARGIN, BS, R = 128, 8, 8
PLANES = 7  # dx, dy, sad, sad(dx-1), sad(dx+1), sad(dy-1), sad(dy+1)


def pad(img, w, h, out=None):
  """img (rows, cols) -> padded uint8 (h + 2M, w + 2M), edges replicated. Writes into `out` if given"""
  hh, ww = min(h, img.shape[0]), min(w, img.shape[1])
  if out is None:
    out = np.empty((h + 2 * MARGIN, w + 2 * MARGIN), np.uint8)
  core = out[MARGIN:MARGIN + h, MARGIN:MARGIN + w]
  core[:hh, :ww] = img[:hh, :ww]
  if ww < w: core[:, ww:] = core[:, ww - 1:ww]
  if hh < h: core[hh:, :] = core[hh - 1:hh, :]
  out[:MARGIN, :] = out[MARGIN:MARGIN + 1, :]  # rows above / below; then columns left / right
  out[MARGIN + h:, :] = out[MARGIN + h - 1:MARGIN + h, :]
  out[:, :MARGIN] = out[:, MARGIN:MARGIN + 1]
  out[:, MARGIN + w:] = out[:, MARGIN + w - 1:MARGIN + w]
  return out


class CPUMatcher:
  """numpy, identical to the DSP kernel (same search order, first minimum wins)"""
  def match(self, prev, cur, w, h, cx, cy):
    bh, bw = h // BS, w // BS
    c = cur[MARGIN:MARGIN + h, MARGIN:MARGIN + w].astype(np.int16)
    best = np.full((bh, bw), 2 ** 31 - 1, np.int64); bdx = np.zeros((bh, bw), np.int16); bdy = np.zeros((bh, bw), np.int16)
    for dy in range(-R, R + 1):
      for dx in range(-R, R + 1):
        y0, x0 = MARGIN + dy + cy, MARGIN + dx + cx
        s = np.abs(c - prev[y0:y0 + h, x0:x0 + w].astype(np.int16)).reshape(bh, BS, bw, BS).sum((1, 3), dtype=np.int64)
        better = s < best
        best = np.where(better, s, best); bdx = np.where(better, dx, bdx); bdy = np.where(better, dy, bdy)
    out = np.empty((PLANES, bh, bw), np.int16)
    out[0], out[1], out[2] = bdx + cx, bdy + cy, np.minimum(best, 32767)
    by, bx = np.mgrid[0:bh, 0:bw]
    for k, (ox, oy) in enumerate(((-1, 0), (1, 0), (0, -1), (0, 1)), start=3):
      ys = (MARGIN + by * BS + out[1] + oy)[..., None, None] + np.arange(BS)[:, None]
      xs = (MARGIN + bx * BS + out[0] + ox)[..., None, None] + np.arange(BS)[None, :]
      cc = c.reshape(bh, BS, bw, BS).transpose(0, 2, 1, 3)
      out[k] = np.minimum(np.abs(cc - prev[ys, xs].astype(np.int16)).sum((2, 3)), 32767)
    # off the search window the kernel has no SAD for a neighbour: 32767, as on the DSP
    rx, ry = out[0] - cx, out[1] - cy
    out[3][rx == -R] = 32767; out[4][rx == R] = 32767; out[5][ry == -R] = 32767; out[6][ry == R] = 32767
    return out


_DSP = None


def _dsp(lib_path=None, testsig_dir='/data/movers'):
  """One FastRPC session per process, shared by every matcher: (device, kernel handle)"""
  global _DSP
  if _DSP is None:
    from tinygrad.runtime.ops_dsp import DSPDevice
    # the DSP only loads our unsigned kernel with this device's test signature, which it asks the host for by file name
    os.makedirs(testsig_dir, exist_ok=True)
    serial = int(open('/sys/devices/soc0/serial_number').read().strip(), 0)
    if not os.path.exists(os.path.join(testsig_dir, f'testsig-0x{serial:08x}.so')):
      import tinygrad
      repo = os.path.dirname(os.path.dirname(os.path.realpath(tinygrad.__file__)))  # tinygrad is a symlink into tinygrad_repo
      gen = os.path.join(repo, 'extra', 'testsig', 'generate_testsig.py')
      subprocess.run([sys.executable, gen, '-t', str(serial), '-o', testsig_dir], check=True, capture_output=True)
    os.chdir(testsig_dir)
    dev = DSPDevice('DSP')
    lib = open(lib_path or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dsp', 'bm.so'), 'rb').read()
    _DSP = (dev, dev.open_lib(lib))
  return _DSP


class DSPMatcher:
  """The HVX kernel on the compute DSP. Frames are written straight into DSP-shared (ION) buffers"""
  def __init__(self, w, h, lib_path=None, testsig_dir='/data/movers'):
    from tinygrad.runtime.ops_dsp import rpc_prep_args, rpc_sc
    from tinygrad.runtime.autogen import qcom_dsp
    from tinygrad.device import BufferSpec
    self._prep, self._sc, self._q = rpc_prep_args, rpc_sc, qcom_dsp
    self.w, self.h = w, h
    self.stride = w + 2 * MARGIN
    self.dev, self.handle = _dsp(lib_path, testsig_dir)
    alloc = lambda n: self.dev.allocator.alloc(((n + 4095) // 4096) * 4096, BufferSpec()).buf  # noqa: E731
    fsize = (h + 2 * MARGIN) * self.stride
    self.frames = [alloc(fsize) for _ in range(2)]
    self.params = alloc(6 * 4)
    self.nb = (w // BS) * (h // BS)
    self.out = alloc(PLANES * self.nb * 2)
    self.scratch = alloc((2 * R + 1) ** 2 * 128)  # the kernel's cost table
    self.views = [np.frombuffer((ctypes.c_uint8 * fsize).from_address(f.va_addr), np.uint8).reshape(h + 2 * MARGIN, self.stride) for f in self.frames]
    self.out_view = np.frombuffer((ctypes.c_int16 * (PLANES * self.nb)).from_address(self.out.va_addr), np.int16).reshape(PLANES, h // BS, w // BS)
    self.params_view = np.frombuffer((ctypes.c_int32 * 6).from_address(self.params.va_addr), np.int32)
    self.cur = 0

  def next_frame(self):
    """The buffer to write the next (padded) frame into"""
    self.cur ^= 1
    return self.views[self.cur]

  def match(self, prev_idx, cur_idx, cx, cy):
    self.params_view[:] = (self.w, self.h, self.stride, R, cx, cy)
    import struct, array
    bufs = [self.params, self.frames[cur_idx], self.frames[prev_idx], self.out, self.scratch]
    pra, fds, attrs, _ = self._prep(ins=[vv := memoryview(bytearray(len(bufs) * 8)), off := memoryview(bytearray(len(bufs) * 4))],
                                    outs=[timer := memoryview(bytearray(8)).cast('Q')], in_fds=[b.share_info.fd for b in bufs])
    for i, b in enumerate(bufs): struct.pack_into('i', vv, i * 8, b.size)
    off.cast('I')[:] = array.array('I', tuple(b.offset for b in bufs))
    self._q.FASTRPC_IOCTL_INVOKE_ATTRS(self.dev.rpc_fd, fds=fds, attrs=attrs,
                                      inv=self._q.struct_fastrpc_ioctl_invoke(handle=self.handle, sc=self._sc(method=2, ins=2, outs=1, fds=len(bufs)), pra=pra))
    self.dsp_us = timer[0]
    return self.out_view.copy()
