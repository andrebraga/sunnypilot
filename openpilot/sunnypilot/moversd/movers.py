"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Movers that cut across our track, from both road cameras, without classification.

Motion per 8x8 block at half resolution (block matching: on the compute DSP in the car, numpy offline, identical), our own
rotation taken out with the gyro, then the motion component across the direction the static scene streams in as we drive
(away from the point we're heading to).
Static scenery and anything moving along our track stream radially and drop out; what's left cuts across our track.
Connected silhouettes of it, one direction at a time, are put on the road with the car's calibration: distance, lateral
offset, height and moving silhouette area in metres.

numpy + OpenCV, no scipy: the same code runs on the car (live frames) and offline (recorded video).
"""
import json
import os

import cv2
import numpy as np

from blockmatch import BS, MARGIN, R, pad

W, H = 1928, 1208
SCALE = 0.5
VIEW_FROM_DEVICE = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float)  # device x fwd y right z down -> camera x right y down z fwd
LENS = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'lens.json')))

FLOOR = {'wide': 0.8, 'road': 1.5}  # px per frame at half res (the road camera has ~4.4x the pixels per degree)
CURV = 80  # SAD curvature (one pixel either side of the best shift, in x and in y): below, flat or a pure edge
INVALID = -128  # crossness field value where the block match isn't trustworthy
MIN_AX2 = 0.25 ** 2  # mean across_x^2 over a blob below which its lateral speed is not observable
# The wide camera sees the dash reflected in the windshield over the near road: a fixed, textured layer over a moving
# one, and block matching there reports motion that isn't. Blocks (wide band, 8x8 at half res) where the car's own
# structure shows as edges in the average of ~3000 frames from two sets of daytime drives, within 8 m of road.
REFLECTION = {'wide': np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'reflection_wide.npy'))}
WINDOW_MARGIN = 1.5  # half-res px: road whose predicted motion comes closer than this to the search window's edge isn't measured
F_HALF = {'wide': LENS['f'] * SCALE, 'road': 2648.0 * SCALE}
BAND = {'wide': (28, 250, 1760, 820), 'road': (0, 480, 1928, 1208)}  # full-res x0, y0, x1, y1


def rotvec_to_mat(v):
  v = np.asarray(v, float); th = np.linalg.norm(v)
  if th < 1e-12:
    return np.eye(3)
  k = v / th; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
  return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def euler_to_mat(rpy):
  """openpilot's rot_from_euler: R = Rz(yaw) Ry(pitch) Rx(roll)"""
  r, p, y = rpy
  Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
  Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
  Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
  return Rz @ Ry @ Rx


def wide_px_to_ray(px):
  f, k = LENS['f'], LENS['k1']
  u = px - [LENS['cx'], LENS['cy']]; r = np.linalg.norm(u, axis=-1, keepdims=True) + 1e-9
  t = r / f
  for _ in range(6):
    t = t - (f * (t + k * t ** 3) - r) / (f * (1 + 3 * k * t ** 2))
  return np.concatenate([np.sin(t) * u / r, np.cos(t)], -1)


def wide_ray_to_px(d):
  f, k = LENS['f'], LENS['k1']
  t = np.arccos(np.clip(d[..., 2] / np.linalg.norm(d, axis=-1), -1, 1))[..., None]
  rho = np.linalg.norm(d[..., :2], axis=-1, keepdims=True) + 1e-12
  return np.array([LENS['cx'], LENS['cy']]) + f * (t + k * t ** 3) * d[..., :2] / rho


def road_px_to_ray(px):
  kr = LENS['road_kr']; xd = (px - [W / 2, H / 2]) / 2648.0; xu = xd.copy()
  for _ in range(6):
    xu = xd / (1 + kr * np.sum(xu ** 2, -1, keepdims=True))
  d = np.concatenate([xu, np.ones(xu.shape[:-1] + (1,))], -1)
  return d / np.linalg.norm(d, axis=-1, keepdims=True)


def road_ray_to_px(d):
  xu = d[..., :2] / d[..., 2:3]
  return np.array([W / 2, H / 2]) + 2648.0 * xu * (1 + LENS['road_kr'] * np.sum(xu ** 2, -1, keepdims=True))


R_WIDE_FROM_ROAD = rotvec_to_mat(LENS['road_to_wide_rotvec'])
CAMS = {'wide': (wide_px_to_ray, wide_ray_to_px, R_WIDE_FROM_ROAD), 'road': (road_px_to_ray, road_ray_to_px, np.eye(3))}


def silhouettes(blobs, overlap=0.3, gap_px=48):
  """Blobs of one sign stacked on each other (overlapping horizontally, a small vertical gap) are one mover: a person's
  legs and torso move differently and split into fragments. -> groups of blob indices"""
  par = list(range(len(blobs)))

  def root(i):
    while par[i] != i:
      par[i] = par[par[i]]
      i = par[i]
    return i
  for i, (a, sa) in enumerate((b[0], b[1]) for b in blobs):
    for j in range(i + 1, len(blobs)):
      b, sb = blobs[j][0], blobs[j][1]
      if sa != sb or min(a[2], b[2]) - max(a[0], b[0]) < overlap * min(a[2] - a[0], b[2] - b[0]):
        continue
      if max(a[1], b[1]) - min(a[3], b[3]) <= max(min(a[3] - a[1], b[3] - b[1]), gap_px):
        par[root(i)] = root(j)
  groups = {}
  for i in range(len(blobs)):
    groups.setdefault(root(i), []).append(i)
  return list(groups.values())


class CameraMovers:
  """matcher_factory(w, h) -> blockmatch.DSPMatcher (car) or a CPUMatcher (offline)"""
  def __init__(self, cam, rpy_calib, height, matcher_factory):
    self.cam = cam
    self.to_ray, self.to_px, R_cam_road = CAMS[cam]
    x0, y0, x1, y1 = [int(v * SCALE) for v in BAND[cam]]
    self.box = (x0, y0, x1, y1)
    self.w = ((x1 - x0 + 127) // 128) * 128  # matcher frame: width a multiple of 128, height of 8
    self.h = ((y1 - y0) // BS) * BS
    self.bh, self.bw = self.h // BS, self.w // BS
    by, bx = np.mgrid[0:self.bh, 0:self.bw].astype(np.float32)
    grid = np.stack([x0 + bx * BS + BS / 2, y0 + by * BS + BS / 2], -1)  # block centres, half-res px
    rays = self.to_ray(grid / SCALE)
    self.Rcam = R_cam_road @ VIEW_FROM_DEVICE  # device -> this camera
    eps = 1e-3; self.J = []
    for ax in range(3):  # image motion (half-res px) per rad of rotation about each device axis (points at infinity)
      w = np.zeros(3); w[ax] = eps
      Rot = rotvec_to_mat(self.Rcam @ w)
      self.J.append(((self.to_px(rays @ Rot) * SCALE - grid) / eps).astype(np.float32))
    self.grid, self.rays = grid, rays
    ci = (self.bh // 2, self.bw // 2)
    self.J_centre = np.array([J[ci] for J in self.J])  # (3 axes, 2)
    self.set_calibration(rpy_calib, height)
    self.m = matcher_factory(self.w, self.h)
    self.dsp = hasattr(self.m, 'next_frame')
    self.prev = None
    self.field = None  # the last frame's crossness (int8, 1/8 px per frame; INVALID: no trustworthy match): logged

  def set_calibration(self, rpy_calib, height):
    self.rpy, self.h_cam = np.asarray(rpy_calib, float), float(height)
    device_from_car = euler_to_mat(self.rpy)
    self.car_from_cam = device_from_car.T @ self.Rcam.T
    t = self.Rcam @ (device_from_car @ np.array([1.0, 0, 0]))  # where the car is heading, in this camera
    away = self.to_px(self.rays - 0.02 * t) * SCALE - self.grid
    away /= np.linalg.norm(away, axis=-1, keepdims=True) + 1e-9
    self.across = np.stack([-away[..., 1], away[..., 0]], -1).astype(np.float32)
    self.Ja = [(J * self.across).sum(-1) for J in self.J]  # each rotation field's across component
    # the road's image motion per metre we drive forward, at each block (half-res px); nan above the horizon
    d = self.rays @ self.car_from_cam.T
    hit = d[..., 2] > 1e-3
    P = np.where(hit[..., None], d * (self.h_cam / np.where(hit, d[..., 2], 1.0))[..., None], np.nan)
    P2 = (P - np.array([1.0, 0, 0])) @ self.car_from_cam  # car frame -> this camera
    with np.errstate(invalid='ignore'):
      self.Jt = np.where(hit[..., None] & (P[..., :1] > 1.0), self.to_px(np.nan_to_num(P2, nan=1.0)) * SCALE - self.grid, np.nan).astype(np.float32)

  def ground(self, px_full):
    d = self.to_ray(np.asarray(px_full, float)) @ self.car_from_cam.T  # car frame: x fwd, y right, z down
    s = np.where(d[:, 2] > 0.01, self.h_cam / np.maximum(d[:, 2], 1e-6), np.nan)
    return s * d[:, 0], s * d[:, 1]

  def crop(self, y_full):
    """y_full: full-res luma (H x W). The band at half resolution"""
    x0, y0, x1, y1 = self.box
    half = cv2.resize(y_full, (int(W * SCALE), int(H * SCALE)), interpolation=cv2.INTER_AREA)
    return half[y0:y1, x0:x1]

  def update(self, y_full, ang_dev, dt=0.05, speed=None):
    """Returns (sprites [(x0, y0, x1, y1 full-res px, sign, Z, X, height m, area m2, lateral speed m/s)], band crop).
    Leaves what the sprites are made from in self.field, for the log: from it (and our motion) sprites_from_field() gives
    exactly the car's sprites offline"""
    img = self.crop(y_full)
    if self.dsp:
      pad(img, self.w, self.h, out=self.m.next_frame()); cur = self.m.cur
    else:
      cur = pad(img, self.w, self.h)
    prev, self.prev = self.prev, cur
    self.field = np.full((self.bh, self.bw), INVALID, np.int8)
    if prev is None:
      return [], img
    w = np.asarray(ang_dev, np.float32) * dt
    rot_c = w @ self.J_centre  # our rotation's image motion at the band centre
    lim = MARGIN - R - BS
    cx, cy = (int(np.clip(round(-v), -lim, lim)) for v in rot_c)  # search around where the rotation moves things
    o = self.m.match(prev, cur, cx, cy) if self.dsp else self.m.match(prev, cur, self.w, self.h, cx, cy)
    dx, dy, s, xm, xp, ym, yp = (o[k].astype(np.float32) for k in range(7))
    kx, ky = xm + xp - 2 * s, ym + yp - 2 * s
    sx = np.where(kx > 0, (xm - xp) / (2 * np.maximum(kx, 1e-6)), 0.0).clip(-0.5, 0.5)
    sy = np.where(ky > 0, (ym - yp) / (2 * np.maximum(ky, 1e-6)), 0.0).clip(-0.5, 0.5)
    fx, fy = -(dx + sx), -(dy + sy)  # motion of the block from the previous frame to this one, half-res px
    valid = (np.minimum(kx, ky) >= CURV) & (np.abs(dx - cx) < R) & (np.abs(dy - cy) < R)  # well localised, not at the window edge
    cross = fx * self.across[..., 0] + fy * self.across[..., 1] - (self.Ja[0] * w[0] + self.Ja[1] * w[1] + self.Ja[2] * w[2])
    # crossness in 1/8 px per frame (int8; INVALID where the match isn't trustworthy)
    self.field = np.where(valid, np.clip(np.rint(cross * 8), -127, 127), INVALID).astype(np.int8)
    return self.sprites_from_field(self.field, ang_dev, speed, dt), img

  def measurable(self, ang_dev, speed, dt=0.05):
    """blocks where the road's predicted motion (our rotation, and our speed over the ground plane) stays well inside
    the block search window: near the car at speed it doesn't, and the best match in the window is then some texture
    alias -- false crossing movers at the bottom of the band"""
    if speed is None:
      return np.ones((self.bh, self.bw), bool)
    w = np.asarray(ang_dev, np.float32) * dt
    rot = w[0] * self.J[0] + w[1] * self.J[1] + w[2] * self.J[2]
    lim = MARGIN - R - BS
    centre = -np.array([np.clip(round(-v), -lim, lim) for v in w @ self.J_centre], np.float32)  # the window's centre as image motion
    pred = rot + self.Jt * (speed * dt)
    with np.errstate(invalid='ignore'):
      return ~(np.abs(pred - centre) > R - WINDOW_MARGIN).any(-1)  # nan (above the horizon): measurable

  def sprites_from_field(self, field, ang_dev, speed=None, dt=0.05):
    valid = (field != INVALID) & self.measurable(ang_dev, speed, dt)
    if self.cam in REFLECTION:
      valid &= ~REFLECTION[self.cam]
    cross = np.where(valid, field.astype(np.float32) / 8, 0.0).astype(np.float32)
    sig = float(np.median(np.abs(cross[valid]))) * 1.4826 if valid.any() else 1.0
    thr = max(FLOOR[self.cam], 5.0 * sig)
    x0, y0, _, _ = self.box
    k = BS / SCALE  # full-res px per block
    blobs = []  # (box full-res, sign, cells, sum crossness * across_x, sum across_x^2)
    ax = self.across[..., 0]
    for sign in (1, -1):
      cells = ((cross * sign) > thr).astype(np.uint8)
      if not cells.any():
        continue
      cells = cv2.morphologyEx(cells, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
      n, lab, st, _ = cv2.connectedComponentsWithStats(cells)
      for i in range(1, n):
        bx, by, bw, bh, area = st[i]
        if area < 2:
          continue
        box = [x0 / SCALE + bx * k, y0 / SCALE + by * k, x0 / SCALE + (bx + bw) * k, y0 / SCALE + (by + bh) * k]
        m = lab == i
        blobs.append((box, sign, int(area), float((cross[m] * ax[m]).sum()), float((ax[m] ** 2).sum())))
    out = []
    f_full = F_HALF[self.cam] / SCALE
    for g in silhouettes(blobs):
      box = [min(blobs[j][0][0] for j in g), min(blobs[j][0][1] for j in g), max(blobs[j][0][2] for j in g), max(blobs[j][0][3] for j in g)]
      area, cax, axx = (sum(blobs[j][q] for j in g) for q in (2, 3, 4))
      Z, X = self.ground(np.array([[(box[0] + box[2]) / 2, box[3]]]))  # by its lowest edge: its feet
      Z, X = float(Z[0]), float(X[0])
      if not np.isfinite(Z) or Z < 0.5 or Z > 60:
        continue
      # its lateral speed over the ground, measured, not differentiated: sideways motion vx shows as f vx / Z px/s
      # horizontally, of which the cross product keeps the across_x share; least squares over its cells. Near the
      # horizon line sideways motion looks like expansion: not observable there (nan)
      v = cax / axx / F_HALF[self.cam] / dt * Z if axx >= MIN_AX2 * area else float('nan')
      out.append((*box, blobs[g[0]][1], Z, X, (box[3] - box[1]) * Z / f_full, area * k * k * (Z / f_full) ** 2, v))
    return out
