// Block-matching motion on the compute DSP (HVX, 128-byte vectors).
// Frames: uint8, padded by MARGIN px on every side, row stride a multiple of 128. For each 8x8 block of the current
// frame: the integer shift (within +-R of a global centre shift) to the previous frame with the smallest sum of absolute
// differences, plus the SADs one pixel either side of it (for sub-pixel refinement on the CPU).
#include <hexagon_types.h>
#include <hvx_hexagon_protos.h>

struct dcvs_v2_req { int type; int _pad; _Bool dcvs_enable; char dcvs_option; _Bool set_latency; int latency;
  _Bool set_dcvs_params; short _pad2; char target_corner; char min_corner; char max_corner; int _pad3[3];};
int HAP_power_set(void*, void*);
typedef union { struct { void *pv; unsigned int len; } buf; struct { int fd; unsigned int offset; } dma; } remote_arg;
void* HAP_mmap(void *addr, int len, int prot, int flags, int fd, long offset);
int HAP_munmap(void *addr, int len);
unsigned long long HAP_perf_get_time_us(void);

typedef long HVX_UV __attribute__((__vector_size__(128), __aligned__(1)));
#define BS 8
#define MARGIN 128  // a multiple of 128: current-frame rows are loaded with aligned vector loads

typedef struct { int w, h, stride, r, cx, cy; } params_t;
#define RMAX 8
// cost table (host-provided scratch, no globals: the DSP loader caps the segment count): per strip, word 2j of entry k =
// SAD of block j at shift k  // w, h: frame size without padding (w % 128 == 0, h % 8 == 0)

__attribute__((unused)) static inline unsigned sad8(const unsigned char *a, const unsigned char *b, int stride) {
  unsigned s = 0;
  for (int y = 0; y < BS; y++)
    for (int x = 0; x < BS; x++) { int d = (int)a[y * stride + x] - (int)b[y * stride + x]; s += d < 0 ? -d : d; }
  return s;
}

__attribute__((noinline)) static void match(const params_t *p, const unsigned char * restrict cur0, const unsigned char * restrict prev0,
                                            short * restrict out, HVX_Vector * restrict cost) {
  const int S = p->stride, R = p->r, bw = p->w / BS, bh = p->h / BS, nb = bw * bh;
  const unsigned char *cur = cur0 + MARGIN * S + MARGIN, *prev = prev0 + MARGIN * S + MARGIN;
  short *odx = out, *ody = out + nb, *osad = out + 2 * nb, *oxm = out + 3 * nb, *oxp = out + 4 * nb, *oym = out + 5 * nb, *oyp = out + 6 * nb;
  HVX_Vector best_v __attribute__((aligned(128))), code_v __attribute__((aligned(128)));
  const HVX_Vector ones = Q6_V_vsplat_R(0x01010101);
  (void)ones;
  for (int by = 0; by < bh; by++) {
    for (int sx = 0; sx < p->w; sx += 128) {
      HVX_Vector best = Q6_V_vsplat_R(0x7fffffff), code = Q6_V_vsplat_R(0);
      const unsigned char *crow = cur + by * BS * S + sx;
      HVX_Vector cvec[BS];
#pragma unroll
      for (int r = 0; r < BS; r++) cvec[r] = *(const HVX_Vector *)(crow + r * S);
      for (int dy = -R; dy <= R; dy++) {
        for (int dx = -R; dx <= R; dx++) {
          const unsigned char *prow = prev + (by * BS + dy + p->cy) * S + sx + dx + p->cx;
          HVX_Vector acc = Q6_V_vzero();
#pragma unroll
          for (int r = 0; r < BS; r++) {
            HVX_Vector q = *(const HVX_UV *)(prow + r * S);
            acc = Q6_Vuw_vrmpyacc_VuwVubRub(acc, Q6_Vub_vabsdiff_VubVub(cvec[r], q), 0x01010101);
          }
          HVX_Vector sum = Q6_Vw_vadd_VwVw(acc, Q6_V_vror_VR(acc, 4));  // word 2j = SAD of block j (8 columns)
          cost[(dy + R) * (2 * R + 1) + (dx + R)] = sum;
          HVX_VectorPred better = Q6_Q_vcmp_gt_VwVw(best, sum);
          best = Q6_V_vmux_QVV(better, sum, best);
          code = Q6_V_vmux_QVV(better, Q6_V_vsplat_R(((dy + 128) << 8) | (dx + 128)), code);
        }
      }
      best_v = best; code_v = code;
      const int *bv = (const int *)&best_v, *cv = (const int *)&code_v;
      for (int j = 0; j < 16 && sx + j * BS < p->w; j++) {
        int bx = sx / BS + j, i = by * bw + bx;
        int dx = (cv[2 * j] & 0xff) - 128, dy = ((cv[2 * j] >> 8) & 0xff) - 128;
        odx[i] = dx + p->cx; ody[i] = dy + p->cy; osad[i] = bv[2 * j] > 32767 ? 32767 : bv[2 * j];
        // the SADs one pixel either side of the best shift were computed in the search: look them up (32767 off the window)
        const int k = (dy + R) * (2 * R + 1) + (dx + R), n = 2 * R + 1;
        const int *cs = (const int *)cost;
#define C(kk) (cs[(kk) * 32 + 2 * j] > 32767 ? 32767 : cs[(kk) * 32 + 2 * j])
        oxm[i] = dx > -R ? C(k - 1) : 32767; oxp[i] = dx < R ? C(k + 1) : 32767;
        oym[i] = dy > -R ? C(k - n) : 32767; oyp[i] = dy < R ? C(k + n) : 32767;
#undef C
      }
    }
  }
}

// buffers: 0 params (params_t), 1 current frame (padded), 2 previous frame (padded), 3 out (7 planes of int16 per block),
// 4 scratch ((2R+1)^2 vectors)
int entry(unsigned long long handle, unsigned int sc, remote_arg *pra) {
  struct dcvs_v2_req req = {.type = 7, .dcvs_enable = 0, .set_latency = 1, .latency = 100, .set_dcvs_params = 1, .target_corner = 6};
  HAP_power_set((void *)handle, (void *)&req);
  if ((sc >> 24) != 2) return 0;
  int sz[5]; for (int i = 0; i < 5; i++) sz[i] = *(int *)((char *)pra[0].buf.pv + i * 8);
  int *off = (int *)pra[1].buf.pv;
  void *b[5];
  for (int i = 0; i < 5; i++) b[i] = (char *)HAP_mmap(0, sz[i], 3, 0, pra[3 + i].dma.fd, 0) + off[i];
  unsigned long long start = HAP_perf_get_time_us();
  match((const params_t *)b[0], (const unsigned char *)b[1], (const unsigned char *)b[2], (short *)b[3], (HVX_Vector *)b[4]);
  *(unsigned long long *)(pra[2].buf.pv) = HAP_perf_get_time_us() - start;
  for (int i = 0; i < 5; i++) HAP_munmap((char *)b[i] - off[i], sz[i]);
  return 0;
}
