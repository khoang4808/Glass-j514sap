/* SPDX-License-Identifier: MIT */
#ifndef NTASI_APPLE_MCA_CROSSOVER_CORE_H
#define NTASI_APPLE_MCA_CROSSOVER_CORE_H

/*
 * Fixed-point 2-way Linkwitz-Riley (LR4) speaker crossover + woofer subsonic
 * high-pass + excursion peak ceiling for the 6-speaker MacBook Pro 14" array
 * (J314 / J414 / J514) at 48 kHz.
 *
 * Pure integer Q2.30 biquad arithmetic (zero floating point) so it is safe at
 * DISPATCH_LEVEL inside the DMA refill DPC and bit-exact in host unit tests.
 *
 * Acoustic & mechanical protection per side (left and right independent):
 *   - Tweeters (slots 2, 3): 4th-order LR HPF @ 1600 Hz (-24 dB/oct, plus
 *     TAS2764's built-in 800 Hz hardware DC_BLK0 HPF) + -2.0 dB trim + peak
 *     ceiling (-1.4 dBFS).  Blocks bass/low-mid energy (>24 dB at 800 Hz,
 *     >48 dB at 400 Hz, >72 dB at 200 Hz, >96 dB at 100 Hz) to prevent tweeter
 *     mechanical excursion damage.
 *   - Woofers (slots 0, 1, 4, 5): 4th-order LR subsonic HPF @ 150 Hz
 *     (-24 dB/oct below 150 Hz to protect the force-cancelling laptop woofers
 *     from sub-bass over-excursion) cascaded with 4th-order LR LPF @ 1600 Hz
 *     (sums flat with the tweeter HPF) + peak ceiling (-1.4 dBFS).
 */

#include <stddef.h>
#include <stdint.h>

#ifndef NTASI_MCA_CROSSOVER_ENABLED
#define NTASI_MCA_CROSSOVER_ENABLED 0
#endif

#define NTASI_MCA_FIR_TAPS 256u

struct ntasi_mca_biquad_state {
    int64_t x1;
    int64_t x2;
    int64_t y1;
    int64_t y2;
};

struct ntasi_mca_limiter_state {
    int64_t  env_q31;
    uint32_t hold_cnt;
};

struct ntasi_mca_crossover_side {
    /* Bankstown psychoacoustic bass enhancer (20-200 Hz -> 200-600 Hz harmonics) */
    struct ntasi_mca_biquad_state bx_hpf_20;
    struct ntasi_mca_biquad_state bx_lpf_200;
    struct ntasi_mca_biquad_state bx_hpf_200;
    struct ntasi_mca_biquad_state bx_lpf_600;
    /* Shared 256-tap circular FIR history buffer (Q27) */
    int32_t fir_hist[NTASI_MCA_FIR_TAPS];
    unsigned int fir_pos;
    /* Woofer 70 Hz LR4 subsonic excursion protection */
    struct ntasi_mca_biquad_state wf_hpf[2];
    /* Tweeter 200 Hz safety sub-bass block (on top of J314 tweeter FIR + HW 800 Hz HPF) */
    struct ntasi_mca_biquad_state tw_hpf;
};

struct ntasi_mca_crossover_state {
    struct ntasi_mca_crossover_side left;
    struct ntasi_mca_crossover_side right;
    /* Stereo-linked peak-hold dynamic envelope limiters (no per-sample waveshaping) */
    struct ntasi_mca_limiter_state wf_lim;
    struct ntasi_mca_limiter_state tw_lim;
};

void ntasi_mca_crossover_reset(struct ntasi_mca_crossover_state *state);

/*
 * Map `frames` stereo 24-in-32 left-justified samples in `in` (2 * frames)
 * into six crossover-filtered amplifier slots in `out` (6 * frames):
 *   slot 0: Left Woofer 1     slot 1: Right Woofer 1
 *   slot 2: Left Tweeter      slot 3: Right Tweeter
 *   slot 4: Left Woofer 2     slot 5: Right Woofer 2
 *
 * Returns 0 (NTASI_MCA_RENDER_OK) on success, negative error code on invalid
 * arguments or insufficient out_capacity.
 */
int ntasi_mca_crossover_map_stereo_to_amps(struct ntasi_mca_crossover_state *state,
                                           const int32_t *in, size_t frames,
                                           int32_t *out, size_t out_capacity);

#endif /* NTASI_APPLE_MCA_CROSSOVER_CORE_H */
