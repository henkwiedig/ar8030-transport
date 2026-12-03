/*
 * bc_replay -- replays a flight trace (extract_trace.py) through the real
 * tx/bitrate_ctl.c in virtual time and reports how the video would have
 * fared.
 *
 *   replay <trace.csv> <rules|pi> [key=value ...]
 *
 * bb_ioctl, http_get_status, clock_gettime and usleep are mocked: every
 * usleep() of the controller advances a virtual clock and steps the plant
 * model, so a 15-minute flight replays in well under a second,
 * single-threaded and deterministic. key=value overrides PI/rules
 * parameters (see apply_override()) for tuning sweeps.
 *
 * Plant model (constants measured on the Ascent air, 2026-10-02/03):
 *  - encoder: 100 fps, output rate follows the set rate with a 300 ms
 *    first-order lag, a keyframe every 100 frames (gopSize 1.0 s) at 4x
 *    the average frame, the other frames scaled so the mean stays at the
 *    rate; waybeam refuses rates below its floor (409, wb_floor=, default
 *    1000; divided by video0.fpsDivisor, as waybeam's is); optionally an
 *    encoder floor (enc_floor=, kbps, default 0 = none): the rate at QP 51,
 *    which it delivers whatever it is asked for below that -- ~500 on the
 *    bench with the default bins, more in motion; video0.fpsDivisor=N
 *    (tx -D) encodes every Nth frame, N times as far apart, and divides the
 *    encoder floor by N;
 *  - encode latency 12 ms (healthy "pts age" on the bench);
 *  - frame-shm ring of 8 slots between encoder and transmitter, a frame
 *    arriving at a full ring is dropped (waybeam full_drops);
 *  - transmitter drains frame by frame at 0.59 x link capacity (21.5 of
 *    36.7 Mbit/s measured at MCS 12), nothing while disconnected;
 *  - the delay the controller sees is pts -> last byte written (EWMA 1/8),
 *    exactly what tx/main.c publishes;
 *  - radio distress from the trace: ground SNR / LDPC drive the LDPC ratio
 *    the air would read and BB_EVENT_RETX_TOO_MANY events.
 */
#include "bitrate_ctl.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* ------------------------------------------------------------ trace */
typedef struct {
    double t;
    int conn;
    double cap;
    double snr;
    int ldpc;
} sample_t;
static sample_t *tr;
static int tr_n;

static void load_trace(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) {
        perror(path);
        exit(1);
    }
    char line[256];
    int cap = 0;
    if (!fgets(line, sizeof(line), f)) /* header */
        exit(1);
    while (fgets(line, sizeof(line), f)) {
        if (tr_n == cap) {
            cap = cap ? cap * 2 : 1024;
            tr = realloc(tr, cap * sizeof(*tr));
        }
        sample_t *s = &tr[tr_n];
        if (sscanf(line, "%lf,%d,%lf,%lf,%d", &s->t, &s->conn, &s->cap, &s->snr, &s->ldpc) == 5)
            tr_n++;
    }
    fclose(f);
}

static int tr_idx;
static const sample_t *trace_at(double t)
{
    while (tr_idx + 1 < tr_n && tr[tr_idx + 1].t <= t)
        tr_idx++;
    return &tr[tr_idx];
}

/* ------------------------------------------------------- virtual time */
static uint64_t vt_us; /* virtual CLOCK_MONOTONIC */

int clock_gettime(clockid_t id, struct timespec *ts)
{
    (void)id;
    ts->tv_sec = (time_t)(vt_us / 1000000u);
    ts->tv_nsec = (long)(vt_us % 1000000u) * 1000;
    return 0;
}

/* ------------------------------------------------------------- plant */
#define FPS          100
#define GOP          100
#define ENC_LAG_S    0.3
#define ENC_LAT_MS   20.0
#define RING_SLOTS   8
static int wb_floor = 1000; /* waybeam's floor (300 on CV610 from 0.84.3), override wb_floor= */
static int enc_floor = 0;   /* encoder's own floor at the full frame rate, override enc_floor= */
static int fps_div = 1;     /* video0.fpsDivisor as last set */
static unsigned n_fps_switch;
static int focus_on;             /* fpv.roiEnabled as last set (tx -F, roi_max_kbps=) */
static unsigned n_focus_switch;
static double n_focus_ms[3];     /* connected ms with focus on: set < 3000, 3000-6000, >= 6000 */
static double n_div_ms[5];  /* connected ms at each divisor */
/* calibrated against the recorded flights, overridable via env for that */
static double IDR_FACTOR = 4.0;
static double DRAIN_EFF = 0.72; /* calibrated: rules replay vs recorded 03.10 flights */

static bitrate_ctl_cfg_t cfg;
static volatile int g_stop;
static venc_frame_ring_hdr_t ring_hdr;
static venc_frame_ring_t ring = {.hdr = &ring_hdr};

static double set_kbps = 8000;   /* what waybeam was told */
static double enc_kbps = 8000;   /* what the encoder currently produces */
static double next_frame_us;
static unsigned frame_no;
typedef struct {
    double bits;
    double pts_us;
} frame_t;
static frame_t q[RING_SLOTS];
static int q_head, q_n;
static int inflight;
typedef struct {
    double bits;   /* written into the chip, still to go out over the radio */
    double pts_us;
    int written;   /* tx has handed over the whole frame */
} chip_frame_t;
#define CHIP_FRAMES 256
static chip_frame_t chip_q[CHIP_FRAMES];
static int chip_head, chip_n;
static double chip_bits;
/* calibrated against the PI flight 2026-10-03 13:22 (queue D per capacity) */
static double SDIO_KBPS = 21700;            /* host -> chip, measured write rate */
static double CHIP_BUF_BITS = 65536 * 8.0;  /* tx_buf_size */

/* per-capacity samples of the published queueing delay (DSTAT=1) */
static double ds_cap[16], *ds_val[16];
static size_t ds_n[16];
static int ds_caps;
static void dstat_add(double cap, double v)
{
    int i;
    for (i = 0; i < ds_caps && ds_cap[i] != cap; i++)
        ;
    if (i == ds_caps) {
        if (ds_caps == 16)
            return;
        ds_cap[ds_caps++] = cap;
    }
    ds_val[i] = realloc(ds_val[i], (ds_n[i] + 1) * sizeof(double));
    ds_val[i][ds_n[i]++] = v;
}
static frame_t cur;
static int cur_behind;      /* frames waiting in the ring when cur was taken */
static uint64_t cur_take_us;
static double cur_left;
static double delay_ewma_us = 0;
static int low_water = RING_SLOTS;
static uint64_t lw_window_start;
static double next_retx_us;
static double tl_from = -1, tl_to = -1; /* TIMELINE=from,to (trace seconds) */

/* bb_ioctl event callbacks */
static void (*retx_cb)(void *, void *);
static void (*mcs_cb)(void *, void *);
static double last_cap;

/* stats */
static uint64_t n_frames, n_drop, n_late50, n_late100;
static double max_delay_ms, sum_set_good, n_set_good, sum_set, n_set, sum_sent;
static double sec_start_sum, sec_start_n, sec_ring_max;
static uint64_t sec_start_us;
static double *sec_avgs;
static size_t n_sec;
static uint64_t n_sec_ring50;
static double *delays;
static size_t n_delays, cap_delays;

static void record_delay(double ms)
{
    if (n_delays == cap_delays) {
        cap_delays = cap_delays ? cap_delays * 2 : 65536;
        delays = realloc(delays, cap_delays * sizeof(double));
    }
    delays[n_delays++] = ms;
    if (ms > 50)
        n_late50++;
    if (ms > 100)
        n_late100++;
    if (ms > max_delay_ms)
        max_delay_ms = ms;
}

static void plant_step_1ms(void)
{
    double t_s = vt_us / 1e6;
    const sample_t *s = trace_at(t_s);
    double cap = s->conn ? s->cap : 0;
    if (cap != last_cap && mcs_cb)
        mcs_cb(NULL, NULL);
    last_cap = cap;

    /* encoder */
    double out_kbps = set_kbps;
    if (out_kbps < (double)enc_floor / fps_div)
        out_kbps = (double)enc_floor / fps_div;
    enc_kbps += (out_kbps - enc_kbps) * (0.001 / ENC_LAG_S);
    if (s->conn)
        n_div_ms[fps_div]++;
    if (s->conn && focus_on)
        n_focus_ms[set_kbps < 3000 ? 0 : set_kbps < 6000 ? 1 : 2]++;
    if (vt_us >= next_frame_us) {
        next_frame_us += 1e6 * fps_div / FPS;
        double avg = enc_kbps * 1000.0 * fps_div / FPS;
        double bits = (frame_no % GOP == 0) ? avg * IDR_FACTOR : avg * (GOP - IDR_FACTOR) / (GOP - 1);
        frame_no++;
        if (s->conn) {
            n_frames++;
            if (q_n == RING_SLOTS) {
                n_drop++;
            } else {
                q[(q_head + q_n) % RING_SLOTS] = (frame_t){bits, (double)vt_us - ENC_LAT_MS * 1000};
                q_n++;
            }
        }
    }

    /* link down: the air resets the ring and the transmitter (a new
     * session starts on reconnect), nothing queued survives */
    if (!s->conn) {
        q_n = 0;
        inflight = 0;
        chip_n = 0;
        chip_bits = 0;
    }

    /* transmitter, two stages like the real air:
     *  1. tx writes the frame into the chip's buffer over SDIO (SDIO_KBPS),
     *     as far as the buffer has room -- the write time tx/main.c
     *     measures;
     *  2. the chip drains its buffer over the radio at cap x DRAIN_EFF --
     *     a frame counts as delivered (end-to-end delay stats) once its
     *     last bit has gone out. */
    double rf_bits = cap * DRAIN_EFF;          /* kbps -> bits per ms */
    while (rf_bits > 0 && chip_n) {
        chip_frame_t *cf = &chip_q[chip_head];
        if (cf->bits <= 0 && !cf->written)
            break; /* head frame is still being written */
        double take = cf->bits < rf_bits ? cf->bits : rf_bits;
        cf->bits -= take;
        rf_bits -= take;
        chip_bits -= take;
        sum_sent += take;
        if (cf->bits <= 0 && cf->written) {
            record_delay(((double)vt_us - cf->pts_us) / 1000.0);
            chip_head = (chip_head + 1) % CHIP_FRAMES;
            chip_n--;
        }
    }
    double sdio_bits = SDIO_KBPS;               /* kbps -> bits per ms */
    while (sdio_bits > 0) {
        if (!inflight) {
            if (!q_n)
                break;
            cur = q[q_head];
            q_head = (q_head + 1) % RING_SLOTS;
            q_n--;
            cur_left = cur.bits;
            inflight = 1;
            cur_behind = q_n;
            cur_take_us = vt_us;
            sec_start_sum += ((double)vt_us - cur.pts_us) / 1000.0;
            sec_start_n++;
            if (chip_n == CHIP_FRAMES) /* bookkeeping limit, never hit in practice */
                break;
            chip_q[(chip_head + chip_n) % CHIP_FRAMES] = (chip_frame_t){0, cur.pts_us, 0};
            chip_n++;
        }
        double room = CHIP_BUF_BITS - chip_bits;
        if (room <= 0)
            break;
        double take = cur_left < sdio_bits ? cur_left : sdio_bits;
        if (take > room)
            take = room;
        cur_left -= take;
        sdio_bits -= take;
        chip_bits += take;
        chip_q[(chip_head + chip_n - 1) % CHIP_FRAMES].bits += take;
        if (cur_left <= 0) {
            inflight = 0;
            chip_q[(chip_head + chip_n - 1) % CHIP_FRAMES].written = 1;
            /* what tx/main.c publishes: frames behind x frame interval + write time */
            double q_us = cur_behind * (1e6 * fps_div / FPS) + (double)(vt_us - cur_take_us) + 2000; /* + RPC overhead */
            delay_ewma_us += (q_us - delay_ewma_us) / 8.0;
            __atomic_store_n(&cfg.delay_us, (uint32_t)delay_ewma_us, __ATOMIC_RELEASE);
            __atomic_store_n(&cfg.last_tx_done_ms, vt_us / 1000, __ATOMIC_RELEASE);
        }
    }

    /* per-capacity queueing delay, sampled every 100 ms, for calibration */
    if (s->conn && vt_us % 100000 == 0)
        dstat_add(cap, delay_ewma_us / 1000.0);

    /* ring low water, published per 200 ms window like waybeam */
    if (q_n < low_water)
        low_water = q_n;
    if (vt_us - lw_window_start >= 200000) {
        __atomic_store_n(&ring_hdr.low_water_slots, (uint16_t)low_water, __ATOMIC_RELAXED);
        low_water = q_n;
        lw_window_start = vt_us;
    }

    /* radio distress -> RETX_TOO_MANY events */
    if (s->conn && retx_cb && vt_us >= next_retx_us) {
        double period = 0;
        if (s->snr < 6 || s->ldpc >= 300)
            period = 0.3;
        else if (s->snr < 10 || s->ldpc > 0)
            period = 1.0;
        if (period > 0) {
            retx_cb(NULL, NULL);
            next_retx_us = vt_us + period * 1e6;
        }
    }

    /* per-second figures comparable with the recorded "tx stats" */
    if (vt_us - sec_start_us >= 1000000) {
        sec_ring_max = q_n; /* instantaneous at the boundary, like the "tx stats" print */
        if (s->conn && sec_start_n) {
            sec_avgs = realloc(sec_avgs, (n_sec + 1) * sizeof(double));
            sec_avgs[n_sec++] = sec_start_sum / sec_start_n;
            if (sec_ring_max >= RING_SLOTS / 2)
                n_sec_ring50++;
        }
        sec_start_sum = sec_start_n = sec_ring_max = 0;
        sec_start_us = vt_us;
    }

    if (tl_from >= 0 && t_s >= tl_from && t_s <= tl_to && vt_us % 250000 == 0)
        printf("tl %7.2f cap %6.0f set %6.0f enc %6.0f delay %6.1f ring %d\n", t_s, cap, set_kbps, enc_kbps,
               delay_ewma_us / 1000.0, q_n);

    /* bookkeeping */
    if (s->conn) {
        sum_set += set_kbps;
        n_set++;
        if (cap >= 18288) {
            sum_set_good += set_kbps;
            n_set_good++;
        }
    }
}

int usleep(useconds_t us)
{
    for (useconds_t i = 0; i < us / 1000; i++) {
        vt_us += 1000;
        plant_step_1ms();
    }
    if (vt_us / 1e6 > tr[tr_n - 1].t)
        g_stop = 1;
    return 0;
}

/* --------------------------------------------------------- SDK mocks */
int bb_ioctl(bb_dev_handle_t *dev, uint32_t req, const void *in, void *out)
{
    (void)dev;
    const sample_t *s = trace_at(vt_us / 1e6);
    if (req == BB_GET_MCS) {
        if (!s->conn)
            return -1;
        ((bb_get_mcs_out_t *)out)->throughput = (uint32_t)s->cap;
        return 0;
    }
    if (req == BB_GET_USER_QUALITY) {
        bb_get_user_quality_out_t *o = out;
        double r = (s->snr < 5 || s->ldpc >= 300) ? 1.0 : (s->snr < 9 || s->ldpc > 0) ? 0.3 : 0.0;
        o->qualities[0].ldpc_num = 1000;
        o->qualities[0].ldpc_err = (uint16_t)(r * 1000);
        return s->conn ? 0 : -1;
    }
    if (req == BB_SET_EVENT_SUBSCRIBE) {
        const bb_set_event_callback_t *sub = in;
        if (sub->event == BB_EVENT_RETX_TOO_MANY)
            retx_cb = (void (*)(void *, void *))sub->callback;
        if (sub->event == BB_EVENT_MCS_CHANGE)
            mcs_cb = (void (*)(void *, void *))sub->callback;
        return 0;
    }
    return 0;
}

int http_get_status(const char *host, int port, const char *path, int timeout_ms)
{
    (void)host;
    (void)port;
    (void)timeout_ms;
    /* one request is accepted or refused as a whole, like waybeam's */
    int div = fps_div;
    const char *d = strstr(path, "fpsDivisor=");
    if (d) {
        div = atoi(d + 11);
        if (div != 1 && div != 2 && div != 4)
            return 409;
    }
    if (strstr(path, "fpv.roiEnabled=")) {
        int on = strstr(path, "fpv.roiEnabled=true") != NULL;
        if (on != focus_on)
            n_focus_switch++;
        focus_on = on;
    }
    const char *b = strstr(path, "bitrate=");
    unsigned v = b ? (unsigned)atoi(b + 8) : (unsigned)set_kbps;
    if (v < (unsigned)wb_floor / (unsigned)div)
        return 409;
    if (div != fps_div)
        n_fps_switch++;
    fps_div = div;
    if (b)
        set_kbps = v;
    return 200;
}

/* ------------------------------------------------------------ config */
static void defaults(int mode)
{
    static ar8030_link_t link = {.dev = (bb_dev_handle_t *)1, .sockfd = -1};
    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = mode;
    cfg.link = &link;
    cfg.waybeam_host = "127.0.0.1";
    cfg.waybeam_port = 80;
    /* tx/main.c defaults */
    cfg.margin = 0.545;
    cfg.min_kbps = 512;
    cfg.max_kbps = 35000;
    cfg.hysteresis = 0.05;
    cfg.min_interval_ms = 500;
    cfg.poll_interval_ms = 500;
    cfg.ring = &ring;
    cfg.ring_backlog_high_slots = 6;
    cfg.ring_backoff = 0.92;
    cfg.ramp_step = 0.25;
    cfg.ramp_settle_ms = 1000;
    cfg.unstable_window_ms = 3000;
    cfg.unstable_ramp_step = 0.10;
    cfg.probe_ceiling_frac = 0.95;
    cfg.probe_hold_ms = 15000;
    cfg.roi_max_kbps = 0;
    cfg.roi_recovery_ms = 1500;
    cfg.fps_div_max = 1;
    cfg.fps_recovery_ms = 1000;
    cfg.ldpc_ratio_high = 0; /* = tx/main.c: off, the air reads its uplink */
    cfg.ldpc_backoff = 0.85;
    cfg.ldpc_severe_ratio = 0;
    cfg.retx_severe_events = 3;
    cfg.severe_backoff = 0.4;
    cfg.retx_event_backoff = 0.85;
    /* = tx/main.c's PI defaults */
    cfg.pi_delay_set_ms = 15;
    cfg.pi_kp_up = 0.006;
    cfg.pi_kp_down = 0.02;
    cfg.pi_ki_up = 0.01;
    cfg.pi_ki_down = 0.05;
    cfg.pi_k_min = 0.2;
    cfg.pi_k_max = 1.1;
    cfg.pi_slew_up = 2.0;
    cfg.pi_severe_k = 0.5;
    cfg.pi_retx_severe_events = 6;
    cfg.pi_mild_trim = 0.85;
    cfg.pi_recover_per_s = 0;
    cfg.stop_flag = &g_stop;
}

static void apply_override(const char *kv)
{
    char key[64];
    double v;
    if (sscanf(kv, "%63[^=]=%lf", key, &v) != 2) {
        fprintf(stderr, "bad override %s\n", kv);
        exit(1);
    }
#define D(name) else if (!strcmp(key, #name)) cfg.name = v
#define I(name) else if (!strcmp(key, #name)) cfg.name = (int)v
    if (0) {
    }
    D(pi_delay_set_ms); D(pi_kp_up); D(pi_kp_down); D(pi_ki_up); D(pi_ki_down); D(pi_k_min); D(pi_k_max);
    D(pi_slew_up); D(pi_severe_k); D(pi_mild_trim); D(margin); D(ramp_step); D(severe_backoff);
    D(ldpc_ratio_high); D(ldpc_severe_ratio); I(retx_severe_events); I(pi_retx_severe_events); D(pi_recover_per_s);
    I(max_kbps); I(min_kbps); I(roi_max_kbps); I(unstable_window_ms); I(ramp_settle_ms);
    I(fps_div_max); I(fps_recovery_ms); I(roi_recovery_ms);
    else if (!strcmp(key, "wb_floor"))
        wb_floor = (int)v;
    else if (!strcmp(key, "enc_floor"))
        enc_floor = (int)v;
    else {
        fprintf(stderr, "unknown key %s\n", key);
        exit(1);
    }
}

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: replay <trace.csv> <rules|pi> [key=value ...]\n");
        return 1;
    }
    load_trace(argv[1]);
    defaults(!strcmp(argv[2], "pi") ? BITRATE_CTL_MODE_PI : BITRATE_CTL_MODE_RULES);
    for (int i = 3; i < argc; i++)
        apply_override(argv[i]);
    if (getenv("TIMELINE"))
        sscanf(getenv("TIMELINE"), "%lf,%lf", &tl_from, &tl_to);
    if (getenv("IDR_FACTOR"))
        IDR_FACTOR = atof(getenv("IDR_FACTOR"));
    if (getenv("DRAIN_EFF"))
        DRAIN_EFF = atof(getenv("DRAIN_EFF"));
    if (getenv("SDIO_KBPS"))
        SDIO_KBPS = atof(getenv("SDIO_KBPS"));
    if (getenv("CHIP_BUF_KB"))
        CHIP_BUF_BITS = atof(getenv("CHIP_BUF_KB")) * 1024 * 8;
    if (!getenv("REPLAY_LOG") && !freopen("/dev/null", "w", stderr))
        return 1;

    vt_us = 1000000;
    next_frame_us = vt_us;
    bitrate_ctl_run(&cfg);

    qsort(delays, n_delays, sizeof(double), cmp_d);
    qsort(sec_avgs, n_sec, sizeof(double), cmp_d);
    if (getenv("DSTAT"))
        for (int i = 0; i < ds_caps; i++) {
            qsort(ds_val[i], ds_n[i], sizeof(double), cmp_d);
            size_t m = ds_n[i];
            printf("dstat C=%5.0f n=%5zu queue D p10/p50/p90 %5.1f/%5.1f/%5.1f ms\n", ds_cap[i], m,
                   ds_val[i][m / 10], ds_val[i][m / 2], ds_val[i][m * 9 / 10]);
        }
    if (getenv("CALIB"))
        printf("calib %-6s write-start avg/s p50 %5.1f p90 %5.1f max %6.1f ms  ring>=50%% in %.1f%% of s  dropped %.2f%%\n",
               argv[2], n_sec ? sec_avgs[n_sec / 2] : 0, n_sec ? sec_avgs[n_sec * 9 / 10] : 0,
               n_sec ? sec_avgs[n_sec - 1] : 0, n_sec ? 100.0 * n_sec_ring50 / n_sec : 0,
               n_frames ? 100.0 * n_drop / n_frames : 0);
    double p50 = n_delays ? delays[n_delays / 2] : 0, p99 = n_delays ? delays[n_delays * 99 / 100] : 0;
    printf("%-6s frames %6llu  dropped %5llu (%.2f%%)  delay p50 %5.1f p99 %6.1f max %7.1f ms  "
           ">50ms %5.2f%% >100ms %5.2f%%  mean set %6.0f kbps (good link %6.0f)  sent %5.2f Mbit/s\n",
           argv[2], (unsigned long long)n_frames, (unsigned long long)n_drop,
           n_frames ? 100.0 * n_drop / n_frames : 0, p50, p99, max_delay_ms,
           n_delays ? 100.0 * n_late50 / n_delays : 0, n_delays ? 100.0 * n_late100 / n_delays : 0,
           n_set ? sum_set / n_set : 0, n_set_good ? sum_set_good / n_set_good : 0,
           n_set ? sum_sent / (n_set / 1000.0) / 1e6 : 0);
    if (cfg.roi_max_kbps)
        printf("%-6s focus on %.1f%% of the time (set <3000 %.1f%%, 3000-6000 %.1f%%, >=6000 %.1f%%), %u switches\n",
               argv[2], n_set ? 100.0 * (n_focus_ms[0] + n_focus_ms[1] + n_focus_ms[2]) / n_set : 0,
               n_set ? 100.0 * n_focus_ms[0] / n_set : 0, n_set ? 100.0 * n_focus_ms[1] / n_set : 0,
               n_set ? 100.0 * n_focus_ms[2] / n_set : 0, n_focus_switch);
    if (cfg.fps_div_max > 1)
        printf("%-6s frame rate 1/2 %.1f%% 1/4 %.1f%% of the time, %u switches\n", argv[2],
               n_set ? 100.0 * n_div_ms[2] / n_set : 0, n_set ? 100.0 * n_div_ms[4] / n_set : 0, n_fps_switch);
    return 0;
}
