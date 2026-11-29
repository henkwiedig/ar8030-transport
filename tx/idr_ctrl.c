#include "idr_ctrl.h"

#include "ar8030_chunk.h"
#include "bitrate_ctl.h"
#include "chunk_stream.h"
#include "http_get.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define IDR_CTRL_READ_TIMEOUT_MS 200
#define IDR_CTRL_TOKENS          16 /* recent tokens remembered for dedup */

static long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* ar8030_chunk_read_fn on the video socket's reverse direction. The fd is
 * reloaded per call: tx's main loop reopens the socket after a daemon
 * reconnect (see ar8030_link.h); a read on a closed/stale fd just fails
 * and the stream reader retries. */
static int read_reverse(void *ctx, uint8_t *buf, uint32_t cap, int timeout_ms)
{
    ar8030_link_t *link = ctx;
    int sockfd = __atomic_load_n(&link->sockfd, __ATOMIC_ACQUIRE);
    if (sockfd < 0) {
        usleep((useconds_t)timeout_ms * 1000);
        return 0;
    }
    int n = bb_socket_read(sockfd, buf, cap, timeout_ms);
    if (n < 0)
        usleep((useconds_t)timeout_ms * 1000); /* don't spin on a dead fd */
    return n;
}

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

struct seen_token {
    char token[AR8030_CTRL_MAX_PAYLOAD];
    long long at_ms;
};

struct idr_state {
    long long last_honored_ms;
    long long deferred_since_ms; /* 0 = no request held back */
};

static void honor(idr_ctrl_cfg_t *cfg, struct idr_state *st, const char *token, long long now)
{
    long long held = st->deferred_since_ms ? now - st->deferred_since_ms : -1;
    st->last_honored_ms = now;
    st->deferred_since_ms = 0; /* this keyframe answers a held request too */
    int status = http_get_status(cfg->waybeam_host, cfg->waybeam_port, "/request/idr", 1000);
    if (token && (cfg->verbose || status != 200))
        fprintf(stderr, "tx: idr request token=%s -> waybeam /request/idr status=%d\n", token, status);
    else if (!token)
        fprintf(stderr, "tx: idr request held %lld ms (link congested) -> waybeam /request/idr status=%d\n", held,
                status);
}

/* A request that came while the link was congested is held, not dropped,
 * and sent as soon as bitrate_ctl_congested() clears. Dropped, it left the
 * ground's picture broken until the next scheduled keyframe: 14 s with
 * resilience off in the 2026-11-28 flight. Called after every read
 * attempt, so at least every IDR_CTRL_READ_TIMEOUT_MS. */
static void send_held(idr_ctrl_cfg_t *cfg, struct idr_state *st)
{
    if (!st->deferred_since_ms || bitrate_ctl_congested())
        return;
    long long now = now_ms();
    /* Same rule as a new token: one keyframe per coalesce window. */
    if (st->last_honored_ms && now - st->last_honored_ms < cfg->coalesce_ms)
        return;
    honor(cfg, st, NULL, now);
}

static void handle_idr(idr_ctrl_cfg_t *cfg, const char *token, struct seen_token *seen, struct idr_state *st)
{
    long long now = now_ms();
    for (int i = 0; i < IDR_CTRL_TOKENS; i++) {
        if (seen[i].at_ms && now - seen[i].at_ms < cfg->dedup_ms && strcmp(seen[i].token, token) == 0) {
            if (cfg->verbose)
                fprintf(stderr, "tx: idr request token=%s: duplicate, ignored\n", token);
            return;
        }
    }
    int oldest = 0;
    for (int i = 1; i < IDR_CTRL_TOKENS; i++)
        if (seen[i].at_ms < seen[oldest].at_ms)
            oldest = i;
    snprintf(seen[oldest].token, sizeof(seen[oldest].token), "%s", token);
    seen[oldest].at_ms = now;

    if (bitrate_ctl_congested()) {
        if (cfg->verbose)
            fprintf(stderr, "tx: idr request token=%s: held (link congested)\n", token);
        if (!st->deferred_since_ms)
            st->deferred_since_ms = now;
        return;
    }

    if (st->last_honored_ms && now - st->last_honored_ms < cfg->coalesce_ms) {
        if (cfg->verbose)
            fprintf(stderr, "tx: idr request token=%s: coalesced (%lld ms after the last)\n", token,
                    now - st->last_honored_ms);
        return;
    }
    honor(cfg, st, token, now);
}

void *idr_ctrl_thread_main(void *arg)
{
    idr_ctrl_cfg_t *cfg = arg;

    /* chunk_stream needs room for the largest chunk a header may claim,
     * even though control chunks are tiny -- see its init() comment. */
    uint32_t stream_cap = AR8030_CHUNK_HDR_SIZE + AR8030_CHUNK_MAX_PAYLOAD;
    uint8_t *stream_buf = malloc(stream_cap);
    uint8_t *payload = malloc(AR8030_CHUNK_MAX_PAYLOAD);
    if (!stream_buf || !payload) {
        fprintf(stderr, "tx: idr ctrl: OOM, keyframe requests disabled\n");
        free(stream_buf);
        free(payload);
        return NULL;
    }

    ar8030_chunk_stream_t stream;
    ar8030_chunk_stream_init(&stream, read_reverse, cfg->link, stream_buf, stream_cap, IDR_CTRL_READ_TIMEOUT_MS,
                             cfg->stop_flag);

    struct seen_token seen[IDR_CTRL_TOKENS];
    memset(seen, 0, sizeof(seen));
    struct idr_state st = {0};

    while (!*cfg->stop_flag) {
        struct ar8030_chunk_hdr hdr;
        uint32_t len = 0;
        int got = ar8030_chunk_stream_read(&stream, &hdr, payload, AR8030_CHUNK_MAX_PAYLOAD, &len);
        send_held(cfg, &st);
        if (got <= 0)
            continue;
        uint64_t read_us = now_us(); /* t2 of a SYNC: as close to arrival as this thread gets */
        if (hdr.codec != AR8030_CHUNK_CODEC_CTRL || len == 0 || len >= AR8030_CTRL_MAX_PAYLOAD)
            continue;
        char cmd[AR8030_CTRL_MAX_PAYLOAD];
        memcpy(cmd, payload, len);
        cmd[len] = '\0';
        uint32_t sync_seq;
        uint64_t t1;
        if (strncmp(cmd, "SYNC ", 5) == 0 && sscanf(cmd + 5, "%" SCNx32 " %" SCNx64, &sync_seq, &t1) == 2) {
            if (cfg->outq) {
                tx_outq_item_t reply = {.codec = AR8030_CHUNK_CODEC_CTRL, .is_syncr = 1,
                                        .sync_seq = sync_seq, .t1_us = t1, .t2_us = read_us};
                tx_outq_push(cfg->outq, &reply);
            }
        } else if (strncmp(cmd, "IDR ", 4) == 0 && cmd[4])
            handle_idr(cfg, cmd + 4, seen, &st);
        else if (cfg->verbose)
            fprintf(stderr, "tx: unknown control message \"%s\", ignored\n", cmd);
    }

    free(stream_buf);
    free(payload);
    return NULL;
}
