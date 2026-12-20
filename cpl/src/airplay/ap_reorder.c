#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "ap_reorder.h"
#include "cp_log.h"

#define RESYNC_BACK 512   /* this far behind is a restarted sequence, not a late packet */

struct slot {
    bool used;
    uint32_t timestamp;
    size_t len, cap;
    uint64_t arrived_ns;
    uint8_t *data;
    /* while the packet is missing: asked for (ap_reorder_missing) */
    uint16_t asked_seq;
    uint8_t asks;                      /* 0: asked_seq is not set */
    uint64_t asked_ns;
};

struct ap_reorder {
    struct ap_reorder_ops ops;
    void *user;
    uint64_t wait_ns;
    bool started;
    uint16_t next;                     /* the sequence number to deliver next */
    unsigned held;                     /* used slots, all after next */
    struct slot slots[AP_REORDER_SLOTS];
    struct ap_reorder_stats stats;
};

static struct slot *slot_of(struct ap_reorder *r, uint16_t seq)
{
    return &r->slots[seq & (AP_REORDER_SLOTS - 1u)];
}

struct ap_reorder *ap_reorder_new(const struct ap_reorder_ops *ops, void *user, unsigned wait_ms)
{
    struct ap_reorder *r = calloc(1, sizeof(*r));
    if (!r)
        return NULL;
    r->ops = *ops;
    r->user = user;
    r->wait_ns = (uint64_t)wait_ms * 1000000u;
    return r;
}

void ap_reorder_free(struct ap_reorder *r)
{
    if (!r)
        return;
    for (unsigned i = 0; i < AP_REORDER_SLOTS; i++)
        free(r->slots[i].data);
    free(r);
}

void ap_reorder_reset(struct ap_reorder *r)
{
    for (unsigned i = 0; i < AP_REORDER_SLOTS; i++) {
        r->slots[i].used = false;
        r->slots[i].asks = 0;
    }
    r->held = 0;
    r->started = false;
}

void ap_reorder_set_wait(struct ap_reorder *r, unsigned wait_ms) { r->wait_ns = (uint64_t)wait_ms * 1000000u; }

const struct ap_reorder_stats *ap_reorder_stats(const struct ap_reorder *r) { return &r->stats; }

/* Delivers the held packets that follow without a gap. */
static void deliver_run(struct ap_reorder *r)
{
    while (r->held) {
        struct slot *s = slot_of(r, r->next);
        uint16_t seq = r->next;
        if (!s->used)
            return;
        s->used = false;
        s->asks = 0;
        r->held--;
        r->next++;
        r->ops.deliver(r->user, s->data, s->len, s->timestamp, seq);
    }
}

/* Something is held: gives up the packets missing before the first held one, then delivers on. */
static void skip_gap(struct ap_reorder *r)
{
    uint16_t from = r->next;
    unsigned n = 0;
    while (!slot_of(r, r->next)->used) {
        slot_of(r, r->next)->asks = 0;
        r->next++;
        n++;
    }
    if (n) {
        r->stats.lost += n;
        r->ops.lost(r->user, from, n);
    }
    deliver_run(r);
}

/* Returns false without memory (the packet then counts as missing). */
static bool hold(struct ap_reorder *r, uint16_t seq, uint32_t timestamp, const uint8_t *data,
                 size_t len, uint64_t now_ns)
{
    struct slot *s = slot_of(r, seq);
    if (s->cap < len) {
        uint8_t *p = realloc(s->data, len);
        if (!p)
            return false;
        s->data = p;
        s->cap = len;
    }
    memcpy(s->data, data, len);
    s->len = len;
    s->timestamp = timestamp;
    s->arrived_ns = now_ns;
    s->used = true;
    r->held++;
    if (r->held > r->stats.max_held)
        r->stats.max_held = r->held;
    return true;
}

void ap_reorder_put(struct ap_reorder *r, uint16_t seq, uint32_t timestamp, const uint8_t *data,
                    size_t len, uint64_t now_ns)
{
    int ahead;
    if (len > AP_REORDER_MAX_PAYLOAD)
        return;
    if (!r->started) {
        r->started = true;
        r->next = seq;
    }
    ahead = (int16_t)(uint16_t)(seq - r->next);
    if (ahead < 0 && ahead > -RESYNC_BACK) {
        r->stats.late++;
        return;
    }
    if (ahead < 0 || ahead >= 2 * (int)AP_REORDER_SLOTS) {
        while (r->held)
            skip_gap(r);
        r->stats.resyncs++;
        r->next = seq;
        ahead = 0;
    }
    /* Too far ahead for the window: the oldest gaps are given up until it fits. */
    while (ahead >= (int)AP_REORDER_SLOTS && r->held) {
        skip_gap(r);
        ahead = (int16_t)(uint16_t)(seq - r->next);
    }
    if (ahead >= (int)AP_REORDER_SLOTS) {   /* a long loss with nothing held */
        r->stats.resyncs++;
        r->next = seq;
        ahead = 0;
    }
    if (ahead == 0) {
        slot_of(r, seq)->asks = 0;
        if (r->held)
            r->stats.reordered++;
        r->next++;
        r->ops.deliver(r->user, data, len, timestamp, seq);
        deliver_run(r);
        return;
    }
    if (slot_of(r, seq)->used) {
        r->stats.late++;                   /* the same packet twice */
        return;
    }
    {
        /* Behind a packet that is already held: late, but in time. */
        bool overtaken = false;
        for (uint16_t s = (uint16_t)(seq + 1); (uint16_t)(s - r->next) < AP_REORDER_SLOTS; s++)
            overtaken |= slot_of(r, s)->used;
        if (hold(r, seq, timestamp, data, len, now_ns) && overtaken)
            r->stats.reordered++;
    }
}

int ap_reorder_poll(struct ap_reorder *r, uint64_t now_ns)
{
    while (r->held) {
        /* The gap is as old as the first packet that came after it. */
        uint64_t since = UINT64_MAX;
        for (unsigned i = 0; i < AP_REORDER_SLOTS; i++)
            if (r->slots[i].used && r->slots[i].arrived_ns < since)
                since = r->slots[i].arrived_ns;
        if (now_ns < since + r->wait_ns)
            return (int)((since + r->wait_ns - now_ns + 999999u) / 1000000u);
        skip_gap(r);
    }
    return -1;
}

unsigned ap_reorder_missing(struct ap_reorder *r, uint64_t now_ns, unsigned again_ms, unsigned max_asks,
                            uint16_t *seq)
{
    unsigned n = 0, held = r->held;
    if (!max_asks)
        return 0;
    for (uint16_t at = r->next; held; at++) {
        struct slot *s = slot_of(r, at);
        bool ask = false;
        if (s->used) {
            held--;
        } else {
            if (s->asked_seq != at)
                s->asks = 0;           /* that was an earlier packet in this slot */
            ask = s->asks == 0 || (s->asks < max_asks && now_ns >= s->asked_ns + (uint64_t)again_ms * 1000000u);
        }
        if (!ask) {
            if (n)
                break;
            continue;
        }
        if (n++ == 0)
            *seq = at;
        s->asked_seq = at;
        s->asked_ns = now_ns;
        s->asks++;
    }
    return n;
}

int ap_reorder_awaits(struct ap_reorder *r, uint16_t seq)
{
    const struct slot *s = slot_of(r, seq);
    return r->started && (uint16_t)(seq - r->next) < AP_REORDER_SLOTS && !s->used && s->asks > 0 &&
           s->asked_seq == seq;
}

/* ---------------- the playout hold (ap_reorder.h) ---------------- */

#define TAG "ap-audio"
#define MS_NS 1000000ll
#define TRACK_MIN_UNITS 16u            /* a drift step needs this many units in its window */

struct unit {
    uint32_t timestamp;
    uint16_t seq;
    unsigned lost;                     /* 0: a unit; else this many lost from seq */
    size_t len, cap;
    int64_t release_ns;
    uint8_t *data;
};

struct ap_playout {
    struct ap_reorder_ops ops;
    void *user;
    int type, rate;
    unsigned spf;
    int64_t lead0_ns;                  /* lead_ms */
    int64_t lead_ns;                   /* now: lead_ms + what late units added */
    int64_t out_ns;
    bool running;
    uint32_t anchor_ts;
    int64_t anchor_ns;                 /* release time of anchor_ts */
    uint32_t next_ts;                  /* the next unit's, for a lost one's place */
    unsigned head, count;
    struct unit units[AP_PLAYOUT_SLOTS];
    /* drift tracking */
    int64_t track_start_ns, track_wait_max;
    unsigned long track_n;
    struct ap_playout_stats stats;
    struct ap_playout_window win;
};

static void window_clear(struct ap_playout *p)
{
    memset(&p->win, 0, sizeof(p->win));
    p->win.wait_min_ns = INT64_MAX;
    p->win.wait_max_ns = INT64_MIN;
    p->win.held_max = p->count;
}

static void track_clear(struct ap_playout *p, int64_t now)
{
    p->track_start_ns = now;
    p->track_wait_max = INT64_MIN;
    p->track_n = 0;
}

struct ap_playout *ap_playout_new(const struct ap_reorder_ops *ops, void *user, int type, int rate,
                                  unsigned spf, unsigned lead_ms, unsigned out_ms)
{
    struct ap_playout *p;
    if (rate <= 0 || !spf)
        return NULL;
    p = calloc(1, sizeof(*p));
    if (!p)
        return NULL;
    p->ops = *ops;
    p->user = user;
    p->type = type;
    p->rate = rate;
    p->spf = spf;
    if (lead_ms > AP_PLAYOUT_LEAD_MAX_MS)
        lead_ms = AP_PLAYOUT_LEAD_MAX_MS;
    p->lead0_ns = p->lead_ns = (int64_t)lead_ms * MS_NS;
    p->out_ns = (int64_t)out_ms * MS_NS;
    window_clear(p);
    return p;
}

void ap_playout_free(struct ap_playout *p)
{
    if (!p)
        return;
    for (unsigned i = 0; i < AP_PLAYOUT_SLOTS; i++)
        free(p->units[i].data);
    free(p);
}

void ap_playout_reset(struct ap_playout *p)
{
    p->head = p->count = 0;
    p->running = false;
}

const struct ap_playout_stats *ap_playout_stats(const struct ap_playout *p) { return &p->stats; }

void ap_playout_window(struct ap_playout *p, struct ap_playout_window *w)
{
    *w = p->win;
    w->lead_ms = (unsigned)(p->lead_ns / MS_NS);
    window_clear(p);
}

/* The release time of timestamp ts on the current schedule (a signed 32-bit distance: right across
 * the wrap; the anchor is moved up at every drift step, so the distance stays small). */
static int64_t release_of(const struct ap_playout *p, uint32_t ts)
{
    return p->anchor_ns + (int64_t)(int32_t)(ts - p->anchor_ts) * 1000000000ll / p->rate;
}

static void start_run(struct ap_playout *p, uint32_t ts, int64_t now)
{
    p->running = true;
    p->anchor_ts = ts;
    p->anchor_ns = now + p->lead0_ns;
    p->lead_ns = p->lead0_ns;
    p->stats.runs++;
    track_clear(p, now);
}

/* Hands on the oldest held unit (or reports the lost ones in its place). */
static void release_head(struct ap_playout *p)
{
    struct unit *u = &p->units[p->head];
    p->head = (p->head + 1u) & (AP_PLAYOUT_SLOTS - 1u);
    p->count--;
    if (u->lost) {
        p->stats.lost += u->lost;
        p->ops.lost(p->user, u->seq, u->lost);
    } else {
        p->stats.released++;
        p->ops.deliver(p->user, u->data, u->len, u->timestamp, u->seq);
    }
}

int64_t ap_playout_poll(struct ap_playout *p, uint64_t now_ns)
{
    const int64_t now = (int64_t)now_ns;
    while (p->count) {
        const struct unit *u = &p->units[p->head];
        if (u->release_ns > now)
            return u->release_ns - now;
        release_head(p);
    }
    return -1;
}

/* Returns the slot for the next entry (the oldest goes out early if the hold is full), or NULL
 * without memory for len bytes. */
static struct unit *slot_next(struct ap_playout *p, size_t len)
{
    struct unit *u;
    if (p->count == AP_PLAYOUT_SLOTS) {
        p->stats.overflows++;
        if (p->stats.overflows == 1 || p->stats.overflows % 100 == 0)
            LOGW(TAG, "[ap-audio.hold_full] audio stream type=%d hold full (%u units): the oldest goes out before "
                      "its time (%lu so far)",
                 p->type, AP_PLAYOUT_SLOTS, p->stats.overflows);
        release_head(p);
    }
    u = &p->units[(p->head + p->count) & (AP_PLAYOUT_SLOTS - 1u)];
    if (u->cap < len) {
        uint8_t *d = realloc(u->data, len);
        if (!d)
            return NULL;
        u->data = d;
        u->cap = len;
    }
    return u;
}

static void held_one_more(struct ap_playout *p)
{
    p->count++;
    if (p->count > p->stats.max_held)
        p->stats.max_held = p->count;
    if (p->count > p->win.held_max)
        p->win.held_max = p->count;
}

/* Drift: the earliest unit of the last AP_PLAYOUT_TRACK_MS should wait the lead. */
static void track(struct ap_playout *p, int64_t wait, uint32_t ts, int64_t now)
{
    int64_t err, step, lim, span;
    if (wait > p->track_wait_max)
        p->track_wait_max = wait;
    p->track_n++;
    span = now - p->track_start_ns;
    if (span < (int64_t)AP_PLAYOUT_TRACK_MS * MS_NS || p->track_n < TRACK_MIN_UNITS)
        return;
    err = p->track_wait_max - p->lead_ns;
    step = err / 8;
    lim = span / 1000000 * AP_PLAYOUT_TRACK_PPM;   /* ns: ppm of the span */
    if (step > lim)
        step = lim;
    if (step < -lim)
        step = -lim;
    p->anchor_ns -= step;              /* waited too long: earlier */
    p->stats.tracked_ns -= step;
    p->win.tracked_ns -= step;
    /* move the anchor up to this unit, so the distance in release_of stays small */
    p->anchor_ns = release_of(p, ts);
    p->anchor_ts = ts;
    track_clear(p, now);
}

void ap_playout_put(struct ap_playout *p, uint16_t seq, uint32_t timestamp, const uint8_t *data,
                    size_t len, uint64_t now_ns)
{
    const int64_t now = (int64_t)now_ns;
    int64_t release, wait;
    struct unit *u;
    if (len > AP_REORDER_MAX_PAYLOAD)
        return;
    ap_playout_poll(p, now_ns);
    if (!p->running) {
        start_run(p, timestamp, now);
        LOGI(TAG, "audio stream type=%d hold run %lu: first unit ts=%u goes out in %ld ms, the rest by RTP time",
             p->type, p->stats.runs, timestamp, (long)(p->lead0_ns / MS_NS));
    }
    release = release_of(p, timestamp);
    wait = release - now;
    if (wait < -(p->lead_ns + p->out_ns) || wait > p->lead_ns + (int64_t)AP_PLAYOUT_JUMP_MS * MS_NS) {
        start_run(p, timestamp, now);
        LOGI(TAG, "audio stream type=%d hold run %lu: unit ts=%u came %ld ms %s its release time (%s): it goes out in "
                  "%ld ms, the rest by RTP time",
             p->type, p->stats.runs, timestamp, (long)((wait < 0 ? -wait : wait) / MS_NS),
             wait < 0 ? "after" : "before", wait < 0 ? "a pause" : "a timestamp jump", (long)(p->lead0_ns / MS_NS));
        release = p->anchor_ns;
        wait = release - now;
    }
    if (wait < p->win.wait_min_ns)
        p->win.wait_min_ns = wait;
    if (wait > p->win.wait_max_ns)
        p->win.wait_max_ns = wait;
    p->win.units++;
    if (wait < -p->out_ns) {
        /* the output ran dry: later from here, so it primes again from paced units, not from a burst */
        const int64_t shift = -wait;
        p->anchor_ns += shift;
        p->lead_ns += shift;
        if (p->lead_ns > (int64_t)AP_PLAYOUT_LEAD_MAX_MS * MS_NS)
            p->lead_ns = (int64_t)AP_PLAYOUT_LEAD_MAX_MS * MS_NS;
        p->stats.reanchors++;
        if (p->stats.reanchors <= 5 || p->stats.reanchors % 50 == 0)
            LOGW(TAG, "[ap-audio.hold_late] audio stream type=%d unit ts=%u came %ld ms after its release time, more "
                      "than the output's %ld ms: the schedule moves %ld ms later, lead now %ld ms (%lu so far)",
                 p->type, timestamp, (long)(shift / MS_NS), (long)(p->out_ns / MS_NS), (long)(shift / MS_NS),
                 (long)(p->lead_ns / MS_NS), p->stats.reanchors);
        release = now;
        wait = 0;
        track_clear(p, now);
    } else if (wait < 0) {
        p->stats.late++;               /* goes out at once: the output's buffer covers it */
    }
    track(p, wait, timestamp, now);
    p->next_ts = timestamp + p->spf;
    if (!p->count && release <= now) {
        p->stats.released++;
        p->ops.deliver(p->user, data, len, timestamp, seq);
        return;
    }
    u = slot_next(p, len);
    if (!u)
        return;                        /* no memory: counts as not come (the decoder conceals the hole's edge) */
    memcpy(u->data, data, len);
    u->len = len;
    u->timestamp = timestamp;
    u->seq = seq;
    u->lost = 0;
    u->release_ns = release;
    held_one_more(p);
}

void ap_playout_lost(struct ap_playout *p, uint16_t seq, unsigned count, uint64_t now_ns)
{
    struct unit *u;
    int64_t release;
    if (!count)
        return;
    ap_playout_poll(p, now_ns);
    if (!p->running) {
        p->stats.lost += count;
        p->ops.lost(p->user, seq, count);
        return;
    }
    release = release_of(p, p->next_ts);
    p->next_ts += count * p->spf;
    if (!p->count && release <= (int64_t)now_ns) {
        p->stats.lost += count;
        p->ops.lost(p->user, seq, count);
        return;
    }
    u = slot_next(p, 0);
    if (!u)
        return;
    u->len = 0;
    u->timestamp = 0;
    u->seq = seq;
    u->lost = count;
    u->release_ns = release;
    held_one_more(p);
}
