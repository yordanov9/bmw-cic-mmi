/* Host regression test for retransmission bookkeeping (no CIC SDK required).
 * From the repository root:
 * cc -std=c99 -Wall -Wextra -Werror -I cpl/src/airplay -I cpl/src/common \
 *    cpl/tests/ap_reorder_test.c cpl/src/airplay/ap_reorder.c -o /tmp/ap_reorder_test
 * /tmp/ap_reorder_test
 */
#include "ap_reorder.h"
#include "cp_log.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Stub only the logging dependency; exercise the real production reorder code. */
void cp_log(enum cp_log_level level, const char *tag, const char *fmt, ...)
{
    (void)level; (void)tag; (void)fmt;
}
struct trace { unsigned delivered, lost; uint16_t last; };
static void deliver(void *user, const uint8_t *data, size_t len, uint32_t timestamp, uint16_t seq)
{
    struct trace *t = user;
    (void)data; (void)len; (void)timestamp;
    t->delivered++;
    t->last = seq;
}
static void lost(void *user, uint16_t seq, unsigned count)
{
    struct trace *t = user;
    (void)seq;
    t->lost += count;
}
static const struct ap_reorder_ops ops = { deliver, lost };
static void put(struct ap_reorder *r, uint16_t seq, uint64_t now)
{
    const uint8_t payload = 42;
    ap_reorder_put(r, seq, 0, &payload, 1, now);
}
static void expect_gap(struct ap_reorder *r, uint16_t expected, uint64_t now)
{
    uint16_t seq = 0;
    assert(ap_reorder_missing(r, now, 10, 1, &seq) == 1);
    assert(seq == expected);
    assert(ap_reorder_awaits(r, expected));
    assert(ap_reorder_missing(r, now + 20000000, 10, 1, &seq) == 0);
}
static void test_reused_sequence(int skip)
{
    struct trace t = {0};
    struct ap_reorder *r = ap_reorder_new(&ops, &t, 10);
    assert(r);
    put(r, 100, 0);
    put(r, 102, 1000000);
    expect_gap(r, 101, 1000000);
    if (skip) {
        assert(ap_reorder_poll(r, 11000000) == -1);
        assert(t.lost == 1);
    } else {
        put(r, 101, 2000000);
        assert(t.lost == 0);
    }
    assert(t.last == 102);
    assert(!ap_reorder_awaits(r, 101));
    /* A new stream segment reuses the same 16-bit sequence numbers. */
    put(r, 1000, 30000000);
    put(r, 100, 31000000);
    put(r, 102, 32000000);
    assert(!ap_reorder_awaits(r, 101));
    expect_gap(r, 101, 32000000);
    ap_reorder_free(r);
}
static void test_wrap(void)
{
    struct trace t = {0};
    struct ap_reorder *r = ap_reorder_new(&ops, &t, 10);
    assert(r);
    put(r, 100, 0);
    put(r, 102, 1000000);
    expect_gap(r, 101, 1000000);
    put(r, 101, 2000000);
    for (uint32_t i = 103; i <= 65636; ++i)
        put(r, (uint16_t)i, 2000000 + (uint64_t)i * 1000000);
    put(r, 102, 70000000000ULL);
    assert(!ap_reorder_awaits(r, 101));
    expect_gap(r, 101, 70000000000ULL);
    assert(ap_reorder_stats(r)->resyncs == 0);
    ap_reorder_free(r);
}
static void test_no_retries(void)
{
    struct trace t = {0};
    struct ap_reorder *r = ap_reorder_new(&ops, &t, 10);
    uint16_t seq = 999;
    assert(r);
    put(r, 100, 0);
    put(r, 102, 1000000);
    assert(ap_reorder_missing(r, 1000000, 10, 0, &seq) == 0);
    assert(seq == 999);
    assert(!ap_reorder_awaits(r, 101));
    ap_reorder_free(r);
}
int main(int argc, char **argv)
{
    if (argc != 2 || !strcmp(argv[1], "reused")) test_reused_sequence(0);
    if (argc != 2 || !strcmp(argv[1], "skipped")) test_reused_sequence(1);
    if (argc != 2 || !strcmp(argv[1], "wrap")) test_wrap();
    if (argc != 2 || !strcmp(argv[1], "disabled")) test_no_retries();
    puts("ap_reorder regression tests passed");
    return 0;
}
