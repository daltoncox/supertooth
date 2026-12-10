/* Active Info Collection scheduling (bredr_active_info.c) with a stub
 * query and a fake clock (inline mode, no adapter): trigger once per
 * (LAP, UAP), inquiry LAPs skipped, partial -> retry only the missing steps
 * -> complete, backoff timing, max attempts, staleness pause, UAP change,
 * and the registry sink. */
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "bredr_active_info.h"
#include "bredr_codec.h"
#include "bredr_registry.h"
#include "test_assert.h"

#define LAP 0x1FC475u
#define UAP 0x15u

static double g_now;
static double fake_clock(void *ctx)
{
    (void)ctx;
    return g_now;
}

/* Stub adapter: what each call can deliver. */
typedef struct {
    unsigned int calls;
    uint32_t last_want;
    uint32_t last_lap;
    uint8_t last_uap;
    int acl_fails_left;   /* ACL steps fail this many more calls */
    int name_works;
} stub_t;

static uint32_t stub_query(void *ctx, uint32_t lap, uint8_t uap, uint32_t want,
                           hci_remote_info_t *info)
{
    stub_t *s = (stub_t *)ctx;
    s->calls++;
    s->last_want = want;
    s->last_lap = lap;
    s->last_uap = uap;
    uint32_t got = 0u;
    if ((want & HCI_INFO_NAME) && s->name_works)
    {
        snprintf(info->name, sizeof(info->name), "Phone %02X", uap);
        got |= HCI_INFO_NAME;
    }
    if (want & HCI_INFO_ACL_STEPS)
    {
        if (s->acl_fails_left > 0)
        {
            s->acl_fails_left--;
            info->last_status = 0x04; /* Page Timeout */
            info->last_failed_step = HCI_INFO_FEATURES;
        }
        else
        {
            info->lmp_version = 0x0C;
            info->manufacturer = 15;
            info->features[0][0] = 0xbf; /* no extended pages */
            info->pages_valid = 1u;
            got |= want & HCI_INFO_ACL_STEPS;
        }
    }
    info->done |= got;
    return got;
}

typedef struct {
    unsigned int count;
    uint32_t lap;
    uint8_t uap;
    bredr_remote_info_t last;
    bredr_registry_t *reg;
} sink_t;

static void sink_fn(void *ctx, uint32_t lap, uint8_t uap, const bredr_remote_info_t *info)
{
    sink_t *k = (sink_t *)ctx;
    k->count++;
    k->lap = lap;
    k->uap = uap;
    k->last = *info;
    if (k->reg)
        bredr_registry_set_remote_info(k->reg, lap, uap, info);
}

static bredr_active_info_t *make(stub_t *st, sink_t *sk, uint32_t allowed,
                                 unsigned int max_attempts)
{
    bredr_active_info_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.query = stub_query;
    cfg.query_ctx = st;
    cfg.allowed_steps = allowed;
    cfg.sink = sink_fn;
    cfg.sink_ctx = sk;
    cfg.inline_mode = 1;
    cfg.clock = fake_clock;
    cfg.max_attempts = max_attempts;
    cfg.stale_ms = 100000.0;
    return bredr_active_info_create(&cfg);
}

static void test_trigger_and_retry(void)
{
    stub_t st = {.name_works = 1, .acl_fails_left = 1};
    sink_t sk = {0};
    g_now = 1000.0;
    bredr_active_info_t *s = make(&st, &sk, HCI_INFO_ALL, 0);
    TEST_ASSERT(s != NULL);

    bredr_active_info_observe(s, LAP, UAP, 0);
    CHECK_TRUE("no query without UAP", st.calls == 0u);
    bredr_active_info_observe(s, BREDR_LAP_GIAC, 0x00, 1);
    CHECK_TRUE("inquiry LAP skipped", st.calls == 0u);

    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_U64("first query", st.calls, 1u);
    CHECK_TRUE("first wants all", st.last_want == HCI_INFO_ALL);
    CHECK_TRUE("addressed", st.last_lap == LAP && st.last_uap == UAP);
    CHECK_TRUE("partial pending", sk.last.state == BREDR_REMOTE_INFO_PENDING &&
                                      sk.last.have == BREDR_REMOTE_HAVE_NAME);
    CHECK(strstr(sk.last.last_error, "Page Timeout") != NULL, "error '%s'",
          sk.last.last_error);

    /* Same (LAP, UAP) again: no new query. */
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_U64("no duplicate query", st.calls, 1u);

    /* Retry after the first backoff only, and only the missing steps. */
    g_now += bredr_active_info_backoff_ms(1) - 1.0;
    bredr_active_info_poll(s);
    CHECK_U64("not before backoff", st.calls, 1u);
    g_now += 1.0;
    bredr_active_info_poll(s);
    CHECK_U64("retried", st.calls, 2u);
    CHECK_TRUE("retry wants ACL steps only", st.last_want == HCI_INFO_ACL_STEPS);
    CHECK_TRUE("complete", sk.last.state == BREDR_REMOTE_INFO_COMPLETE);
    CHECK_TRUE("have all", sk.last.have == HCI_INFO_ALL && sk.last.attempts == 2u);
    CHECK_TRUE("fields", sk.last.lmp_version == 0x0C && sk.last.manufacturer == 15u &&
                             strcmp(sk.last.name, "Phone 15") == 0);

    g_now += 1e6;
    bredr_active_info_poll(s);
    CHECK_U64("done stays done", st.calls, 2u);
    bredr_active_info_free(s);
}

static void test_name_only(void)
{
    stub_t st = {.name_works = 1, .acl_fails_left = 100};
    sink_t sk = {0};
    g_now = 0.0;
    bredr_active_info_t *s = make(&st, &sk, HCI_INFO_NAME, 0);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_TRUE("name-only wants name", st.last_want == HCI_INFO_NAME);
    CHECK_TRUE("name-only complete", sk.last.state == BREDR_REMOTE_INFO_COMPLETE);
    bredr_active_info_free(s);
}

static void test_gives_up_and_stale(void)
{
    stub_t st = {.name_works = 0, .acl_fails_left = 100};
    sink_t sk = {0};
    g_now = 0.0;
    bredr_active_info_t *s = make(&st, &sk, HCI_INFO_ALL, 3);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_U64("attempt 1", st.calls, 1u);

    /* Unheard past stale_ms: retries pause... */
    g_now += 150000.0;
    bredr_active_info_poll(s);
    CHECK_U64("paused while stale", st.calls, 1u);
    /* ...and resume once the piconet is heard again. */
    bredr_active_info_observe(s, LAP, UAP, 1);
    bredr_active_info_poll(s);
    CHECK_U64("resumed", st.calls, 2u);

    for (int i = 0; i < 10; i++)
    {
        g_now += 130000.0;
        bredr_active_info_observe(s, LAP, UAP, 1);
        bredr_active_info_poll(s);
    }
    CHECK_U64("max attempts", st.calls, 3u);
    CHECK_TRUE("gave up", sk.last.state == BREDR_REMOTE_INFO_GAVE_UP && sk.last.have == 0u);
    bredr_active_info_free(s);
}

static void test_uap_change(void)
{
    stub_t st = {.name_works = 1, .acl_fails_left = 100};
    sink_t sk = {0};
    g_now = 0.0;
    bredr_active_info_t *s = make(&st, &sk, HCI_INFO_ALL, 0);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_U64("old UAP queried", st.calls, 1u);
    bredr_active_info_observe(s, LAP, 0x47u, 1);
    CHECK_U64("new UAP queried", st.calls, 2u);
    CHECK_TRUE("new UAP addressed", st.last_uap == 0x47u && sk.uap == 0x47u);

    /* The superseded target no longer retries. */
    g_now += 1e6;
    bredr_active_info_observe(s, LAP, 0x47u, 1);
    bredr_active_info_poll(s);
    CHECK_TRUE("only the current UAP retries", st.last_uap == 0x47u);
    bredr_active_info_free(s);
}

static void make_event(bredr_event_t *ev, uint32_t lap, uint32_t clkn)
{
    memset(ev, 0, sizeof(*ev));
    ev->meta.radio_sample_rate_hz = 3200u;
    ev->meta.radio_start_sample_index = clkn;
    ev->frame.lap = lap;
}

static void test_registry_sink(void)
{
    bredr_registry_t reg;
    bredr_registry_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.promote_threshold = 1u;
    rc.hop_solver = BREDR_HOP_SOLVER_OFF;
    bredr_registry_init(&reg, &rc);
    bredr_event_t ev;
    make_event(&ev, LAP, 100u);
    TEST_ASSERT(bredr_registry_submit(&reg, &ev, NULL, NULL) == 0);
    TEST_ASSERT(reg.conns_count == 1u);
    reg.conns[0].link->uap = UAP; /* as if recovered */

    stub_t st = {.name_works = 1, .acl_fails_left = 0};
    sink_t sk = {.reg = &reg};
    g_now = 0.0;
    bredr_active_info_t *s = make(&st, &sk, HCI_INFO_ALL, 0);
    bredr_active_info_observe(s, LAP, UAP, 1);

    /* The Central member row carries the info (name, manufacturer, the
     * full record); the piconet row has none of it. */
    make_event(&ev, LAP, 200u);
    reg.conns[0].link->central_pkts = 1u;
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    const bredr_device_snapshot_t *central = NULL;
    bredr_device_snapshot_t d[4];
    size_t nd = bredr_registry_get_devices(&reg, d, 4);
    for (size_t i = 0; i < nd; i++)
        if (d[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
            central = &d[i];
    CHECK_TRUE("central row exists", central != NULL);
    if (central)
    {
        CHECK_TRUE("central row named", strcmp(central->name, "Phone 15") == 0 &&
                                            strstr(central->manufacturer, "Broadcom"));
        CHECK_TRUE("central row has info",
                   central->remote.state == BREDR_REMOTE_INFO_COMPLETE &&
                   central->remote.lmp_version == 0x0C && !central->local_adapter);
    }

    /* A different current UAP hides it, and late writes for the old UAP
     * are refused. */
    reg.conns[0].link->uap = 0x47u;
    nd = bredr_registry_get_devices(&reg, d, 4);
    for (size_t i = 0; i < nd; i++)
        if (d[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
            CHECK_TRUE("hidden after UAP change",
                       d[i].remote.state == BREDR_REMOTE_INFO_NONE && d[i].name[0] == 0);
    bredr_remote_info_t ri;
    memset(&ri, 0, sizeof(ri));
    CHECK_TRUE("stale UAP write refused",
               bredr_registry_set_remote_info(&reg, LAP, UAP, &ri) != 0);
    CHECK_TRUE("unknown LAP refused",
               bredr_registry_set_remote_info(&reg, 0x123456u, UAP, &ri) != 0);

    bredr_active_info_free(s);
    bredr_registry_free(&reg);
}

/* A local adapter's piconet: UAP seeded from its BD_ADDR (also after an
 * idle reset), central labelled "<name> (hciN)". */
static void test_local_adapter(void)
{
    bredr_registry_t reg;
    bredr_registry_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.promote_threshold = 1u;
    rc.idle_reset_clkn = 1000u;
    rc.hop_solver = BREDR_HOP_SOLVER_OFF;
    bredr_registry_init(&reg, &rc);

    bredr_local_adapter_t a;
    memset(&a, 0, sizeof(a));
    a.lap = 0xACE9C4u;
    a.uap = 0xA9u;
    a.nap = 0x4C82u;
    a.dev_id = 0;
    snprintf(a.name, sizeof(a.name), "alderaan");
    bredr_registry_set_local_adapters(&reg, &a, 1);

    bredr_event_t ev;
    make_event(&ev, 0xACE9C4u, 100u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    make_event(&ev, 0x123456u, 100u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);

    bredr_connection_snapshot_t c[2];
    size_t n = bredr_registry_get_connections(&reg, c, 2);
    TEST_ASSERT(n == 2u);
    for (size_t i = 0; i < n; i++)
    {
        if (c[i].lap == 0xACE9C4u)
            CHECK_TRUE("local UAP seeded", c[i].uap_valid && c[i].uap == 0xA9u);
        else
            CHECK_TRUE("other LAP not seeded", !c[i].uap_valid);
    }

    /* Idle reset clears uap_valid; the next packet re-seeds it. */
    make_event(&ev, 0xACE9C4u, 5000u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    n = bredr_registry_get_connections(&reg, c, 2);
    for (size_t i = 0; i < n; i++)
        if (c[i].lap == 0xACE9C4u)
            CHECK_TRUE("re-seeded after reset", c[i].uap_valid && c[i].uap == 0xA9u);

    reg.conns[0].link->central_pkts = 1u;
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    bredr_device_snapshot_t d[4];
    size_t nd = bredr_registry_get_devices(&reg, d, 4);
    int labelled = 0;
    for (size_t i = 0; i < nd; i++)
        if (d[i].lt_addr == BREDR_DEVICE_LT_CENTRAL && d[i].lap == 0xACE9C4u)
            labelled = d[i].local_adapter && strcmp(d[i].name, "alderaan (hci0)") == 0 &&
                       d[i].nap_source == BREDR_NAP_LOCAL && d[i].nap == 0x4C82u;
    CHECK_TRUE("local central labelled", labelled);

    bredr_registry_free(&reg);
}

static void test_utf8_truncation(void)
{
    hci_remote_info_t src;
    memset(&src, 0, sizeof(src));
    /* 62 ASCII bytes then a 3-byte character straddling the 63-byte cap. */
    memset(src.name, 'a', 62);
    memcpy(src.name + 62, "\xE2\x80\x99", 3);
    bredr_remote_info_t dst;
    bredr_active_info_to_remote(&src, BREDR_REMOTE_INFO_COMPLETE, 1, &dst);
    CHECK_U64("no split sequence", strlen(dst.name), 62u);
}

static void test_threaded_smoke(void)
{
    /* Worker thread: query runs, then free() joins promptly. */
    stub_t st = {.name_works = 1, .acl_fails_left = 0};
    sink_t sk = {0};
    bredr_active_info_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.query = stub_query;
    cfg.query_ctx = &st;
    cfg.allowed_steps = HCI_INFO_ALL;
    cfg.sink = sink_fn;
    cfg.sink_ctx = &sk;
    bredr_active_info_t *s = bredr_active_info_create(&cfg);
    TEST_ASSERT(s != NULL);
    bredr_active_info_observe(s, LAP, UAP, 1);
    for (int i = 0; i < 200 && sk.last.state != BREDR_REMOTE_INFO_COMPLETE; i++)
    {
        struct timespec ts = {0, 5 * 1000 * 1000};
        nanosleep(&ts, NULL);
    }
    bredr_active_info_free(s);
    CHECK_TRUE("thread completed", st.calls == 1u &&
                                       sk.last.state == BREDR_REMOTE_INFO_COMPLETE);
}

int main(void)
{
    test_trigger_and_retry();
    test_name_only();
    test_gives_up_and_stale();
    test_uap_change();
    test_registry_sink();
    test_local_adapter();
    test_utf8_truncation();
    test_threaded_smoke();
    return test_finish("test_bredr_active_info");
}
