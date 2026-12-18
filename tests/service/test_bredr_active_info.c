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
    int role_refused;     /* role switches fail */
    unsigned int rs_calls; /* calls that asked for role switches */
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
    if (want & HCI_INFO_ROLE_SWITCH)
    {
        s->rs_calls++;
        if (s->role_refused)
        {
            info->last_status = 0x21; /* Role Change Not Allowed */
            info->last_failed_step = HCI_INFO_ROLE_SWITCH;
        }
        else
        {
            info->role_switches += 3u;
            got |= HCI_INFO_ROLE_SWITCH;
        }
    }
    info->done |= got & ~HCI_INFO_ROLE_SWITCH;
    return got;
}

static int g_nap_known;
static int fake_nap_known(void *ctx, uint32_t lap, uint8_t uap)
{
    (void)ctx;
    (void)lap;
    (void)uap;
    return g_nap_known;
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

static bredr_active_info_t *make_nap(stub_t *st, sink_t *sk, uint32_t allowed)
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
    cfg.stale_ms = 1e9;
    cfg.nap_known = fake_nap_known;
    cfg.max_role_switch_attempts = 3u;
    return bredr_active_info_create(&cfg);
}

/* Role switching for the NAP: requested while it is unknown, ends when
 * the registry learns it (not when the switch succeeds), capped, and never
 * on a backend without the privilege. */
static void test_nap_role_switch(void)
{
    const uint32_t priv = HCI_INFO_ALL | HCI_INFO_ROLE_SWITCH;
    stub_t st = {.name_works = 1};
    sink_t sk = {0};
    g_now = 0.0;
    g_nap_known = 0;
    bredr_active_info_t *s = make_nap(&st, &sk, priv);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_TRUE("first query asks for role switch",
               st.calls == 1u && (st.last_want & HCI_INFO_ROLE_SWITCH));
    CHECK_TRUE("identity done, NAP pending",
               sk.last.state == BREDR_REMOTE_INFO_PENDING && sk.last.nap_wanted &&
               sk.last.role_switches == 3u && (sk.last.have & HCI_INFO_FEATURES));

    /* FHS caught: the next due check completes without querying. */
    g_nap_known = 1;
    g_now += bredr_active_info_backoff_ms(1u);
    bredr_active_info_poll(s);
    CHECK_U64("no query once NAP known", st.calls, 1u);
    CHECK_TRUE("complete after NAP", sk.last.state == BREDR_REMOTE_INFO_COMPLETE &&
                                         !sk.last.nap_wanted);
    bredr_active_info_free(s);

    /* Never caught: stops after the cap, still "complete" (identity done). */
    stub_t st2 = {.name_works = 1};
    sink_t sk2 = {0};
    g_nap_known = 0;
    g_now = 0.0;
    s = make_nap(&st2, &sk2, priv);
    bredr_active_info_observe(s, LAP, UAP, 1);
    for (int i = 0; i < 20; i++)
    {
        g_now += 200000.0;
        bredr_active_info_poll(s);
    }
    CHECK_U64("capped role-switch queries", st2.rs_calls, 3u);
    CHECK_TRUE("complete without NAP", sk2.last.state == BREDR_REMOTE_INFO_COMPLETE &&
                                           !sk2.last.nap_wanted);
    bredr_active_info_free(s);

    /* Refused switches: logged, still capped. */
    stub_t st3 = {.name_works = 1, .role_refused = 1};
    sink_t sk3 = {0};
    g_now = 0.0;
    s = make_nap(&st3, &sk3, priv);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK(strstr(sk3.last.last_error, "role switch") != NULL, "error '%s'",
          sk3.last.last_error);
    for (int i = 0; i < 20; i++)
    {
        g_now += 200000.0;
        bredr_active_info_poll(s);
    }
    CHECK_U64("refused: capped", st3.rs_calls, 3u);
    bredr_active_info_free(s);

    /* Already known at the start: never asked. */
    stub_t st4 = {.name_works = 1};
    sink_t sk4 = {0};
    g_nap_known = 1;
    g_now = 0.0;
    s = make_nap(&st4, &sk4, priv);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_TRUE("known NAP: no role switch", st4.calls == 1u && st4.rs_calls == 0u &&
                                                sk4.last.state == BREDR_REMOTE_INFO_COMPLETE);
    bredr_active_info_free(s);

    /* Names-only backend: never. */
    stub_t st5 = {.name_works = 1};
    sink_t sk5 = {0};
    g_nap_known = 0;
    s = make_nap(&st5, &sk5, HCI_INFO_NAME);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_TRUE("names only: no role switch",
               st5.rs_calls == 0u && sk5.last.state == BREDR_REMOTE_INFO_COMPLETE);
    bredr_active_info_free(s);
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

/* A UAP confirmed by a successful page (name collected) is never lost:
 * recovery settling elsewhere or an idle reset gets it re-seeded, and a
 * late confirmation forces it back. A driver-reported NAP is ground truth. */
static void test_confirmed_uap(void)
{
    bredr_registry_t reg;
    bredr_registry_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.promote_threshold = 1u;
    rc.idle_reset_clkn = 1000u;
    rc.hop_solver = BREDR_HOP_SOLVER_OFF;
    bredr_registry_init(&reg, &rc);
    bredr_event_t ev;
    make_event(&ev, LAP, 100u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    bredr_link_t *p = reg.conns[0].link;
    p->uap = UAP;
    p->uap_valid = 1;

    bredr_remote_info_t ri;
    memset(&ri, 0, sizeof(ri));
    ri.state = BREDR_REMOTE_INFO_PENDING;
    TEST_ASSERT(bredr_registry_set_remote_info(&reg, LAP, UAP, &ri) == 0);
    p->uap = 0x47u; /* not confirmed yet: recovery may move */
    make_event(&ev, LAP, 150u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    CHECK_TRUE("unconfirmed UAP may change", p->uap == 0x47u);

    /* Late result for the old UAP with a name: accepted and enforced. */
    ri.have = BREDR_REMOTE_HAVE_NAME;
    snprintf(ri.name, sizeof(ri.name), "Phone");
    CHECK_TRUE("confirmed write accepted",
               bredr_registry_set_remote_info(&reg, LAP, UAP, &ri) == 0);
    CHECK_TRUE("forced back to confirmed UAP", p->uap == UAP && p->uap_valid);

    /* Recovery / hop solver settle elsewhere: corrected on the next packet. */
    p->uap = 0x47u;
    make_event(&ev, LAP, 200u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    CHECK_TRUE("wrong UAP corrected", p->uap == UAP && p->uap_valid);

    /* Tracking lost (idle reset clears uap_valid): re-seeded. */
    make_event(&ev, LAP, 9000u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    CHECK_TRUE("re-seeded after tracking loss", p->uap == UAP && p->uap_valid);

    /* No NAP yet; the driver reports one: ground truth. */
    CHECK_TRUE("NAP unknown", !bredr_registry_nap_known(&reg, LAP, UAP));
    ri.nap = 0x8C85u;
    ri.nap_valid = 1;
    bredr_registry_set_remote_info(&reg, LAP, UAP, &ri);
    CHECK_TRUE("NAP from driver", bredr_registry_nap_known(&reg, LAP, UAP));
    p->central_pkts = 1u;
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    bredr_device_snapshot_t d[4];
    size_t nd = bredr_registry_get_devices(&reg, d, 4);
    int ok = 0;
    for (size_t i = 0; i < nd; i++)
        if (d[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
            ok = d[i].nap_source == BREDR_NAP_HCI && d[i].nap == 0x8C85u;
    CHECK_TRUE("central shows driver NAP", ok);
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


/* ---- Discovery (HCI inquiry) -------------------------------------------- */

#define DISC_LAP 0x2A3B4Cu
#define DISC_UAP 0x5Du
#define DISC_NAP 0xBEEFu
#define LOCAL_DISC_LAP 0x0F0F0Fu

/* Fake inquiry: delivers its results, checks the preempt predicate after
 * each, optionally moves the clock mid-inquiry and checks it again. */
typedef struct {
    unsigned int calls;
    size_t n;
    hci_inquiry_result_t res[4];
    int preempted_after_result; /* preempt() fired right after a result */
    double advance_to;          /* > 0: set g_now mid-inquiry, then check */
    uint8_t status;
} disc_stub_t;
static disc_stub_t g_disc;

static uint8_t fake_discover(void *ctx, uint8_t length, int (*preempt)(void *),
                             void *pctx, bredr_active_discover_result_fn on_result,
                             void *rctx, int *preempted)
{
    (void)ctx;
    (void)length;
    *preempted = 0;
    g_disc.calls++;
    if (g_disc.status)
        return g_disc.status;
    for (size_t i = 0; i < g_disc.n; i++)
    {
        on_result(rctx, &g_disc.res[i]);
        if (preempt(pctx))
            g_disc.preempted_after_result = 1;
    }
    if (g_disc.advance_to > 0.0)
    {
        g_now = g_disc.advance_to;
        if (preempt(pctx))
            *preempted = 1;
    }
    return 0u;
}

typedef struct {
    unsigned int count;
    bredr_registry_t *reg;
} disc_sink_t;

static int disc_sink(void *ctx, const hci_inquiry_result_t *r)
{
    disc_sink_t *k = (disc_sink_t *)ctx;
    k->count++;
    uint32_t lap = (uint32_t)r->bdaddr.b[0] | ((uint32_t)r->bdaddr.b[1] << 8) |
                   ((uint32_t)r->bdaddr.b[2] << 16);
    if (k->reg)
    {
        bredr_discovered_t d;
        memset(&d, 0, sizeof(d));
        d.lap = lap;
        d.uap = r->bdaddr.b[3];
        d.nap = (uint16_t)(r->bdaddr.b[4] | (r->bdaddr.b[5] << 8));
        d.cod = r->cod;
        snprintf(d.name, sizeof(d.name), "%.*s", (int)sizeof(d.name) - 1, r->name);
        bredr_registry_note_discovered(k->reg, &d);
    }
    return lap != LOCAL_DISC_LAP; /* never probe our own adapters */
}

static hci_inquiry_result_t disc_result(uint32_t lap, uint8_t uap, uint16_t nap)
{
    hci_inquiry_result_t r;
    memset(&r, 0, sizeof(r));
    r.bdaddr = hci_bdaddr_make(lap, uap, nap);
    r.cod = 0x240404u;
    r.rssi = -50;
    r.rssi_valid = 1u;
    return r;
}

static bredr_active_info_t *make_disc(stub_t *st, sink_t *sk, disc_sink_t *dk,
                                      uint32_t allowed)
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
    cfg.discover = fake_discover;
    cfg.discover_sink = disc_sink;
    cfg.discover_sink_ctx = dk;
    cfg.discover_interval_ms = 30000.0;
    return bredr_active_info_create(&cfg);
}

/* Inquiry while idle, its finds queried afterwards (not mid-inquiry), local
 * adapters never queried, the interval respected. */
static void test_discovery_schedule(void)
{
    memset(&g_disc, 0, sizeof(g_disc));
    g_disc.res[0] = disc_result(DISC_LAP, DISC_UAP, DISC_NAP);
    g_disc.res[1] = disc_result(LOCAL_DISC_LAP, 0x01, 0x0001);
    g_disc.n = 2;
    stub_t st = {.name_works = 1};
    sink_t sk = {0};
    disc_sink_t dk = {0};
    g_now = 0.0;
    bredr_active_info_t *s = make_disc(&st, &sk, &dk, HCI_INFO_ALL);

    bredr_active_info_poll(s);
    CHECK_U64("one inquiry", g_disc.calls, 1u);
    CHECK_U64("both results published", dk.count, 2u);
    CHECK_TRUE("own finds do not cut the inquiry short", !g_disc.preempted_after_result);
    CHECK_U64("found device queried after", st.calls, 1u);
    CHECK_TRUE("queried the found device", st.last_lap == DISC_LAP && st.last_uap == DISC_UAP);
    CHECK_TRUE("complete", sk.last.state == BREDR_REMOTE_INFO_COMPLETE);

    g_now = 29000.0;
    bredr_active_info_poll(s);
    CHECK_U64("interval respected", g_disc.calls, 1u);
    g_now = 30000.0;
    bredr_active_info_poll(s);
    CHECK_U64("next inquiry after interval", g_disc.calls, 2u);
    CHECK_U64("local adapter never queried", st.calls, 1u);
    bredr_active_info_free(s);
}

/* A query for a piconet the SDR heard becomes due mid-inquiry: the inquiry
 * gives way, the query runs, and inquiry resumes soon after. */
static void test_discovery_preempted(void)
{
    memset(&g_disc, 0, sizeof(g_disc));
    stub_t st = {.name_works = 1, .acl_fails_left = 1};
    sink_t sk = {0};
    disc_sink_t dk = {0};
    g_now = 0.0;
    bredr_active_info_t *s = make_disc(&st, &sk, &dk, HCI_INFO_ALL);

    /* First query (ACL fails, retry due at 5 s) runs before any inquiry:
     * queries come first. The inquiry then runs past 5 s. */
    g_disc.advance_to = 6000.0;
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_U64("inquiry ran after the query", g_disc.calls, 1u);
    CHECK_U64("retry ran once the inquiry gave way", st.calls, 2u);
    CHECK_TRUE("retry completed", sk.last.state == BREDR_REMOTE_INFO_COMPLETE);
    g_disc.advance_to = 0.0;
    g_now = 6500.0;
    bredr_active_info_poll(s);
    CHECK_U64("short pause after preemption", g_disc.calls, 1u);
    g_now = 7000.0;
    bredr_active_info_poll(s);
    CHECK_U64("inquiry resumes ~1 s later, not after the interval", g_disc.calls, 2u);
    bredr_active_info_free(s);
}

/* Command Disallowed (bluetoothd discovering): retried after the interval.
 * Discovery alone (no query steps) creates no targets. */
static void test_discovery_only_and_errors(void)
{
    memset(&g_disc, 0, sizeof(g_disc));
    g_disc.status = 0x0C;
    stub_t st = {.name_works = 1};
    sink_t sk = {0};
    disc_sink_t dk = {0};
    g_now = 0.0;
    bredr_active_info_t *s = make_disc(&st, &sk, &dk, 0u);
    bredr_active_info_poll(s);
    CHECK_U64("disallowed attempt", g_disc.calls, 1u);
    g_now = 10000.0;
    bredr_active_info_poll(s);
    CHECK_U64("waits the interval after an error", g_disc.calls, 1u);

    g_disc.status = 0u;
    g_disc.res[0] = disc_result(DISC_LAP, DISC_UAP, DISC_NAP);
    g_disc.n = 1;
    g_now = 30000.0;
    bredr_active_info_poll(s);
    bredr_active_info_observe(s, LAP, UAP, 1);
    CHECK_U64("published", dk.count, 1u);
    CHECK_TRUE("no queries, no targets", st.calls == 0u && sk.count == 0u);
    bredr_active_info_free(s);
}

/* With only the connection steps excluded, a device only the inquiry
 * found is never connected to (names only); once the SDR hears its
 * piconet it is a central like any other and gets the extended steps. */
static void test_discovery_no_connect(void)
{
    memset(&g_disc, 0, sizeof(g_disc));
    g_disc.res[0] = disc_result(DISC_LAP, DISC_UAP, DISC_NAP);
    g_disc.n = 1;
    stub_t st = {.name_works = 1};
    sink_t sk = {0};
    disc_sink_t dk = {0};
    g_now = 0.0;
    bredr_active_info_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.query = stub_query;
    cfg.query_ctx = &st;
    cfg.allowed_steps = HCI_INFO_ALL;
    cfg.sink = sink_fn;
    cfg.sink_ctx = &sk;
    cfg.inline_mode = 1;
    cfg.clock = fake_clock;
    cfg.discover = fake_discover;
    cfg.discover_sink = disc_sink;
    cfg.discover_sink_ctx = &dk;
    cfg.discover_interval_ms = 30000.0;
    cfg.discovered_exclude_steps = HCI_INFO_PRIVILEGED_STEPS;
    bredr_active_info_t *s = bredr_active_info_create(&cfg);

    bredr_active_info_poll(s);
    CHECK_U64("found device queried once", st.calls, 1u);
    CHECK_TRUE("name only, no connection", st.last_want == HCI_INFO_NAME);
    CHECK_TRUE("complete without connecting", sk.last.state == BREDR_REMOTE_INFO_COMPLETE);
    g_now = 30000.0;
    bredr_active_info_poll(s); /* found again: still left alone */
    CHECK_U64("not connected to on later inquiries", st.calls, 1u);

    /* The SDR hears its piconet: connect for the rest. */
    bredr_active_info_observe(s, DISC_LAP, DISC_UAP, 1);
    CHECK_U64("extended query once the SDR hears it", st.calls, 2u);
    CHECK_TRUE("asked for the connection steps",
               (st.last_want & HCI_INFO_ACL_STEPS) == HCI_INFO_ACL_STEPS &&
               !(st.last_want & HCI_INFO_NAME));
    bredr_active_info_free(s);

    /* Extended info only (no names) and the option off: nothing to ask a
     * found device, so no target at all. */
    memset(&st, 0, sizeof(st));
    memset(&sk, 0, sizeof(sk));
    g_disc.calls = 0;
    g_now = 0.0;
    cfg.allowed_steps = HCI_INFO_PRIVILEGED_STEPS;
    s = bredr_active_info_create(&cfg);
    bredr_active_info_poll(s);
    CHECK_TRUE("no target for a found device", g_disc.calls == 1u && st.calls == 0u &&
                                                   sk.count == 0u);
    bredr_active_info_free(s);
}

/* Paging found devices off (every paging step excluded): a found device is
 * never queried, only listed from its responses; once the SDR hears its
 * piconet it gets every probe. */
static void test_discovery_no_page(void)
{
    memset(&g_disc, 0, sizeof(g_disc));
    g_disc.res[0] = disc_result(DISC_LAP, DISC_UAP, DISC_NAP);
    g_disc.n = 1;
    stub_t st = {.name_works = 1};
    sink_t sk = {0};
    disc_sink_t dk = {0};
    g_now = 0.0;
    bredr_active_info_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.query = stub_query;
    cfg.query_ctx = &st;
    cfg.allowed_steps = HCI_INFO_ALL | HCI_INFO_ROLE_SWITCH;
    cfg.sink = sink_fn;
    cfg.sink_ctx = &sk;
    cfg.inline_mode = 1;
    cfg.clock = fake_clock;
    cfg.discover = fake_discover;
    cfg.discover_sink = disc_sink;
    cfg.discover_sink_ctx = &dk;
    cfg.discover_interval_ms = 10000.0;
    cfg.discovered_exclude_steps = HCI_INFO_ALL | HCI_INFO_ROLE_SWITCH;
    bredr_active_info_t *s = bredr_active_info_create(&cfg);

    bredr_active_info_poll(s);
    g_now = 10000.0;
    bredr_active_info_poll(s);
    CHECK_TRUE("found twice, listed, never paged",
               g_disc.calls == 2u && dk.count == 2u && st.calls == 0u && sk.count == 0u);

    bredr_active_info_observe(s, DISC_LAP, DISC_UAP, 1);
    CHECK_U64("paged once the SDR hears its piconet", st.calls, 1u);
    CHECK_TRUE("every probe", (st.last_want & HCI_INFO_ALL) == HCI_INFO_ALL);
    bredr_active_info_free(s);
}

/* A complete name in the inquiry response is credited: the device is not
 * paged for it (paging would put its access code on air). A shortened name
 * still gets a Remote Name Request; an SDR-heard central still gets its
 * connection steps. */
static void test_discovery_eir_name(void)
{
    memset(&g_disc, 0, sizeof(g_disc));
    g_disc.res[0] = disc_result(DISC_LAP, DISC_UAP, DISC_NAP);
    g_disc.res[0].name_valid = 1u;
    g_disc.res[0].name_complete = 1u;
    snprintf(g_disc.res[0].name, sizeof(g_disc.res[0].name), "Soundbar");
    g_disc.res[1] = disc_result(0x112233u, 0x44u, 0x0001u);
    g_disc.res[1].name_valid = 1u;
    snprintf(g_disc.res[1].name, sizeof(g_disc.res[1].name), "Sho");
    g_disc.n = 2;
    stub_t st = {.name_works = 1};
    sink_t sk = {0};
    disc_sink_t dk = {0};
    g_now = 0.0;
    bredr_active_info_t *s = make_disc(&st, &sk, &dk, HCI_INFO_NAME);

    bredr_active_info_poll(s);
    CHECK_U64("only the short-named device paged", st.calls, 1u);
    CHECK_TRUE("paged the short-named one", st.last_lap == 0x112233u);
    bredr_active_info_free(s);

    /* Complete name alone: published complete with the name, never paged. */
    g_disc.n = 1;
    g_disc.calls = 0;
    memset(&st, 0, sizeof(st));
    st.name_works = 1;
    memset(&sk, 0, sizeof(sk));
    g_now = 0.0;
    s = make_disc(&st, &sk, &dk, HCI_INFO_NAME);
    bredr_active_info_poll(s);
    CHECK_U64("not paged", st.calls, 0u);
    CHECK_TRUE("complete", sk.last.state == BREDR_REMOTE_INFO_COMPLETE);
    CHECK_TRUE("has the name", (sk.last.have & BREDR_REMOTE_HAVE_NAME) &&
                                   strcmp(sk.last.name, "Soundbar") == 0);
    bredr_active_info_free(s);

    /* SDR-heard central with a pending query: the inquiry name removes the
     * name step, the connection steps remain. */
    g_disc.calls = 0;
    memset(&st, 0, sizeof(st));
    st.name_works = 1;
    st.acl_fails_left = 1; /* first query fails, so the target stays pending */
    memset(&sk, 0, sizeof(sk));
    g_now = 0.0;
    s = make_disc(&st, &sk, &dk, HCI_INFO_ACL_STEPS);
    bredr_active_info_observe(s, DISC_LAP, DISC_UAP, 1);
    CHECK_U64("central queried", st.calls, 1u);
    g_now = 5000.0; /* retry due; inquiry first (none ran yet) */
    bredr_active_info_poll(s);
    CHECK_TRUE("inquiry ran", g_disc.calls >= 1u);
    CHECK_TRUE("name credited without the name step",
               strcmp(sk.last.name, "Soundbar") == 0 && !(st.last_want & HCI_INFO_NAME));
    bredr_active_info_free(s);
}

/* Registry: a device in no piconet is its own DISCOVERABLE row; once its
 * piconet is tracked it shows as that Central (flagged, NAP from inquiry,
 * UAP enforced, earlier probe results kept). */
static void test_discovery_registry(void)
{
    bredr_registry_t reg;
    bredr_registry_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.promote_threshold = 1u;
    rc.hop_solver = BREDR_HOP_SOLVER_OFF;
    bredr_registry_init(&reg, &rc);

    bredr_discovered_t d;
    memset(&d, 0, sizeof(d));
    d.lap = DISC_LAP;
    d.uap = DISC_UAP;
    d.nap = DISC_NAP;
    d.cod = 0x240404u;
    d.rssi = -48;
    d.rssi_valid = 1;
    snprintf(d.name, sizeof(d.name), "Spk");
    CHECK_TRUE("new", bredr_registry_note_discovered(&reg, &d) == 1);
    snprintf(d.name, sizeof(d.name), "Speaker");
    d.name_complete = 1;
    CHECK_TRUE("update", bredr_registry_note_discovered(&reg, &d) == 0);
    d.name[0] = '\0';
    d.name_complete = 0;
    bredr_registry_note_discovered(&reg, &d); /* no name: keeps the old one */

    bredr_discovered_snapshot_t ds[4];
    size_t n = bredr_registry_get_discovered(&reg, ds, 4);
    CHECK_U64("one discoverable row", n, 1u);
    if (n == 1u)
    {
        CHECK_TRUE("row kind", ds[0].kind == ENTITY_BREDR_DISCOVERED);
        CHECK_TRUE("row addr", strcmp(ds[0].addr_str, "BE:EF:5D:2A:3B:4C") == 0);
        CHECK_TRUE("row name kept", strcmp(ds[0].name, "Speaker") == 0);
        CHECK_TRUE("row fields", ds[0].total_packets == 3u && ds[0].rssi_valid &&
                                     ds[0].rssi_db == -48.0f && ds[0].has_cod);
    }
    CHECK_TRUE("NAP known from inquiry", bredr_registry_nap_known(&reg, DISC_LAP, DISC_UAP));

    bredr_remote_info_t ri;
    memset(&ri, 0, sizeof(ri));
    ri.state = BREDR_REMOTE_INFO_COMPLETE;
    ri.have = BREDR_REMOTE_HAVE_NAME;
    snprintf(ri.name, sizeof(ri.name), "Living Room Speaker");
    CHECK_TRUE("remote info stored on discovered device",
               bredr_registry_set_remote_info(&reg, DISC_LAP, DISC_UAP, &ri) == 0);
    n = bredr_registry_get_discovered(&reg, ds, 4);
    CHECK_TRUE("probed name wins", n == 1u &&
                                       strcmp(ds[0].name, "Living Room Speaker") == 0);

    /* Its piconet appears (peripheral traffic only): the row folds into it. */
    bredr_event_t ev;
    make_event(&ev, DISC_LAP, 100u);
    bredr_connection_snapshot_t cs;
    TEST_ASSERT(bredr_registry_submit(&reg, &ev, &cs, NULL) == 0);
    CHECK_TRUE("snapshot: LAP was discovered, UAP seeded, not tracked",
               cs.discovered && cs.uap_valid && !(cs.clk_known && cs.tracking_state > 0));
    CHECK_U64("no discoverable row while in a piconet",
              bredr_registry_get_discovered(&reg, ds, 4), 0u);
    CHECK_TRUE("UAP from inquiry enforced", reg.conns[0].link->uap_valid &&
                                                reg.conns[0].link->uap == DISC_UAP);
    bredr_device_snapshot_t dv[4];
    size_t nd = bredr_registry_get_devices(&reg, dv, 4);
    const bredr_device_snapshot_t *central = NULL;
    for (size_t i = 0; i < nd; i++)
        if (dv[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
            central = &dv[i];
    CHECK_TRUE("central row materialized", central != NULL);
    if (central)
    {
        CHECK_TRUE("central flagged", central->discoverable);
        CHECK_TRUE("central NAP from inquiry", central->nap == DISC_NAP &&
                                                   central->nap_source == BREDR_NAP_INQUIRY);
        CHECK_TRUE("central keeps probe results",
                   strcmp(central->name, "Living Room Speaker") == 0 &&
                   central->remote.state == BREDR_REMOTE_INFO_COMPLETE);
        CHECK_TRUE("central CoD", central->has_cod && central->cod == 0x240404u);
    }

    /* A piconet tracked before the inquiry: flagged at once. */
    make_event(&ev, LAP, 200u);
    TEST_ASSERT(bredr_registry_submit(&reg, &ev, NULL, NULL) == 0);
    d.lap = LAP;
    d.uap = UAP;
    bredr_registry_note_discovered(&reg, &d);
    nd = bredr_registry_get_devices(&reg, dv, 4);
    int flagged = 0;
    for (size_t i = 0; i < nd; i++)
        if (dv[i].lap == LAP && dv[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
            flagged = dv[i].discoverable;
    CHECK_TRUE("existing piconet's central flagged", flagged);
    CHECK_U64("still no discoverable rows", bredr_registry_get_discovered(&reg, ds, 4), 0u);
    bredr_registry_free(&reg);
}

int main(void)
{
    test_trigger_and_retry();
    test_name_only();
    test_gives_up_and_stale();
    test_uap_change();
    test_registry_sink();
    test_nap_role_switch();
    test_confirmed_uap();
    test_local_adapter();
    test_utf8_truncation();
    test_threaded_smoke();
    test_discovery_schedule();
    test_discovery_preempted();
    test_discovery_only_and_errors();
    test_discovery_no_connect();
    test_discovery_eir_name();
    test_discovery_no_page();
    test_discovery_registry();
    return test_finish("test_bredr_active_info");
}
