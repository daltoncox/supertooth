/* CLI option parsing: value parsers, per-mode option gating, defaults and
 * stray-argument rejection (cli_options.c). */
#include <getopt.h>
#include <stdio.h>
#include <string.h>

#include "cli_options.h"
#include "test_assert.h"

static const cli_mode_t k_le = {
    "le", "LE", CLI_F_VIEW | CLI_F_DECODE | CLI_F_LE | CLI_F_LE_WINDOW,
};
static const cli_mode_t k_bredr = {
    "bredr", "BR/EDR", CLI_F_VIEW | CLI_F_DECODE | CLI_F_BREDR | CLI_F_LAP,
};
static const cli_mode_t k_record = {"record", "Record", 0u};

/* Reset getopt between parses (glibc re-initialises on optind = 0). */
static void reset_getopt(void)
{
#ifdef __GLIBC__
    optind = 0;
#else
    extern int optreset;
    optreset = 1;
    optind = 1;
#endif
    opterr = 0;
}

static cli_parse_result_t parse(const cli_mode_t *mode, cli_opts_t *o,
                                int argc, const char *const *args)
{
    char *argv[16];
    for (int i = 0; i < argc; i++)
        argv[i] = (char *)args[i];
    argv[argc] = NULL;
    reset_getopt();
    cli_opts_defaults(mode, o);
    /* Silence the usage text printed on errors. */
    FILE *saved = stderr;
    stderr = fopen("/dev/null", "w");
    cli_parse_result_t r = cli_parse_args(mode, argc, argv, o);
    fclose(stderr);
    stderr = saved;
    return r;
}

static void test_value_parsers(void)
{
    unsigned int v = 0u;
    uint32_t lap = 0u;
    bool b = false;

    CHECK_TRUE("bredr count all", cli_parse_bredr_channel_count("all", &v) == 0 && v == 79u);
    CHECK_TRUE("bredr count ALL", cli_parse_bredr_channel_count("ALL", &v) == 0 && v == 79u);
    CHECK_TRUE("bredr count 79", cli_parse_bredr_channel_count("79", &v) == 0 && v == 79u);
    CHECK_TRUE("bredr count 20", cli_parse_bredr_channel_count("20", &v) == 0 && v == 20u);
    CHECK_TRUE("bredr count 2", cli_parse_bredr_channel_count("2", &v) == 0 && v == 2u);
    CHECK_TRUE("bredr count odd", cli_parse_bredr_channel_count("21", &v) != 0);
    CHECK_TRUE("bredr count 0", cli_parse_bredr_channel_count("0", &v) != 0);
    CHECK_TRUE("bredr count 80", cli_parse_bredr_channel_count("80", &v) != 0);
    CHECK_TRUE("bredr count junk", cli_parse_bredr_channel_count("12x", &v) != 0);
    CHECK_TRUE("bredr count empty", cli_parse_bredr_channel_count("", &v) != 0);
    CHECK_TRUE("bredr count neg", cli_parse_bredr_channel_count("-2", &v) != 0);

    CHECK_TRUE("bredr bottom 78", cli_parse_bredr_bottom("78", &v) == 0 && v == 78u);
    CHECK_TRUE("bredr bottom 79", cli_parse_bredr_bottom("79", &v) != 0);
    CHECK_TRUE("le count 40", cli_parse_le_channel_count("40", &v) == 0 && v == 40u);
    CHECK_TRUE("le count 0", cli_parse_le_channel_count("0", &v) != 0);
    CHECK_TRUE("le count 41", cli_parse_le_channel_count("41", &v) != 0);
    CHECK_TRUE("le bottom 39", cli_parse_le_bottom("39", &v) == 0 && v == 39u);
    CHECK_TRUE("le bottom 40", cli_parse_le_bottom("40", &v) != 0);

    CHECK_TRUE("lap hex", cli_parse_lap("0x9E8B33", &lap) == 0 && lap == 0x9E8B33u);
    CHECK_TRUE("lap max", cli_parse_lap("0xFFFFFF", &lap) == 0 && lap == 0xFFFFFFu);
    CHECK_TRUE("lap too big", cli_parse_lap("0x1000000", &lap) != 0);
    CHECK_TRUE("ac errors 64", cli_parse_ac_errors("64", &v) == 0 && v == 64u);
    CHECK_TRUE("ac errors 65", cli_parse_ac_errors("65", &v) != 0);

    CHECK_TRUE("on", cli_parse_on_off("on", &b) == 0 && b);
    CHECK_TRUE("1", cli_parse_on_off("1", &b) == 0 && b);
    CHECK_TRUE("off", cli_parse_on_off("off", &b) == 0 && !b);
    CHECK_TRUE("0", cli_parse_on_off("0", &b) == 0 && !b);
    CHECK_TRUE("NULL is on", cli_parse_on_off(NULL, &b) == 0 && b);
    CHECK_TRUE("bad on/off", cli_parse_on_off("maybe", &b) != 0);

    unsigned int phys = 0u;
    CHECK_TRUE("le-phy 1m", cli_parse_le_phys("1m", &phys) == 0 && phys == LE_PHY_MASK_1M);
    CHECK_TRUE("le-phy list", cli_parse_le_phys("1M,coded", &phys) == 0 &&
                                  phys == (LE_PHY_MASK_1M | LE_PHY_MASK_CODED));
    CHECK_TRUE("le-phy all", cli_parse_le_phys("all", &phys) == 0 && phys == LE_PHY_MASK_ALL);
    CHECK_TRUE("le-phy 2m", cli_parse_le_phys("2m", &phys) == 0 && phys == LE_PHY_MASK_2M);
    CHECK_TRUE("le-phy bad", cli_parse_le_phys("3m", &phys) != 0);
    CHECK_TRUE("le-phy empty", cli_parse_le_phys("", &phys) != 0);
    CHECK_TRUE("le-phy trailing comma", cli_parse_le_phys("1m,", &phys) != 0);

    CHECK_TRUE("view names", strcmp(cli_view_name(APP_OUTPUT_MODE_FULL), "full") == 0 &&
                                 strcmp(cli_view_name(APP_OUTPUT_MODE_DEVICES), "devices") == 0);
}

static void test_defaults(void)
{
    cli_opts_t o;
    cli_opts_defaults(&k_le, &o);
    CHECK_TRUE("default view summary", o.view == APP_OUTPUT_MODE_SUMMARY);
    CHECK_TRUE("default crc on", o.enforce_crc);
    CHECK_TRUE("default le phys all", o.le_phys == LE_PHY_MASK_ALL);
    CHECK_TRUE("le default bottom 37", o.bottom == 37u);
    CHECK_TRUE("le default count", o.channels >= 1u && o.channels <= 40u);
    cli_opts_defaults(&k_bredr, &o);
    CHECK_TRUE("bredr default bottom 0", o.bottom == 0u);
    CHECK_TRUE("bredr default count", o.channels >= 2u && o.channels <= 79u);
    CHECK_TRUE("default no lap", !o.lap_filter_enabled);
    CHECK_TRUE("default full clock solving on", o.full_clock_solving);
    CHECK_TRUE("default probes off", !o.probe_names && !o.probe_extended &&
                                         !o.probe_discoverable);
    CHECK_TRUE("default discover interval", o.discover_interval_s == 30u);
    CHECK_TRUE("default page discoverable off", !o.page_discoverable);
    CHECK_TRUE("default hci0", o.hci_dev == 0 && !o.list_hci);
    CHECK_TRUE("default no device export", o.export_devices == NULL);
}

static void test_parse_le(void)
{
    cli_opts_t o;
    const char *args[] = {"le", "-v", "full", "-c", "3", "-b", "38",
                          "--enforce-crc", "off", "--debug", "--exhaustive",
                          "--pfb-threads", "2", "-g", "16"};
    CHECK_TRUE("le parse ok",
               parse(&k_le, &o, (int)(sizeof(args) / sizeof(args[0])), args) == CLI_PARSE_OK);
    CHECK_TRUE("le view", o.view == APP_OUTPUT_MODE_FULL);
    CHECK_TRUE("le channels", o.channels == 3u && o.channels_explicit);
    CHECK_TRUE("le bottom", o.bottom == 38u && o.bottom_explicit);
    CHECK_TRUE("le crc off", !o.enforce_crc);
    CHECK_TRUE("le debug", o.debug && o.exhaustive);
    CHECK_TRUE("le pfb", o.pfb_threads == 2u);
    CHECK_TRUE("le gain", o.gain_raw && strcmp(o.gain_raw, "16") == 0);

    /* -c is an LE count here: 41 is out of range, 3 (odd) is fine. A bad
     * count is recorded, not fatal at parse time: the mode reports it with
     * the radio's valid counts once the device is resolved. */
    const char *bad_count[] = {"le", "-c", "41"};
    CHECK_TRUE("le -c 41 deferred", parse(&k_le, &o, 3, bad_count) == CLI_PARSE_OK);
    CHECK_TRUE("le -c 41 flagged", o.channels_invalid && !o.channels_explicit &&
                                   o.channels_bad_arg && strcmp(o.channels_bad_arg, "41") == 0);
    const char *bare_count[] = {"le", "-c"};
    CHECK_TRUE("le bare -c deferred", parse(&k_le, &o, 2, bare_count) == CLI_PARSE_OK);
    CHECK_TRUE("le bare -c flagged", o.channels_invalid && o.channels_bad_arg == NULL);
    const char *bare_then_opt[] = {"le", "-c", "--debug"};
    CHECK_TRUE("le -c before option", parse(&k_le, &o, 3, bare_then_opt) == CLI_PARSE_OK &&
                                      o.channels_invalid && !o.channels_bad_arg && o.debug);
    const char *attached[] = {"le", "-c5", "--channels=6"};
    CHECK_TRUE("le attached -c", parse(&k_le, &o, 3, attached) == CLI_PARSE_OK &&
                                 o.channels == 6u && !o.channels_invalid);
    /* BR/EDR-only options don't exist in LE mode. */
    const char *lap[] = {"le", "-l", "0x123456"};
    CHECK_TRUE("le -l rejected", parse(&k_le, &o, 3, lap) == CLI_PARSE_EXIT_FAIL);
    const char *ac[] = {"le", "--ac-errors", "2"};
    CHECK_TRUE("le --ac-errors rejected", parse(&k_le, &o, 3, ac) == CLI_PARSE_EXIT_FAIL);
    const char *fcs[] = {"le", "--full-clock-solving", "off"};
    CHECK_TRUE("le --full-clock-solving rejected",
               parse(&k_le, &o, 3, fcs) == CLI_PARSE_EXIT_FAIL);
}

static void test_parse_bredr(void)
{
    cli_opts_t o;
    const char *args[] = {"bredr", "-l", "0x9E8B33", "-c", "all",
                          "--ac-errors", "3", "-d", "file:x.wav"};
    CHECK_TRUE("bredr parse ok",
               parse(&k_bredr, &o, (int)(sizeof(args) / sizeof(args[0])), args) == CLI_PARSE_OK);
    CHECK_TRUE("bredr lap", o.lap_filter_enabled && o.lap_filter == 0x9E8B33u);
    CHECK_TRUE("bredr all", o.channels == 79u);
    CHECK_TRUE("bredr ac", o.ac_errors == 3u);
    CHECK_TRUE("bredr device spaced arg",
               o.list_devices && o.device_spec && strcmp(o.device_spec, "file:x.wav") == 0);

    const char *bare_d[] = {"bredr", "-d"};
    CHECK_TRUE("bare -d ok", parse(&k_bredr, &o, 2, bare_d) == CLI_PARSE_OK);
    CHECK_TRUE("bare -d lists", o.list_devices && o.device_spec == NULL);

    const char *fcs_off[] = {"bredr", "--full-clock-solving", "off"};
    CHECK_TRUE("bredr full clock off parse",
               parse(&k_bredr, &o, 3, fcs_off) == CLI_PARSE_OK && !o.full_clock_solving);
    const char *fcs_on[] = {"bredr", "--full-clock-solving", "on"};
    CHECK_TRUE("bredr full clock on parse",
               parse(&k_bredr, &o, 3, fcs_on) == CLI_PARSE_OK && o.full_clock_solving);
    const char *fcs_bad[] = {"bredr", "--full-clock-solving", "maybe"};
    CHECK_TRUE("bredr full clock bad value",
               parse(&k_bredr, &o, 3, fcs_bad) == CLI_PARSE_EXIT_FAIL);

    const char *pn[] = {"bredr", "--probe-names", "on"};
    CHECK_TRUE("probe names only", parse(&k_bredr, &o, 3, pn) == CLI_PARSE_OK &&
                                       o.probe_names && !o.probe_extended);
    const char *pe[] = {"bredr", "--probe-extended-info", "on"};
    CHECK_TRUE("probe extended only", parse(&k_bredr, &o, 3, pe) == CLI_PARSE_OK &&
                                          !o.probe_names && o.probe_extended);
    const char *pboth[] = {"bredr", "--probe-names", "on", "--probe-extended-info", "1"};
    CHECK_TRUE("probe both", parse(&k_bredr, &o, 5, pboth) == CLI_PARSE_OK &&
                                 o.probe_names && o.probe_extended);
    const char *pd[] = {"bredr", "--probe-discoverable", "on", "--discover-interval", "120"};
    CHECK_TRUE("probe discoverable", parse(&k_bredr, &o, 5, pd) == CLI_PARSE_OK &&
                                         o.probe_discoverable && !o.probe_names &&
                                         o.discover_interval_s == 120u);
    const char *pdx[] = {"bredr", "--page-discoverable", "on"};
    CHECK_TRUE("probe discoverable extended", parse(&k_bredr, &o, 3, pdx) == CLI_PARSE_OK &&
                                                  o.page_discoverable);
    const char *pdx_bad[] = {"bredr", "--page-discoverable", "maybe"};
    CHECK_TRUE("probe discoverable extended bad value",
               parse(&k_bredr, &o, 3, pdx_bad) == CLI_PARSE_EXIT_FAIL);
    const char *pd_bad[] = {"bredr", "--discover-interval", "45"};
    CHECK_TRUE("discover interval outside the set",
               parse(&k_bredr, &o, 3, pd_bad) == CLI_PARSE_EXIT_FAIL);
    const char *pd_junk[] = {"bredr", "--discover-interval", "30s"};
    CHECK_TRUE("discover interval junk",
               parse(&k_bredr, &o, 3, pd_junk) == CLI_PARSE_EXIT_FAIL);
    const char *pd_le[] = {"le", "--probe-discoverable", "on"};
    CHECK_TRUE("le --probe-discoverable rejected",
               parse(&k_le, &o, 3, pd_le) == CLI_PARSE_EXIT_FAIL);
    const char *ai_bad[] = {"bredr", "--probe-names", "yes please"};
    CHECK_TRUE("probe names bad value",
               parse(&k_bredr, &o, 3, ai_bad) == CLI_PARSE_EXIT_FAIL);
    const char *old_flag[] = {"bredr", "--active-info", "on"};
    CHECK_TRUE("--active-info gone",
               parse(&k_bredr, &o, 3, old_flag) == CLI_PARSE_EXIT_FAIL);
    const char *hci_eq[] = {"bredr", "--hci=hci1"};
    CHECK_TRUE("--hci=hci1", parse(&k_bredr, &o, 2, hci_eq) == CLI_PARSE_OK &&
                                 o.hci_dev == 1 && !o.list_hci);
    const char *hci_sp[] = {"bredr", "--hci", "2", "--probe-names", "on"};
    CHECK_TRUE("--hci 2 spaced", parse(&k_bredr, &o, 5, hci_sp) == CLI_PARSE_OK &&
                                     o.hci_dev == 2 && o.probe_names);
    const char *hci_bare[] = {"bredr", "--hci"};
    CHECK_TRUE("bare --hci lists", parse(&k_bredr, &o, 2, hci_bare) == CLI_PARSE_OK &&
                                       o.list_hci);
    const char *hci_bare_opt[] = {"bredr", "--hci", "--debug"};
    CHECK_TRUE("bare --hci before option lists",
               parse(&k_bredr, &o, 3, hci_bare_opt) == CLI_PARSE_OK && o.list_hci && o.debug);
    const char *hci_bad[] = {"bredr", "--hci", "usb0"};
    CHECK_TRUE("--hci bad", parse(&k_bredr, &o, 3, hci_bad) == CLI_PARSE_EXIT_FAIL);
    const char *ai_le[] = {"le", "--probe-names", "on"};
    CHECK_TRUE("le --probe-names rejected", parse(&k_le, &o, 3, ai_le) == CLI_PARSE_EXIT_FAIL);

    const char *crc[] = {"bredr", "--enforce-crc", "off"};
    CHECK_TRUE("bredr --enforce-crc rejected", parse(&k_bredr, &o, 3, crc) == CLI_PARSE_EXIT_FAIL);
    const char *lephy[] = {"bredr", "--le-phy", "1m"};
    CHECK_TRUE("bredr --le-phy rejected", parse(&k_bredr, &o, 3, lephy) == CLI_PARSE_EXIT_FAIL);
    const char *odd_count[] = {"bredr", "-c", "21"};
    CHECK_TRUE("bredr odd -c flagged", parse(&k_bredr, &o, 3, odd_count) == CLI_PARSE_OK &&
                                       o.channels_invalid &&
                                       strcmp(o.channels_bad_arg, "21") == 0);
    const char *stray[] = {"bredr", "extra"};
    CHECK_TRUE("stray positional rejected", parse(&k_bredr, &o, 2, stray) == CLI_PARSE_EXIT_FAIL);
    const char *bad_view[] = {"bredr", "-v", "rssi"};
    CHECK_TRUE("bad view rejected", parse(&k_bredr, &o, 3, bad_view) == CLI_PARSE_EXIT_FAIL);
    const char *pfb[] = {"bredr", "--pfb-threads", "0"};
    CHECK_TRUE("pfb 0 rejected", parse(&k_bredr, &o, 3, pfb) == CLI_PARSE_EXIT_FAIL);
    const char *exp[] = {"bredr", "--export-devices", "out.json"};
    CHECK_TRUE("export parse ok", parse(&k_bredr, &o, 3, exp) == CLI_PARSE_OK &&
                                      o.export_devices &&
                                      strcmp(o.export_devices, "out.json") == 0);
    const char *exp_empty[] = {"le", "--export-devices", ""};
    CHECK_TRUE("empty export rejected", parse(&k_le, &o, 3, exp_empty) == CLI_PARSE_EXIT_FAIL);
}

static void test_parse_record(void)
{
    cli_opts_t o;
    const char *ok[] = {"record", "-c", "20", "-b", "10", "--debug"};
    CHECK_TRUE("record parse ok", parse(&k_record, &o, 6, ok) == CLI_PARSE_OK);
    CHECK_TRUE("record window", o.channels == 20u && o.bottom == 10u);
    const char *view[] = {"record", "-v", "full"};
    CHECK_TRUE("record -v rejected", parse(&k_record, &o, 3, view) == CLI_PARSE_EXIT_FAIL);
    const char *exh[] = {"record", "--exhaustive"};
    CHECK_TRUE("record --exhaustive rejected", parse(&k_record, &o, 2, exh) == CLI_PARSE_EXIT_FAIL);
    const char *exp[] = {"record", "--export-devices", "out.csv"};
    CHECK_TRUE("record --export-devices rejected",
               parse(&k_record, &o, 3, exp) == CLI_PARSE_EXIT_FAIL);

    FILE *saved = stdout;
    stdout = fopen("/dev/null", "w");
    const char *help[] = {"record", "-h"};
    cli_parse_result_t rh = parse(&k_record, &o, 2, help);
    const char *ver[] = {"record", "--version"};
    cli_parse_result_t rv = parse(&k_record, &o, 2, ver);
    fclose(stdout);
    stdout = saved;
    CHECK_TRUE("help exits ok", rh == CLI_PARSE_EXIT_OK);
    CHECK_TRUE("version exits ok", rv == CLI_PARSE_EXIT_OK);
}

int main(void)
{
    test_value_parsers();
    test_defaults();
    test_parse_le();
    test_parse_bredr();
    test_parse_record();
    return test_finish("test_cli_options");
}
