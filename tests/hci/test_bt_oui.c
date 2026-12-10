/* OUI registry parsing (hwdb and IEEE oui.txt formats) and longest-prefix
 * lookup (bt_oui.c), from fixture files. */
#include <stdio.h>
#include <string.h>

#include "bt_oui.h"
#include "test_assert.h"
#include "test_util.h"

static void write_file(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    TEST_ASSERT(f != NULL);
    fputs(text, f);
    fclose(f);
}

static void check_name(const char *what, uint64_t addr, const char *want)
{
    const char *got = bt_oui_lookup(addr);
    if (!want)
        CHECK(got == NULL, "%s: got \"%s\", want none", what, got ? got : "");
    else
        CHECK(got && strcmp(got, want) == 0, "%s: got \"%s\", want \"%s\"", what,
              got ? got : "(none)", want);
}

int main(void)
{
    char path[512];
    test_tmp_path(path, sizeof(path), "oui.hwdb");
    write_file(path,
               "# comment\n\n"
               "OUI:000015*\n ID_OUI_FROM_DATABASE=DATAPOINT CORPORATION\n\n"
               "OUI:A4C138*\n ID_OUI_FROM_DATABASE=Telink Semiconductor (Taipei) Co. Ltd.\n\n"
               "OUI:70B3D5*\n ID_OUI_FROM_DATABASE=IEEE Registration Authority\n\n"
               "OUI:70B3D5123*\n ID_OUI_FROM_DATABASE=Small Vendor\n\n"
               "OUI:F8B0B3C*\n ID_OUI_FROM_DATABASE=Medium Vendor\n\n");
    CHECK(bt_oui_load(path) == 5, "hwdb entry count");
    CHECK_TRUE("available", bt_oui_available());
    check_name("MA-L", 0x0000151FC475ull, "DATAPOINT CORPORATION");
    check_name("MA-L parens kept", 0xA4C138000001ull, "Telink Semiconductor (Taipei) Co. Ltd.");
    check_name("MA-S beats MA-L", 0x70B3D5123456ull, "Small Vendor");
    check_name("MA-L under MA-S block", 0x70B3D5FFF000ull, "IEEE Registration Authority");
    check_name("MA-M", 0xF8B0B3C12345ull, "Medium Vendor");
    check_name("MA-M miss", 0xF8B0B3D12345ull, NULL);
    check_name("unregistered", 0x123456789ABCull, NULL);
    remove(path);

    test_tmp_path(path, sizeof(path), "oui.txt");
    write_file(path,
               "OUI/MA-L\t\t\tOrganization\n"
               "00-00-15   (hex)\t\tDATAPOINT CORPORATION\n"
               "000015     (base 16)\t\tDATAPOINT CORPORATION\n"
               "\t\t\t\tSAN ANTONIO  TX  78238\n\n"
               "28-6C-07   (hex)\t\tXIAOMI Electronics,CO.,LTD\r\n");
    CHECK(bt_oui_load(path) == 2, "oui.txt entry count");
    check_name("oui.txt", 0x0000151FC475ull, "DATAPOINT CORPORATION");
    check_name("oui.txt CRLF", 0x286C07AABBCCull, "XIAOMI Electronics,CO.,LTD");
    remove(path);

    CHECK(bt_oui_load("/nonexistent/oui") == -1, "missing file");
    CHECK_TRUE("unavailable after failed load", !bt_oui_available());
    check_name("no registry", 0x0000151FC475ull, NULL);
    return test_finish("test_bt_oui");
}
