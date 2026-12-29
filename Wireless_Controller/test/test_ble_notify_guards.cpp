// Host tests for BLE notify length guards (pure header).
#include <stdio.h>

#include "../src/bt/ble_notify_guards.h"

static int g_fail = 0, g_checks = 0;
static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok)
    {
        g_fail++;
        printf("  [FAIL] %s\n", what);
    }
}

int main()
{
    // Status: fields need 20 bytes (args32[3] at packet bytes 16..19).
    check(!btNotifyStatusLengthOk(0) && !btNotifyStatusLengthOk(1) && !btNotifyStatusLengthOk(19),
          "status 0/1/19 refused");
    check(btNotifyStatusLengthOk(20) && btNotifyStatusLengthOk(103) && btNotifyStatusLengthOk(104),
          "status 20/103/104 accepted");
    // Rest header: cmd needs 2 bytes.
    check(!btNotifyRestLengthOk(0) && !btNotifyRestLengthOk(1), "rest 0/1 refused");
    check(btNotifyRestLengthOk(2) && btNotifyRestLengthOk(104), "rest 2/104 accepted");
    // Auth: args32[1] needs 12 bytes.
    check(!btNotifyAuthLengthOk(8) && !btNotifyAuthLengthOk(11), "auth 8/11 refused");
    check(btNotifyAuthLengthOk(12) && btNotifyAuthLengthOk(104), "auth 12/104 accepted");
    // Preset: args16[0..4] needs 14 bytes.
    check(!btNotifyPresetLengthOk(12) && !btNotifyPresetLengthOk(13), "preset 12/13 refused");
    check(btNotifyPresetLengthOk(14) && btNotifyPresetLengthOk(104), "preset 14/104 accepted");
    // Per-command dispatch.
    check(!btNotifyCommandLengthOk(BT_CMD_AUTHPACKET, 11) && btNotifyCommandLengthOk(BT_CMD_AUTHPACKET, 12),
          "cmd auth boundary 11/12");
    check(!btNotifyCommandLengthOk(BT_CMD_PRESETREPORT, 13) && btNotifyCommandLengthOk(BT_CMD_PRESETREPORT, 14),
          "cmd preset boundary 13/14");
    check(!btNotifyCommandLengthOk(BT_CMD_GETCONFIGVALUES, 103) && btNotifyCommandLengthOk(BT_CMD_GETCONFIGVALUES, 104),
          "cmd config needs full 104");
    check(!btNotifyCommandLengthOk(BT_CMD_UPDATESTATUSREQUEST, 103) &&
              btNotifyCommandLengthOk(BT_CMD_UPDATESTATUSREQUEST, 104),
          "cmd update-status needs full 104");
    check(btNotifyCommandLengthOk(0, 2) && !btNotifyCommandLengthOk(0, 1), "other cmd needs only header");
    check(btNotifyFullPacketLengthOk(104) && !btNotifyFullPacketLengthOk(103), "full packet boundary");
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
