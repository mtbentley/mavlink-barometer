/* Emit the same numeric fields as the Wireshark MAVLink dissector. */
#include <common/mavlink.h>
#include <inttypes.h>
#include <stdio.h>

int main(void) {
  mavlink_message_t msg;
  int byte;
  while ((byte = getchar()) != EOF) {
    int result = mavlink_frame_char(MAVLINK_COMM_0, byte, &msg, NULL);
    if (result == MAVLINK_FRAMING_INCOMPLETE)
      continue;
    if (result == MAVLINK_FRAMING_BAD_CRC) {
      puts("BAD_CRC");
      continue;
    }
    if (result != MAVLINK_FRAMING_OK)
      return 1;
    printf("%u %u %u %u %u %u %u %u %u ", msg.magic, msg.len,
           msg.incompat_flags, msg.compat_flags, msg.seq, msg.sysid, msg.compid,
           msg.msgid, msg.checksum);
    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
      mavlink_heartbeat_t h;
      mavlink_msg_heartbeat_decode(&msg, &h);
      printf("%u %u %u %" PRIu32 " %u %u\n", h.type, h.autopilot, h.base_mode,
             h.custom_mode, h.system_status, h.mavlink_version);
    } else if (msg.msgid == MAVLINK_MSG_ID_SCALED_PRESSURE) {
      mavlink_scaled_pressure_t p;
      mavlink_msg_scaled_pressure_decode(&msg, &p);
      printf("%" PRIu32 " %.9g %.9g %d %d\n", p.time_boot_ms, p.press_abs,
             p.press_diff, p.temperature, p.temperature_press_diff);
    } else {
      return 1;
    }
  }
  return ferror(stdin) != 0;
}
