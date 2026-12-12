/* Report only completed frames from the public C SDK parser. */
#include <common/mavlink.h>
#include <stdio.h>

int main(void) {
  mavlink_message_t message;
  mavlink_status_t status;
  int byte;
  while ((byte = getchar()) != EOF) {
    if (mavlink_parse_char(MAVLINK_COMM_0, (uint8_t)byte, &message, &status)) {
      printf("%u %u %u\n", (unsigned)message.seq,
             (unsigned)status.current_rx_seq,
             (unsigned)status.packet_rx_drop_count);
    }
  }
  return ferror(stdin) || ferror(stdout);
}
