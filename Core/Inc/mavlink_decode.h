#ifndef MAVLINK_DECODE_H
#define MAVLINK_DECODE_H

#include "mavlink_min.h"
/* Generated encode helpers take packed-member addresses. Keep the project's
   warnings enabled; isolate this upstream header warning to the include. */
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#endif
#include "../../ThirdParty/mavlink/common/mavlink.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

/* Convert a CRC-validated message, then use any generated
   mavlink_msg_<name>_decode() from common/mavlink.h. Omitted fields are zero.
   This does not authenticate signatures; the receive parser only delivers
   unsigned messages. */
int mav_decode_native(const MavMessage *message, mavlink_message_t *native);
int mav_decode_odometry(const MavMessage *message, mavlink_odometry_t *odometry);

#endif
