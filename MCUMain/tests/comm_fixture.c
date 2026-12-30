/* PC-only adapter for the real mcu_comm v2 codec, no USB controller. */
#include "protocol.h"
#include "control_v1.h"
#include <string.h>

#define NODE_ID 0x4730129aU

size_t loopback_frame(const uint8_t *packet, size_t length, uint64_t now, uint8_t *reply)
{
	struct mcu_comm_decoded_frame frame;
	if (length < 34 || ((size_t)packet[0] << 8 | packet[1]) != length - 2 ||
	    mcu_comm_protocol_decode(packet + 2, length - 2, &frame) ||
	    frame.payload_length + 34U != length || frame.flags != MCU_COMM_FRAME_FLAG_MASTER) {
		return 0;
	}
	char payload[M6_PAYLOAD + 1];
	char result[M6_PAYLOAD];
	struct mcu_comm_tx tx = {.destination = frame.source};
	if (frame.frame_type == MCU_COMM_FRAME_ENUM_REQUEST &&
	    frame.destination == MCU_COMM_DEVICE_ID_BROADCAST && !frame.command &&
	    !frame.payload_length) {
		tx.frame_type = MCU_COMM_FRAME_ENUM_RESPONSE;
	} else {
		if (frame.frame_type != MCU_COMM_FRAME_DATA || frame.destination != NODE_ID ||
		    frame.command != M6_CONTROL_COMMAND || frame.payload_length > M6_PAYLOAD ||
		    memchr(frame.payload, 0, frame.payload_length)) {
			return 0;
		}
		memcpy(payload, frame.payload, frame.payload_length);
		payload[frame.payload_length] = 0;
		tx.frame_type = MCU_COMM_FRAME_DATA;
		tx.command = frame.command;
		tx.data = (const uint8_t *)result;
		tx.length = control_dispatch(frame.source, now, payload, result);
		if (!tx.length) {
			return 0;
		}
	}
	size_t n;
	if (mcu_comm_protocol_encode(NODE_ID, 2, MCU_COMM_ROLE_NODE, frame.sequence + 2, now, &tx,
				     reply + 2, M6_PAYLOAD + 32, &n)) {
		return 0;
	}
	reply[0] = n >> 8;
	reply[1] = n & 255;
	return n + 2;
}
