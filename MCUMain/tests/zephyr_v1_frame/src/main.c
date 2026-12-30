/* Offline framing checks only. No USB stack, motor driver or application dispatch. */
#include <errno.h>
#include <string.h>

#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include "protocol.h"

#define HOST_ID 0x11223344U
#define SIM_ID  0x55667788U
#define VECTOR(reply, raw, wire) {reply, (const uint8_t *)raw, sizeof(raw) - 1U, \
				 (const uint8_t *)wire, sizeof(wire) - 1U}

static const struct {
	bool reply;
	const uint8_t *payload;
	size_t len;
	const uint8_t *packet;
	size_t size;
} vectors[] = {
#include "vectors.inc"
};

static uint8_t output[2 + MCU_COMM_FRAME_HEADER_SIZE + CONFIG_MCU_COMM_MAX_PAYLOAD];

ZTEST(m6_wire, test_c_encodes_python_packets)
{
	bool long_reply = false;
	bool at_capacity = false;

	ARRAY_FOR_EACH(vectors, i) {
		const bool reply = vectors[i].reply;
		const struct mcu_comm_tx tx = {
			.frame_type = MCU_COMM_FRAME_DATA,
			.destination = reply ? HOST_ID : SIM_ID,
			.command = 0x4d36U,
			.data = vectors[i].payload,
			.length = vectors[i].len,
		};
		size_t n;

		zassert_ok(mcu_comm_protocol_encode(
			reply ? SIM_ID : HOST_ID, reply ? 2U : 0U, MCU_COMM_ROLE_NODE,
			0xaabbccddU + i, 123456U + i, &tx, output + 2, sizeof(output) - 2, &n));
		sys_put_be16(n, output);
		zassert_equal(n + 2, vectors[i].size);
		zassert_mem_equal(output, vectors[i].packet, n + 2, "vector %zu", i);
		long_reply |= reply && tx.length > 256;
		at_capacity |= tx.length == 2048;
	}
	zassert_true(long_reply);
	zassert_true(at_capacity);
	printk("M6 compared %zu complete packets, including >256 byte reply and 2048 byte payload\n",
	       ARRAY_SIZE(vectors));
}

ZTEST(m6_wire, test_c_decodes_python_packets)
{
	struct mcu_comm_decoded_frame decoded;

	ARRAY_FOR_EACH(vectors, i) {
		const bool reply = vectors[i].reply;
		const uint8_t *wire = vectors[i].packet;
		size_t n = sys_get_be16(wire);

		zassert_equal(n + 2, vectors[i].size);
		zassert_equal(n, MCU_COMM_FRAME_HEADER_SIZE + vectors[i].len);
		zassert_ok(mcu_comm_protocol_decode(wire + 2, n, &decoded));
		zassert_equal(decoded.frame_type, MCU_COMM_FRAME_DATA);
		zassert_equal(decoded.flags, 0);
		zassert_equal(decoded.source, reply ? SIM_ID : HOST_ID);
		zassert_equal(decoded.destination, reply ? HOST_ID : SIM_ID);
		zassert_equal(decoded.device_type, reply ? 2U : 0U);
		zassert_equal(decoded.command, 0x4d36U);
		zassert_equal(decoded.sequence, 0xaabbccddU + i);
		zassert_equal(decoded.timestamp_ms, 123456U + i);
		zassert_equal(decoded.payload_length, vectors[i].len);
		zassert_mem_equal(decoded.payload, vectors[i].payload, vectors[i].len);
	}
}

ZTEST(m6_wire, test_crc_rejects_header_crc_and_payload_corruption)
{
	struct mcu_comm_decoded_frame decoded;

	ARRAY_FOR_EACH(vectors, i) {
		size_t n = vectors[i].size - 2;
		const size_t offsets[] = {20, 28, n - 1};

		memcpy(output, vectors[i].packet + 2, n);
		ARRAY_FOR_EACH(offsets, k) {
			output[offsets[k]] ^= 1U;
			zassert_equal(mcu_comm_protocol_decode(output, n, &decoded), -EBADMSG);
			output[offsets[k]] ^= 1U;
		}
	}
}

ZTEST_SUITE(m6_wire, NULL, NULL, NULL, NULL, NULL);
