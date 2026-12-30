/* SPDX-License-Identifier: Apache-2.0 */
#include <zephyr/kernel.h>
#include "app.h"
#ifdef CONFIG_USB_DEVICE_STACK_NEXT
#include <zephyr/usb/usbd.h>
#endif
extern void arm_start(void);

#ifdef M6_PROTOCOL_USB
#include <zephyr/drivers/uart.h>
#include "control_v1.h"

/* The stock serial initializer registers only cdc_acm_0. Keep that function
 * first for the existing Shell and explicitly register the binary port. */
BUILD_ASSERT(DT_SAME_NODE(DT_INST(0, zephyr_cdc_acm_uart), DT_CHOSEN(zephyr_shell_uart)));
BUILD_ASSERT(DT_SAME_NODE(DT_INST(1, zephyr_cdc_acm_uart), DT_CHOSEN(mcu_comm_usb)));
USBD_DEVICE_DEFINE(m6_usb, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)), 0x2fe3, 0x000d);
USBD_DESC_LANG_DEFINE(m6_lang);
USBD_DESC_MANUFACTURER_DEFINE(m6_mfr, "MCU Main");
USBD_DESC_PRODUCT_DEFINE(m6_product, CONFIG_MCU_BASE_APP_MODEL);
USBD_DESC_SERIAL_NUMBER_DEFINE(m6_sn);
USBD_DESC_CONFIG_DEFINE(m6_fs_desc, "FS Configuration");
USBD_CONFIGURATION_DEFINE(m6_fs, 0, 125, &m6_fs_desc);

static void usb_event(struct usbd_context *const ctx, const struct usbd_msg *const msg)
{
	ARG_UNUSED(ctx);
	const struct device *port = DEVICE_DT_GET(DT_CHOSEN(mcu_comm_usb));
	uint32_t dtr;
	if (msg->type == USBD_MSG_RESET || msg->type == USBD_MSG_VBUS_REMOVED ||
	    (msg->type == USBD_MSG_CONFIGURATION && !msg->status) ||
	    (msg->type == USBD_MSG_CDC_ACM_CONTROL_LINE_STATE && msg->dev == port &&
	     !uart_line_ctrl_get(port, UART_LINE_CTRL_DTR, &dtr) && !dtr)) {
		m6_protocol_disconnected();
	}
}

static int desk_usb_init(void)
{
	int err = usbd_add_descriptor(&m6_usb, &m6_lang);
	if (!err) {
		err = usbd_add_descriptor(&m6_usb, &m6_mfr);
	}
	if (!err) {
		err = usbd_add_descriptor(&m6_usb, &m6_product);
	}
	if (!err) {
		err = usbd_add_descriptor(&m6_usb, &m6_sn);
	}
	if (!err) {
		err = usbd_add_configuration(&m6_usb, USBD_SPEED_FS, &m6_fs);
	}
	if (!err) {
		err = usbd_register_class(&m6_usb, "cdc_acm_0", USBD_SPEED_FS, 1);
	}
	if (!err) {
		err = usbd_register_class(&m6_usb, "cdc_acm_1", USBD_SPEED_FS, 1);
	}
	if (!err) {
		err = usbd_device_set_code_triple(&m6_usb, USBD_SPEED_FS, USB_BCC_MISCELLANEOUS,
						  0x02, 0x01);
	}
	if (!err) {
		err = usbd_msg_register_cb(&m6_usb, usb_event);
	}
	return err ? err : usbd_init(&m6_usb);
}
#endif

int mcu_base_app_board_init(void)
{
#ifdef CONFIG_USB_DEVICE_STACK_NEXT
	/* Leave a disconnect interval between the OTA20 and application PIDs. */
	k_msleep(250);
#ifdef M6_PROTOCOL_USB
	int rc = desk_usb_init();
	if (rc) {
		return rc;
	}
#endif
	STRUCT_SECTION_FOREACH(usbd_context, ctx) {
		int err = usbd_enable(ctx);

		if (err) {
			return err;
		}
	}
#endif
	arm_start();
	return 0;
}
