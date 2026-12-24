#include "usb.h"

#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/desig.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/usb/dwc/otg_fs.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/cdc.h>
#include <libopencm3/usb/usbd.h>

#include "ring.h"

#define EP_OUT 0x01
#define EP_IN 0x82
#define EP_NOTIF 0x83
#define PKT 64

static const struct usb_device_descriptor dev_desc = {
	.bLength = USB_DT_DEVICE_SIZE,
	.bDescriptorType = USB_DT_DEVICE,
	.bcdUSB = 0x0200,
	.bDeviceClass = USB_CLASS_CDC,
	.bDeviceSubClass = 0,
	.bDeviceProtocol = 0,
	.bMaxPacketSize0 = 64,
	.idVendor = 0x0483,
	.idProduct = 0x5740,
	.bcdDevice = 0x0100,
	.iManufacturer = 1,
	.iProduct = 2,
	.iSerialNumber = 3,
	.bNumConfigurations = 1,
};

static const struct usb_endpoint_descriptor comm_ep[] = {{
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = EP_NOTIF,
	.bmAttributes = USB_ENDPOINT_ATTR_INTERRUPT,
	.wMaxPacketSize = 16,
	.bInterval = 255,
}};

static const struct usb_endpoint_descriptor data_ep[] = {
	{
		.bLength = USB_DT_ENDPOINT_SIZE,
		.bDescriptorType = USB_DT_ENDPOINT,
		.bEndpointAddress = EP_OUT,
		.bmAttributes = USB_ENDPOINT_ATTR_BULK,
		.wMaxPacketSize = PKT,
		.bInterval = 1,
	},
	{
		.bLength = USB_DT_ENDPOINT_SIZE,
		.bDescriptorType = USB_DT_ENDPOINT,
		.bEndpointAddress = EP_IN,
		.bmAttributes = USB_ENDPOINT_ATTR_BULK,
		.wMaxPacketSize = PKT,
		.bInterval = 1,
	},
};

static const struct {
	struct usb_cdc_header_descriptor header;
	struct usb_cdc_call_management_descriptor call_mgmt;
	struct usb_cdc_acm_descriptor acm;
	struct usb_cdc_union_descriptor cdc_union;
} __attribute__((packed)) cdcacm_functional = {
	.header = {
		.bFunctionLength = sizeof(struct usb_cdc_header_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_HEADER,
		.bcdCDC = 0x0110,
	},
	.call_mgmt = {
		.bFunctionLength = sizeof(struct usb_cdc_call_management_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_CALL_MANAGEMENT,
		.bmCapabilities = 0,
		.bDataInterface = 1,
	},
	.acm = {
		.bFunctionLength = sizeof(struct usb_cdc_acm_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_ACM,
		.bmCapabilities = 2, /* line coding + control line state */
	},
	.cdc_union = {
		.bFunctionLength = sizeof(struct usb_cdc_union_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_UNION,
		.bControlInterface = 0,
		.bSubordinateInterface0 = 1,
	},
};

static const struct usb_interface_descriptor comm_iface[] = {{
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 0,
	.bAlternateSetting = 0,
	.bNumEndpoints = 1,
	.bInterfaceClass = USB_CLASS_CDC,
	.bInterfaceSubClass = USB_CDC_SUBCLASS_ACM,
	.bInterfaceProtocol = USB_CDC_PROTOCOL_AT,
	.iInterface = 0,
	.endpoint = comm_ep,
	.extra = &cdcacm_functional,
	.extralen = sizeof(cdcacm_functional),
}};

static const struct usb_interface_descriptor data_iface[] = {{
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 1,
	.bAlternateSetting = 0,
	.bNumEndpoints = 2,
	.bInterfaceClass = USB_CLASS_DATA,
	.bInterfaceSubClass = 0,
	.bInterfaceProtocol = 0,
	.iInterface = 0,
	.endpoint = data_ep,
}};

static const struct usb_interface ifaces[] = {
	{.num_altsetting = 1, .altsetting = comm_iface},
	{.num_altsetting = 1, .altsetting = data_iface},
};

static const struct usb_config_descriptor config = {
	.bLength = USB_DT_CONFIGURATION_SIZE,
	.bDescriptorType = USB_DT_CONFIGURATION,
	.wTotalLength = 0,
	.bNumInterfaces = 2,
	.bConfigurationValue = 1,
	.iConfiguration = 0,
	.bmAttributes = 0x80,
	.bMaxPower = 0x32,
	.interface = ifaces,
};

static char serial[25];
static const char *strings[] = {
	"nemanjan00",
	"Puck GNSS/IMU",
	serial,
};

static usbd_device *dev;
static uint8_t control_buf[128];

static uint8_t rx_storage[1024];
static uint8_t tx_storage[4096];
static ring_t rx = RING_INIT(rx_storage);
static ring_t tx = RING_INIT(tx_storage);

static volatile int configured;
static volatile int rx_nak;
static volatile int tx_busy;
static int dtr, rts;
static struct usb_cdc_line_coding coding = {
	.dwDTERate = 115200,
	.bCharFormat = USB_CDC_1_STOP_BITS,
	.bParityType = USB_CDC_NO_PARITY,
	.bDataBits = 8,
};

static void line_coding_done(usbd_device *d, struct usb_setup_data *req)
{
	usb_on_line_coding(coding.dwDTERate);
}

static enum usbd_request_return_codes control_cb(usbd_device *d, struct usb_setup_data *req, uint8_t **buf,
	uint16_t *len, usbd_control_complete_callback *complete)
{
	switch (req->bRequest) {
	case USB_CDC_REQ_SET_CONTROL_LINE_STATE:
		dtr = !!(req->wValue & 1);
		rts = !!(req->wValue & 2);
		usb_on_control_line(dtr, rts);
		return USBD_REQ_HANDLED;
	case USB_CDC_REQ_SET_LINE_CODING:
		if (*len < sizeof(coding))
			return USBD_REQ_NOTSUPP;
		__builtin_memcpy(&coding, *buf, sizeof(coding));
		*complete = line_coding_done;
		return USBD_REQ_HANDLED;
	case USB_CDC_REQ_GET_LINE_CODING:
		*buf = (uint8_t *)&coding;
		*len = sizeof(coding);
		return USBD_REQ_HANDLED;
	}
	return USBD_REQ_NOTSUPP;
}

static void rx_cb(usbd_device *d, uint8_t ep)
{
	uint8_t pkt[PKT];
	uint16_t n = usbd_ep_read_packet(d, EP_OUT, pkt, PKT);
	for (uint16_t i = 0; i < n; i++)
		ring_put(&rx, pkt[i]);
	/* Hold the host off until there is room for another full packet */
	if (ring_free(&rx) < PKT) {
		usbd_ep_nak_set(d, EP_OUT, 1);
		rx_nak = 1;
	}
}

static void tx_kick(void)
{
	if (!configured || tx_busy)
		return;
	uint32_t used = ring_used(&tx);
	if (!used)
		return;
	uint8_t pkt[PKT];
	uint32_t n = used < PKT ? used : PKT;
	for (uint32_t i = 0; i < n; i++)
		pkt[i] = tx.buf[(tx.tail + i) & tx.mask];
	if (usbd_ep_write_packet(dev, EP_IN, pkt, (uint16_t)n)) {
		tx.tail += n;
		tx_busy = 1;
	}
}

/*
 * The next packet is only queued from here. libopencm3 sets SNAK on the
 * endpoint just before calling this, so writing any earlier (from the main
 * loop, right after the transfer finished) gets the fresh packet NAKed forever.
 */
static void tx_done_cb(usbd_device *d, uint8_t ep)
{
	tx_busy = 0;
	tx_kick();
}

static void set_config_cb(usbd_device *d, uint16_t wValue)
{
	tx_busy = 0;
	usbd_ep_setup(d, EP_OUT, USB_ENDPOINT_ATTR_BULK, PKT, rx_cb);
	usbd_ep_setup(d, EP_IN, USB_ENDPOINT_ATTR_BULK, PKT, tx_done_cb);
	usbd_ep_setup(d, EP_NOTIF, USB_ENDPOINT_ATTR_INTERRUPT, 16, NULL);
	usbd_register_control_callback(d, USB_REQ_TYPE_CLASS | USB_REQ_TYPE_INTERFACE,
		USB_REQ_TYPE_TYPE | USB_REQ_TYPE_RECIPIENT, control_cb);
	configured = 1;
}

static void reset_cb(void)
{
	configured = 0;
	tx_busy = 0;
	dtr = rts = 0;
}

void usb_init(void)
{
	desig_get_unique_id_as_string(serial, sizeof(serial));

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_OTGFS);
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO11 | GPIO12);
	gpio_set_af(GPIOA, GPIO_AF10, GPIO11 | GPIO12);

	dev = usbd_init(&otgfs_usb_driver, &dev_desc, &config, strings, 3, control_buf, sizeof(control_buf));

	/* PA9 is UART1 TX on this board, not VBUS: run without VBUS sensing */
	OTG_FS_GCCFG |= OTG_GCCFG_NOVBUSSENS;
	OTG_FS_GCCFG &= ~(OTG_GCCFG_VBUSBSEN | OTG_GCCFG_VBUSASEN);

	usbd_register_set_config_callback(dev, set_config_cb);
	usbd_register_reset_callback(dev, reset_cb);
}

void usb_poll(void)
{
	usbd_poll(dev);

	if (rx_nak && ring_free(&rx) >= PKT) {
		rx_nak = 0;
		usbd_ep_nak_set(dev, EP_OUT, 0);
	}

	tx_kick();
}

size_t usb_write(const uint8_t *data, size_t len)
{
	if (!configured)
		return 0;
	size_t n = 0;
	while (n < len && ring_put(&tx, data[n]))
		n++;
	return n;
}

size_t usb_tx_free(void)
{
	return ring_free(&tx);
}

int usb_read(uint8_t *b)
{
	return ring_get(&rx, b);
}

int usb_configured(void)
{
	return configured;
}

int usb_dtr(void)
{
	return dtr;
}

int usb_rts(void)
{
	return rts;
}

uint32_t usb_baud(void)
{
	return coding.dwDTERate;
}
