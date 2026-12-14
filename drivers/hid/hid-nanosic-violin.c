// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi Pad 7S Pro (violin / O81A) Nanosic 8030 POGO Floating Keyboard &
 * Multi-Touch Precision Trackpad HID driver
 *
 * Bus:   dw_i2c10 (0xec10a000), I2C slave address 0x4c (compatible "nanosic,803")
 * Power: PMIC HLDO3 (3.3V via SPMI) + MLDO5 (1.8V via FF-A)
 * Boot:  RAM-only MCU — downloads MCU_Upgrade.bin to reg 0x5c (bootID 0xC8)
 * HID:   4 virtual HID devices (Keyboard, Consumer, Mouse, Precision Touchpad)
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hid.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <soc/xring/xr_spmi.h>
#include <soc/xring/xsp_ffa.h>

/* PMIC regulator IDs and control registers for Nanosic 8030 */
#define MPMIC_MLDO5				25
#define TOP_REG_HLDO3_PWR_REG			0x0a28U
#define TOP_REG_SW_HLDO3_VSET			0x0a2bU
/* HLDO3: 2700 mV .. 3475 mV, 25 mV step -> (3300 - 2700) / 25 = 24 (0x18) */
#define HLDO3_VSET_3300MV			0x18U
#define HLDO3_PWR_ENABLE			0x01U

#define XR_MAKE_FFA_FID(grp, id)		((((0xc3U << 16) + (grp)) << 8) + (id))
#define BL31_PMIC_REGULATOR_GROUP		0x1cU
#define FID_BL31_PMIC_REGULATOR_ENABLE		XR_MAKE_FFA_FID(BL31_PMIC_REGULATOR_GROUP, 0x00)
#define FID_BL31_PMIC_REGULATOR_SET_MV		XR_MAKE_FFA_FID(BL31_PMIC_REGULATOR_GROUP, 0x03)

/* Nanosic 8030 ROM Bootloader (I2C slave 0x4c, reg 0x5c) */
#define NANOSIC_FW_NAME				"MCU_Upgrade.bin"
#define NANOSIC_BOOT_REG			0x5c
#define NANOSIC_BOOT_ID_EXPECTED		0xC8
#define NANOSIC_FW_HDR_OFFSET			0x7FC0
#define NANOSIC_FW_HDR_SIZE			0x40
#define NANOSIC_FW_CHUNK_LEN			512
#define NANOSIC_FW_DELAY_MS			3

/* Nanosic 8030 Runtime I2C wire framing (slave 0x4c, reg 0x4c) */
#define NANOSIC_I2C_READ_LEN			68
#define NANOSIC_I2C_WRITE_LEN			66
#define NANOSIC_FIELD_HOST			0x80
#define NANOSIC_FIELD_803X			0x18
#define NANOSIC_FIELD_176X			0x38

#define NANOSIC_VID				0x15D9
#define NANOSIC_PID_TOUCH			0x00A1
#define NANOSIC_PID_MOUSE			0x00A2
#define NANOSIC_PID_KEYBOARD			0x00A3
#define NANOSIC_PID_CONSUMER			0x00A4

#define TOUCH_PAD_X_SIZE_DESC			3683
#define TOUCH_PAD_Y_SIZE_DESC			2175
#define MI_DISPLAY_X_SIZE_DESC			110
#define MI_DISPLAY_Y_SIZE_DESC			50
#define TOUCH_PAD_PRESSURE_MAX			65535
#define UNIT_CM					0x11
#define UNIT_EXP_NEG1				0x0F

/* Report ID 0x05: 9-byte Keyboard HID report */
static u8 nanosic_kbd_rdesc[] = {
	0x05, 0x01,       /* Usage Page (Generic Desktop) */
	0x09, 0x06,       /* Usage (Keyboard) */
	0xA1, 0x01,       /* Collection (Application) */
	0x85, 0x05,       /*   Report ID (5) */
	0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
	0x19, 0xE0,       /*   Usage Minimum (0xE0) */
	0x29, 0xE7,       /*   Usage Maximum (0xE7) */
	0x15, 0x00,       /*   Logical Minimum (0) */
	0x25, 0x01,       /*   Logical Maximum (1) */
	0x75, 0x01,       /*   Report Size (1) */
	0x95, 0x08,       /*   Report Count (8) */
	0x81, 0x02,       /*   Input (Data,Var,Abs) */
	0x81, 0x03,       /*   Input (Const,Var,Abs) */
	0x95, 0x05,       /*   Report Count (5) */
	0x05, 0x08,       /*   Usage Page (LEDs) */
	0x19, 0x01,       /*   Usage Minimum (Num Lock) */
	0x29, 0x05,       /*   Usage Maximum (Kana) */
	0x91, 0x02,       /*   Output (Data,Var,Abs) */
	0x95, 0x01,       /*   Report Count (1) */
	0x75, 0x03,       /*   Report Size (3) */
	0x91, 0x01,       /*   Output (Const,Array,Abs) */
	0x95, 0x06,       /*   Report Count (6) */
	0x75, 0x08,       /*   Report Size (8) */
	0x15, 0x00,       /*   Logical Minimum (0) */
	0x26, 0xA4, 0x00, /*   Logical Maximum (164) */
	0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
	0x19, 0x00,       /*   Usage Minimum (0x00) */
	0x2A, 0xA4, 0x00, /*   Usage Maximum (0xA4) */
	0x81, 0x00,       /*   Input (Data,Array,Abs) */
	0xC0,             /* End Collection */
};

/* Report ID 0x06: Consumer Control (media/brightness/volume) */
static u8 nanosic_cons_rdesc[] = {
	0x05, 0x0C,       /* Usage Page (Consumer) */
	0x09, 0x01,       /* Usage (Consumer Control) */
	0xA1, 0x01,       /* Collection (Application) */
	0x85, 0x06,       /*   Report ID (6) */
	0x15, 0x00,       /*   Logical Minimum (0) */
	0x26, 0x80, 0x03, /*   Logical Maximum (0x0380) */
	0x19, 0x00,       /*   Usage Minimum (0) */
	0x2A, 0x80, 0x03, /*   Usage Maximum (0x0380) */
	0x75, 0x10,       /*   Report Size (16) */
	0x95, 0x01,       /*   Report Count (1) */
	0x81, 0x00,       /*   Input (Data,Array,Abs) */
	0xC0,             /* End Collection */
};

/* Report ID 0x02: 8-byte Relative Mouse HID report */
static u8 nanosic_mouse_rdesc[] = {
	0x05, 0x01,       /* Usage Page (Generic Desktop) */
	0x09, 0x02,       /* Usage (Mouse) */
	0xA1, 0x01,       /* Collection (Application) */
	0x85, 0x02,       /*   Report ID (2) */
	0x09, 0x01,       /*   Usage (Pointer) */
	0xA1, 0x00,       /*   Collection (Physical) */
	0x05, 0x09,       /*     Usage Page (Button) */
	0x19, 0x01,       /*     Usage Minimum (1) */
	0x29, 0x05,       /*     Usage Maximum (5) */
	0x15, 0x00,       /*     Logical Minimum (0) */
	0x25, 0x01,       /*     Logical Maximum (1) */
	0x95, 0x05,       /*     Report Count (5) */
	0x75, 0x01,       /*     Report Size (1) */
	0x81, 0x02,       /*     Input (Data,Var,Abs) */
	0x95, 0x01,       /*     Report Count (1) */
	0x75, 0x03,       /*     Report Size (3) */
	0x81, 0x01,       /*     Input (Const,Array,Abs) */
	0x05, 0x01,       /*     Usage Page (Generic Desktop) */
	0x09, 0x30,       /*     Usage (X) */
	0x09, 0x31,       /*     Usage (Y) */
	0x09, 0x38,       /*     Usage (Wheel) */
	0x16, 0x00, 0x80, /*     Logical Minimum (-32768) */
	0x26, 0xFF, 0x7F, /*     Logical Maximum (32767) */
	0x75, 0x10,       /*     Report Size (16) */
	0x95, 0x03,       /*     Report Count (3) */
	0x81, 0x06,       /*     Input (Data,Var,Rel) */
	0xC0,             /*   End Collection */
	0xC0,             /* End Collection */
};

#define NANOSIC_TOUCH_FINGER_BLOCK \
	0x05, 0x0D, /* Usage Page (Digitizer) */ \
	0x09, 0x22, /* Usage (Finger) */ \
	0xA1, 0x02, /* Collection (Logical) */ \
	0x09, 0x42, /*   Usage (Tip Switch) */ \
	0x15, 0x00, \
	0x25, 0x01, \
	0x75, 0x01, \
	0x95, 0x01, \
	0x81, 0x02, \
	0x95, 0x07, /*   Pad remaining 7 flag bits (in_range/valid/rsv) */ \
	0x81, 0x03, \
	0x15, 0x00, \
	0x26, 0xFF, 0x00, /* Logical Max (255) for Contact ID */ \
	0x75, 0x08, \
	0x09, 0x51, /*   Usage (Contact Identifier) */ \
	0x95, 0x01, \
	0x81, 0x02, \
	0x75, 0x10, /*   Skip 16-bit raw tip_pressure so libinput uses Tip Switch */ \
	0x95, 0x01, \
	0x81, 0x03, \
	0x05, 0x01, /*   Usage Page (Generic Desktop) */ \
	0x15, 0x00, \
	0x26, (TOUCH_PAD_X_SIZE_DESC & 0xFF), ((TOUCH_PAD_X_SIZE_DESC >> 8) & 0xFF), \
	0x75, 0x10, \
	0x55, UNIT_EXP_NEG1, \
	0x65, UNIT_CM, \
	0x09, 0x30, /*   Usage (X) */ \
	0x35, 0x00, \
	0x46, (MI_DISPLAY_X_SIZE_DESC & 0xFF), ((MI_DISPLAY_X_SIZE_DESC >> 8) & 0xFF), \
	0x81, 0x02, \
	0x09, 0x31, /*   Usage (Y) */ \
	0x26, (TOUCH_PAD_Y_SIZE_DESC & 0xFF), ((TOUCH_PAD_Y_SIZE_DESC >> 8) & 0xFF), \
	0x46, (MI_DISPLAY_Y_SIZE_DESC & 0xFF), ((MI_DISPLAY_Y_SIZE_DESC >> 8) & 0xFF), \
	0x81, 0x02, \
	0x55, 0x00, /*   Reset Unit Exponent (0) */ \
	0x65, 0x00, /*   Reset Unit (None) */ \
	0x35, 0x00, /*   Reset Physical Min (0) */ \
	0x45, 0x00, /*   Reset Physical Max (0) */ \
	0xC0        /* End Collection */

/* Report ID 0x19: 27-byte Precision Multi-Touch Clickpad HID report */
static u8 nanosic_touch_rdesc[] = {
	0x05, 0x0D, /* Usage Page (Digitizer) */
	0x09, 0x05, /* Usage (Touch Pad) */
	0xA1, 0x01, /* Collection (Application) */
	0x85, 0x19, /*   Report ID (25) */
	/* Clickpad Button 1 (1 bit) + 7-bit pad -> enables INPUT_PROP_BUTTONPAD */
	0x15, 0x00,
	0x25, 0x01,
	0x35, 0x00,
	0x45, 0x01,
	0x75, 0x01,
	0x95, 0x01,
	0x05, 0x09, /*   Usage Page (Button) */
	0x09, 0x01, /*   Button 1 (Clickpad surface) */
	0x81, 0x02,
	0x95, 0x07,
	0x81, 0x03,
	/* 3 finger slots per report (3 * 8 = 24 bytes) */
	NANOSIC_TOUCH_FINGER_BLOCK,
	NANOSIC_TOUCH_FINGER_BLOCK,
	NANOSIC_TOUCH_FINGER_BLOCK,
	/* Contact Count (1 byte) + Contact Count Maximum Feature */
	0x05, 0x0D,
	0x09, 0x54, /*   Contact Count */
	0x95, 0x01,
	0x75, 0x08,
	0x15, 0x00,
	0x25, 0x08,
	0x81, 0x02,
	0x09, 0x55, /*   Contact Count Maximum */
	0xB1, 0x02,
	/* Win8 Precision Touchpad certification feature blob */
	0x06, 0x00, 0xFF,
	0x09, 0xC5,
	0x15, 0x00,
	0x26, 0xFF, 0x00,
	0x75, 0x08,
	0x96, 0x00, 0x01,
	0xB1, 0x02,
	0xC0,       /* End Collection */
};

struct nanosic_hid_desc {
	const char *name;
	u8 *rdesc;
	unsigned int rsize;
	u16 product;
};

struct nanosic_dev {
	struct i2c_client *client;
	struct device *dev;

	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *status_gpio;
	struct gpio_desc *sleep_gpio;
	struct gpio_desc *ls_en_gpio;
	int irq;

	struct mutex io_lock;
	struct delayed_work init_work;
	struct work_struct screen_on_work;

	struct hid_device *kbd_hid;
	struct hid_device *cons_hid;
	struct hid_device *mouse_hid;
	struct hid_device *touch_hid;

	u8 fw_tx[NANOSIC_FW_CHUNK_LEN + 1];
	u8 fw_chunk[NANOSIC_FW_CHUNK_LEN];

	u32 rx_packets;
	u32 hid_events;
	u32 tp_packets;
	u32 mouse_packets;
	bool kbd_connected;
};

static const struct nanosic_hid_desc nanosic_hid_descs[] = {
	{
		.name = "Xiaomi Pad 7S Pro Keyboard",
		.rdesc = nanosic_kbd_rdesc,
		.rsize = sizeof(nanosic_kbd_rdesc),
		.product = NANOSIC_PID_KEYBOARD,
	},
	{
		.name = "Xiaomi Pad 7S Pro Consumer",
		.rdesc = nanosic_cons_rdesc,
		.rsize = sizeof(nanosic_cons_rdesc),
		.product = NANOSIC_PID_CONSUMER,
	},
	{
		.name = "Xiaomi Pad 7S Pro Mouse",
		.rdesc = nanosic_mouse_rdesc,
		.rsize = sizeof(nanosic_mouse_rdesc),
		.product = NANOSIC_PID_MOUSE,
	},
	{
		.name = "Xiaomi Pad 7S Pro Touchpad",
		.rdesc = nanosic_touch_rdesc,
		.rsize = sizeof(nanosic_touch_rdesc),
		.product = NANOSIC_PID_TOUCH,
	},
};

static int nanosic_hid_start(struct hid_device *hdev)
{
	return 0;
}

static void nanosic_hid_stop(struct hid_device *hdev)
{
	hdev->claimed = 0;
}

static int nanosic_hid_open(struct hid_device *hdev)
{
	return 0;
}

static void nanosic_hid_close(struct hid_device *hdev)
{
}

static int nanosic_hid_parse(struct hid_device *hdev)
{
	const struct nanosic_hid_desc *desc = hdev->driver_data;

	return hid_parse_report(hdev, desc->rdesc, desc->rsize);
}

static int nanosic_hid_raw_request(struct hid_device *hdev, unsigned char reportnum,
				   __u8 *buf, size_t len, unsigned char rtype,
				   int reqtype)
{
	if (reqtype == HID_REQ_GET_REPORT && rtype == HID_FEATURE_REPORT &&
	    reportnum == 0x19) {
		memset(buf, 0, len);
		if (len >= 1)
			buf[0] = reportnum;
		if (len >= 2)
			buf[1] = 8; /* Contact Count Maximum */
		return len;
	}
	return len;
}

static int nanosic_hid_output_report(struct hid_device *hdev, __u8 *buf, size_t size)
{
	return size;
}

static const struct hid_ll_driver nanosic_hid_ll_driver = {
	.start = nanosic_hid_start,
	.stop = nanosic_hid_stop,
	.open = nanosic_hid_open,
	.close = nanosic_hid_close,
	.parse = nanosic_hid_parse,
	.raw_request = nanosic_hid_raw_request,
	.output_report = nanosic_hid_output_report,
};

static struct hid_device *nanosic_create_hid(struct nanosic_dev *ndev,
					     const struct nanosic_hid_desc *desc)
{
	struct hid_device *hid;
	int ret;

	hid = hid_allocate_device();
	if (IS_ERR(hid))
		return hid;

	strscpy(hid->name, desc->name, sizeof(hid->name));
	snprintf(hid->phys, sizeof(hid->phys), "i2c-%d/%02x/pogo",
		 ndev->client->adapter->nr, ndev->client->addr);
	strscpy(hid->uniq, "nanosic-8030", sizeof(hid->uniq));

	hid->ll_driver = &nanosic_hid_ll_driver;
	hid->bus = BUS_VIRTUAL;
	hid->vendor = NANOSIC_VID;
	hid->product = desc->product;
	hid->version = 0x0100;
	hid->country = 0;
	hid->driver_data = (void *)desc;
	hid->dev.parent = ndev->dev;

	ret = hid_add_device(hid);
	if (ret) {
		hid_destroy_device(hid);
		return ERR_PTR(ret);
	}

	return hid;
}

static int nanosic_power_on(struct nanosic_dev *ndev)
{
	struct xsp_ffa_msg msg;
	int ret_v, ret_en, ret_m_v, ret_m_en;

	/* 1. HLDO3 (vdd, 3.3V, unsec PMIC via SPMI) */
	ret_v = xr_spmi_write_pmic_byte(TOP_REG_SW_HLDO3_VSET, HLDO3_VSET_3300MV);
	udelay(100);
	ret_en = xr_spmi_write_pmic_byte(TOP_REG_HLDO3_PWR_REG, HLDO3_PWR_ENABLE);
	udelay(240);

	/* 2. MLDO5 (dvdd, 1.8V, secure PMIC via FF-A) */
	memset(&msg, 0, sizeof(msg));
	msg.fid = FID_BL31_PMIC_REGULATOR_SET_MV;
	msg.data0 = MPMIC_MLDO5;
	msg.data1 = 1800;
	ret_m_v = xrsp_ffa_direct_message(&msg);
	if (!ret_m_v && msg.ret)
		ret_m_v = (int)msg.ret;

	memset(&msg, 0, sizeof(msg));
	msg.fid = FID_BL31_PMIC_REGULATOR_ENABLE;
	msg.data0 = MPMIC_MLDO5;
	msg.data1 = 0;
	ret_m_en = xrsp_ffa_direct_message(&msg);
	if (!ret_m_en && msg.ret)
		ret_m_en = (int)msg.ret;
	udelay(240);

	dev_info(ndev->dev,
		 "POGO input power: hldo3(v=%d,en=%d) mldo5(v=%d,en=%d)\n",
		 ret_v, ret_en, ret_m_v, ret_m_en);

	msleep(2);
	return (ret_v || ret_en || ret_m_v || ret_m_en) ? -EIO : 0;
}

static int nanosic_i2c_read_reg(struct nanosic_dev *ndev, u8 reg_addr,
				u8 *buf, size_t len)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = ndev->client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg_addr,
		},
		{
			.addr = ndev->client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	mutex_lock(&ndev->io_lock);
	ret = i2c_transfer(ndev->client->adapter, msgs, 2);
	mutex_unlock(&ndev->io_lock);

	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	return len;
}

static int nanosic_i2c_write_reg(struct nanosic_dev *ndev, u8 reg_addr,
				 const u8 *payload, size_t len)
{
	struct i2c_msg msg;
	int ret;

	if (len > NANOSIC_FW_CHUNK_LEN)
		return -EINVAL;

	mutex_lock(&ndev->io_lock);
	ndev->fw_tx[0] = reg_addr;
	memcpy(ndev->fw_tx + 1, payload, len);

	msg.addr = ndev->client->addr;
	msg.flags = 0;
	msg.len = len + 1;
	msg.buf = ndev->fw_tx;

	ret = i2c_transfer(ndev->client->adapter, &msg, 1);
	mutex_unlock(&ndev->io_lock);

	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	return len;
}

static int nanosic_fw_write(struct nanosic_dev *ndev, const u8 *buf, size_t len)
{
	int ret = nanosic_i2c_write_reg(ndev, NANOSIC_BOOT_REG, buf, len);

	msleep(NANOSIC_FW_DELAY_MS);
	return ret;
}

static int nanosic_fw_read_byte(struct nanosic_dev *ndev, u8 cmd, u8 *val)
{
	int ret;

	ret = nanosic_fw_write(ndev, &cmd, 1);
	if (ret < 0)
		return ret;
	ret = nanosic_i2c_read_reg(ndev, NANOSIC_BOOT_REG, val, 1);
	return ret < 0 ? ret : 0;
}

static u32 nanosic_fw_checksum32(const u8 *data, u32 len)
{
	u32 sum = 0;
	u32 i;

	for (i = 0; i + 4 <= len; i += 4)
		sum += get_unaligned_le32(data + i);
	return sum;
}

static int nanosic_download_firmware(struct nanosic_dev *ndev)
{
	const struct firmware *fw = NULL;
	const u8 *hdr, *app;
	u8 boot_id = 0, st1 = 0, st2 = 0, st3 = 0;
	u8 hdr_buf[65] = { 0 };
	u8 cmd;
	u32 img_size, ram_sum, offset = 0;
	int i, ret;

	ret = request_firmware(&fw, NANOSIC_FW_NAME, ndev->dev);
	if (ret) {
		dev_err(ndev->dev, "POGO input: request_firmware(%s) failed: %d\n",
			NANOSIC_FW_NAME, ret);
		return ret;
	}

	if (fw->size < NANOSIC_FW_HDR_OFFSET + NANOSIC_FW_HDR_SIZE) {
		dev_err(ndev->dev, "POGO input: firmware too short (%zu)\n", fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	hdr = fw->data + NANOSIC_FW_HDR_OFFSET;
	app = hdr + NANOSIC_FW_HDR_SIZE;
	img_size = get_unaligned_le32(hdr + 48);
	if (NANOSIC_FW_HDR_OFFSET + NANOSIC_FW_HDR_SIZE + img_size > fw->size) {
		dev_err(ndev->dev, "POGO input: bad img_size %u vs fw %zu\n",
			img_size, fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	ret = nanosic_fw_read_byte(ndev, 0x04, &boot_id);
	if (ret || boot_id != NANOSIC_BOOT_ID_EXPECTED) {
		dev_err(ndev->dev, "POGO input: bootID mismatch: ret=%d id=0x%02x (expect 0xC8)\n",
			ret, boot_id);
		release_firmware(fw);
		return ret ? ret : -EIO;
	}

	nanosic_fw_read_byte(ndev, 0x05, &st1);

	/* Build 65-byte bootloader header packet (cmd 0x06) */
	ram_sum = nanosic_fw_checksum32(app, img_size);
	hdr_buf[0] = 0x06;
	memcpy(&hdr_buf[1], &hdr[0], 7);       /* CompanyName "NANO IC" */
	hdr_buf[8] = 0x40;
	hdr_buf[9] = 0x81;                     /* Chip ID 0x8140 */
	hdr_buf[10] = 0x45;
	hdr_buf[11] = 0x23;                    /* RAM code source */
	hdr_buf[14] = 0x40;                    /* RAM code dest */
	memcpy(&hdr_buf[18], &hdr[48], 4);     /* RAM code size */
	memcpy(&hdr_buf[22], &hdr[21], 4);     /* App entry 0x1fff0044 */
	memcpy(&hdr_buf[26], &hdr[25], 2);     /* PID */
	memcpy(&hdr_buf[28], &hdr[27], 2);     /* VID */
	memcpy(&hdr_buf[30], &hdr[29], 2);     /* FW version */
	put_unaligned_le32(ram_sum, &hdr_buf[53]);
	for (i = 1; i < 64; i++)
		hdr_buf[64] += hdr_buf[i];

	ret = nanosic_fw_write(ndev, hdr_buf, sizeof(hdr_buf));
	if (ret < 0) {
		dev_err(ndev->dev, "POGO input: fw header write err: %d\n", ret);
		release_firmware(fw);
		return ret;
	}

	nanosic_fw_read_byte(ndev, 0x05, &st2);

	/* Stream SRAM binary in 512-byte chunks (cmd 0x07, up to 503 payload bytes) */
	while (offset < img_size) {
		u32 plen = min_t(u32, img_size - offset, NANOSIC_FW_CHUNK_LEN - 9);

		memset(ndev->fw_chunk, 0, sizeof(ndev->fw_chunk));
		ndev->fw_chunk[0] = 0x07;
		put_unaligned_be32(offset, &ndev->fw_chunk[1]);
		put_unaligned_be32(plen, &ndev->fw_chunk[5]);
		memcpy(&ndev->fw_chunk[9], app + offset, plen);

		ret = nanosic_fw_write(ndev, ndev->fw_chunk, sizeof(ndev->fw_chunk));
		if (ret < 0) {
			dev_err(ndev->dev, "POGO input: fw chunk write err at %u: %d\n",
				offset, ret);
			release_firmware(fw);
			return ret;
		}
		offset += plen;
	}

	/* Verify checksum (0x08), read status, and jump to SRAM app (0x09) */
	cmd = 0x08;
	ret = nanosic_fw_write(ndev, &cmd, 1);
	if (ret < 0) {
		release_firmware(fw);
		return ret;
	}
	nanosic_fw_read_byte(ndev, 0x05, &st3);

	{
		u8 fw_maj = hdr[29];
		u8 fw_min = hdr[30];

		cmd = 0x09;
		ret = nanosic_fw_write(ndev, &cmd, 1);
		release_firmware(fw);
		if (ret < 0)
			return ret;

		dev_info(ndev->dev,
			 "POGO input: loaded %s v%u.%u (%u B, sum=0x%08x, id=0x%02x, st=%02x/%02x/%02x)\n",
			 NANOSIC_FW_NAME, fw_maj, fw_min, img_size, ram_sum,
			 boot_id, st1, st2, st3);
	}

	/* Wait 200ms for SRAM firmware to boot */
	msleep(200);
	return 0;
}

static int nanosic_i2c_read(struct nanosic_dev *ndev, u8 *buf, size_t len)
{
	return nanosic_i2c_read_reg(ndev, ndev->client->addr, buf, len);
}

static int nanosic_i2c_write(struct nanosic_dev *ndev, const u8 *payload, size_t len)
{
	return nanosic_i2c_write_reg(ndev, ndev->client->addr, payload, len);
}

static int nanosic_send_read_version(struct nanosic_dev *ndev)
{
	u8 cmd[NANOSIC_I2C_WRITE_LEN] = {
		0x32, 0x00, 0x4F, 0x30, NANOSIC_FIELD_HOST, NANOSIC_FIELD_803X,
		0x01, 0x00, 0x00
	};
	int i;

	for (i = 2; i < 8; i++)
		cmd[8] += cmd[i];

	return nanosic_i2c_write(ndev, cmd, sizeof(cmd));
}

static int nanosic_send_screen_on(struct nanosic_dev *ndev)
{
	u8 cmd[NANOSIC_I2C_WRITE_LEN] = {
		0x32, 0x00, 0x4E, 0x31, NANOSIC_FIELD_HOST, NANOSIC_FIELD_176X,
		0x25, 0x01, 0x01, 0x00
	};
	int i;

	for (i = 2; i < 9; i++)
		cmd[9] += cmd[i];

	return nanosic_i2c_write(ndev, cmd, sizeof(cmd));
}

static void nanosic_screen_on_work(struct work_struct *work)
{
	struct nanosic_dev *ndev = container_of(work, struct nanosic_dev, screen_on_work);

	msleep(20);
	nanosic_send_screen_on(ndev);
}

static void nanosic_handle_vendor(struct nanosic_dev *ndev, const u8 *p, int len)
{
	u8 src, dst, cmd;

	if (len < 6)
		return;

	src = p[2];
	dst = p[3];
	cmd = p[4];

	if (cmd == 0x01 && src == NANOSIC_FIELD_803X && dst == NANOSIC_FIELD_HOST && len >= 12) {
		char ver[21] = { 0 };
		int copy_len = min_t(int, len - 7, 20);

		memcpy(ver, p + 7, copy_len);
		dev_info(ndev->dev, "POGO input: 803x MCU firmware version=%s\n", ver);
	} else if (cmd == 0x01 && src == NANOSIC_FIELD_176X && dst == NANOSIC_FIELD_HOST && len >= 12) {
		u16 v_kbd = p[6] | (p[7] << 8);
		u16 v_tp = p[8] | (p[9] << 8);

		dev_info(ndev->dev, "POGO input: 176x keyboard fw=0x%04x touchpad fw=0x%04x\n",
			 v_kbd, v_tp);
	} else if (cmd == 0xA2 && src == NANOSIC_FIELD_176X && dst == NANOSIC_FIELD_HOST && len >= 10) {
		u8 st = p[9];
		bool conn = !!(st & BIT(0));
		bool pwr = !!(st & BIT(1));
		bool err = !!(st & BIT(6));

		dev_info(ndev->dev, "POGO input: keyboard connected=%d power=%d pogo=%s\n",
			 conn, pwr, err ? "ERROR" : "OK");
		if (conn && !ndev->kbd_connected)
			schedule_work(&ndev->screen_on_work);
		ndev->kbd_connected = conn;
	}
}

static void nanosic_parse_packet(struct nanosic_dev *ndev, u8 *data, int datalen)
{
	u8 *p = data;
	int left = datalen;
	u8 first, third, type;

	if (left < 4)
		return;

	first = p[0];
	third = p[2];
	if (first != 0x57 && first != 0xD7)
		return;
	if (third != 0x39 && third != 0x4A && third != 0x5B && third != 0x6C)
		return;

	p += 3;
	left -= 3;
	ndev->rx_packets++;

	while (left > 0) {
		type = p[0];
		switch (type) {
		case 0x05:
			if (left < 9)
				return;
			if (ndev->kbd_hid)
				hid_input_report(ndev->kbd_hid, HID_INPUT_REPORT, p, 9, 0);
			ndev->hid_events++;
			p += 9;
			left -= 9;
			break;
		case 0x06:
			if (left < 5)
				return;
			if (ndev->cons_hid)
				hid_input_report(ndev->cons_hid, HID_INPUT_REPORT, p, 5, 0);
			ndev->hid_events++;
			p += 5;
			left -= 5;
			break;
		case 0x02:
			if (left < 8)
				return;
			if (ndev->mouse_packets < 5)
				dev_info(ndev->dev, "POGO input mouse#%u: %*ph\n",
					 ndev->mouse_packets, 8, p);
			ndev->mouse_packets++;
			if (ndev->mouse_hid)
				hid_input_report(ndev->mouse_hid, HID_INPUT_REPORT, p, 8, 0);
			ndev->hid_events++;
			p += 8;
			left -= 8;
			break;
		case 0x19:
			if (left < 27)
				return;
			if (ndev->tp_packets < 5)
				dev_info(ndev->dev, "POGO input tp#%u: btn=%02x cc=%u f0=[%02x id=%u p=%u x=%u y=%u]\n",
					 ndev->tp_packets, p[1], p[26], p[2], p[3],
					 get_unaligned_le16(p + 4),
					 get_unaligned_le16(p + 6),
					 get_unaligned_le16(p + 8));
			ndev->tp_packets++;
			if (ndev->touch_hid)
				hid_input_report(ndev->touch_hid, HID_INPUT_REPORT, p, 27, 0);
			ndev->hid_events++;
			p += 27;
			left -= 27;
			break;
		case 0x22:
			if (left < 16)
				return;
			nanosic_handle_vendor(ndev, p, 16);
			p += 16;
			left -= 16;
			break;
		case 0x23:
			if (left < 32)
				return;
			nanosic_handle_vendor(ndev, p, 32);
			p += 32;
			left -= 32;
			break;
		case 0x24:
		case 0x26:
			nanosic_handle_vendor(ndev, p, left);
			return;
		default:
			return;
		}
	}
}

static irqreturn_t nanosic_irq_thread(int irq, void *dev_id)
{
	struct nanosic_dev *ndev = dev_id;
	u8 buf[NANOSIC_I2C_READ_LEN] = { 0 };
	int ret;

	gpiod_set_value_cansleep(ndev->sleep_gpio, 1);

	ret = nanosic_i2c_read(ndev, buf, sizeof(buf));
	if (ret > 0)
		nanosic_parse_packet(ndev, buf, ret);
	else
		dev_warn_ratelimited(ndev->dev, "POGO input I2C read err: %d\n", ret);

	return IRQ_HANDLED;
}

static void nanosic_hw_reset(struct nanosic_dev *ndev, bool first_boot)
{
	gpiod_set_value_cansleep(ndev->reset_gpio, 0);
	gpiod_set_value_cansleep(ndev->sleep_gpio, 0);
	if (first_boot) {
		gpiod_set_value_cansleep(ndev->ls_en_gpio, 0);
		nanosic_power_on(ndev);
		gpiod_set_value_cansleep(ndev->ls_en_gpio, 1);
		msleep(2);
	} else {
		msleep(20);
	}
	gpiod_set_value_cansleep(ndev->reset_gpio, 1);
	msleep(500);
	gpiod_set_value_cansleep(ndev->sleep_gpio, 1);
	msleep(50);
}

static void nanosic_init_work(struct work_struct *work)
{
	struct nanosic_dev *ndev = container_of(work, struct nanosic_dev, init_work.work);
	u8 buf[NANOSIC_I2C_READ_LEN] = { 0 };
	int retry, ret = -EIO;

	/* Power on, reset, and download MCU_Upgrade.bin into 8030 SRAM (up to 3 tries) */
	for (retry = 0; retry < 3; retry++) {
		nanosic_hw_reset(ndev, retry == 0);
		ret = nanosic_download_firmware(ndev);
		if (!ret)
			break;
		dev_warn(ndev->dev, "POGO input: fw download attempt %d failed (%d)\n",
			 retry + 1, ret);
	}
	if (ret) {
		dev_err(ndev->dev, "POGO input: MCU_Upgrade.bin download failed after 3 attempts\n");
		return;
	}

	/* Register the 4 standard HID input devices (Keyboard, Consumer, Mouse, Touchpad) */
	ndev->kbd_hid = nanosic_create_hid(ndev, &nanosic_hid_descs[0]);
	if (IS_ERR(ndev->kbd_hid)) {
		dev_err(ndev->dev, "POGO input: kbd HID register failed: %ld\n",
			PTR_ERR(ndev->kbd_hid));
		ndev->kbd_hid = NULL;
	}
	ndev->cons_hid = nanosic_create_hid(ndev, &nanosic_hid_descs[1]);
	if (IS_ERR(ndev->cons_hid)) {
		dev_err(ndev->dev, "POGO input: consumer HID register failed: %ld\n",
			PTR_ERR(ndev->cons_hid));
		ndev->cons_hid = NULL;
	}
	ndev->mouse_hid = nanosic_create_hid(ndev, &nanosic_hid_descs[2]);
	if (IS_ERR(ndev->mouse_hid)) {
		dev_err(ndev->dev, "POGO input: mouse HID register failed: %ld\n",
			PTR_ERR(ndev->mouse_hid));
		ndev->mouse_hid = NULL;
	}
	ndev->touch_hid = nanosic_create_hid(ndev, &nanosic_hid_descs[3]);
	if (IS_ERR(ndev->touch_hid)) {
		dev_err(ndev->dev, "POGO input: touchpad HID register failed: %ld\n",
			PTR_ERR(ndev->touch_hid));
		ndev->touch_hid = NULL;
	}

	ndev->irq = gpiod_to_irq(ndev->irq_gpio);
	if (ndev->irq < 0) {
		dev_err(ndev->dev, "POGO input: gpiod_to_irq failed: %d\n", ndev->irq);
		return;
	}

	ret = devm_request_threaded_irq(ndev->dev, ndev->irq, NULL,
					nanosic_irq_thread,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"nanosic-8030", ndev);
	if (ret) {
		dev_err(ndev->dev, "POGO input: request_threaded_irq(%d) failed: %d\n",
			ndev->irq, ret);
		return;
	}

	/* Probe 8030 MCU over I2C and notify keyboard that display is ON */
	ret = nanosic_send_read_version(ndev);
	dev_info(ndev->dev, "POGO input: 8030 active (irq=%d, irq_lvl=%d, status_lvl=%d, ver_wr=%d)\n",
		 ndev->irq, gpiod_get_value_cansleep(ndev->irq_gpio),
		 gpiod_get_value_cansleep(ndev->status_gpio), ret);

	msleep(30);
	if (ndev->rx_packets == 0) {
		int r = nanosic_i2c_read(ndev, buf, sizeof(buf));
		if (r > 0) {
			dev_info(ndev->dev, "POGO input: initial poll rx hdr=%02x %02x %02x %02x\n",
				 buf[0], buf[1], buf[2], buf[3]);
			nanosic_parse_packet(ndev, buf, r);
		}
	}

	nanosic_send_screen_on(ndev);
}

static int nanosic_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nanosic_dev *ndev;

	if (!xrsp_ffa_is_ready())
		return -EPROBE_DEFER;

	ndev = devm_kzalloc(dev, sizeof(*ndev), GFP_KERNEL);
	if (!ndev)
		return -ENOMEM;

	ndev->client = client;
	ndev->dev = dev;
	mutex_init(&ndev->io_lock);
	INIT_DELAYED_WORK(&ndev->init_work, nanosic_init_work);
	INIT_WORK(&ndev->screen_on_work, nanosic_screen_on_work);
	i2c_set_clientdata(client, ndev);

	ndev->reset_gpio = devm_gpiod_get(dev, "reset_pin", GPIOD_OUT_LOW);
	if (IS_ERR(ndev->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ndev->reset_gpio), "failed to get reset_pin\n");

	ndev->sleep_gpio = devm_gpiod_get(dev, "sleep_pin", GPIOD_OUT_LOW);
	if (IS_ERR(ndev->sleep_gpio))
		return dev_err_probe(dev, PTR_ERR(ndev->sleep_gpio), "failed to get sleep_pin\n");

	ndev->ls_en_gpio = devm_gpiod_get(dev, "i2c_ls_en_pin", GPIOD_OUT_LOW);
	if (IS_ERR(ndev->ls_en_gpio))
		return dev_err_probe(dev, PTR_ERR(ndev->ls_en_gpio), "failed to get i2c_ls_en_pin\n");

	ndev->status_gpio = devm_gpiod_get(dev, "status_pin", GPIOD_IN);
	if (IS_ERR(ndev->status_gpio))
		return dev_err_probe(dev, PTR_ERR(ndev->status_gpio), "failed to get status_pin\n");

	ndev->irq_gpio = devm_gpiod_get(dev, "irq_pin", GPIOD_IN);
	if (IS_ERR(ndev->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(ndev->irq_gpio), "failed to get irq_pin\n");

	dev_info(dev, "POGO input: probing Nanosic 8030 on i2c-%d addr=0x%02x\n",
		 client->adapter->nr, client->addr);

	/* Run power-on + MCU_Upgrade.bin download asynchronously */
	schedule_delayed_work(&ndev->init_work, msecs_to_jiffies(1500));

	return 0;
}

static void nanosic_remove(struct i2c_client *client)
{
	struct nanosic_dev *ndev = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&ndev->init_work);
	cancel_work_sync(&ndev->screen_on_work);
	if (ndev->touch_hid)
		hid_destroy_device(ndev->touch_hid);
	if (ndev->mouse_hid)
		hid_destroy_device(ndev->mouse_hid);
	if (ndev->cons_hid)
		hid_destroy_device(ndev->cons_hid);
	if (ndev->kbd_hid)
		hid_destroy_device(ndev->kbd_hid);
}

static const struct of_device_id nanosic_of_match[] = {
	{ .compatible = "nanosic,803" },
	{ }
};
MODULE_DEVICE_TABLE(of, nanosic_of_match);

static const struct i2c_device_id nanosic_id_table[] = {
	{ "nanosic,803", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, nanosic_id_table);

static struct i2c_driver nanosic_driver = {
	.driver = {
		.name = "hid-nanosic-violin",
		.of_match_table = nanosic_of_match,
	},
	.probe = nanosic_probe,
	.remove = nanosic_remove,
	.id_table = nanosic_id_table,
};
module_i2c_driver(nanosic_driver);

MODULE_DESCRIPTION("Xiaomi Pad 7S Pro Nanosic 8030 POGO Keyboard and Trackpad HID Driver");
MODULE_LICENSE("GPL");
