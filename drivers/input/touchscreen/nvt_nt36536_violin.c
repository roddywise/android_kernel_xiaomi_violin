// SPDX-License-Identifier: GPL-2.0-only
/*
 * Novatek NT36536 (Cascade SPI TDDI / XM-HTC THP) Touchscreen Driver
 * for Xiaomi Pad 7S Pro 12.5 (violin / XRING O1) on Mainline Linux 7.3
 *
 * Implements the NT36536 cascade SPI firmware download protocol and an
 * in-kernel adaptive-baseline 2D connected-component sub-pixel centroid
 * multitouch tracker outputting standard Linux MT-B events directly to
 * libinput / Wayland (3200x2136 landscape).
 */

#define pr_fmt(fmt) "nvt-nt36536: " fmt

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#define NVT_FW_NAME			"novatek_nt36536_violin_fw_tm00.bin"

#define NVT_SPI_WRITE_MASK(a)		((a) | 0x80)
#define NVT_SPI_READ_MASK(a)		((a) & 0x7F)
#define NVT_DUMMY_BYTES			1
#define NVT_TRANSFER_LEN		(15 * 1024)
#define NVT_DATA_BUF_LEN		(8 * 1024)
#define NVT_FLASH_SECTOR_SIZE		4096

/* NT36536 Hardware Register Addresses (from o81a nt36xxx_mem_map.h) */
#define NT36536_CHIP_VER_TRIM_ADDR	0x1FB104
#define NT36536_SWRST_SIF_ADDR		0x1FB43E
#define NT36536_ENB_CASC_ADDR		0x1FB12C

/* NT36536 Cascade Memory Map (TOUCH_THP_SUPPORT = 1) */
#define NT36536_EVENT_BUF_ADDR		0x133300
#define NT36536_XM_HTC_POLL_INFO_ADDR	0x109F78
#define NT36536_BOOT_RDY_ADDR		0x1FB50D
#define NT36536_TX_AUTO_COPY_EN		0x1FC825
#define NT36536_SPI_DMA_TX_INFO		0x1FC814
#define NT36536_ILM_DES_ADDR		0x1FCC30
#define NT36536_ILM_LENGTH_ADDR		0x1FCC34
#define NT36536_G_ILM_CHECKSUM_ADDR	0x1FCC38
#define NT36536_DLM_DES_ADDR		0x1FCC40
#define NT36536_DLM_LENGTH_ADDR		0x1FCC44
#define NT36536_G_DLM_CHECKSUM_ADDR	0x1FCC48
#define NT36536_R_ILM_CHECKSUM_ADDR	0x1FCC7C
#define NT36536_R_DLM_CHECKSUM_ADDR	0x1FCC80
#define NT36536_BLD_ILM_DLM_CRC_ADDR	0x1FB532

#define EVENT_MAP_HOST_CMD		0x50
#define EVENT_MAP_RESET_COMPLETE	0x60
#define RESET_STATE_INIT		0xA0
#define RESET_STATE_MAX			0xAF

#define XM_HTC_POLL_INFO_LEN		39
#define XM_HTC_FINGER_CRC_LEN		0x04C3
#define XM_HTC_STYLUS_CRC_LEN		0x050D

/* Landscape 3200x2136 display coordinates */
#define DISP_MAX_X			3200
#define DISP_MAX_Y			2136
#define MAX_ROWS			48
#define MAX_COLS			64
#define MAX_CONTACTS			10

/* Runtime-tunable parameters via /sys/module/nvt_nt36536_violin/parameters/ */
static int orient = 2;		/* bit0=flip_x, bit1=flip_y, bit2=swap_xy */
module_param(orient, int, 0644);
MODULE_PARM_DESC(orient, "Touch orientation bitmask (bit0=flip_x, bit1=flip_y, bit2=swap_xy)");

static int thresh = 140;	/* Peak delta threshold above baseline */
module_param(thresh, int, 0644);
MODULE_PARM_DESC(thresh, "Touch detection threshold in raw capacitance counts");

static int polarity = 1;	/* 1=positive delta (O81A NT36536), -1=negative, 0=auto */
module_param(polarity, int, 0644);
MODULE_PARM_DESC(polarity, "Mutual capacitance signal polarity (1=pos default, -1=neg, 0=auto)");

static bool verify_crc = true;
module_param(verify_crc, bool, 0644);
MODULE_PARM_DESC(verify_crc, "Verify XM-HTC 16-bit payload checksum on every SPI frame (default true)");

static int debug_frames = 5;	/* Log first N valid frames for live telemetry */
module_param(debug_frames, int, 0644);
MODULE_PARM_DESC(debug_frames, "Number of initial valid frames to log in dmesg");

struct nvt_bin_part {
	char name[16];
	u32 bin_addr;
	u32 sram_addr;
	u32 size;
	u32 crc;
};

struct nvt_violin_ts {
	struct spi_device *spi;
	struct input_dev *input_dev;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *lcd_id_gpio;
	struct mutex spi_lock;
	struct delayed_work init_work;

	u8 *xbuf;
	u8 *rbuf;
	u8 *fwbuf;
	u8 *data_buf;

	u16 frame_len;
	int irq;
	bool irq_enabled;

	/* Adaptive 2D capacitance baseline tracker */
	u32 frame_cnt;
	u32 bad_crc_cnt;
	u32 base_frames;
	u32 base_target_frames;
	int num_rows;
	int num_cols;
	bool base_ready;
	s32 base_acc[MAX_ROWS][MAX_COLS];
	s16 base[MAX_ROWS][MAX_COLS];
	s16 diff[MAX_ROWS][MAX_COLS];
	int detected_pol;

	/* 2-frame onset debounce & active contact memory */
	int prev_n_cand;
	int prev_cand_r[MAX_CONTACTS];
	int prev_cand_c[MAX_CONTACTS];
	int active_n;
	int active_r[MAX_CONTACTS];
	int active_c[MAX_CONTACTS];
};

static u16 nvt_xm_htc_cal_checksum(const u8 *data, size_t n_u16)
{
	u32 sum = 0;
	size_t i;

	for (i = 0; i < n_u16; i++)
		sum += (u16)data[i * 2] | ((u16)data[i * 2 + 1] << 8);

	return (u16)((~sum) + 1);
}

static inline u32 get_u32_le(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static int nvt_spi_rw(struct nvt_violin_ts *ts, u8 *buf, size_t len, bool is_read)
{
	struct spi_message m;
	struct spi_transfer t[2];
	size_t len_64x;

	memset(t, 0, sizeof(t));
	memset(ts->xbuf, 0, len + NVT_DUMMY_BYTES);
	memcpy(ts->xbuf, buf, len);

	spi_message_init(&m);
	if (is_read) {
		if (len > 256) {
			len_64x = ALIGN(len, 64);
			t[0].tx_buf = ts->xbuf;
			t[0].rx_buf = NULL;
			t[0].len = NVT_DUMMY_BYTES;
			spi_message_add_tail(&t[0], &m);

			t[1].tx_buf = NULL;
			t[1].rx_buf = ts->rbuf;
			t[1].len = len_64x;
			spi_message_add_tail(&t[1], &m);
		} else {
			t[0].tx_buf = ts->xbuf;
			t[0].rx_buf = ts->rbuf;
			t[0].len = len + NVT_DUMMY_BYTES;
			spi_message_add_tail(&t[0], &m);
		}
	} else {
		t[0].tx_buf = ts->xbuf;
		t[0].len = len;
		spi_message_add_tail(&t[0], &m);
	}

	return spi_sync(ts->spi, &m);
}

static int nvt_spi_read(struct nvt_violin_ts *ts, u8 *buf, size_t len)
{
	int ret = -EIO, retry;

	mutex_lock(&ts->spi_lock);
	buf[0] = NVT_SPI_READ_MASK(buf[0]);
	for (retry = 0; retry < 5; retry++) {
		ret = nvt_spi_rw(ts, buf, len, true);
		if (!ret)
			break;
	}
	if (!ret) {
		if (len > 256)
			memcpy(buf + 1, ts->rbuf + 1, len - 1);
		else
			memcpy(buf + 1, ts->rbuf + 2, len - 1);
	}
	mutex_unlock(&ts->spi_lock);
	return ret;
}

static int nvt_spi_write(struct nvt_violin_ts *ts, u8 *buf, size_t len)
{
	int ret = -EIO, retry;

	mutex_lock(&ts->spi_lock);
	buf[0] = NVT_SPI_WRITE_MASK(buf[0]);
	for (retry = 0; retry < 5; retry++) {
		ret = nvt_spi_rw(ts, buf, len, false);
		if (!ret)
			break;
	}
	mutex_unlock(&ts->spi_lock);
	return ret;
}

static int nvt_set_page(struct nvt_violin_ts *ts, u32 addr)
{
	u8 buf[3] = {
		0xFF,
		(addr >> 15) & 0xFF,
		(addr >> 7) & 0xFF,
	};
	return nvt_spi_write(ts, buf, 3);
}

static int nvt_write_addr(struct nvt_violin_ts *ts, u32 addr, u8 val)
{
	u8 buf[2];
	int ret;

	ret = nvt_set_page(ts, addr);
	if (ret)
		return ret;
	buf[0] = addr & 0x7F;
	buf[1] = val;
	return nvt_spi_write(ts, buf, 2);
}

static void nvt_bootloader_reset(struct nvt_violin_ts *ts)
{
	nvt_write_addr(ts, NT36536_SWRST_SIF_ADDR, 0x69);
	mdelay(5);
}

static int nvt_check_chip_id(struct nvt_violin_ts *ts)
{
	u8 buf[8];
	int retry;

	for (retry = 0; retry < 5; retry++) {
		nvt_bootloader_reset(ts);
		nvt_set_page(ts, NT36536_CHIP_VER_TRIM_ADDR);

		memset(buf, 0, sizeof(buf));
		buf[0] = NT36536_CHIP_VER_TRIM_ADDR & 0x7F;
		nvt_spi_write(ts, buf, 7);

		memset(buf, 0, sizeof(buf));
		buf[0] = NT36536_CHIP_VER_TRIM_ADDR & 0x7F;
		if (nvt_spi_read(ts, buf, 7))
			continue;

		dev_info(&ts->spi->dev, "chip trim id: %02X %02X %02X %02X %02X %02X\n",
			 buf[1], buf[2], buf[3], buf[4], buf[5], buf[6]);

		/* Match NT36536 / NT36532 (bytes [4..6] = 23 65 03 or 32 65 03) */
		if (buf[5] == 0x65 && buf[6] == 0x03 &&
		    (buf[4] == 0x23 || buf[4] == 0x32))
			return 0;

		msleep(10);
	}
	return -ENODEV;
}

static void nvt_set_bld_crc_bank(struct nvt_violin_ts *ts, u32 des_addr,
				 u32 sram_addr, u32 len_addr, u32 size,
				 u32 g_crc_addr, u32 crc)
{
	u8 buf[8];

	nvt_set_page(ts, des_addr);

	buf[0] = des_addr & 0x7F;
	buf[1] = sram_addr & 0xFF;
	buf[2] = (sram_addr >> 8) & 0xFF;
	buf[3] = (sram_addr >> 16) & 0xFF;
	nvt_spi_write(ts, buf, 4);

	buf[0] = len_addr & 0x7F;
	buf[1] = size & 0xFF;
	buf[2] = (size >> 8) & 0xFF;
	buf[3] = (size >> 16) & 0xFF;
	nvt_spi_write(ts, buf, 4);

	buf[0] = g_crc_addr & 0x7F;
	buf[1] = crc & 0xFF;
	buf[2] = (crc >> 8) & 0xFF;
	buf[3] = (crc >> 16) & 0xFF;
	buf[4] = (crc >> 24) & 0xFF;
	nvt_spi_write(ts, buf, 5);
}

static int nvt_write_sram(struct nvt_violin_ts *ts, const u8 *fwdata,
			  u32 sram_addr, u32 size, u32 bin_addr)
{
	while (size > 0) {
		u32 chunk = min_t(u32, size, NVT_TRANSFER_LEN);
		int ret;

		ret = nvt_set_page(ts, sram_addr);
		if (ret)
			return ret;

		ts->fwbuf[0] = sram_addr & 0x7F;
		memcpy(ts->fwbuf + 1, fwdata + bin_addr, chunk);
		ret = nvt_spi_write(ts, ts->fwbuf, chunk + 1);
		if (ret)
			return ret;

		sram_addr += chunk;
		bin_addr += chunk;
		size -= chunk;
	}
	return 0;
}

static int nvt_wait_tx_auto_copy(struct nvt_violin_ts *ts)
{
	u8 buf[2];
	int i;

	for (i = 0; i < 200; i++) {
		nvt_set_page(ts, NT36536_TX_AUTO_COPY_EN);
		buf[0] = NT36536_TX_AUTO_COPY_EN & 0x7F;
		buf[1] = 0xFF;
		if (!nvt_spi_read(ts, buf, 2) && buf[1] == 0x00)
			return 0;
		usleep_range(1000, 1500);
	}
	dev_err(&ts->spi->dev, "wait tx_auto_copy timeout (0x%02X)\n", buf[1]);
	return -ETIMEDOUT;
}

static int nvt_check_fw_reset_state(struct nvt_violin_ts *ts)
{
	u8 buf[6];
	int i;

	nvt_set_page(ts, NT36536_EVENT_BUF_ADDR | EVENT_MAP_RESET_COMPLETE);
	for (i = 0; i < 50; i++) {
		memset(buf, 0, sizeof(buf));
		buf[0] = EVENT_MAP_RESET_COMPLETE;
		if (!nvt_spi_read(ts, buf, 6) &&
		    buf[1] >= RESET_STATE_INIT && buf[1] <= RESET_STATE_MAX) {
			dev_info(&ts->spi->dev, "FW boot state OK: 0x%02X\n", buf[1]);
			return 0;
		}
		usleep_range(10000, 12000);
	}
	dev_err(&ts->spi->dev, "FW reset state timeout: %02X %02X %02X %02X %02X\n",
		buf[1], buf[2], buf[3], buf[4], buf[5]);
	return -ETIMEDOUT;
}

static int nvt_download_firmware(struct nvt_violin_ts *ts)
{
	const struct firmware *fw = NULL;
	struct nvt_bin_part *parts = NULL;
	u32 end, pos, info_sec_num = 0, ovly_sec_num = 0, total_parts = 0;
	u8 casc_2nd, ovly_info, find_hdr = 0;
	u32 list;
	size_t need_sz = 0;
	int ret, retry, sectors;

	ret = request_firmware(&fw, NVT_FW_NAME, &ts->spi->dev);
	if (ret) {
		dev_err(&ts->spi->dev, "request_firmware(%s) failed: %d\n", NVT_FW_NAME, ret);
		return ret;
	}

	sectors = fw->size / NVT_FLASH_SECTOR_SIZE;
	for (; sectors > 0; sectors--) {
		const u8 *tag = fw->data + sectors * NVT_FLASH_SECTOR_SIZE - 3;

		if (!memcmp(tag, "NVT", 3) || !memcmp(tag, "MOD", 3)) {
			need_sz = sectors * NVT_FLASH_SECTOR_SIZE;
			break;
		}
	}
	if (!need_sz || (u8)(fw->data[need_sz - 4096] + fw->data[need_sz - 4095]) != 0xFF) {
		dev_err(&ts->spi->dev, "invalid Novatek FW image (need_sz=%zu)\n", need_sz);
		ret = -EINVAL;
		goto out_release;
	}

	end = get_u32_le(fw->data);
	pos = 0x30;
	while (pos < end) {
		if (get_u32_le(fw->data + pos + 4) != 0 &&
		    get_u32_le(fw->data + pos + 8) == 0) {
			end = pos + 0x10;
			break;
		}
		pos += 0x10;
	}
	for (pos = 0x30; pos < end; pos += 0x10)
		info_sec_num++;

	casc_2nd = (fw->data[0x20] & 0x02) >> 1;
	if (casc_2nd) {
		info_sec_num++;
		end *= 2;
	}
	ovly_info = (fw->data[0x28] & 0x10) >> 4;
	ovly_sec_num = ovly_info ? (fw->data[0x28] & 0x0F) : 0;
	total_parts = 2 + ovly_sec_num + info_sec_num;

	parts = kcalloc(total_parts + 1, sizeof(*parts), GFP_KERNEL);
	if (!parts) {
		ret = -ENOMEM;
		goto out_release;
	}

	for (list = 0; list < total_parts; list++) {
		if (list < 2) {
			parts[list].bin_addr = get_u32_le(fw->data + list * 12);
			parts[list].sram_addr = get_u32_le(fw->data + 4 + list * 12);
			parts[list].size = get_u32_le(fw->data + 8 + list * 12);
			parts[list].crc = get_u32_le(fw->data + 0x18 + list * 4);
		} else if (list < 2 + info_sec_num) {
			if (!find_hdr)
				pos = 0x30 + 0x10 * (list - 2);
			else if (casc_2nd)
				pos = end - 0x10;
			parts[list].sram_addr = get_u32_le(fw->data + pos);
			parts[list].size = get_u32_le(fw->data + pos + 4);
			parts[list].bin_addr = get_u32_le(fw->data + pos + 8);
			parts[list].crc = get_u32_le(fw->data + pos + 12);
			if (parts[list].bin_addr < end && parts[list].size != 0)
				find_hdr = 1;
		} else {
			pos = parts[1].bin_addr + 0x10 * (list - 2 - info_sec_num);
			parts[list].sram_addr = get_u32_le(fw->data + pos);
			parts[list].size = get_u32_le(fw->data + pos + 4);
			parts[list].bin_addr = get_u32_le(fw->data + pos + 8);
			parts[list].crc = get_u32_le(fw->data + pos + 12);
		}
		if ((size_t)parts[list].bin_addr + parts[list].size > fw->size) {
			ret = -EINVAL;
			goto out_free;
		}
	}

	dev_info(&ts->spi->dev, "downloading FW %s (ver=0x%02X, parts=%u, casc_2nd=%u)...\n",
		 NVT_FW_NAME, fw->data[need_sz - 4096], total_parts, casc_2nd);

	for (retry = 0; retry < 3; retry++) {
		u8 buf[8];

		nvt_bootloader_reset(ts);

		/* Configure HW CRC banks for ILM & DLM */
		nvt_set_bld_crc_bank(ts, NT36536_ILM_DES_ADDR, parts[0].sram_addr,
				     NT36536_ILM_LENGTH_ADDR, parts[0].size,
				     NT36536_G_ILM_CHECKSUM_ADDR, parts[0].crc);
		nvt_set_bld_crc_bank(ts, NT36536_DLM_DES_ADDR, parts[1].sram_addr,
				     NT36536_DLM_LENGTH_ADDR, parts[1].size,
				     NT36536_G_DLM_CHECKSUM_ADDR, parts[1].crc);

		if (casc_2nd)
			nvt_write_addr(ts, NT36536_TX_AUTO_COPY_EN, 0x56);

		ret = 0;
		for (list = 0; list < total_parts; list++) {
			if (!parts[list].size)
				continue;
			ret = nvt_write_sram(ts, fw->data, parts[list].sram_addr,
					     parts[list].size + 1, parts[list].bin_addr);
			if (ret)
				break;
		}
		if (ret)
			continue;

		if (casc_2nd) {
			ret = nvt_wait_tx_auto_copy(ts);
			if (ret)
				continue;
		}

		/* Clear reset status & enable FW CRC check */
		nvt_set_page(ts, NT36536_EVENT_BUF_ADDR);
		memset(buf, 0, sizeof(buf));
		buf[0] = EVENT_MAP_RESET_COMPLETE & 0x7F;
		nvt_spi_write(ts, buf, 7);

		buf[0] = EVENT_MAP_HOST_CMD & 0x7F;
		buf[1] = 0xAE;
		buf[2] = 0x00;
		nvt_spi_write(ts, buf, 3);

		/* Set Boot Ready bit */
		nvt_write_addr(ts, NT36536_BOOT_RDY_ADDR, 1);
		mdelay(5);

		ret = nvt_check_fw_reset_state(ts);
		if (!ret)
			break;
	}

out_free:
	kfree(parts);
out_release:
	release_firmware(fw);
	return ret;
}

static int nvt_get_poll_info(struct nvt_violin_ts *ts)
{
	u8 buf[XM_HTC_POLL_INFO_LEN + 2];
	int ret;

	memset(buf, 0, sizeof(buf));
	nvt_set_page(ts, NT36536_XM_HTC_POLL_INFO_ADDR);
	buf[0] = NT36536_XM_HTC_POLL_INFO_ADDR & 0x7F;
	ret = nvt_spi_read(ts, buf, XM_HTC_POLL_INFO_LEN + 1);
	if (ret)
		return ret;

	ts->frame_len = (u16)buf[3] | ((u16)buf[4] << 8);
	if (!ts->frame_len || ts->frame_len > (NVT_DATA_BUF_LEN - 258))
		ts->frame_len = 5000;

	dev_info(&ts->spi->dev, "XM-HTC poll info OK: frame_len=%u\n", ts->frame_len);
	nvt_set_page(ts, NT36536_EVENT_BUF_ADDR);
	return 0;
}

/*
 * Adaptive-baseline 2D blob/centroid multitouch tracker for 40x60 mutual cap matrix
 */
static void nvt_release_all_contacts(struct nvt_violin_ts *ts)
{
	if (!ts->active_n)
		return;
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
	ts->active_n = 0;
}

static void nvt_process_cap_matrix(struct nvt_violin_ts *ts, const s16 *raw,
				   int rows, int cols, u8 frame_type)
{
	struct input_mt_pos pos[MAX_CONTACTS];
	int slots[MAX_CONTACTS];
	int cand_r[MAX_CONTACTS], cand_c[MAX_CONTACTS], cand_v[MAX_CONTACTS];
	int peak_r[MAX_CONTACTS], peak_c[MAX_CONTACTS], peak_v[MAX_CONTACTS];
	int n_cand = 0, n_peaks = 0;
	int r, c, i, j;
	s32 max_pos = 0, max_neg = 0;
	int max_pr = 0, max_pc = 0;
	int shifted_cells = 0;
	int pol;

	if (rows <= 0 || cols <= 0 || rows > MAX_ROWS || cols > MAX_COLS)
		return;

	if (ts->num_rows != rows || ts->num_cols != cols) {
		ts->num_rows = rows;
		ts->num_cols = cols;
		ts->frame_cnt = 0;
		ts->base_frames = 0;
		ts->base_target_frames = 8;
		ts->base_ready = false;
		ts->prev_n_cand = 0;
		nvt_release_all_contacts(ts);
		memset(ts->base_acc, 0, sizeof(ts->base_acc));
	}

	ts->frame_cnt++;

	/* Calibrate baseline (8 frames at boot, 4 frames on TDDI mode-switch recal) */
	if (!ts->base_ready) {
		u32 target = ts->base_target_frames ? ts->base_target_frames : 8;

		for (r = 0; r < rows; r++)
			for (c = 0; c < cols; c++)
				ts->base_acc[r][c] += raw[r * cols + c];
		ts->base_frames++;
		if (ts->base_frames >= target) {
			for (r = 0; r < rows; r++)
				for (c = 0; c < cols; c++)
					ts->base[r][c] = (s16)(ts->base_acc[r][c] / (s32)target);
			ts->base_ready = true;
			dev_info(&ts->spi->dev,
				 "baseline calibrated (%dx%d, frames=%u, center_raw=%d)\n",
				 rows, cols, target, ts->base[rows / 2][cols / 2]);
		}
		return;
	}

	for (r = 0; r < rows; r++) {
		for (c = 0; c < cols; c++) {
			s32 d = (s32)raw[r * cols + c] - (s32)ts->base[r][c];

			if (abs(d) >= thresh / 2)
				shifted_cells++;
			ts->diff[r][c] = (s16)clamp_t(s32, d, -32000, 32000);
			if (d > max_pos) {
				max_pos = d;
				max_pr = r;
				max_pc = c;
			}
			if (-d > max_neg)
				max_neg = -d;
		}
	}

	/*
	 * TDDI display refresh-rate switches (e.g. 144 <-> 120 <-> 60 Hz) or
	 * charger plug transients can shift the entire 40x60 baseline globally.
	 * If >25% of all cells jump simultaneously, lift contacts & recalibrate.
	 */
	if (shifted_cells > (rows * cols) / 4) {
		dev_info_ratelimited(&ts->spi->dev,
				     "global baseline shift (%d/%d cells), recalibrating\n",
				     shifted_cells, rows * cols);
		nvt_release_all_contacts(ts);
		ts->prev_n_cand = 0;
		ts->base_ready = false;
		ts->base_frames = 0;
		ts->base_target_frames = 4;
		memset(ts->base_acc, 0, sizeof(ts->base_acc));
		return;
	}

	if (polarity != 0) {
		pol = (polarity > 0) ? 1 : -1;
	} else {
		if (!ts->detected_pol) {
			if (max_pos >= thresh && max_pos >= max_neg)
				ts->detected_pol = 1;
			else if (max_neg >= thresh && max_neg > max_pos)
				ts->detected_pol = -1;
		}
		pol = ts->detected_pol ? ts->detected_pol : 1;
	}

	/* Slowly track baseline drift when screen is untouched */
	if (max_pos < thresh / 2 && max_neg < thresh / 2) {
		for (r = 0; r < rows; r++)
			for (c = 0; c < cols; c++)
				ts->base[r][c] += (raw[r * cols + c] - ts->base[r][c]) >> 4;
	}

	/* Find local 2D finger clusters above threshold (reject isolated 1-cell spikes) */
	for (r = 0; r < rows; r++) {
		for (c = 0; c < cols; c++) {
			int val = pol * ts->diff[r][c];
			int adj_cnt = 0;
			bool is_peak = true;

			if (val < thresh || val > 12000)
				continue;

			for (i = max(0, r - 1); i <= min(rows - 1, r + 1) && is_peak; i++) {
				for (j = max(0, c - 1); j <= min(cols - 1, c + 1); j++) {
					int nb = pol * ts->diff[i][j];

					if (nb > val || (nb == val && (i < r || (i == r && j < c)))) {
						is_peak = false;
						break;
					}
					if ((i != r || j != c) && nb >= thresh / 4)
						adj_cnt++;
				}
			}
			if (!is_peak || (adj_cnt < 1 && val < thresh * 3))
				continue;

			/* Merge peaks closer than 3 cells */
			for (i = 0; i < n_cand; i++) {
				if (abs(cand_r[i] - r) <= 3 && abs(cand_c[i] - c) <= 3) {
					if (val > cand_v[i]) {
						cand_r[i] = r;
						cand_c[i] = c;
						cand_v[i] = val;
					}
					is_peak = false;
					break;
				}
			}
			if (!is_peak)
				continue;

			if (n_cand < MAX_CONTACTS) {
				cand_r[n_cand] = r;
				cand_c[n_cand] = c;
				cand_v[n_cand] = val;
				n_cand++;
			}
		}
	}

	/* 2-frame onset debounce: new contact must persist across 2 consecutive frames */
	for (i = 0; i < n_cand; i++) {
		bool confirmed = false;

		for (j = 0; j < ts->active_n; j++) {
			if (abs(cand_r[i] - ts->active_r[j]) <= 5 &&
			    abs(cand_c[i] - ts->active_c[j]) <= 5) {
				confirmed = true;
				break;
			}
		}
		if (!confirmed) {
			for (j = 0; j < ts->prev_n_cand; j++) {
				if (abs(cand_r[i] - ts->prev_cand_r[j]) <= 4 &&
				    abs(cand_c[i] - ts->prev_cand_c[j]) <= 4) {
					confirmed = true;
					break;
				}
			}
		}
		if (confirmed && n_peaks < MAX_CONTACTS) {
			peak_r[n_peaks] = cand_r[i];
			peak_c[n_peaks] = cand_c[i];
			peak_v[n_peaks] = cand_v[i];
			n_peaks++;
		}
	}

	ts->prev_n_cand = n_cand;
	for (i = 0; i < n_cand; i++) {
		ts->prev_cand_r[i] = cand_r[i];
		ts->prev_cand_c[i] = cand_c[i];
	}
	ts->active_n = n_peaks;
	for (i = 0; i < n_peaks; i++) {
		ts->active_r[i] = peak_r[i];
		ts->active_c[i] = peak_c[i];
	}

	/* Compute 5x5 sub-pixel weighted centroids and map to 3200x2136 */
	for (i = 0; i < n_peaks; i++) {
		s64 sum_w = 0, sum_r = 0, sum_c = 0;
		int pr = peak_r[i], pc = peak_c[i];
		int floor_thd = thresh / 3;
		int x, y;

		for (r = max(0, pr - 2); r <= min(rows - 1, pr + 2); r++) {
			for (c = max(0, pc - 2); c <= min(cols - 1, pc + 2); c++) {
				int w = pol * ts->diff[r][c] - floor_thd;

				if (w > 0) {
					sum_w += w;
					sum_r += (s64)w * r;
					sum_c += (s64)w * c;
				}
			}
		}
		if (sum_w <= 0) {
			sum_w = 1;
			sum_r = pr;
			sum_c = pc;
		}

		if ((rows > cols) ^ !!(orient & 4)) {
			x = (int)div64_s64(sum_r * (DISP_MAX_X - 1), sum_w * max(1, rows - 1));
			y = (int)div64_s64(sum_c * (DISP_MAX_Y - 1), sum_w * max(1, cols - 1));
		} else {
			x = (int)div64_s64(sum_c * (DISP_MAX_X - 1), sum_w * max(1, cols - 1));
			y = (int)div64_s64(sum_r * (DISP_MAX_Y - 1), sum_w * max(1, rows - 1));
		}
		if (orient & 1)
			x = (DISP_MAX_X - 1) - x;
		if (orient & 2)
			y = (DISP_MAX_Y - 1) - y;

		pos[i].x = clamp(x, 0, DISP_MAX_X - 1);
		pos[i].y = clamp(y, 0, DISP_MAX_Y - 1);
	}

	if (debug_frames > 0) {
		debug_frames--;
		dev_info(&ts->spi->dev,
			 "frame#%u type=%u %dx%d max_pos=%d@(%d,%d) max_neg=%d pol=%d orient=%d contacts=%d bad_crc=%u\n",
			 ts->frame_cnt, frame_type, rows, cols, max_pos, max_pr, max_pc,
			 max_neg, pol, orient, n_peaks, ts->bad_crc_cnt);
	}

	input_mt_assign_slots(ts->input_dev, slots, pos, n_peaks, 0);
	for (i = 0; i < n_peaks; i++) {
		input_mt_slot(ts->input_dev, slots[i]);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, true);
		input_report_abs(ts->input_dev, ABS_MT_POSITION_X, pos[i].x);
		input_report_abs(ts->input_dev, ABS_MT_POSITION_Y, pos[i].y);
		input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR,
				 clamp(peak_v[i] / 8, 10, 255));
	}
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
}

static irqreturn_t nvt_irq_thread(int irq, void *dev_id)
{
	struct nvt_violin_ts *ts = dev_id;
	static bool rt_set;

	if (unlikely(!rt_set)) {
		sched_set_fifo(current);
		rt_set = true;
	}
	u8 *pkt;
	u8 proto_type, num_col, num_row, frame_type;
	u16 crc, crc_r;
	s32 crc_len, crc_r_len;
	size_t rx_len = 256 + ts->frame_len + 1;
	int ret;

	if (rx_len > NVT_DATA_BUF_LEN)
		rx_len = NVT_DATA_BUF_LEN;

	ts->data_buf[0] = 0x00;
	ret = nvt_spi_read(ts, ts->data_buf, rx_len);
	if (ret)
		return IRQ_HANDLED;

	pkt = ts->data_buf + 1 + 256;
	proto_type = pkt[0];
	crc = (u16)pkt[4] | ((u16)pkt[5] << 8);
	crc_len = (s32)get_u32_le(pkt + 8);
	crc_r = (u16)pkt[12] | ((u16)pkt[13] << 8);
	crc_r_len = (s32)get_u32_le(pkt + 16);

	if (((crc_len != XM_HTC_FINGER_CRC_LEN && crc_len != XM_HTC_STYLUS_CRC_LEN) ||
	     crc_r != (u16)(~crc) || crc_r_len != ~crc_len) && proto_type != 0xFF) {
		ts->bad_crc_cnt++;
		return IRQ_HANDLED;
	}

	if (verify_crc && proto_type != 0xFF && crc_len > 0 &&
	    20 + (size_t)crc_len * 4 <= ts->frame_len) {
		u16 crc_cal = nvt_xm_htc_cal_checksum(pkt + 20, (size_t)crc_len * 2);

		if (crc_cal != crc) {
			ts->bad_crc_cnt++;
			dev_dbg_ratelimited(&ts->spi->dev,
					    "SPI frame payload checksum mismatch (hdr=0x%04x calc=0x%04x bad=%u)\n",
					    crc, crc_cal, ts->bad_crc_cnt);
			return IRQ_HANDLED;
		}
	}

	num_col = pkt[48];
	num_row = pkt[49];
	frame_type = pkt[56];

	if (frame_type == 0 || frame_type == 3 || frame_type == 14) {
		size_t mat_bytes = (size_t)num_row * num_col * sizeof(s16);

		if (64 + mat_bytes <= ts->frame_len)
			nvt_process_cap_matrix(ts, (const s16 *)(pkt + 64),
					       num_row, num_col, frame_type);
	}

	return IRQ_HANDLED;
}

static void nvt_init_work_fn(struct work_struct *work)
{
	struct nvt_violin_ts *ts = container_of(work, struct nvt_violin_ts, init_work.work);
	int ret;

	ret = nvt_check_chip_id(ts);
	if (ret) {
		dev_err(&ts->spi->dev, "NT36536 chip ID check failed (%d)\n", ret);
		return;
	}

	ret = nvt_download_firmware(ts);
	if (ret) {
		dev_err(&ts->spi->dev, "NT36536 firmware download failed (%d)\n", ret);
		return;
	}

	ret = nvt_get_poll_info(ts);
	if (ret) {
		dev_err(&ts->spi->dev, "NT36536 poll info read failed (%d)\n", ret);
		return;
	}

	ret = devm_request_threaded_irq(&ts->spi->dev, ts->irq, NULL,
					nvt_irq_thread,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"nvt-nt36536-violin", ts);
	if (ret) {
		dev_err(&ts->spi->dev, "request_threaded_irq(%d) failed: %d\n",
			ts->irq, ret);
		return;
	}
	ts->irq_enabled = true;
	dev_info(&ts->spi->dev,
		 "Xiaomi Pad 7S Pro NT36536 multitouch ONLINE! (irq=%d, 3200x2136)\n",
		 ts->irq);
}

static int nvt_violin_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct nvt_violin_ts *ts;
	struct pinctrl *pinctrl;
	struct pinctrl_state *st;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	mutex_init(&ts->spi_lock);
	INIT_DELAYED_WORK(&ts->init_work, nvt_init_work_fn);

	ts->xbuf = devm_kzalloc(dev, NVT_TRANSFER_LEN + 64, GFP_KERNEL);
	ts->rbuf = devm_kzalloc(dev, NVT_TRANSFER_LEN + 64, GFP_KERNEL);
	ts->fwbuf = devm_kzalloc(dev, NVT_TRANSFER_LEN + 64, GFP_KERNEL);
	ts->data_buf = devm_kzalloc(dev, NVT_DATA_BUF_LEN + 64, GFP_KERNEL);
	if (!ts->xbuf || !ts->rbuf || !ts->fwbuf || !ts->data_buf)
		return -ENOMEM;

	pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(pinctrl)) {
		st = pinctrl_lookup_state(pinctrl, "pmx_default");
		if (!IS_ERR(st))
			pinctrl_select_state(pinctrl, st);
	} else if (PTR_ERR(pinctrl) == -EPROBE_DEFER) {
		return -EPROBE_DEFER;
	}

	ts->irq_gpio = devm_gpiod_get(dev, "novatek,irq", GPIOD_IN);
	if (IS_ERR(ts->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->irq_gpio), "failed to get novatek,irq-gpio\n");

	ts->irq = gpiod_to_irq(ts->irq_gpio);
	if (ts->irq < 0)
		return dev_err_probe(dev, ts->irq, "gpiod_to_irq failed\n");

	ts->lcd_id_gpio = devm_gpiod_get_optional(dev, "novatek,lcd_id", GPIOD_IN);
	if (!IS_ERR_OR_NULL(ts->lcd_id_gpio))
		dev_info(dev, "lcd_id_gpio=%d\n", gpiod_get_value_cansleep(ts->lcd_id_gpio));

	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0;
	if (!spi->max_speed_hz || spi->max_speed_hz > 19200000)
		spi->max_speed_hz = 19200000;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup failed\n");

	ts->input_dev = devm_input_allocate_device(dev);
	if (!ts->input_dev)
		return -ENOMEM;

	ts->input_dev->name = "Xiaomi Pad 7S Pro Touchscreen (NT36536)";
	ts->input_dev->id.bustype = BUS_SPI;
	ts->input_dev->dev.parent = dev;

	__set_bit(EV_SYN, ts->input_dev->evbit);
	__set_bit(EV_KEY, ts->input_dev->evbit);
	__set_bit(EV_ABS, ts->input_dev->evbit);
	__set_bit(BTN_TOUCH, ts->input_dev->keybit);
	__set_bit(INPUT_PROP_DIRECT, ts->input_dev->propbit);

	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_X, 0, DISP_MAX_X - 1, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_Y, 0, DISP_MAX_Y - 1, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	ret = input_mt_init_slots(ts->input_dev, MAX_CONTACTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED | INPUT_MT_TRACK);
	if (ret)
		return ret;

	ret = input_register_device(ts->input_dev);
	if (ret)
		return ret;

	spi_set_drvdata(spi, ts);
	/* Defer firmware download slightly so SPI/GPIO/display settle cleanly */
	schedule_delayed_work(&ts->init_work, msecs_to_jiffies(200));

	dev_info(dev, "NT36536 probed on SPI9 (speed=%u Hz, irq=%d)\n",
		 spi->max_speed_hz, ts->irq);
	return 0;
}

static void nvt_violin_remove(struct spi_device *spi)
{
	struct nvt_violin_ts *ts = spi_get_drvdata(spi);

	cancel_delayed_work_sync(&ts->init_work);
}

static const struct of_device_id nvt_violin_of_match[] = {
	{ .compatible = "NVT_xiaomi_touch_TC" },
	{ }
};
MODULE_DEVICE_TABLE(of, nvt_violin_of_match);

static struct spi_driver nvt_violin_driver = {
	.driver = {
		.name = "nvt-nt36536-violin",
		.of_match_table = nvt_violin_of_match,
	},
	.probe = nvt_violin_probe,
	.remove = nvt_violin_remove,
};
module_spi_driver(nvt_violin_driver);

MODULE_DESCRIPTION("Novatek NT36536 SPI Touchscreen Driver for Xiaomi Pad 7S Pro");
MODULE_LICENSE("GPL");
