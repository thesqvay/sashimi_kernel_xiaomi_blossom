/*
 * Copyright (C) 2010 - 2018 Novatek, Inc.
 * Copyright (C) 2021 XiaoMi, Inc.
 *
 * $Revision: 43560 $
 * $Date: 2019-04-19 11:34:19 +0800 (週五, 19 四月 2019) $
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <linux/math64.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/gpio.h>
#include <linux/proc_fs.h>
#include <linux/input/mt.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/pm_runtime.h>

#if defined(CONFIG_FB)
#include <linux/notifier.h>
#include <linux/fb.h>
#elif defined(CONFIG_HAS_EARLYSUSPEND)
#include <linux/earlysuspend.h>
#endif

#include "nt36xxx.h"

//#include <linux/spi/spi-geni-qcom.h>
#if NVT_TOUCH_ESD_PROTECT
#include <linux/jiffies.h>
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if defined(CONFIG_TOUCHSCREEN_COMMON)
#include "tpd.h"
#endif

#ifdef CHECK_TOUCH_VENDOR
extern char mtkfb_lcm_name[256];

//---Touch Vendor ID---
static uint8_t touch_vendor_id = 0;
#endif

#if NVT_TOUCH_ESD_PROTECT
static struct delayed_work nvt_esd_check_work;
static struct workqueue_struct *nvt_esd_check_wq;
static unsigned long irq_timer = 0;
uint8_t esd_check = false;
uint8_t esd_retry = 0;
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if NVT_TOUCH_EXT_PROC
extern int32_t nvt_extra_proc_init(void);
extern void nvt_extra_proc_deinit(void);
#endif

#ifdef CONFIG_TOUCHSCREEN_NT36XXX_HOSTDL_SPI_MP_CTRLRAM
extern int32_t nvt_mp_proc_init(void);
extern void nvt_mp_proc_deinit(void);
#endif

/*2019.12.06 longcheer taocheng add charger mode begin*/
/*function description*/
#if NVT_USB_PLUGIN
static void nvt_ts_usb_plugin_work_func(struct work_struct *work);
static DECLARE_DELAYED_WORK(nvt_usb_plugin_work, nvt_ts_usb_plugin_work_func);
static atomic_t active_fingers = ATOMIC_INIT(0);
static unsigned int touch_lift_grace_ms = 12;
static u8 nvt_slot_live[TOUCH_MAX_FINGER_NUM];
static u8 nvt_slot_miss[TOUCH_MAX_FINGER_NUM];
static struct delayed_work nvt_lift_confirm_work;
static void nvt_lift_confirm_work_func(struct work_struct *work);
extern touchscreen_usb_plugin_data_t g_touchscreen_usb_pulgin;
#endif
/*2019.12.06 longcheer taocheng add charger mode end*/

struct nvt_ts_data *ts;

extern atomic_t recovery_in_progress;
extern atomic_t nvt_fw_gen;
static atomic_t nvt_diff_probe_in_progress = ATOMIC_INIT(0);

static inline void nvt_spi_retry_delay(void)
{
	if (atomic_read(&recovery_in_progress) ||
	    atomic_read(&nvt_diff_probe_in_progress))
		usleep_range(200, 400);
	else
		msleep(20);
}

#if BOOT_UPDATE_FIRMWARE
static struct workqueue_struct *nvt_fwu_wq;
extern void Boot_Update_Firmware(struct work_struct *work);
#endif

#if defined(CONFIG_FB)
static void nvt_ts_resume_work(struct work_struct *work);
static int nvt_fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data);
#elif defined(CONFIG_HAS_EARLYSUSPEND)
static void nvt_ts_early_suspend(struct early_suspend *h);
static void nvt_ts_late_resume(struct early_suspend *h);
#endif

#if WAKEUP_GESTURE
static int lct_nvt_tp_gesture_callback(bool flag);
#endif

uint32_t ENG_RST_ADDR  = 0x7FFF80;
uint32_t SWRST_N8_ADDR = 0; //read from dtsi
uint32_t SPI_RD_FAST_ADDR = 0;	//read from dtsi

#if TOUCH_KEY_NUM > 0
const uint16_t touch_key_array[TOUCH_KEY_NUM] = {
	KEY_BACK,
	KEY_HOME,
	KEY_MENU
};
#endif

#if WAKEUP_GESTURE
const uint16_t gesture_key_array[] = {
	KEY_WAKEUP,  //GESTURE_WORD_C
	KEY_WAKEUP,  //GESTURE_WORD_W
	KEY_WAKEUP,  //GESTURE_WORD_V
	KEY_WAKEUP,  //GESTURE_DOUBLE_CLICK
	KEY_WAKEUP,  //GESTURE_WORD_Z
	KEY_WAKEUP,  //GESTURE_WORD_M
	KEY_WAKEUP,  //GESTURE_WORD_O
	KEY_WAKEUP,  //GESTURE_WORD_e
	KEY_WAKEUP,  //GESTURE_WORD_S
	KEY_WAKEUP,  //GESTURE_SLIDE_UP
	KEY_WAKEUP,  //GESTURE_SLIDE_DOWN
	KEY_WAKEUP,  //GESTURE_SLIDE_LEFT
	KEY_WAKEUP,  //GESTURE_SLIDE_RIGHT
};
#endif

#ifdef CONFIG_MTK_SPI
const struct mt_chip_conf spi_ctrdata = {
	.setuptime = 25,
	.holdtime = 25,
	.high_time = 5,	/* 10MHz (SPI_SPEED=100M / (high_time+low_time(10ns)))*/
	.low_time = 5,
	.cs_idletime = 2,
	.ulthgh_thrsh = 0,
	.cpol = 0,
	.cpha = 0,
	.rx_mlsb = 1,
	.tx_mlsb = 1,
	.tx_endian = 0,
	.rx_endian = 0,
	.com_mod = DMA_TRANSFER,
	.pause = 0,
	.finish_intr = 1,
	.deassert = 0,
	.ulthigh = 0,
	.tckdly = 0,
};
#endif

#ifdef CONFIG_SPI_MT65XX
const struct mtk_chip_config spi_ctrdata = {
	.cs_setuptime = 35,
};
#endif

uint8_t bTouchIsAwake = 0;

#if WAKEUP_GESTURE
#define WAKEUP_OFF 4
#define WAKEUP_ON 5
int nvt_gesture_switch(struct input_dev *dev, unsigned int type, unsigned int code, int value)
{
	NVT_LOG("Enter. type = %u, code = %u, value = %d\n", type, code, value);
	if (type == EV_SYN && code == SYN_CONFIG) {
		if (value == WAKEUP_OFF)
			lct_nvt_tp_gesture_callback(false);
		else if (value == WAKEUP_ON)
			lct_nvt_tp_gesture_callback(true);
	}
	NVT_LOG("Exit\n");
	return 0;
}
#endif
/*2019.12.6 longcheer taocheng add charger mode begin*/
/*function description*/
#if NVT_USB_PLUGIN
void nvt_ts_usb_event_callback(void)
{
	schedule_delayed_work(&nvt_usb_plugin_work, 0);
}

static int last_nvt_usb_state = -1;

static void nvt_ts_usb_plugin_work_func(struct work_struct *work)
{
	int32_t ret;
	int cur_state = !!g_touchscreen_usb_pulgin.usb_plugged_in;

	if (!bTouchIsAwake)
		return;
	if (cur_state == READ_ONCE(last_nvt_usb_state))
		return;

	msleep(35);
	mutex_lock(&ts->lock);
	cur_state = !!g_touchscreen_usb_pulgin.usb_plugged_in;
	if (!bTouchIsAwake || cur_state == READ_ONCE(last_nvt_usb_state)) {
		mutex_unlock(&ts->lock);
		return;
	}

	if (atomic_read(&active_fingers) > 0) {
		mutex_unlock(&ts->lock);
		schedule_delayed_work(&nvt_usb_plugin_work, msecs_to_jiffies(200));
		return;
	}

	if (READ_ONCE(debug_logs))
		NVT_LOG("usb_plugged_in = %d\n", cur_state);

	ret = nvt_write_addr(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HOST_CMD,
			     cur_state ? 0x53 : 0x51);
	if (ret < 0) {
		NVT_ERR("Write pwr plug switch command fail!\n");
		mutex_unlock(&ts->lock);
		schedule_delayed_work(&nvt_usb_plugin_work, msecs_to_jiffies(500));
		return;
	}
	WRITE_ONCE(last_nvt_usb_state, cur_state);
	mutex_unlock(&ts->lock);
}
#endif
/*2019.12.6 longcheer taocheng add charger mode end*/

/*******************************************************
Description:
	Novatek touchscreen irq enable/disable function.

return:
	n.a.
*******************************************************/
static DEFINE_MUTEX(nvt_irq_mutex);
static DEFINE_SPINLOCK(nvt_irq_lock);

static void __nvt_irq_enable(bool enable)
{
	unsigned long flags;
	bool do_op = false;

	spin_lock_irqsave(&nvt_irq_lock, flags);
	if (enable && !ts->irq_enabled) {
		ts->irq_enabled = true;
		do_op = true;
	} else if (!enable && ts->irq_enabled) {
		ts->irq_enabled = false;
		do_op = true;
	}
	spin_unlock_irqrestore(&nvt_irq_lock, flags);

	if (do_op) {
		if (enable)
			enable_irq(ts->client->irq);
		else
			disable_irq(ts->client->irq);
	}
}

/* Serialize shadow IRQ state with the actual IRQ depth transition. */
static void nvt_irq_enable(bool enable)
{
	mutex_lock(&nvt_irq_mutex);
	__nvt_irq_enable(enable);
	mutex_unlock(&nvt_irq_mutex);
}

/* Snapshot and disable atomically with respect to other IRQ state changes. */
static bool nvt_irq_disable_for_recovery(void)
{
	bool was_enabled;

	mutex_lock(&nvt_irq_mutex);
	was_enabled = READ_ONCE(ts->irq_enabled);
	if (was_enabled)
		__nvt_irq_enable(false);
	mutex_unlock(&nvt_irq_mutex);

	return was_enabled;
}

/* Avoid re-enabling IRQ after a concurrent suspend. */
static void nvt_irq_enable_if_awake(void)
{
	mutex_lock(&nvt_irq_mutex);
	if (READ_ONCE(bTouchIsAwake))
		__nvt_irq_enable(true);
	mutex_unlock(&nvt_irq_mutex);
}

/*******************************************************
Description:
	Novatek touchscreen spi read/write core function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static inline int32_t spi_read_write(struct spi_device *client, uint8_t *buf, size_t len , NVT_SPI_RW rw)
{
	struct spi_message m;
	struct spi_transfer t = {
		.len    = len,
	};

	memcpy(ts->xbuf, buf, len);

	switch (rw) {
		case NVTREAD:
			t.tx_buf = ts->xbuf;
			t.rx_buf = ts->rbuf;
			t.len    = (len + DUMMY_BYTES);
			break;

		case NVTWRITE:
			t.tx_buf = ts->xbuf;
			break;
	}

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	return spi_sync(client, &m);
}

/*******************************************************
Description:
	Novatek touchscreen spi read function.

return:
	Executive outcomes. 2---succeed. -5---I/O error
*******************************************************/
int32_t CTP_SPI_READ(struct spi_device *client, uint8_t *buf, uint16_t len)
{
	int32_t ret = -1;
	int32_t retries = 0;

	if (unlikely(!buf || len == 0 || len + DUMMY_BYTES > sizeof(ts->rbuf)))
		return -EINVAL;


	mutex_lock(&ts->xbuf_lock);

	buf[0] = SPI_READ_MASK(buf[0]);

	while (retries < 5) {
		ret = spi_read_write(client, buf, len, NVTREAD);
		if (ret == 0) break;
		retries++;
		nvt_spi_retry_delay();
		NVT_ERR("error, retry=%d\n", retries);
	}

	if (unlikely(retries == 5)) {
		NVT_ERR("read error, ret=%d\n", ret);
		ret = -EIO;
	} else {
		memcpy((buf+1), (ts->rbuf+2), (len-1));
	}

	mutex_unlock(&ts->xbuf_lock);

	return ret;
}

static int32_t nvt_ts_read_touch_packet(struct spi_device *client, uint8_t *buf, uint16_t len)
{
	unsigned int slots = clamp_t(unsigned int,
				     atomic_read(&active_fingers) + 1U, 2U,
				     (unsigned int)TOUCH_MAX_FINGER_NUM);
	uint16_t cmd_len;
	struct spi_message m;
	struct spi_transfer t;
	int retry;
	int32_t ret = -EIO;

	if (unlikely(!buf || len < 2 || len + DUMMY_BYTES > sizeof(ts->rbuf)))
		return -EINVAL;
	if (ts->max_button_num)
		slots = TOUCH_MAX_FINGER_NUM;
	cmd_len = (uint16_t)(1 + 6 * slots);
	if (cmd_len > len)
		cmd_len = len;

	mutex_lock(&ts->xbuf_lock);

	ts->xbuf[0] = SPI_READ_MASK(0x00);
	ts->xbuf[1] = 0x00;

	memset(&t, 0, sizeof(t));
	t.tx_buf = ts->xbuf;
	t.rx_buf = ts->rbuf;
	t.len = cmd_len + DUMMY_BYTES;

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);

	for (retry = 0; retry < 3; retry++) {
		ret = spi_sync(client, &m);
		if (ret == 0)
			break;
		if (retry == 0)
			usleep_range(200, 400);
		else if (retry == 1)
			usleep_range(1000, 1200);
	}

	if (ret == 0) {
		memcpy(buf + 1, ts->rbuf + 2, cmd_len - 1);
		if (cmd_len < len)
			memset(buf + cmd_len, 0, len - cmd_len);
	}
	mutex_unlock(&ts->xbuf_lock);

	if (ret < 0) {
		NVT_ERR("touch packet SPI read failed: %d\n", ret);
		return -EIO;
	}
	buf[0] = SPI_READ_MASK(0x00);
	return 0;
}

int32_t nvt_spi_read_xdata(uint8_t offset, uint8_t *dst, uint16_t payload_len)
{
	struct spi_message m;
	struct spi_transfer t = {
		.tx_buf = ts->xbuf,
		.rx_buf = ts->rbuf,
		.len = payload_len + 1 + DUMMY_BYTES,
	};
	int32_t ret = -1, retries = 0;

	if (unlikely(!dst || payload_len == 0 ||
		     (size_t)payload_len + 1 + DUMMY_BYTES > sizeof(ts->rbuf)))
		return -EINVAL;
	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	mutex_lock(&ts->xbuf_lock);
	ts->xbuf[0] = SPI_READ_MASK(offset);
	ts->xbuf[1] = 0;
	while (retries < 2) {
		ret = spi_sync(ts->client, &m);
		if (ret == 0) {
			memcpy(dst, ts->rbuf + 2, payload_len);
			break;
		}
		if (++retries < 2)
			usleep_range(200, 400);
	}
	mutex_unlock(&ts->xbuf_lock);
	return ret;
}


int32_t nvt_spi_read_xdata_page(uint32_t addr, uint8_t *dst, uint16_t payload_len)
{
	struct spi_message m;
	struct spi_transfer t[2];
	int32_t ret = -1, retries = 0;

	if (unlikely(!dst || payload_len == 0 ||
		     (size_t)payload_len + 1 + DUMMY_BYTES > sizeof(ts->rbuf)))
		return -EINVAL;

	memset(t, 0, sizeof(t));
	mutex_lock(&ts->xbuf_lock);
	ts->xbuf[0] = SPI_WRITE_MASK(0xFF);
	ts->xbuf[1] = (addr >> 15) & 0xFF;
	ts->xbuf[2] = (addr >> 7) & 0xFF;
	ts->xbuf[4] = SPI_READ_MASK((uint8_t)(addr & 0x7F));
	ts->xbuf[5] = 0;

	t[0].tx_buf = &ts->xbuf[0];
	t[0].len = 3;
	t[0].cs_change = 1;
	t[1].tx_buf = &ts->xbuf[4];
	t[1].rx_buf = &ts->rbuf[0];
	t[1].len = payload_len + 1 + DUMMY_BYTES;

	spi_message_init(&m);
	spi_message_add_tail(&t[0], &m);
	spi_message_add_tail(&t[1], &m);

	while (retries < 2) {
		ret = spi_sync(ts->client, &m);
		if (ret == 0) {
			memcpy(dst, ts->rbuf + 2, payload_len);
			break;
		}
		if (++retries < 2)
			usleep_range(200, 400);
	}
	mutex_unlock(&ts->xbuf_lock);
	return ret;
}

int32_t nvt_write_addr_pair(uint32_t addr1, uint8_t data1,
			    uint32_t addr2, uint8_t data2)
{
	struct spi_message m;
	struct spi_transfer t[4];
	int32_t ret = -1, retries = 0;

	memset(t, 0, sizeof(t));
	mutex_lock(&ts->xbuf_lock);
	ts->xbuf[0] = SPI_WRITE_MASK(0xFF);
	ts->xbuf[1] = (addr1 >> 15) & 0xFF;
	ts->xbuf[2] = (addr1 >> 7) & 0xFF;
	ts->xbuf[4] = SPI_WRITE_MASK(addr1 & 0x7F);
	ts->xbuf[5] = data1;
	ts->xbuf[8] = SPI_WRITE_MASK(0xFF);
	ts->xbuf[9] = (addr2 >> 15) & 0xFF;
	ts->xbuf[10] = (addr2 >> 7) & 0xFF;
	ts->xbuf[12] = SPI_WRITE_MASK(addr2 & 0x7F);
	ts->xbuf[13] = data2;

	t[0].tx_buf = &ts->xbuf[0];
	t[0].len = 3;
	t[0].cs_change = 1;
	t[1].tx_buf = &ts->xbuf[4];
	t[1].len = 2;
	t[1].cs_change = 1;
	t[2].tx_buf = &ts->xbuf[8];
	t[2].len = 3;
	t[2].cs_change = 1;
	t[3].tx_buf = &ts->xbuf[12];
	t[3].len = 2;

	spi_message_init(&m);
	spi_message_add_tail(&t[0], &m);
	spi_message_add_tail(&t[1], &m);
	spi_message_add_tail(&t[2], &m);
	spi_message_add_tail(&t[3], &m);

	while (retries < 5) {
		ret = spi_sync(ts->client, &m);
		if (ret == 0)
			break;
		retries++;
		nvt_spi_retry_delay();
	}
	mutex_unlock(&ts->xbuf_lock);
	if (ret)
		NVT_ERR("write pair 0x%06X/0x%06X failed, ret = %d\n",
			addr1, addr2, ret);
	return ret;
}

int32_t nvt_spi_write_sram_page(uint32_t sram_addr, const uint8_t *data, uint32_t len, u32 speed_hz)
{
	struct spi_message m;
	struct spi_transfer t[3];
	int32_t ret = -1, retries = 0;

	if (unlikely(!data || len == 0 || len + 1 > NVT_TRANSFER_LEN + 1))
		return -EINVAL;

	memset(t, 0, sizeof(t));
	mutex_lock(&ts->xbuf_lock);
	ts->xbuf[0] = SPI_WRITE_MASK(0xFF);
	ts->xbuf[1] = (sram_addr >> 15) & 0xFF;
	ts->xbuf[2] = (sram_addr >> 7) & 0xFF;
	ts->xbuf[4] = SPI_WRITE_MASK((uint8_t)(sram_addr & 0x7F));

	t[0].tx_buf = &ts->xbuf[0];
	t[0].len = 3;
	t[0].speed_hz = speed_hz;
	t[0].cs_change = 1;

	t[1].tx_buf = &ts->xbuf[4];
	t[1].len = 1;
	t[1].speed_hz = speed_hz;

	t[2].tx_buf = data;
	t[2].len = len;
	t[2].speed_hz = speed_hz;

	spi_message_init(&m);
	spi_message_add_tail(&t[0], &m);
	spi_message_add_tail(&t[1], &m);
	spi_message_add_tail(&t[2], &m);

	while (retries < 5) {
		ret = spi_sync(ts->client, &m);
		if (ret == 0)
			break;
		retries++;
		nvt_spi_retry_delay();
	}
	mutex_unlock(&ts->xbuf_lock);
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen spi write function.

return:
	Executive outcomes. 1---succeed. -5---I/O error
*******************************************************/
int32_t CTP_SPI_WRITE(struct spi_device *client, uint8_t *buf, uint32_t len)
{
	int32_t ret = -1;
	int32_t retries = 0;

	if (unlikely(!buf || len == 0 || len > NVT_TRANSFER_LEN + 1))
		return -EINVAL;

	mutex_lock(&ts->xbuf_lock);

	buf[0] = SPI_WRITE_MASK(buf[0]);

	while (retries < 5) {
		ret = spi_read_write(client, buf, len, NVTWRITE);
		if (ret == 0)	break;
		retries++;
		nvt_spi_retry_delay();
		NVT_ERR("error, retry=%d\n", retries);
	}

	if (unlikely(retries == 5)) {
		NVT_ERR("error, ret=%d\n", ret);
		ret = -EIO;
	}

	mutex_unlock(&ts->xbuf_lock);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen set index/page/addr address.

return:
	Executive outcomes. 0---succeed. -5---access fail.
*******************************************************/
int32_t nvt_set_page(uint32_t addr)
{
	uint8_t buf[4] = {0};

	buf[0] = 0xFF;	//set index/page/addr command
	buf[1] = (addr >> 15) & 0xFF;
	buf[2] = (addr >> 7) & 0xFF;

	return CTP_SPI_WRITE(ts->client, buf, 3);
}

/*******************************************************
Description:
	Novatek touchscreen write data to specify address.

return:
	Executive outcomes. 0---succeed. -5---access fail.
*******************************************************/
int32_t nvt_write_addr(uint32_t addr, uint8_t data)
{
	struct spi_message m;
	struct spi_transfer t[2];
	int32_t ret = -1, retries = 0;

	memset(t, 0, sizeof(t));
	mutex_lock(&ts->xbuf_lock);
	ts->xbuf[0] = SPI_WRITE_MASK(0xFF);
	ts->xbuf[1] = (addr >> 15) & 0xFF;
	ts->xbuf[2] = (addr >> 7) & 0xFF;
	ts->xbuf[4] = SPI_WRITE_MASK(addr & 0x7F);
	ts->xbuf[5] = data;

	t[0].tx_buf = &ts->xbuf[0];
	t[0].len = 3;
	t[0].cs_change = 1;
	t[1].tx_buf = &ts->xbuf[4];
	t[1].len = 2;

	spi_message_init(&m);
	spi_message_add_tail(&t[0], &m);
	spi_message_add_tail(&t[1], &m);

	while (retries < 5) {
		ret = spi_sync(ts->client, &m);
		if (ret == 0)
			break;
		retries++;
		nvt_spi_retry_delay();
	}
	mutex_unlock(&ts->xbuf_lock);
	if (ret)
		NVT_ERR("write data to 0x%06X failed, ret = %d\n", addr, ret);
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen enable hw bld crc function.

return:
	0 on success; negative errno on SPI failure.
*******************************************************/
int32_t nvt_bld_crc_enable(void)
{
	uint8_t val = 0xFF;
	int32_t ret = nvt_spi_read_xdata_page(ts->mmap->BLD_CRC_EN_ADDR, &val, 1);

	if (ret < 0)
		return ret;
	return nvt_write_addr(ts->mmap->BLD_CRC_EN_ADDR, val | 0x80);
}

int32_t nvt_fw_crc_enable(void)
{
	return nvt_write_addr_pair(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_RESET_COMPLETE, 0x00,
				   ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HOST_CMD, 0xAE);
}

/*******************************************************
Description:
	Novatek touchscreen set boot ready function.

return:
	0 on success; negative errno on SPI failure.
*******************************************************/
int32_t nvt_boot_ready(void)
{
	int32_t ret;

	ret = nvt_write_addr(ts->mmap->BOOT_RDY_ADDR, 1);
	if (ret < 0)
		return ret;

	udelay(120);

	if (!ts->hw_crc) {
		ret = nvt_write_addr_pair(ts->mmap->BOOT_RDY_ADDR, 0,
					  ts->mmap->POR_CD_ADDR, 0xA0);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen eng reset cmd
    function.

return:
	n.a.
*******************************************************/
void nvt_eng_reset(void)
{
	//---eng reset cmds to ENG_RST_ADDR---
	nvt_write_addr(ENG_RST_ADDR, 0x5A);

	mdelay(1);	//wait tMCU_Idle2TP_REX_Hi after TP_RST
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU
    function.

return:
	n.a.
*******************************************************/
void nvt_sw_reset(void)
{
	//---software reset cmds to SWRST_N8_ADDR---
	nvt_write_addr(SWRST_N8_ADDR, 0x55);

	msleep(10);
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU then into idle mode
    function.

return:
	n.a.
*******************************************************/
void nvt_sw_reset_idle(void)
{
	//---MCU idle cmds to SWRST_N8_ADDR---
	nvt_write_addr(SWRST_N8_ADDR, 0xAA);

	usleep_range(15000, 16000);
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU (boot) function.

return:
	n.a.
*******************************************************/
int32_t nvt_bootloader_reset(void)
{
	int32_t ret;

	ret = nvt_write_addr(SWRST_N8_ADDR, 0x69);
	if (ret < 0)
		return ret;

	usleep_range(150, 200);

	if (SPI_RD_FAST_ADDR) {
		ret = nvt_write_addr(SPI_RD_FAST_ADDR, 0x00);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen clear FW status function.

return:
	Executive outcomes. 0---succeed. -1---fail.
*******************************************************/
int32_t nvt_clear_fw_status(void)
{
	uint8_t buf[8] = {0};
	int32_t i = 0, ret = 0;
	const int32_t retry = 100;

	ret = nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE);
	if (ret < 0)
		return ret;

	for (i = 0; i < retry; i++) {
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		ret = CTP_SPI_WRITE(ts->client, buf, 2);
		if (ret < 0)
			return ret;

		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0xFF;
		ret = CTP_SPI_READ(ts->client, buf, 2);
		if (ret < 0)
			return ret;

		if (buf[1] == 0x00)
			break;

		usleep_range(1000, 1200);
	}

	if (i >= retry) {
		NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
		return -1;
	}
	return 0;
}

static int32_t __nvt_check_fw_status_poll(int32_t retry,
					  unsigned int first_min,
					  unsigned int first_max,
					  unsigned int poll_min,
					  unsigned int poll_max)
{
	uint8_t buf[8] = {0};
	int32_t i = 0, ret = 0;

	for (i = 0; i < retry; i++) {
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		ret = CTP_SPI_READ(ts->client, buf, 2);
		if (ret < 0)
			return ret;

		if ((buf[1] & 0xF0) == 0xA0)
			return (buf[1] & 0x01);

		if (i == 0)
			usleep_range(first_min, first_max);
		else
			usleep_range(poll_min, poll_max);
	}

	NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
	return -ETIMEDOUT;
}

/* Keep the legacy timeout for general callers; DIFF probes must not stall IRQ. */
int32_t nvt_check_fw_status_nopage(void)
{
	return __nvt_check_fw_status_poll(500, 5800, 6200, 300, 350);
}


static unsigned int adc_first_wait_us = 2500;
static unsigned int adc_poll_wait_us = 450;

static u32 nvt_last_poll_step_us;

static int32_t nvt_check_fw_status_nopage_fast(void)
{
	uint8_t buf[8] = {0};
	int32_t i, ret;
	unsigned int first_us = clamp_t(unsigned int, READ_ONCE(adc_first_wait_us), 50U, 15000U);
	unsigned int fine_us = clamp_t(unsigned int, READ_ONCE(adc_poll_wait_us), 50U, 5000U);
	u64 t0 = ktime_get_ns();

	for (i = 0; i < 160; i++) {
		u64 el = div64_u64(ktime_get_ns() - t0, 1000ULL);

		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		ret = CTP_SPI_READ(ts->client, buf, 2);
		if (ret < 0)
			return ret;
		if ((buf[1] & 0xF0) == 0xA0)
			return (buf[1] & 0x01);

		if (i == 0) {
			WRITE_ONCE(nvt_last_poll_step_us, first_us);
			usleep_range(first_us, first_us + 100U);
		} else if (el <= 4400ULL) {
			WRITE_ONCE(nvt_last_poll_step_us, fine_us);
			usleep_range(fine_us, fine_us + 50U);
		} else if (el <= 12000ULL) {
			WRITE_ONCE(nvt_last_poll_step_us, 200U);
			usleep_range(200U, 250U);
		} else {
			WRITE_ONCE(nvt_last_poll_step_us, 400U);
			usleep_range(400U, 460U);
		}
	}
	NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
	return -ETIMEDOUT;
}

int32_t nvt_check_fw_status(void)
{
	int32_t ret = nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE);

	if (ret < 0)
		return ret;
	{
		int32_t st = nvt_check_fw_status_nopage();
		return (st < 0) ? st : 0;
	}
}

int32_t nvt_check_fw_reset_state(RST_COMPLETE_STATE check_reset_state)
{
	uint8_t buf[8] = {0};
	int32_t ret = 0;
	int32_t retry = 0;
	int32_t retry_max = (check_reset_state == RESET_STATE_INIT) ? 200 : 1000;

	while (1) {
		if (retry == 0) {
			ret = nvt_spi_read_xdata_page(
				ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_RESET_COMPLETE,
				buf + 1, 5);
		} else {
			buf[0] = EVENT_MAP_RESET_COMPLETE;
			buf[1] = 0x00;
			ret = CTP_SPI_READ(ts->client, buf, 6);
		}
		if (ret < 0) {
			NVT_ERR("read reset state failed, ret=%d\n", ret);
			return ret;
		}

		if ((buf[1] >= check_reset_state) && (buf[1] <= RESET_STATE_MAX)) {
			ret = 0;
			break;
		}

		retry++;
		if (unlikely(retry > retry_max)) {
			NVT_ERR("error, retry=%d, buf[1]=0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X\n",
				retry, buf[1], buf[2], buf[3], buf[4], buf[5]);
			ret = -1;
			break;
		}

		usleep_range(100, 130);
	}

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen get novatek project id information
	function.

return:
	Executive outcomes. 0---success. -1---fail.
*******************************************************/
int32_t nvt_read_pid(void)
{
	uint8_t pid[2] = {0};
	int32_t ret;

	ret = nvt_spi_read_xdata_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_PROJECTID,
				      pid, 2);
	if (ret < 0) {
		NVT_ERR("read project id failed, ret=%d\n", ret);
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
		return ret;
	}

	ts->nvt_pid = ((uint16_t)pid[1] << 8) | pid[0];

	ret = nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
	if (ret < 0) {
		NVT_ERR("restore event-buffer page failed, ret=%d\n", ret);
		return ret;
	}

	NVT_LOG("PID=%04X\n", ts->nvt_pid);
	return 0;
}

int32_t nvt_get_fw_info(void)
{
	uint8_t buf[64] = {0};
	uint8_t tp_info_buf[64] = {0};
	uint32_t retry_count = 0;
	int32_t ret = 0;

info_retry:
	ret = nvt_spi_read_xdata_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_FWINFO,
				      buf + 1, 16);
	if (ret < 0) {
		NVT_ERR("read firmware info failed, ret=%d\n", ret);
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
		return ret;
	}
	ts->fw_ver = buf[1];
	ts->x_num = buf[3];
	ts->y_num = buf[4];
	ts->abs_x_max = (uint16_t)((buf[5] << 8) | buf[6]);
	ts->abs_y_max = (uint16_t)((buf[7] << 8) | buf[8]);
	ts->max_button_num = buf[11];

	if ((buf[1] + buf[2]) != 0xFF) {
		NVT_ERR("FW info is broken! fw_ver=0x%02X, ~fw_ver=0x%02X\n", buf[1], buf[2]);
		ts->fw_ver = 0;
		ts->x_num = 18;
		ts->y_num = 32;
		ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
		ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;
		ts->max_button_num = TOUCH_KEY_NUM;

		if (retry_count < 3) {
			retry_count++;
			NVT_ERR("retry_count=%d\n", retry_count);
			goto info_retry;
		} else {
			NVT_ERR("Set default fw_ver=%d, x_num=%d, y_num=%d, "
					"abs_x_max=%d, abs_y_max=%d, max_button_num=%d!\n",
					ts->fw_ver, ts->x_num, ts->y_num,
					ts->abs_x_max, ts->abs_y_max, ts->max_button_num);
			ret = -1;
		}
	} else {
		ret = 0;
	}

#ifdef CHECK_TOUCH_VENDOR
	switch (ts->touch_vendor_id) {
	case TP_VENDOR_DJN:
		snprintf(tp_info_buf, sizeof(tp_info_buf), "[Vendor]dijing,[FW]0x%02x,[IC]nt36525b\n", ts->fw_ver);
		update_lct_tp_info(tp_info_buf, NULL);
		break;
	case TP_VENDOR_HLT:
		snprintf(tp_info_buf, sizeof(tp_info_buf), "[Vendor]helitai,[FW]0x%02x,[IC]nt36525b\n", ts->fw_ver);
		update_lct_tp_info(tp_info_buf, NULL);
		break;
	case TP_VENDOR_EBBG:
		snprintf(tp_info_buf, sizeof(tp_info_buf), "[Vendor]shenchao,[FW]0x%02x,[IC]nt36525b\n", ts->fw_ver);
		update_lct_tp_info(tp_info_buf, NULL);
		break;
	case TP_VENDOR_XNL:
		snprintf(tp_info_buf, sizeof(tp_info_buf), "[Vendor]XINLI,[FW]0x%02x,[IC]nt36525b\n", ts->fw_ver);
		update_lct_tp_info(tp_info_buf, NULL);
		break;
	}
#else
	snprintf(tp_info_buf, sizeof(tp_info_buf), "[Vendor]unknow,[FW]0x%02x,[IC]nt36525b\n", ts->fw_ver);
	update_lct_tp_info(tp_info_buf, NULL);
#endif

	{
		int32_t pid_ret = nvt_read_pid();
		if (pid_ret < 0)
			return pid_ret;
	}
	return ret;
}

#if NVT_TOUCH_PROC
static struct proc_dir_entry *NVT_proc_entry;
#define DEVICE_NAME	"NVTSPI"

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI read function.

return:
	Executive outcomes. 2---succeed. -5,-14---failed.
*******************************************************/
static ssize_t nvt_flash_read(struct file *file, char __user *buff, size_t count, loff_t *offp)
{
	uint8_t *str = NULL;
	int32_t ret = 0;
	int32_t retries = 0;
	int8_t spi_wr = 0;
	uint8_t *buf;
	bool locked = false;

	if ((count > NVT_TRANSFER_LEN + 3) || (count < 3)) {
		NVT_ERR("invalid transfer len!\n");
		return -EFAULT;
	}

	/* allocate buffer for spi transfer */
	str = (uint8_t *)kzalloc((count), GFP_KERNEL);
	if(str == NULL) {
		NVT_ERR("kzalloc for buf failed!\n");
		ret = -ENOMEM;
		goto kzalloc_failed;
	}

	buf = (uint8_t *)kzalloc((count), GFP_KERNEL | GFP_DMA);
	if(buf == NULL) {
		NVT_ERR("kzalloc for buf failed!\n");
		ret = -ENOMEM;
		kfree(str);
		str = NULL;
		goto kzalloc_failed;
	}

	if (copy_from_user(str, buff, count)) {
		NVT_ERR("copy from user error\n");
		ret = -EFAULT;
		goto out;
	}

#if NVT_TOUCH_ESD_PROTECT
	/*
	 * stop esd check work to avoid case that 0x77 report righ after here to enable esd check again
	 * finally lead to trigger esd recovery bootloader reset
	 */
	cancel_delayed_work_sync(&nvt_esd_check_work);
	nvt_esd_check_enable(false);
#endif /* #if NVT_TOUCH_ESD_PROTECT */

	spi_wr = str[0] >> 7;
	{
		uint16_t xfer_len = ((str[0] & 0x7F) << 8) | str[1];
		if (xfer_len == 0 || (size_t)xfer_len + 2 > count) {
			ret = -EINVAL;
			goto out;
		}
		memcpy(buf, str + 2, xfer_len);
	}

	mutex_lock(&ts->lock);
	locked = true;
	if (spi_wr == NVTWRITE) {	//SPI write
		while (retries < 20) {
			ret = CTP_SPI_WRITE(ts->client, buf, ((str[0] & 0x7F) << 8) | str[1]);
			if (!ret)
				break;
			else
				NVT_ERR("error, retries=%d, ret=%d\n", retries, ret);

			retries++;
		}

		if (unlikely(retries == 20)) {
			NVT_ERR("error, ret = %d\n", ret);
			ret = -EIO;
			goto out;
		}
	} else if (spi_wr == NVTREAD) {	//SPI read
		if ((size_t)(((str[0] & 0x7F) << 8) | str[1]) + DUMMY_BYTES > sizeof(ts->rbuf)) {
			ret = -EINVAL;
			goto out;
		}
		while (retries < 20) {
			ret = CTP_SPI_READ(ts->client, buf, ((str[0] & 0x7F) << 8) | str[1]);
			if (!ret)
				break;
			else
				NVT_ERR("error, retries=%d, ret=%d\n", retries, ret);

			retries++;
		}

	mutex_unlock(&ts->lock);
	locked = false;
	if (retries < 20) {
		memcpy(str+2, buf, ((str[0] & 0x7F) << 8) | str[1]);
	}
		// copy buff to user if spi transfer
		if (retries < 20) {
			if (copy_to_user(buff, str, count)) {
				ret = -EFAULT;
				goto out;
			}
		}

		if (unlikely(retries == 20)) {
			NVT_ERR("error, ret = %d\n", ret);
			ret = -EIO;
			goto out;
		}
	} else {
		NVT_ERR("Call error, str[0]=%d\n", str[0]);
		ret = -EFAULT;
		goto out;
	}

out:
	if (locked)
		mutex_unlock(&ts->lock);
	kfree(str);
    kfree(buf);
kzalloc_failed:
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI open function.

return:
	Executive outcomes. 0---succeed. -12---failed.
*******************************************************/
static int32_t nvt_flash_open(struct inode *inode, struct file *file)
{
	struct nvt_flash_data *dev;

	dev = kzalloc(sizeof(struct nvt_flash_data), GFP_KERNEL);
	if (dev == NULL) {
		NVT_ERR("Failed to allocate memory for nvt flash data\n");
		return -ENOMEM;
	}

	rwlock_init(&dev->lock);
	file->private_data = dev;

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI close function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_flash_close(struct inode *inode, struct file *file)
{
	struct nvt_flash_data *dev = file->private_data;

	kfree(dev);

	return 0;
}

static const struct file_operations nvt_flash_fops = {
	.owner = THIS_MODULE,
	.open = nvt_flash_open,
	.release = nvt_flash_close,
	.read = nvt_flash_read,
};

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI initial function.

return:
	Executive outcomes. 0---succeed. -12---failed.
*******************************************************/
static int32_t nvt_flash_proc_init(void)
{
	NVT_proc_entry = proc_create(DEVICE_NAME, 0600, NULL,&nvt_flash_fops);
	if (NVT_proc_entry == NULL) {
		NVT_ERR("Failed!\n");
		return -ENOMEM;
	} else {
		NVT_LOG("Succeeded!\n");
	}

	NVT_LOG("============================================================\n");
	NVT_LOG("Create /proc/%s\n", DEVICE_NAME);
	NVT_LOG("============================================================\n");

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI deinitial function.

return:
	n.a.
*******************************************************/
static void nvt_flash_proc_deinit(void)
{
	if (NVT_proc_entry != NULL) {
		remove_proc_entry(DEVICE_NAME, NULL);
		NVT_proc_entry = NULL;
		NVT_LOG("Removed /proc/%s\n", DEVICE_NAME);
	}
}
#endif

#if WAKEUP_GESTURE
#define GESTURE_WORD_C          12
#define GESTURE_WORD_W          13
#define GESTURE_WORD_V          14
#define GESTURE_DOUBLE_CLICK    15
#define GESTURE_WORD_Z          16
#define GESTURE_WORD_M          17
#define GESTURE_WORD_O          18
#define GESTURE_WORD_e          19
#define GESTURE_WORD_S          20
#define GESTURE_SLIDE_UP        21
#define GESTURE_SLIDE_DOWN      22
#define GESTURE_SLIDE_LEFT      23
#define GESTURE_SLIDE_RIGHT     24
/* customized gesture id */
#define DATA_PROTOCOL           30

/* function page definition */
#define FUNCPAGE_GESTURE         1

/*******************************************************
Description:
	Novatek touchscreen wake up gesture key report function.

return:
	n.a.
*******************************************************/
void nvt_ts_wakeup_gesture_report(uint8_t gesture_id, uint8_t *data)
{
	uint32_t keycode = 0;
	uint8_t func_type = data[2];
	uint8_t func_id = data[3];

	/* support fw specifal data protocol */
	if ((gesture_id == DATA_PROTOCOL) && (func_type == FUNCPAGE_GESTURE)) {
		gesture_id = func_id;
	} else if (gesture_id > DATA_PROTOCOL) {
		NVT_ERR("gesture_id %d is invalid, func_type=%d, func_id=%d\n", gesture_id, func_type, func_id);
		return;
	}

	switch (gesture_id) {
		case GESTURE_WORD_C:
			NVT_LOG("Gesture : Word-C.\n");
			keycode = gesture_key_array[0];
			break;
		case GESTURE_WORD_W:
			NVT_LOG("Gesture : Word-W.\n");
			keycode = gesture_key_array[1];
			break;
		case GESTURE_WORD_V:
			NVT_LOG("Gesture : Word-V.\n");
			keycode = gesture_key_array[2];
			break;
		case GESTURE_DOUBLE_CLICK:
			NVT_LOG("Gesture : Double Click.\n");
			keycode = gesture_key_array[3];
			break;
		case GESTURE_WORD_Z:
			NVT_LOG("Gesture : Word-Z.\n");
			keycode = gesture_key_array[4];
			break;
		case GESTURE_WORD_M:
			NVT_LOG("Gesture : Word-M.\n");
			keycode = gesture_key_array[5];
			break;
		case GESTURE_WORD_O:
			NVT_LOG("Gesture : Word-O.\n");
			keycode = gesture_key_array[6];
			break;
		case GESTURE_WORD_e:
			NVT_LOG("Gesture : Word-e.\n");
			keycode = gesture_key_array[7];
			break;
		case GESTURE_WORD_S:
			NVT_LOG("Gesture : Word-S.\n");
			keycode = gesture_key_array[8];
			break;
		case GESTURE_SLIDE_UP:
			NVT_LOG("Gesture : Slide UP.\n");
			keycode = gesture_key_array[9];
			break;
		case GESTURE_SLIDE_DOWN:
			NVT_LOG("Gesture : Slide DOWN.\n");
			keycode = gesture_key_array[10];
			break;
		case GESTURE_SLIDE_LEFT:
			NVT_LOG("Gesture : Slide LEFT.\n");
			keycode = gesture_key_array[11];
			break;
		case GESTURE_SLIDE_RIGHT:
			NVT_LOG("Gesture : Slide RIGHT.\n");
			keycode = gesture_key_array[12];
			break;
		default:
			break;
	}

	if (keycode > 0) {
		input_report_key(ts->input_dev, keycode, 1);
		input_sync(ts->input_dev);
		input_report_key(ts->input_dev, keycode, 0);
		input_sync(ts->input_dev);
	}
}
#endif

/*******************************************************
Description:
	Novatek touchscreen parse device tree function.

return:
	n.a.
*******************************************************/
#ifdef CONFIG_OF
static int32_t nvt_parse_dt(struct device *dev)
{
	struct device_node *np = dev->of_node;
	int32_t ret = 0;

#if NVT_TOUCH_SUPPORT_HW_RST
	ts->reset_gpio = of_get_named_gpio_flags(np, "novatek,reset-gpio", 0, &ts->reset_flags);
	NVT_LOG("novatek,reset-gpio=%d\n", ts->reset_gpio);
	if (!gpio_is_valid(ts->reset_gpio)) {
		NVT_ERR("invalid novatek,reset-gpio=%d\n", ts->reset_gpio);
		return -EINVAL;
	}
#endif
	ts->irq_gpio = of_get_named_gpio_flags(np, "novatek,irq-gpio", 0, &ts->irq_flags);
	NVT_LOG("novatek,irq-gpio=%d\n", ts->irq_gpio);

	ret = of_property_read_u32(np, "novatek,swrst-n8-addr", &SWRST_N8_ADDR);
	if (ret) {
		NVT_ERR("error reading novatek,swrst-n8-addr. ret=%d\n", ret);
		return ret;
	} else {
		NVT_LOG("SWRST_N8_ADDR=0x%06X\n", SWRST_N8_ADDR);
	}

	ret = of_property_read_u32(np, "novatek,spi-rd-fast-addr", &SPI_RD_FAST_ADDR);
	if (ret) {
		NVT_LOG("not support novatek,spi-rd-fast-addr\n");
		SPI_RD_FAST_ADDR = 0;
		ret = 0;
	} else {
		NVT_LOG("SPI_RD_FAST_ADDR=0x%06X\n", SPI_RD_FAST_ADDR);
	}

	return ret;
}
#else
static int32_t nvt_parse_dt(struct device *dev)
{
#if NVT_TOUCH_SUPPORT_HW_RST
	ts->reset_gpio = NVTTOUCH_RST_PIN;
#endif
	ts->irq_gpio = NVTTOUCH_INT_PIN;
	return 0;
}
#endif

/*******************************************************
Description:
	Novatek touchscreen config and request gpio

return:
	Executive outcomes. 0---succeed. not 0---failed.
*******************************************************/
static int nvt_gpio_config(struct nvt_ts_data *ts)
{
	int32_t ret = 0;

#if NVT_TOUCH_SUPPORT_HW_RST
	/* Request the reset line and hold it low until the reset sequence. */
	if (!gpio_is_valid(ts->reset_gpio)) {
		NVT_ERR("invalid reset GPIO: %d\n", ts->reset_gpio);
		return -EINVAL;
	}
	ret = gpio_request_one(ts->reset_gpio, GPIOF_OUT_INIT_LOW, "NVT-tp-rst");
	if (ret) {
		NVT_ERR("Failed to request NVT-tp-rst GPIO (%d)\n", ret);
		return ret;
	}
#endif

	/* request INT-pin (Input) */
	if (gpio_is_valid(ts->irq_gpio)) {
		ret = gpio_request_one(ts->irq_gpio, GPIOF_IN, "NVT-int");
		if (ret) {
			NVT_ERR("Failed to request NVT-int GPIO\n");
			goto err_request_irq_gpio;
		}
	}

	return ret;

err_request_irq_gpio:
#if NVT_TOUCH_SUPPORT_HW_RST
	gpio_free(ts->reset_gpio);
#endif
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen deconfig gpio

return:
	n.a.
*******************************************************/
static void nvt_gpio_deconfig(struct nvt_ts_data *ts)
{
	if (gpio_is_valid(ts->irq_gpio))
		gpio_free(ts->irq_gpio);
#if NVT_TOUCH_SUPPORT_HW_RST
	if (gpio_is_valid(ts->reset_gpio))
		gpio_free(ts->reset_gpio);
#endif
}

#if NVT_TOUCH_WDT_RECOVERY
static struct delayed_work nvt_wdt_recovery_work;
static struct workqueue_struct *nvt_wdt_recovery_wq;
static atomic_t wdt_recovery_pending = ATOMIC_INIT(0);
static unsigned int wdt_recovery_retry_count;

static bool nvt_queue_wdt_recovery(void)
{
	struct workqueue_struct *wq = READ_ONCE(nvt_wdt_recovery_wq);

	if (!wq || wq != READ_ONCE(nvt_wdt_recovery_wq))
		return false;
	if (atomic_cmpxchg(&wdt_recovery_pending, 0, 1))
		return false;

	mod_delayed_work(wq, &nvt_wdt_recovery_work, 0);
	return true;
}
#endif
static atomic_t nvt_touch_seq = ATOMIC_INIT(0);

#if NVT_TOUCH_DIFF_CHECK
static struct delayed_work nvt_diff_check_work;
static struct workqueue_struct *nvt_diff_check_wq;

static bool drift_monitor_enable = true;
static unsigned int adc_phase_align = 1;
static unsigned int adc_frame_period_us = 16115;

#define PLL_Q               16
#define PLL_US2COV(u)       ((s64)(u) * (s64)(u) * 1024)
#define PLL_COV_NS2(c)      ((s64)(c) * 15625 / 16)

#define PLL_T_SEED_US       16115U
#define PLL_T_MIN_US        15950U
#define PLL_T_MAX_US        16250U

#define PLL_SET_US          3850U
#define PLL_SET_MIN_US      3200U
#define PLL_SET_MAX_US      4300U
#define PLL_ADC_TARGET_US   3700U
#define PLL_ADC_DEAD_LO_US  3400U
#define PLL_ADC_DEAD_HI_US  4000U
#define PLL_SET_STEP_DN     25U
#define PLL_SET_STEP_UP     50U

#define PLL_HIT_LO_US       3000U
#define PLL_HIT_HI_US       4300U
#define PLL_ADC_MAX_US      21500U

#define PLL_SUB_N_INIT      3U
#define PLL_SUB_N_MIN       2U
#define PLL_SUB_N_MAX       4U

#define PLL_P00_INIT        PLL_US2COV(400)
#define PLL_P11_INIT        PLL_US2COV(30)
#define PLL_P00_MIN         PLL_US2COV(15)
#define PLL_P00_MAX         PLL_US2COV(8000)
#define PLL_P11_MIN         4
#define PLL_P11_MAX         PLL_US2COV(200)
#define PLL_P01_LIM         ((s64)1 << 30)
#define PLL_Q11_FRAME       1

#define PLL_JIT_US          70
#define PLL_K_FULL          1024
#define PLL_K_HARD          (1 << 20)
#define PLL_LOCK_E_US       250
#define PLL_LOCK_NEED       3
#define PLL_UNLOCK_MISS     2
#define PLL_PROB_N          2
#define PLL_HUB_E_US        1200

#define PLL_PAIR_FRAMES_MIN 4
#define PLL_PAIR_FRAMES_MAX 150
#define PLL_PAIR_LIM_TRK_NS 20000LL
#define PLL_PAIR_LIM_ACQ_NS 60000LL
#define PLL_PAIR_SLEW_TRK   8000LL
#define PLL_PAIR_SLEW_ACQ   60000LL

#define PLL_SPIN_MAX_NS     150000LL
#define PLL_LEAD_MIN_NS     250000LL
#define PLL_LEAD_MAX_NS     1500000LL

enum { PLL_INIT = 0, PLL_ACQ, PLL_TRACK };

struct nvt_pll {
	s64 a_ns;
	u64 t_q16;
	s64 p00, p01, p11;
	u32 set_us;
	u32 state, lock_cnt, miss_cnt, rej_cnt, prob;
	u32 sub_n;
	s64 slip_ema_ns;
	s64 lead_ns, ema_lock_ns, ema_prep_ns, ema_dev_ns;
	u32 n_tot, n_hit, n_fhit, n_acc, n_rej, n_roll, n_alias, n_slip;
	u32 adc_hit_ema_us;
	s64 last_e;
	u32 last_k, last_sigma_us;
	s64 slot_cnt;
	s64 last_hit_z;
	s64 last_hit_slot;
};

static struct nvt_pll nvt_pll = {
	.t_q16 = ((u64)PLL_T_SEED_US * 1000ULL) << PLL_Q,
	.p00 = PLL_P00_INIT,
	.p11 = PLL_P11_INIT,
	.set_us = PLL_SET_US,
	.prob = PLL_PROB_N,
	.sub_n = PLL_SUB_N_INIT,
	.last_hit_slot = -1,
};

static DEFINE_SPINLOCK(nvt_pll_lock);
static u32 adc_stat_ema_us;
static u32 pll_last_touch_seq;
static int pll_fw_gen_seen;
static atomic_t nvt_fb_is_blanked = ATOMIC_INIT(0);
bool debug_logs = false;
static unsigned int delay_after_touch_ms = 800;
static unsigned int idle_interval_ms = 2000;

static int high_avg_limit = 50;
static int low_avg_limit = -25;
static int high_cell_limit = 50;
static int high_area_percent = 65;
static int low_cell_limit = -25;
static int low_area_percent = 45;
static int high_peak_limit = 0;
static unsigned int peak_min_cells = 2;
static unsigned int peak_confirm_count = 1;

static struct kobject *nvt_dm_mod_kobj;
static struct kobject *nvt_dm_params_kobj;
static ssize_t drift_monitor_enable_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(drift_monitor_enable) ? 1 : 0);
}

static ssize_t drift_monitor_enable_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)
{
	bool val;
	int ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	if (val && !nvt_diff_check_wq)
		return -ENODEV;

	WRITE_ONCE(drift_monitor_enable, val);
	if (val) {
		if (bTouchIsAwake && !atomic_read(&nvt_fb_is_blanked) &&
		    !(ts && ts->dev_pm_suspend) && nvt_diff_check_wq &&
		    atomic_read(&active_fingers) == 0)
			mod_delayed_work(nvt_diff_check_wq, &nvt_diff_check_work,
					 msecs_to_jiffies(clamp_t(unsigned int, READ_ONCE(idle_interval_ms), 500U, 60000U)));
		if (READ_ONCE(debug_logs))
			NVT_LOG("nvt_drift_monitor: enabled via sysfs\n");
	} else {
		if (nvt_diff_check_wq)
			cancel_delayed_work_sync(&nvt_diff_check_work);
		if (READ_ONCE(debug_logs))
			NVT_LOG("nvt_drift_monitor: disabled via sysfs\n");
	}
	return count;
}

static ssize_t adc_phase_align_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(adc_phase_align));
}

static void pll_init(struct nvt_pll *p, u32 seed_us);
static void pll_reacq(struct nvt_pll *p);
static void nvt_pll_set_period(struct nvt_pll *p, u32 new_us, s64 now);

static ssize_t adc_phase_align_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)
{
	unsigned int val;
	unsigned long flags;
	int ret = kstrtouint(buf, 0, &val);
	if (ret || val > 1)
		return ret ? ret : -EINVAL;
	WRITE_ONCE(adc_phase_align, val);
	spin_lock_irqsave(&nvt_pll_lock, flags);
	if (val)
		pll_reacq(&nvt_pll);
	else
		pll_init(&nvt_pll, READ_ONCE(adc_frame_period_us));
	spin_unlock_irqrestore(&nvt_pll_lock, flags);
	WRITE_ONCE(adc_stat_ema_us, 0);
	return count;
}

static struct kobj_attribute nvt_attr_adc_phase_align =
	__ATTR(adc_phase_align, 0644, adc_phase_align_show, adc_phase_align_store);

static ssize_t adc_stats_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct nvt_pll snap;
	unsigned long flags;
	u32 pct, fpct;
	const char *sname;
	u64 t_ns;

	spin_lock_irqsave(&nvt_pll_lock, flags);
	snap = nvt_pll;
	spin_unlock_irqrestore(&nvt_pll_lock, flags);

	pct = snap.n_tot ? (snap.n_hit * 100U) / snap.n_tot : 0;
	fpct = snap.n_tot ? (snap.n_fhit * 100U) / snap.n_tot : 0;
	sname = (snap.state == PLL_TRACK) ? "TRACK" : (snap.state == PLL_ACQ ? "ACQ" : "INIT");
	t_ns = snap.t_q16 >> PLL_Q;

	return scnprintf(buf, PAGE_SIZE,
			 "state=%s  T=%llu.%03llu us  sub=%u (Tsub=%llu us)  D=%u us  lead=%lld us  e=%lld ns  k=%u  sigma=%u us\n"
			 "hit_strict=%u/%u (%u%%)  hit_frame=%u/%u (%u%%)  acc=%u rej=%u roll=%u alias=%u slip=%u avg_adc=%u us hit_adc=%u us\n",
			 sname,
			 (unsigned long long)div64_u64(t_ns, 1000ULL),
			 (unsigned long long)(t_ns % 1000ULL),
			 snap.sub_n,
			 (unsigned long long)div64_u64(t_ns, snap.sub_n ? snap.sub_n : 1U),
			 snap.set_us,
			 (long long)div_s64(snap.lead_ns, 1000),
			 (long long)snap.last_e,
			 snap.last_k,
			 snap.last_sigma_us,
			 snap.n_hit, snap.n_tot, pct,
			 snap.n_fhit, snap.n_tot, fpct,
			 snap.n_acc, snap.n_rej, snap.n_roll, snap.n_alias,
			 snap.n_slip, READ_ONCE(adc_stat_ema_us),
			 snap.adc_hit_ema_us);
}

static struct kobj_attribute nvt_attr_adc_stats = __ATTR_RO(adc_stats);

static ssize_t debug_logs_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(debug_logs) ? 1 : 0);
}

static ssize_t debug_logs_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)
{
	bool val;
	int ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	WRITE_ONCE(debug_logs, val);
	return count;
}

#define NVT_UINT_ATTR(_name, _var, _min, _max) \
static ssize_t _name##_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) \
{ return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(_var)); } \
static ssize_t _name##_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) \
{ unsigned int v; int r = kstrtouint(buf, 0, &v); if (r) return r; WRITE_ONCE(_var, clamp_t(unsigned int, v, _min, _max)); return count; } \
static struct kobj_attribute nvt_attr_##_name = __ATTR(_name, 0644, _name##_show, _name##_store)

#define NVT_INT_ATTR(_name, _var, _min, _max) \
static ssize_t _name##_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) \
{ return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(_var)); } \
static ssize_t _name##_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) \
{ int v; int r = kstrtoint(buf, 0, &v); if (r) return r; WRITE_ONCE(_var, clamp_t(int, v, _min, _max)); return count; } \
static struct kobj_attribute nvt_attr_##_name = __ATTR(_name, 0644, _name##_show, _name##_store)

static struct kobj_attribute nvt_attr_drift_monitor_enable =
	__ATTR(drift_monitor_enable, 0644, drift_monitor_enable_show, drift_monitor_enable_store);
static struct kobj_attribute nvt_attr_debug_logs =
	__ATTR(debug_logs, 0644, debug_logs_show, debug_logs_store);

NVT_UINT_ATTR(spi_flash_speed_x10, spi_flash_speed_x10, 0U, 2000U);
NVT_UINT_ATTR(delay_after_touch_ms, delay_after_touch_ms, 50U, 10000U);
NVT_UINT_ATTR(idle_interval_ms, idle_interval_ms, 500U, 60000U);
NVT_UINT_ATTR(touch_lift_grace_ms, touch_lift_grace_ms, 0U, 30U);
NVT_UINT_ATTR(adc_first_wait_us, adc_first_wait_us, 50U, 15000U);
NVT_UINT_ATTR(adc_poll_wait_us, adc_poll_wait_us, 50U, 5000U);
static ssize_t adc_frame_period_us_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{ return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(adc_frame_period_us)); }
static ssize_t adc_frame_period_us_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)
{
	unsigned int v;
	int r = kstrtouint(buf, 0, &v);
	if (r) return r;
	v = clamp_t(unsigned int, v, PLL_T_MIN_US, PLL_T_MAX_US);
	WRITE_ONCE(adc_frame_period_us, v);
	nvt_pll_set_period(&nvt_pll, v, ktime_get_ns());
	return count;
}
static struct kobj_attribute nvt_attr_adc_frame_period_us =
	__ATTR(adc_frame_period_us, 0644, adc_frame_period_us_show, adc_frame_period_us_store);
NVT_INT_ATTR(high_avg_limit, high_avg_limit, 1, 2000);
NVT_INT_ATTR(high_cell_limit, high_cell_limit, 1, 2000);
NVT_INT_ATTR(high_area_percent, high_area_percent, 1, 100);
NVT_INT_ATTR(low_avg_limit, low_avg_limit, -2000, -1);
NVT_INT_ATTR(low_cell_limit, low_cell_limit, -2000, -1);
NVT_INT_ATTR(low_area_percent, low_area_percent, 1, 100);
NVT_INT_ATTR(high_peak_limit, high_peak_limit, 0, 4000);
NVT_UINT_ATTR(peak_min_cells, peak_min_cells, 1U, 576U);
NVT_UINT_ATTR(peak_confirm_count, peak_confirm_count, 1U, 20U);

static DEFINE_SPINLOCK(nvt_drift_log_lock);
static char nvt_drift_log_buf[PAGE_SIZE];
static size_t nvt_drift_log_len;

static void nvt_drift_log_append(const char *fmt, ...)
{
	char line[256];
	va_list args;
	unsigned long flags;
	u64 ts_ns = ktime_get_boottime_ns();
	unsigned long rem_usec = do_div(ts_ns, 1000000000ULL) / 1000UL;
	int len;

	len = scnprintf(line, sizeof(line), "[%5lu.%06lu] ", (unsigned long)ts_ns, rem_usec);
	va_start(args, fmt);
	len += vscnprintf(line + len, sizeof(line) - len, fmt, args);
	va_end(args);

	if (len <= 0)
		return;
	if (line[len - 1] != '\n' && len < (int)sizeof(line) - 1) {
		line[len++] = '\n';
		line[len] = '\0';
	}

	spin_lock_irqsave(&nvt_drift_log_lock, flags);
	while (nvt_drift_log_len + (size_t)len >= sizeof(nvt_drift_log_buf)) {
		char *nl = memchr(nvt_drift_log_buf, '\n', nvt_drift_log_len);
		size_t drop = nl ? (size_t)(nl - nvt_drift_log_buf) + 1 : nvt_drift_log_len;
		memmove(nvt_drift_log_buf, nvt_drift_log_buf + drop, nvt_drift_log_len - drop);
		nvt_drift_log_len -= drop;
	}
	memcpy(nvt_drift_log_buf + nvt_drift_log_len, line, len);
	nvt_drift_log_len += (size_t)len;
	nvt_drift_log_buf[nvt_drift_log_len] = '\0';
	spin_unlock_irqrestore(&nvt_drift_log_lock, flags);
}

static ssize_t drift_log_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	ssize_t ret;

	spin_lock_irqsave(&nvt_drift_log_lock, flags);
	ret = scnprintf(buf, PAGE_SIZE, "%s", nvt_drift_log_buf);
	spin_unlock_irqrestore(&nvt_drift_log_lock, flags);
	return ret;
}

static ssize_t drift_log_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	unsigned long flags;

	spin_lock_irqsave(&nvt_drift_log_lock, flags);
	nvt_drift_log_len = 0;
	nvt_drift_log_buf[0] = '\0';
	spin_unlock_irqrestore(&nvt_drift_log_lock, flags);
	return count;
}

static struct kobj_attribute nvt_attr_drift_log =
	__ATTR(drift_log, 0644, drift_log_show, drift_log_store);

static ssize_t info_show(struct kobject *kobj, struct kobj_attribute *attr,
			 char *buf)
{
	return scnprintf(buf, PAGE_SIZE,
			 "Created by @thesqvay\n\n"
			 "This Novatek touchscreen matrix drift monitor automatically detects matrix drift that can cause the touchscreen to become unresponsive.\n");
}

static struct kobj_attribute nvt_attr_info = __ATTR_RO(info);

static struct attribute *nvt_dm_attrs[] = {
	&nvt_attr_spi_flash_speed_x10.attr,
	&nvt_attr_drift_monitor_enable.attr,
	&nvt_attr_adc_phase_align.attr,
	&nvt_attr_adc_first_wait_us.attr,
	&nvt_attr_adc_poll_wait_us.attr,
	&nvt_attr_adc_frame_period_us.attr,
	&nvt_attr_debug_logs.attr,
	&nvt_attr_delay_after_touch_ms.attr,
	&nvt_attr_idle_interval_ms.attr,
	&nvt_attr_touch_lift_grace_ms.attr,
	&nvt_attr_high_avg_limit.attr,
	&nvt_attr_high_cell_limit.attr,
	&nvt_attr_high_area_percent.attr,
	&nvt_attr_low_avg_limit.attr,
	&nvt_attr_low_cell_limit.attr,
	&nvt_attr_low_area_percent.attr,
	&nvt_attr_high_peak_limit.attr,
	&nvt_attr_peak_min_cells.attr,
	&nvt_attr_peak_confirm_count.attr,
	&nvt_attr_drift_log.attr,
	NULL,
};

static const struct attribute_group nvt_dm_attr_group = {
	.attrs = nvt_dm_attrs,
};

#endif
#if NVT_TOUCH_WDT_RECOVERY
static uint8_t recovery_cnt = 0;
static uint8_t spi_err_cnt = 0;
#endif

static void nvt_release_all_fingers(void);
static int32_t nvt_process_touch_packet_locked(void);
static void nvt_drain_irq_line(void);

static unsigned int recovery_backoff_ms = 100;
static unsigned long last_fw_recovery_jiffies;
atomic_t recovery_in_progress = ATOMIC_INIT(0);
atomic_t nvt_fw_gen = ATOMIC_INIT(0);

static void nvt_hw_reset_pulse(void)
{
#if NVT_TOUCH_SUPPORT_HW_RST
	if (gpio_is_valid(ts->reset_gpio)) {
		gpio_set_value(ts->reset_gpio, 0);
		usleep_range(2000, 2500);
		gpio_set_value(ts->reset_gpio, 1);
		usleep_range(3000, 3500);
		if (gpio_get_value(ts->reset_gpio) == 0)
			NVT_ERR("reset_gpio failed to return high after pulse!\n");
	}
#endif
}

static irqreturn_t nvt_ts_work_func(int irq, void *dev_id);

static ktime_t nvt_drift_detect_ts;

static int nvt_do_fw_recovery(bool reset_first)
{
	bool was_irq_enabled = false, r_did_work = false, allow_irq;
	int32_t ret = 0;
	ktime_t r_t0, det_ts;
	s64 r_tot_us = 0, react_us = 0;

	if (!bTouchIsAwake)
		return -EAGAIN;
	if (time_before(jiffies, READ_ONCE(last_fw_recovery_jiffies) +
			msecs_to_jiffies(READ_ONCE(recovery_backoff_ms))))
		return -EAGAIN;
	if (atomic_xchg(&recovery_in_progress, 1))
		return -EBUSY;

	r_t0 = ktime_get();
	det_ts = READ_ONCE(nvt_drift_detect_ts);
	if (det_ts > 0) {
		WRITE_ONCE(nvt_drift_detect_ts, 0);
		react_us = max_t(s64, 0, ktime_us_delta(r_t0, det_ts));
	}

	was_irq_enabled = nvt_irq_disable_for_recovery();
	mutex_lock(&ts->lock);
	if (!bTouchIsAwake || time_before(jiffies, last_fw_recovery_jiffies +
			msecs_to_jiffies(READ_ONCE(recovery_backoff_ms)))) {
		ret = -EAGAIN;
		goto out_unlock;
	}
	r_did_work = true;
	nvt_release_all_fingers();
	if (reset_first)
		nvt_hw_reset_pulse();
	ret = nvt_update_firmware_fast(ts->boot_update_firmware_name);
	if (ret != 0 && !reset_first) {
		nvt_hw_reset_pulse();
		ret = nvt_update_firmware_fast(ts->boot_update_firmware_name);
	}
	WRITE_ONCE(last_fw_recovery_jiffies, jiffies);
	WRITE_ONCE(recovery_backoff_ms, ret ? min(recovery_backoff_ms * 2U, 2000U) : 100U);
out_unlock:
	mutex_unlock(&ts->lock);

	allow_irq = was_irq_enabled || ret == 0;
#if LCT_TP_WORK_EN
	allow_irq = allow_irq && get_lct_tp_work_status();
#endif
	if (allow_irq) {
		nvt_irq_enable_if_awake();
		nvt_drain_irq_line();
	}
	r_tot_us = ktime_us_delta(ktime_get(), r_t0);
	atomic_set(&recovery_in_progress, 0);

#if NVT_USB_PLUGIN
	if (r_did_work && ret == 0) {
		WRITE_ONCE(last_nvt_usb_state, -1);
		if (g_touchscreen_usb_pulgin.valid)
			schedule_delayed_work(&nvt_usb_plugin_work, 0);
	}
#endif
	if (r_did_work) {
		const char *st = ret ? "FAIL" : "SUCCEED";
		NVT_ERR("touch_recovery [%s] reaction=%lldus took=%lldus (ret=%d)\n",
			st, (long long)react_us, (long long)r_tot_us, ret);
		nvt_drift_log_append("touch_recovery [%s] reaction=%lldus took=%lldus (ret=%d)\n",
				     st, (long long)react_us, (long long)r_tot_us, ret);
	}
	return ret;
}

#if NVT_TOUCH_ESD_PROTECT
static atomic_t irq_empty_cnt = ATOMIC_INIT(0);
void nvt_esd_check_enable(uint8_t enable)
{
	/* update interrupt timer */
	irq_timer = jiffies;
	/* clear esd_retry counter, if protect function is enabled */
	esd_retry = enable ? 0 : esd_retry;
	/* enable/disable esd check flag */
	esd_check = enable;
}

static uint8_t nvt_fw_recovery(uint8_t *point_data)
{
	uint8_t i = 0;
	uint8_t detected = true;

	/* check pattern */
	for (i=1 ; i<7 ; i++) {
		if (point_data[i] != 0x77) {
			detected = false;
			break;
		}
	}

	return detected;
}



static void nvt_esd_check_func(struct work_struct *work)
{
	unsigned int timer = jiffies_to_msecs(jiffies - irq_timer);
	int empty_irqs = atomic_xchg(&irq_empty_cnt, 0);
	bool irq_storm = (empty_irqs > 450);
	bool touch_stuck = (timer > NVT_TOUCH_ESD_CHECK_PERIOD) && (atomic_read(&active_fingers) > 0);

	if (esd_check && bTouchIsAwake && ((timer > NVT_TOUCH_ESD_CHECK_PERIOD) || irq_storm)) {
		mutex_lock(&ts->lock);
		if (irq_storm || touch_stuck) {
			NVT_ERR("ESD recovery triggered (timer=%d, storm=%d/%d, touch_stuck=%d, retry=%d)\n",
				timer, irq_storm, empty_irqs, touch_stuck, esd_retry);
			nvt_release_all_fingers();
#if NVT_TOUCH_WDT_RECOVERY
			nvt_queue_wdt_recovery();
#endif
			esd_retry++;
		}
		irq_timer = jiffies;
		mutex_unlock(&ts->lock);
	}

	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
}
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if NVT_TOUCH_DIFF_CHECK
#ifndef TEST_MODE_2
#define TEST_MODE_2 0x22
#endif
#ifndef NORMAL_MODE
#define NORMAL_MODE 0x00
#endif
static atomic_t nvt_early_unblank_seen = ATOMIC_INIT(1);
static int32_t nvt_diff_buf[1024];
static uint8_t diff_recovery_fail_cnt = 0;
static unsigned int diff_peak_streak;
extern int32_t nvt_change_mode(uint8_t mode);
extern int32_t nvt_read_mdata_buf(uint32_t xdata_addr, uint32_t xdata_btn_addr, int32_t *out_buf);

static inline s64 pll_fdiv(s64 a, s64 b)
{
	return (a >= 0) ? div64_s64(a, b) : -div64_s64(-a + b - 1, b);
}

static inline s64 pll_cdiv(s64 a, s64 b)
{
	return (a >= 0) ? div64_s64(a + b - 1, b) : -div64_s64(-a, b);
}

static s64 pll_ratio_q16(s64 num, s64 den)
{
	bool neg = num < 0;
	u64 n, d;
	s64 r;

	if (den <= 0)
		return 0;
	n = neg ? (u64)(-num) : (u64)num;
	d = (u64)den;
	while (n > (U64_MAX >> PLL_Q)) {
		n >>= 1;
		d >>= 1;
	}
	if (!d)
		d = 1;
	r = (s64)div64_u64(n << PLL_Q, d);
	if (r > (1LL << PLL_Q))
		r = 1LL << PLL_Q;
	return neg ? -r : r;
}

static inline s64 pll_sigma_t_ns(const struct nvt_pll *p)
{
	return ((s64)int_sqrt((unsigned long)p->p11) << 5) + 1;
}

static void pll_cov_fixup(struct nvt_pll *p)
{
	p->p00 = clamp_t(s64, p->p00, PLL_P00_MIN, PLL_P00_MAX);
	p->p11 = clamp_t(s64, p->p11, PLL_P11_MIN, PLL_P11_MAX);
	p->p01 = clamp_t(s64, p->p01, -PLL_P01_LIM, PLL_P01_LIM);
	if (p->p01 * p->p01 > p->p00 * p->p11)
		p->p01 = 0;
}

static void pll_init(struct nvt_pll *p, u32 seed_us)
{
	u32 sv = clamp_t(u32, seed_us, PLL_T_MIN_US, PLL_T_MAX_US);

	p->t_q16 = ((u64)sv * 1000ULL) << PLL_Q;
	p->a_ns  = 0;
	p->p00 = PLL_P00_INIT;
	p->p01 = 0;
	p->p11 = PLL_P11_INIT;
	p->set_us = PLL_SET_US;
	p->state = PLL_INIT;
	p->lock_cnt = 0;
	p->miss_cnt = 0;
	p->rej_cnt = 0;
	p->prob = PLL_PROB_N;
	p->sub_n = PLL_SUB_N_INIT;
	p->slip_ema_ns = div64_s64((s64)(p->t_q16 >> PLL_Q), PLL_SUB_N_INIT);
	p->adc_hit_ema_us = 0;
	p->ema_lock_ns = 30000;
	p->ema_prep_ns = 60000;
	p->ema_dev_ns = 20000;
	p->lead_ns = 400000;
	p->slot_cnt = 0;
	p->last_hit_z = 0;
	p->last_hit_slot = -1;
}

static void pll_reacq(struct nvt_pll *p)
{
	p->p00 = PLL_P00_INIT;
	p->p01 = 0;
	p->state = PLL_ACQ;
	p->lock_cnt = 0;
	p->miss_cnt = 0;
	p->rej_cnt = 0;
	p->prob = PLL_PROB_N;
	p->last_hit_slot = -1;
}

static void pll_epoch_roll(struct nvt_pll *p, s64 k, s64 Tsub)
{
	s64 ak = k < 0 ? -k : k;
	s64 cap = (s64)int_sqrt((unsigned long)div64_u64(S64_MAX / 4,
				max_t(u64, (u64)p->p11, 1ULL)));

	p->a_ns += k * Tsub;
	p->slot_cnt += k;
	if (ak > cap) {
		p->p00 = PLL_P00_MAX;
		p->p01 = 0;
	} else {
		p->p00 += 2 * k * p->p01 + k * k * p->p11;
		p->p01 += k * p->p11;
	}
	pll_cov_fixup(p);
}

static void nvt_pll_observe(struct nvt_pll *p, s64 t_start, s64 t_end,
			    u32 last_step_us, bool post_touch)
{
	s64 T, Tsub, z, zk, k, e, ae, den, den_ns2, R, k0;
	s64 cand, d, dT, lim, slew, n, frames, nom, delta, m, step_ns, dset;
	u32 adc_us, first_us, t_us, n_est, set_new;
	bool valid, hit, protect;
	unsigned long flags;

	spin_lock_irqsave(&nvt_pll_lock, flags);

	p->n_tot++;
	if (t_end <= t_start) {
		p->n_rej++;
		goto out;
	}

	adc_us = (u32)div64_s64(t_end - t_start, 1000);
	T = (s64)(p->t_q16 >> PLL_Q);
	t_us = (u32)div64_s64(T, 1000);
	Tsub = div64_s64(T, (s32)p->sub_n);
	if (Tsub < 1000000)
		Tsub = 1000000;

	hit = (adc_us >= PLL_HIT_LO_US && adc_us <= PLL_HIT_HI_US);
	if (hit)
		p->n_hit++;
	if (adc_us < t_us - 2000)
		p->n_fhit++;

	last_step_us = clamp_t(u32, last_step_us, 50U, 5000U);
	first_us = clamp_t(u32, READ_ONCE(adc_first_wait_us), 50U, 15000U);

	valid = (adc_us > first_us + 20 && adc_us <= PLL_ADC_MAX_US);
	z = t_end - (s64)last_step_us * 500 - (s64)p->set_us * 1000;

	if (p->state == PLL_INIT) {
		if (!valid)
			goto out;
		p->a_ns = z;
		p->slot_cnt = 0;
		p->last_hit_slot = -1;
		p->state = PLL_ACQ;
		p->n_acc++;
		goto out;
	}

	zk = valid ? z : t_start;
	k = pll_fdiv(zk - p->a_ns + (Tsub >> 1), Tsub);
	if (k > PLL_K_HARD || k < -PLL_K_HARD) {
		p->a_ns = zk;
		p->slot_cnt = 0;
		p->last_hit_slot = -1;
		p->p00 = PLL_P00_INIT;
		p->p01 = 0;
		p->state = PLL_ACQ;
		p->lock_cnt = 0;
		p->miss_cnt = 0;
		p->rej_cnt = 0;
		p->n_alias++;
		goto out;
	}
	if (k > PLL_K_FULL || k < -PLL_K_FULL)
		p->n_roll++;
	pll_epoch_roll(p, k, Tsub);
	p->last_k = (u32)(k < 0 ? -k : k);

	if (!valid) {
		p->n_rej++;
		p->lock_cnt = 0;
		if (++p->rej_cnt >= 3)
			pll_reacq(p);
		goto out;
	}
	p->rej_cnt = 0;

	e = z - p->a_ns;
	p->last_e = e;
	ae = e < 0 ? -e : e;
	protect = post_touch || p->prob;

	if (hit) {
		p->adc_hit_ema_us = p->adc_hit_ema_us ?
			(p->adc_hit_ema_us * 3 + adc_us) / 4 : adc_us;
	} else if (adc_us > PLL_HIT_HI_US) {
		nom = (s64)(p->adc_hit_ema_us ? p->adc_hit_ema_us :
						PLL_ADC_TARGET_US);
		delta = (s64)adc_us * 1000 - nom * 1000;
		m = div64_s64(delta + (Tsub >> 1), Tsub);
		if (m >= 1 && m <= 8) {
			step_ns = div64_s64(delta, m);
			p->slip_ema_ns += (step_ns - p->slip_ema_ns) >> 3;
			p->slip_ema_ns = clamp_t(s64, p->slip_ema_ns,
				div64_s64(T, PLL_SUB_N_MAX),
				div64_s64(T, PLL_SUB_N_MIN));
			n_est = (u32)clamp_t(s64,
				div64_s64(T + (p->slip_ema_ns >> 1),
					  (s32)p->slip_ema_ns),
				PLL_SUB_N_MIN, PLL_SUB_N_MAX);
			if (n_est != p->sub_n) {
				p->sub_n = n_est;
				p->slip_ema_ns = div64_s64(T, (s32)n_est);
				p->last_hit_slot = -1;
				p->state = PLL_ACQ;
				p->lock_cnt = 0;
			}
			p->n_slip++;
		}
	}

	p->p11 += PLL_Q11_FRAME * (s64)p->last_k;
	pll_cov_fixup(p);

	R = (s64)last_step_us * last_step_us * 1024 / 12 + PLL_US2COV(PLL_JIT_US);
	if (protect)
		R *= 4;
	den = p->p00 + R;
	if (den <= 0)
		goto out;
	den_ns2 = PLL_COV_NS2(den);
	p->last_sigma_us = (u32)int_sqrt((unsigned long)
		min_t(u64, div64_u64((u64)den_ns2, 1000000ULL), 100000000ULL));

	if (protect || p->state == PLL_ACQ) {
		k0 = 1LL << PLL_Q;
	} else {
		if (ae > (s64)PLL_HUB_E_US * 1000) {
			R *= 4;
			den = p->p00 + R;
		}
		k0 = pll_ratio_q16(p->p00, den);
		k0 = clamp_t(s64, k0, 1LL << (PLL_Q - 2), 1LL << PLL_Q);
	}

	p->a_ns += (k0 * e) >> PLL_Q;
	p->p00 -= (k0 * p->p00) >> PLL_Q;
	pll_cov_fixup(p);
	p->p00 += p->p00 >> 8;
	p->p11 += p->p11 >> 8;
	pll_cov_fixup(p);
	p->n_acc++;

	if (hit) {
		p->lock_cnt = min(p->lock_cnt + 1, 1000U);
		p->miss_cnt = 0;
	} else {
		p->lock_cnt = 0;
		p->miss_cnt++;
	}
	if (p->prob)
		p->prob--;
	if (p->state != PLL_TRACK) {
		if (p->lock_cnt >= PLL_LOCK_NEED && !p->prob)
			p->state = PLL_TRACK;
	} else if (p->miss_cnt >= PLL_UNLOCK_MISS) {
		p->state = PLL_ACQ;
		p->prob = max_t(u32, p->prob, 1U);
		p->last_hit_slot = -1;
	}

	if (post_touch || p->prob) {
		p->last_hit_slot = -1;
	} else if (hit && ae <= (s64)PLL_HUB_E_US * 1000) {
		if (p->last_hit_slot >= 0) {
			n = p->slot_cnt - p->last_hit_slot;
			if (n > 0) {
				frames = div64_s64(n, (s32)p->sub_n);
				if (frames * (s64)p->sub_n == n &&
				    frames >= PLL_PAIR_FRAMES_MIN &&
				    frames <= PLL_PAIR_FRAMES_MAX) {
					cand = div64_s64(
						(z - p->last_hit_z) * (s64)p->sub_n,
						(s32)n);
					d = cand - T;
					lim = (p->state == PLL_TRACK) ?
						PLL_PAIR_LIM_TRK_NS :
						PLL_PAIR_LIM_ACQ_NS;
					if ((d < 0 ? -d : d) <= lim) {
						slew = (p->state == PLL_TRACK) ?
							PLL_PAIR_SLEW_TRK :
							PLL_PAIR_SLEW_ACQ;
						dT = clamp_t(s64, d / 4, -slew, slew);
						p->t_q16 = (u64)clamp_t(s64,
							(s64)p->t_q16 + (dT << PLL_Q),
							((s64)PLL_T_MIN_US * 1000) << PLL_Q,
							((s64)PLL_T_MAX_US * 1000) << PLL_Q);
					}
				}
			}
		}
		p->last_hit_z = z;
		p->last_hit_slot = p->slot_cnt;
	}

	set_new = p->set_us;
	if (hit) {
		if (adc_us > PLL_ADC_DEAD_HI_US)
			set_new -= PLL_SET_STEP_DN;
		else if (adc_us < PLL_ADC_DEAD_LO_US)
			set_new += PLL_SET_STEP_DN;
	} else if (adc_us > PLL_HIT_HI_US) {
		set_new += PLL_SET_STEP_UP;
	}
	set_new = clamp_t(u32, set_new, PLL_SET_MIN_US, PLL_SET_MAX_US);
	if (set_new != p->set_us) {
		dset = (s64)set_new - (s64)p->set_us;
		p->a_ns -= dset * 1000;
		p->set_us = set_new;
		p->last_hit_slot = -1;
	}
out:
	spin_unlock_irqrestore(&nvt_pll_lock, flags);
}

static u32 nvt_pll_wait_us(struct nvt_pll *p, s64 now, s64 *target)
{
	s64 T, Tsub, k, tgt, w;
	u32 ret, sn;
	unsigned long flags;

	spin_lock_irqsave(&nvt_pll_lock, flags);
	if (p->state == PLL_INIT) {
		*target = 0;
		ret = 0;
		goto out;
	}
	T = (s64)(p->t_q16 >> PLL_Q);
	sn = p->sub_n ? p->sub_n : PLL_SUB_N_INIT;
	Tsub = div64_s64(T, (s32)sn);
	if (Tsub < 1000000)
		Tsub = 1000000;
	k = pll_cdiv(now + p->lead_ns - p->a_ns, Tsub);
	if (k < 0)
		k = 0;
	tgt = p->a_ns + k * Tsub;
	w = clamp_t(s64, tgt - now, 0, 2 * Tsub);
	*target = tgt;
	ret = (u32)div64_s64(w, 1000);
out:
	spin_unlock_irqrestore(&nvt_pll_lock, flags);
	return ret;
}

static void nvt_pll_note_timing(struct nvt_pll *p, s64 lock_ns, s64 prep_ns)
{
	s64 dev, lead;
	unsigned long flags;

	lock_ns = clamp_t(s64, lock_ns, 0, 2000000);
	prep_ns = clamp_t(s64, prep_ns, 0, 2000000);
	spin_lock_irqsave(&nvt_pll_lock, flags);
	dev = lock_ns - p->ema_lock_ns;
	if (dev < 0)
		dev = -dev;
	p->ema_lock_ns += (lock_ns - p->ema_lock_ns) >> 3;
	p->ema_prep_ns += (prep_ns - p->ema_prep_ns) >> 3;
	p->ema_dev_ns  += (dev - p->ema_dev_ns) >> 3;
	lead = p->ema_lock_ns + p->ema_prep_ns + 3 * p->ema_dev_ns + 120000;
	p->lead_ns = clamp_t(s64, lead, PLL_LEAD_MIN_NS, PLL_LEAD_MAX_NS);
	spin_unlock_irqrestore(&nvt_pll_lock, flags);
}

static void nvt_pll_set_period(struct nvt_pll *p, u32 new_us, s64 now)
{
	s64 T, Tsub, k, diff;
	u32 old_us, sn;
	unsigned long flags;

	new_us = clamp_t(u32, new_us, PLL_T_MIN_US, PLL_T_MAX_US);
	spin_lock_irqsave(&nvt_pll_lock, flags);
	p->last_hit_slot = -1;
	sn = p->sub_n ? p->sub_n : PLL_SUB_N_INIT;
	p->sub_n = sn;
	if (p->state == PLL_INIT) {
		p->t_q16 = ((u64)new_us * 1000ULL) << PLL_Q;
		p->slip_ema_ns = div64_s64((s64)new_us * 1000, (s32)sn);
		goto out;
	}
	T = (s64)(p->t_q16 >> PLL_Q);
	old_us = (u32)div64_s64(T, 1000);
	diff = (s64)new_us - (s64)old_us;
	if (diff < 0)
		diff = -diff;
	if (diff > (s64)(old_us / 50)) {
		pll_init(p, new_us);
		goto out;
	}
	Tsub = div64_s64(T, (s32)sn);
	k = pll_fdiv(now - p->a_ns + (Tsub >> 1), Tsub);
	if (k > PLL_K_HARD || k < -PLL_K_HARD) {
		p->a_ns = now;
		p->slot_cnt = 0;
		p->p00 = PLL_P00_INIT;
	} else {
		pll_epoch_roll(p, k, Tsub);
		p->p00 = max_t(s64, p->p00, PLL_US2COV(100));
	}
	p->p01 = 0;
	p->t_q16 = ((u64)new_us * 1000ULL) << PLL_Q;
	p->slip_ema_ns = div64_s64((s64)new_us * 1000, (s32)sn);
	p->p11 = max_t(s64, p->p11, PLL_US2COV(max_t(s64, diff / 4, 2)));
	p->prob = max_t(u32, p->prob, 1U);
	p->lock_cnt = 0;
	if (diff > 20)
		p->state = PLL_ACQ;
	pll_cov_fixup(p);
out:
	spin_unlock_irqrestore(&nvt_pll_lock, flags);
}

static void nvt_pll_touch_end(struct nvt_pll *p)
{
	unsigned long flags;

	spin_lock_irqsave(&nvt_pll_lock, flags);
	p->prob = PLL_PROB_N;
	p->rej_cnt = 0;
	p->miss_cnt = 0;
	p->lock_cnt = 0;
	p->last_hit_slot = -1;
	if (p->state == PLL_TRACK)
		p->state = PLL_ACQ;
	spin_unlock_irqrestore(&nvt_pll_lock, flags);
}

static inline u32 nvt_pll_interval_ms(struct nvt_pll *p, u32 idle_ms)
{
	return (READ_ONCE(p->state) == PLL_TRACK) ? idle_ms : 200U;
}

static int nvt_read_diff_frame_locked(uint8_t *out_pipe, s64 *out_adc_us, s64 *out_cmd_ns)
{
	int total = ts->x_num * ts->y_num;
	int ret = 0, pipe, retries = 0;
	bool sent_cmd = false;
	struct spi_message m;
	struct spi_transfer t[3];
	uint32_t page_addr = ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HOST_CMD;
	u64 t_cmd_ns, t_end_ns;

	if (total <= 0 || (size_t)total + TOUCH_KEY_NUM > 1024)
		return -EINVAL;
	if (atomic_read(&recovery_in_progress))
		return -EBUSY;

	memset(t, 0, sizeof(t));
	mutex_lock(&ts->xbuf_lock);
	ts->xbuf[0] = SPI_WRITE_MASK(0xFF);
	ts->xbuf[1] = (page_addr >> 15) & 0xFF;
	ts->xbuf[2] = (page_addr >> 7) & 0xFF;
	ts->xbuf[4] = SPI_WRITE_MASK(EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE);
	ts->xbuf[5] = 0x00;
	ts->xbuf[8] = SPI_WRITE_MASK(EVENT_MAP_HOST_CMD);
	ts->xbuf[9] = TEST_MODE_2;
	ts->xbuf[10] = 0x00;

	t[0].tx_buf = &ts->xbuf[0];
	t[0].len = 3;
	t[0].cs_change = 1;
	t[1].tx_buf = &ts->xbuf[4];
	t[1].len = 2;
	t[1].cs_change = 1;
	t[2].tx_buf = &ts->xbuf[8];
	t[2].len = 3;

	spi_message_init(&m);
	spi_message_add_tail(&t[0], &m);
	spi_message_add_tail(&t[1], &m);
	spi_message_add_tail(&t[2], &m);

	t_cmd_ns = ktime_get_ns();
	while (retries < 5 && (ret = spi_sync(ts->client, &m)) != 0) {
		retries++;
		nvt_spi_retry_delay();
	}
	mutex_unlock(&ts->xbuf_lock);
	if (ret < 0)
		goto out_bus;

	sent_cmd = true;
	pipe = nvt_check_fw_status_nopage_fast();
	if (pipe < 0) {
		ret = pipe;
		goto out_bus;
	}
	t_end_ns = ktime_get_ns();
	*out_adc_us = (s64)div64_u64(t_end_ns - t_cmd_ns, 1000ULL);
	*out_pipe = (uint8_t)pipe;
	*out_cmd_ns = (s64)t_cmd_ns;

	{
		u32 ema = READ_ONCE(adc_stat_ema_us);
		u32 poll_step = READ_ONCE(nvt_last_poll_step_us);
		bool post_touch = (atomic_read(&nvt_touch_seq) != pll_last_touch_seq);

		pll_last_touch_seq = atomic_read(&nvt_touch_seq);
		ema = ema ? ((ema * 3 + (u32)*out_adc_us) / 4) : (u32)*out_adc_us;
		WRITE_ONCE(adc_stat_ema_us, ema);

		if (READ_ONCE(adc_phase_align))
			nvt_pll_observe(&nvt_pll, t_cmd_ns, t_end_ns, poll_step, post_touch);

		if (unlikely(READ_ONCE(debug_logs))) {
			struct nvt_pll snap;
			unsigned long flags;
			u32 pct;
			const char *st;

			spin_lock_irqsave(&nvt_pll_lock, flags);
			snap = nvt_pll;
			spin_unlock_irqrestore(&nvt_pll_lock, flags);
			pct = snap.n_tot ? (snap.n_hit * 100U) / snap.n_tot : 0;
			st = (snap.state == PLL_TRACK) ? "TRK" :
			     (snap.state == PLL_ACQ ? "ACQ" : "INI");
			NVT_LOG("adc_rls [%s] adc=%lldus D=%u | T=%lluns e=%lldns k=%u sig=%uus | hit=%u%% (%u/%u)\n",
				st, (long long)*out_adc_us, snap.set_us,
				(unsigned long long)(snap.t_q16 >> PLL_Q),
				(long long)snap.last_e, snap.last_k,
				snap.last_sigma_us, pct, snap.n_hit, snap.n_tot);
		}
	}

	ret = (pipe == 0)
		? nvt_read_mdata_buf(ts->mmap->DIFF_PIPE0_ADDR, ts->mmap->DIFF_BTN_PIPE0_ADDR, nvt_diff_buf)
		: nvt_read_mdata_buf(ts->mmap->DIFF_PIPE1_ADDR, ts->mmap->DIFF_BTN_PIPE1_ADDR, nvt_diff_buf);
out_bus:
	if (sent_cmd && (ret >= 0 || ret == -EAGAIN)) {
		int cleanup_ret = nvt_change_mode(NORMAL_MODE);
		if (cleanup_ret < 0) {
			NVT_ERR("nvt_drift_monitor: failed to restore NORMAL_MODE (%d)\n", cleanup_ret);
			ret = cleanup_ret;
		}
	}
	if (ret < 0)
		return ret;
#if NVT_TOUCH_WDT_RECOVERY
	recovery_cnt = 0;
	spi_err_cnt = 0;
#endif
	return 0;
}

static int nvt_analyze_diff_frame(uint8_t pipe, s64 adc_us, s64 took_us, bool log_sum)
{
	int total = ts->x_num * ts->y_num;
	int i, pos_cnt = 0, neg_cnt = 0, peak_cnt = 0, corrupt_cnt = 0;
	int32_t sum = 0, min_val = INT_MAX, max_val = INT_MIN, avg_val;
	int p_val = READ_ONCE(high_cell_limit);
	int p_pct = clamp(READ_ONCE(high_area_percent), 1, 100);
	int p_avg = READ_ONCE(high_avg_limit);
	int n_val = READ_ONCE(low_cell_limit);
	int n_pct = clamp(READ_ONCE(low_area_percent), 1, 100);
	int n_avg = READ_ONCE(low_avg_limit);
	int pk_hi = READ_ONCE(high_peak_limit);
	int pk_thr = (pk_hi > 0) ? pk_hi : INT_MAX;
	unsigned int pk_cells = clamp_t(unsigned int, READ_ONCE(peak_min_cells), 1U, 576U);
	unsigned int pk_need = clamp_t(unsigned int, READ_ONCE(peak_confirm_count), 1U, 20U);

	for (i = 0; i < total; i++) {
		int32_t v = nvt_diff_buf[i];
		if (unlikely(v < -4096 || v > 4096))
			corrupt_cnt++;
		sum += v;
		if (v < min_val) min_val = v;
		if (v > max_val) max_val = v;
		if (v >= p_val) pos_cnt++;
		if (v <= n_val) neg_cnt++;
		if (v >= pk_thr) peak_cnt++;
	}
	avg_val = sum / total;

	if (corrupt_cnt > 0 || (min_val == max_val && min_val != 0)) {
		diff_peak_streak = 0;
		if (log_sum)
			NVT_ERR("diff_check [CORRUPT] corrupt=%d/%d avg=%d min=%d max=%d pipe=%u adc=%lldus took=%lldus\n",
				corrupt_cnt, total, avg_val, min_val, max_val, pipe, (long long)adc_us, (long long)took_us);
		return -EIO;
	}
	if ((pos_cnt * 100 >= total * p_pct) || (avg_val >= p_avg) ||
	    (neg_cnt * 100 >= total * n_pct) || (avg_val <= n_avg)) {
		diff_peak_streak = 0;
		WRITE_ONCE(nvt_drift_detect_ts, ktime_get());
		if (log_sum)
			NVT_ERR("diff_check [DRIFT] avg=%d min=%d max=%d high=%d/%d low=%d/%d pipe=%u adc=%lldus took=%lldus\n",
				avg_val, min_val, max_val, pos_cnt, total, neg_cnt, total, pipe, (long long)adc_us, (long long)took_us);
		nvt_drift_log_append("diff_check [DRIFT] avg=%d min=%d max=%d high=%d/%d low=%d/%d pipe=%u adc=%lldus took=%lldus\n",
				     avg_val, min_val, max_val, pos_cnt, total, neg_cnt, total, pipe, (long long)adc_us, (long long)took_us);
		return 1;
	}
	if (pk_hi > 0 && peak_cnt >= (int)pk_cells) {
		if (++diff_peak_streak >= pk_need) {
			diff_peak_streak = 0;
			WRITE_ONCE(nvt_drift_detect_ts, ktime_get());
			if (log_sum)
				NVT_ERR("diff_check [PEAK] avg=%d min=%d max=%d pk=%d/%u pipe=%u adc=%lldus took=%lldus\n",
					avg_val, min_val, max_val, peak_cnt, pk_cells, pipe, (long long)adc_us, (long long)took_us);
			nvt_drift_log_append("diff_check [PEAK] avg=%d min=%d max=%d pk=%d/%u pipe=%u adc=%lldus took=%lldus\n",
					     avg_val, min_val, max_val, peak_cnt, pk_cells, pipe, (long long)adc_us, (long long)took_us);
			return 1;
		}
	} else {
		diff_peak_streak = 0;
	}
	if (log_sum)
		NVT_LOG("diff_check [OK] avg=%d min=%d max=%d pipe=%u adc=%lldus took=%lldus\n",
			avg_val, min_val, max_val, pipe, (long long)adc_us, (long long)took_us);
	return 0;
}

static inline bool nvt_can_poll_diff(void)
{
	return READ_ONCE(bTouchIsAwake) && !atomic_read(&nvt_fb_is_blanked) &&
	       !(ts && ts->dev_pm_suspend) && READ_ONCE(drift_monitor_enable) &&
	       atomic_read(&active_fingers) == 0 &&
	       !atomic_read(&recovery_in_progress) &&
	       !atomic_read(&wdt_recovery_pending);
}

static void nvt_diff_check_func(struct work_struct *work)
{
	unsigned int idle_ms = clamp_t(unsigned int, READ_ONCE(idle_interval_ms), 500U, 60000U);
	unsigned long next_delay = msecs_to_jiffies(idle_ms);
	int status = 0;
	bool log_sum = READ_ONCE(debug_logs), did_read = false;
	uint8_t pipe = 0;
	s64 adc_us = 0;
	ktime_t t0;
	int seq_before = atomic_read(&nvt_touch_seq);
	int fw_gen = atomic_read(&nvt_fw_gen);

	if (!nvt_can_poll_diff())
		return;

	if (fw_gen != pll_fw_gen_seen) {
		unsigned long flags;
		pll_fw_gen_seen = fw_gen;
		spin_lock_irqsave(&nvt_pll_lock, flags);
		pll_reacq(&nvt_pll);
		spin_unlock_irqrestore(&nvt_pll_lock, flags);
		WRITE_ONCE(adc_stat_ema_us, 0);
	}

	{
		s64 target_ns = 0, t_try, t_locked, t_cmd_ns = 0, rem;
		u32 wait_us, lead_us, poll_us, first_us;

		if (READ_ONCE(adc_phase_align)) {
			if (READ_ONCE(nvt_pll.state) == PLL_TRACK) {
				first_us = 2650;
				poll_us = 100;
			} else {
				first_us = 2400;
				poll_us = 200;
			}
			WRITE_ONCE(adc_first_wait_us, first_us);
			WRITE_ONCE(adc_poll_wait_us, poll_us);

			wait_us = nvt_pll_wait_us(&nvt_pll, ktime_get_ns(), &target_ns);
			lead_us = (u32)div64_s64(READ_ONCE(nvt_pll.lead_ns), 1000);
			if (target_ns > 0 && wait_us > lead_us + 500) {
				u32 slp = wait_us - lead_us - 300;
				if (unlikely(log_sum))
					NVT_LOG("adc_rls [WAIT] coarse=%uus lead=%uus | T=%lluns D=%u\n",
						slp, lead_us, (unsigned long long)(nvt_pll.t_q16 >> PLL_Q), nvt_pll.set_us);
				usleep_range(slp, slp + 150);
			}
			if (!nvt_can_poll_diff() || atomic_read(&nvt_touch_seq) != seq_before)
				return;
		}

		if (target_ns > 0) {
			rem = target_ns - ktime_get_ns();
			if (rem > 300000 && rem < 2000000) {
				u32 fine = (u32)div64_s64(rem, 1000) - 200;
				usleep_range(fine, fine + 80);
			}
			if (!nvt_can_poll_diff() || atomic_read(&nvt_touch_seq) != seq_before)
				return;
		}

		t0 = ktime_get();
		t_try = ktime_get_ns();
		if (target_ns > 0) {
			if (!mutex_trylock(&ts->lock)) {
				mutex_lock(&ts->lock);
				target_ns = 0;
			}
		} else {
			mutex_lock(&ts->lock);
		}
		t_locked = ktime_get_ns();

		if (nvt_can_poll_diff() && atomic_read(&nvt_touch_seq) == seq_before) {
			if (target_ns > 0) {
				rem = target_ns - ktime_get_ns();
				if (rem > 0 && rem <= PLL_SPIN_MAX_NS && !need_resched()) {
					preempt_disable();
					while (ktime_get_ns() < target_ns)
						cpu_relax();
					preempt_enable();
				}
			}
			if (gpio_is_valid(ts->irq_gpio) && gpio_get_value(ts->irq_gpio)) {
				status = -EAGAIN;
			} else {
				atomic_set(&nvt_diff_probe_in_progress, 1);
				status = nvt_read_diff_frame_locked(&pipe, &adc_us, &t_cmd_ns);
				atomic_set(&nvt_diff_probe_in_progress, 0);
				did_read = true;
			}
		}
		mutex_unlock(&ts->lock);
		if (did_read && t_cmd_ns > t_locked)
			nvt_pll_note_timing(&nvt_pll, t_locked - t_try, t_cmd_ns - t_locked);
		nvt_drain_irq_line();
	}
	{
		bool force_reset = false;
		unsigned int eff_idle_ms = READ_ONCE(adc_phase_align)
			? nvt_pll_interval_ms(&nvt_pll, idle_ms)
			: idle_ms;

		if (did_read) {
			if (status == 0) {
				if (atomic_read(&active_fingers) > 0 ||
				    (gpio_is_valid(ts->irq_gpio) && gpio_get_value(ts->irq_gpio))) {
					diff_peak_streak = 0;
					status = -EAGAIN;
				} else {
					status = nvt_analyze_diff_frame(pipe, adc_us, ktime_us_delta(ktime_get(), t0), log_sum);
				}
			} else {
				diff_peak_streak = 0;
				if (status == -EIO || status == -ETIMEDOUT) {
					force_reset = true;
					WRITE_ONCE(nvt_drift_detect_ts, ktime_get());
					status = 1;
				}
			}
		}
		if (status == -EBUSY || status == -EAGAIN) {
			next_delay = msecs_to_jiffies(clamp_t(unsigned int, READ_ONCE(delay_after_touch_ms), 50U, 10000U));
		} else if (status < 0) {
			if (log_sum)
				NVT_ERR("nvt_drift_monitor: measurement invalid (%d), skipping recovery\n", status);
			next_delay = msecs_to_jiffies(2000);
		} else if (status > 0) {
			if (atomic_read(&active_fingers) > 0 ||
			    (gpio_is_valid(ts->irq_gpio) && gpio_get_value(ts->irq_gpio))) {
				next_delay = msecs_to_jiffies(clamp_t(unsigned int, READ_ONCE(delay_after_touch_ms), 50U, 10000U));
			} else {
				int rec_ret = nvt_do_fw_recovery(force_reset);

			if (rec_ret == 0) {
				unsigned long flags;
				diff_recovery_fail_cnt = 0;
				spin_lock_irqsave(&nvt_pll_lock, flags);
				pll_reacq(&nvt_pll);
				spin_unlock_irqrestore(&nvt_pll_lock, flags);
				WRITE_ONCE(adc_stat_ema_us, 0);
				pll_fw_gen_seen = atomic_read(&nvt_fw_gen);
				next_delay = msecs_to_jiffies(eff_idle_ms);
			} else if (rec_ret == -EBUSY || rec_ret == -EAGAIN) {
				next_delay = msecs_to_jiffies(clamp_t(unsigned int, READ_ONCE(recovery_backoff_ms), 100U, 2000U));
			} else if (diff_recovery_fail_cnt < 2) {
				diff_recovery_fail_cnt++;
				next_delay = msecs_to_jiffies(200);
				} else {
					diff_recovery_fail_cnt = 0;
					next_delay = msecs_to_jiffies(eff_idle_ms);
				}
			}
		} else {
			next_delay = msecs_to_jiffies(eff_idle_ms);
		}
	}
	if (nvt_can_poll_diff() && nvt_diff_check_wq &&
	    atomic_read(&nvt_touch_seq) == seq_before)
		mod_delayed_work(nvt_diff_check_wq, &nvt_diff_check_work, next_delay);
}
#endif /* #if NVT_TOUCH_DIFF_CHECK */

#if NVT_TOUCH_WDT_RECOVERY
static void nvt_wdt_recovery_work_func(struct work_struct *work)
{
	struct workqueue_struct *wq = READ_ONCE(nvt_wdt_recovery_wq);
	int ret = nvt_do_fw_recovery(true);
	bool can_retry = bTouchIsAwake && !(ts && ts->dev_pm_suspend);
	unsigned int retry_ms;

#if NVT_TOUCH_DIFF_CHECK
	can_retry = can_retry && !atomic_read(&nvt_fb_is_blanked);
#endif
	can_retry = can_retry && wq && wq == READ_ONCE(nvt_wdt_recovery_wq);

	/* Preserve requests blocked by another recovery or the retry backoff. */
	if (can_retry && (ret == -EBUSY || ret == -EAGAIN)) {
		retry_ms = clamp_t(unsigned int, READ_ONCE(recovery_backoff_ms),
				   100U, 2000U);
		mod_delayed_work(wq, &nvt_wdt_recovery_work,
				 msecs_to_jiffies(retry_ms));
		return;
	}

	/* A failed reload gets one bounded follow-up attempt. */
	if (can_retry && ret < 0 && wdt_recovery_retry_count < 1) {
		wdt_recovery_retry_count++;
		retry_ms = clamp_t(unsigned int, READ_ONCE(recovery_backoff_ms),
				   100U, 2000U);
		mod_delayed_work(wq, &nvt_wdt_recovery_work,
				 msecs_to_jiffies(retry_ms));
		return;
	}

	wdt_recovery_retry_count = 0;
	atomic_set(&wdt_recovery_pending, 0);

#if NVT_TOUCH_DIFF_CHECK
	if (nvt_can_poll_diff() && nvt_diff_check_wq)
		mod_delayed_work(nvt_diff_check_wq, &nvt_diff_check_work,
				 msecs_to_jiffies(min_t(unsigned int,
					 READ_ONCE(idle_interval_ms), 1000U)));
#endif
}

static uint8_t nvt_wdt_fw_recovery(uint8_t *point_data)
{
	uint32_t recovery_cnt_max = 2;
	uint8_t recovery_enable = false;
	uint8_t i;

	recovery_cnt++;

	for (i = 1; i < 7; i++) {
		if ((point_data[i] != 0xFD) && (point_data[i] != 0xFE) &&
		    (point_data[i] != 0x7E) && (point_data[i] != 0x7F)) {
			recovery_cnt = 0;
			break;
		}
	}

	if (recovery_cnt > recovery_cnt_max) {
		recovery_enable = true;
		recovery_cnt = 0;
	}

	return recovery_enable;
}
#endif

static void nvt_release_all_fingers(void)
{
	int i;

#if MT_PROTOCOL_B
	for (i = 0; i < ts->max_touch_num; i++) {
		input_mt_slot(ts->input_dev, i);
		input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
	}
#else
	input_mt_sync(ts->input_dev);
#endif
	input_report_key(ts->input_dev, BTN_TOUCH, 0);
	input_sync(ts->input_dev);
	atomic_set(&active_fingers, 0);
	memset(nvt_slot_live, 0, sizeof(nvt_slot_live));
	memset(nvt_slot_miss, 0, sizeof(nvt_slot_miss));
	cancel_delayed_work(&nvt_lift_confirm_work);
}

static void nvt_touch_idle_finalize_locked(void)
{
#if NVT_TOUCH_DIFF_CHECK
	nvt_pll_touch_end(&nvt_pll);
	if (nvt_diff_check_wq && nvt_can_poll_diff())
		mod_delayed_work(nvt_diff_check_wq, &nvt_diff_check_work,
				 msecs_to_jiffies(clamp_t(unsigned int,
					 READ_ONCE(delay_after_touch_ms), 50U, 10000U)));
#endif
}

static void nvt_lift_confirm_work_func(struct work_struct *work)
{
	int i, live = 0, prev;
	bool changed = false;

	mutex_lock(&ts->lock);
	if (!bTouchIsAwake)
		goto out;

	for (i = 0; i < ts->max_touch_num; i++) {
		if (nvt_slot_live[i] && nvt_slot_miss[i]) {
			nvt_slot_live[i] = 0;
			nvt_slot_miss[i] = 0;
			input_mt_slot(ts->input_dev, i);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
			changed = true;
		}
		if (nvt_slot_live[i])
			live++;
	}
	if (changed) {
		input_report_key(ts->input_dev, BTN_TOUCH, live > 0);
		input_sync(ts->input_dev);
	}
	prev = atomic_xchg(&active_fingers, live);
	if (prev > 0 && live == 0)
		nvt_touch_idle_finalize_locked();
out:
	mutex_unlock(&ts->lock);
}

#define POINT_DATA_LEN 65
static int32_t nvt_process_touch_packet_locked(void)
{
	int32_t ret = -1;
	uint8_t point_data[POINT_DATA_LEN + 1 + DUMMY_BYTES] = {0};
	uint32_t position = 0;
	uint32_t input_x = 0;
	uint32_t input_y = 0;
	uint8_t input_id = 0;
#if MT_PROTOCOL_B
	uint8_t press_id[TOUCH_MAX_FINGER_NUM] = {0};
#endif
	int32_t i = 0;
	int32_t finger_cnt = 0;
	int32_t held_cnt = 0;
	int32_t live_cnt = 0;
	unsigned int grace = READ_ONCE(touch_lift_grace_ms);

	ret = nvt_ts_read_touch_packet(ts->client, point_data, POINT_DATA_LEN + 1);
	if (unlikely(ret < 0)) {
		bool had_fingers = atomic_read(&active_fingers) > 0;
		bool sched_rec = false;
		if (READ_ONCE(debug_logs))
			NVT_ERR("CTP_SPI_READ failed.(%d)\n", ret);
#if NVT_TOUCH_WDT_RECOVERY
		if (++spi_err_cnt >= 3) {
			spi_err_cnt = 0;
			if (READ_ONCE(debug_logs))
				NVT_ERR("SPI consecutive errors, scheduling async recovery\n");
			sched_rec = nvt_queue_wdt_recovery() ||
				    atomic_read(&wdt_recovery_pending);
		}
#endif
#if NVT_TOUCH_DIFF_CHECK
		if (!sched_rec && had_fingers && bTouchIsAwake &&
		    !atomic_read(&nvt_fb_is_blanked) && !(ts && ts->dev_pm_suspend) &&
		    READ_ONCE(drift_monitor_enable) && nvt_diff_check_wq)
			mod_delayed_work(nvt_diff_check_wq, &nvt_diff_check_work,
					 msecs_to_jiffies(clamp_t(unsigned int, READ_ONCE(delay_after_touch_ms), 50U, 10000U)));
#endif
		goto XFER_ERROR;
	}
#if NVT_TOUCH_WDT_RECOVERY
	spi_err_cnt = 0;
	if (nvt_wdt_fw_recovery(point_data)) {
		NVT_ERR("WDT pattern confirmed, scheduling async recovery\n");
		if (!nvt_queue_wdt_recovery() && !atomic_read(&wdt_recovery_pending))
			nvt_release_all_fingers();
		goto XFER_ERROR;
	}
#endif

#if NVT_TOUCH_ESD_PROTECT
	if (nvt_fw_recovery(point_data)) {
		NVT_ERR("ESD 0x77 handshake detected, scheduling async recovery\n");
		nvt_esd_check_enable(true);
#if NVT_TOUCH_WDT_RECOVERY
		if (!nvt_queue_wdt_recovery() && !atomic_read(&wdt_recovery_pending))
			nvt_release_all_fingers();
#else
		nvt_release_all_fingers();
#endif
		goto XFER_ERROR;
	}
#endif

#if WAKEUP_GESTURE
	if (unlikely(bTouchIsAwake == 0)) {
		input_id = (uint8_t)(point_data[1] >> 3);
		nvt_ts_wakeup_gesture_report(input_id, point_data);
		return 0;
	}
#endif

	for (i = 0; i < ts->max_touch_num; i++) {
		position = 1 + 6 * i;
		input_id = (uint8_t) (point_data[position] >> 3);

		if ((input_id == 0) || (input_id > ts->max_touch_num))
			continue;

		if (likely(((point_data[position] & 0x07) == 0x01) ||
			   ((point_data[position] & 0x07) == 0x02))) {
#if NVT_TOUCH_ESD_PROTECT
			irq_timer = jiffies;
#endif
			input_x = (uint32_t) (point_data[position + 1] << 4) + (uint32_t) (point_data[position + 3] >> 4);
			input_y = (uint32_t) (point_data[position + 2] << 4) + (uint32_t) (point_data[position + 3] & 0x0F);

#if MT_PROTOCOL_B
			press_id[input_id - 1] = 1;
			nvt_slot_live[input_id - 1] = 1;
			nvt_slot_miss[input_id - 1] = 0;
			input_mt_slot(ts->input_dev, input_id - 1);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, true);
#else
			input_report_abs(ts->input_dev, ABS_MT_TRACKING_ID, input_id - 1);
			input_report_key(ts->input_dev, BTN_TOUCH, 1);
#endif

			input_report_abs(ts->input_dev, ABS_MT_POSITION_X, input_x);
			input_report_abs(ts->input_dev, ABS_MT_POSITION_Y, input_y);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, TOUCH_FORCE_NUM);

#if !(MT_PROTOCOL_B)
			input_mt_sync(ts->input_dev);
#endif

			finger_cnt++;
		}
	}

#if MT_PROTOCOL_B
	for (i = 0; i < ts->max_touch_num; i++) {
		if (press_id[i] || !nvt_slot_live[i])
			continue;
		if (grace && nvt_slot_miss[i] == 0) {
			nvt_slot_miss[i] = 1;
			held_cnt++;
			continue;
		}
		nvt_slot_live[i] = 0;
		nvt_slot_miss[i] = 0;
		input_mt_slot(ts->input_dev, i);
		input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
	}
	live_cnt = finger_cnt + held_cnt;
	input_report_key(ts->input_dev, BTN_TOUCH, (live_cnt > 0));
#else
	live_cnt = finger_cnt;
	if (finger_cnt == 0) {
		input_report_key(ts->input_dev, BTN_TOUCH, 0);
		input_mt_sync(ts->input_dev);
	}
#endif

#if NVT_TOUCH_DIFF_CHECK
	{
		int prev_fingers = atomic_xchg(&active_fingers, live_cnt);

		if (finger_cnt > 0)
			atomic_inc(&nvt_touch_seq);

		if (nvt_diff_check_wq) {
			if (live_cnt > 0)
				cancel_delayed_work(&nvt_diff_check_work);
			else if (prev_fingers > 0)
				nvt_touch_idle_finalize_locked();
		}
	}
#else
	atomic_set(&active_fingers, live_cnt);
#endif

	if (held_cnt > 0)
		mod_delayed_work(system_wq, &nvt_lift_confirm_work,
				 msecs_to_jiffies(grace ? grace : 12U));
	else
		cancel_delayed_work(&nvt_lift_confirm_work);

#if NVT_TOUCH_ESD_PROTECT
	if (finger_cnt > 0)
		atomic_set(&irq_empty_cnt, 0);
	else
		atomic_inc(&irq_empty_cnt);
#endif

#if TOUCH_KEY_NUM > 0
	if (point_data[61] == 0xF8) {
#if NVT_TOUCH_ESD_PROTECT
		irq_timer = jiffies;
#endif
		for (i = 0; i < ts->max_button_num; i++) {
			input_report_key(ts->input_dev, touch_key_array[i], ((point_data[62] >> i) & 0x01));
		}
	} else {
		for (i = 0; i < ts->max_button_num; i++) {
			input_report_key(ts->input_dev, touch_key_array[i], 0);
		}
	}
#endif

	input_sync(ts->input_dev);
	return 0;

XFER_ERROR:
	return ret < 0 ? ret : -EIO;
}

static void nvt_drain_irq_line_locked(void)
{
	int guard = 0;

	if (!gpio_is_valid(ts->irq_gpio))
		return;

	while (bTouchIsAwake && gpio_get_value(ts->irq_gpio) && guard++ < 8) {
		if (nvt_process_touch_packet_locked() < 0)
			break;
	}
}

static void nvt_drain_irq_line(void)
{
	if (!gpio_is_valid(ts->irq_gpio) || !gpio_get_value(ts->irq_gpio))
		return;

	mutex_lock(&ts->lock);
	nvt_drain_irq_line_locked();
	mutex_unlock(&ts->lock);
}

static irqreturn_t nvt_ts_work_func(int irq, void *data)
{
#if WAKEUP_GESTURE
#ifdef CONFIG_PM
	if (ts->dev_pm_suspend && ts->is_gesture_mode) {
		int32_t ret = wait_for_completion_timeout(&ts->dev_pm_suspend_completion, msecs_to_jiffies(700));
		if (!ret) {
			NVT_ERR("system(spi bus) can't finished resuming procedure, skip it");
			return IRQ_HANDLED;
		}
	}
#endif
#endif

	mutex_lock(&ts->lock);
	(void)nvt_process_touch_packet_locked();
	nvt_drain_irq_line_locked();
	mutex_unlock(&ts->lock);

	return IRQ_HANDLED;
}


/*******************************************************
Description:
	Novatek touchscreen check chip version trim function.

return:
	Executive outcomes. 0---NVT IC. -1---not NVT IC.
*******************************************************/
static int8_t nvt_ts_check_chip_ver_trim(void)
{
	uint8_t buf[8] = {0};
	int32_t retry = 0;
	int32_t list = 0;
	int32_t i = 0;
	int32_t found_nvt_chip = 0;
	int32_t ret = -1;

	//---Check for 5 times---
	for (retry = 5; retry > 0; retry--) {

		ret = nvt_bootloader_reset();
		if (ret < 0)
			continue;

		ret = nvt_set_page(0x1F64E);
		if (ret < 0)
			continue;

		buf[0] = 0x4E;
		buf[1] = 0x00;
		buf[2] = 0x00;
		buf[3] = 0x00;
		buf[4] = 0x00;
		buf[5] = 0x00;
		buf[6] = 0x00;
		ret = CTP_SPI_READ(ts->client, buf, 7);
		if (ret < 0)
			continue;
		NVT_LOG("buf[1]=0x%02X, buf[2]=0x%02X, buf[3]=0x%02X, buf[4]=0x%02X, buf[5]=0x%02X, buf[6]=0x%02X\n",
			buf[1], buf[2], buf[3], buf[4], buf[5], buf[6]);

		// compare read chip id on supported list
		for (list = 0; list < (sizeof(trim_id_table) / sizeof(struct nvt_ts_trim_id_table)); list++) {
			found_nvt_chip = 0;

			// compare each byte
			for (i = 0; i < NVT_ID_BYTE_MAX; i++) {
				if (trim_id_table[list].mask[i]) {
					if (buf[i + 1] != trim_id_table[list].id[i])
						break;
				}
			}

			if (i == NVT_ID_BYTE_MAX) {
				found_nvt_chip = 1;
			}

			if (found_nvt_chip) {
				NVT_LOG("This is NVT touch IC\n");
				ts->mmap = trim_id_table[list].mmap;
				ts->carrier_system = trim_id_table[list].hwinfo->carrier_system;
				ts->hw_crc = trim_id_table[list].hwinfo->hw_crc;
				ret = 0;
				goto out;
			} else {
				ts->mmap = NULL;
				ret = -1;
			}
		}

		usleep_range(10000, 11000);
	}

out:
	return ret;
}

#if WAKEUP_GESTURE
/*******************************************************
Description:
	Novatek touchscreen driver get regulator function.

return:
	Executive outcomes. 0---succeed. negative---failed
*******************************************************/
static int32_t nvt_ts_get_regulator(bool get)
{
	int32_t ret = 0;

	NVT_LOG("get/put regulator : %d \n", get);

	if (!get) {
		goto put_regulator;
	}

	ts->pwr_vdd = regulator_get(&ts->client->dev, "touch_vddio");
	if (IS_ERR_OR_NULL(ts->pwr_vdd)) {
		ret = PTR_ERR(ts->pwr_vdd);
		NVT_ERR("Failed to get vdd regulator");
		goto put_regulator;
	} else {
        if (regulator_count_voltages(ts->pwr_vdd) > 0) {
            ret = regulator_set_voltage(ts->pwr_vdd,
                                        1800000,
                                        1800000);
            if (ret) {
                NVT_ERR("vddio regulator set_vtg failed,ret=%d", ret);
                goto put_regulator;
            }
        }
	}

	ts->pwr_lab = regulator_get(&ts->client->dev, "touch_lab");
	if (IS_ERR_OR_NULL(ts->pwr_lab)) {
		ret = PTR_ERR(ts->pwr_lab);
		NVT_ERR("Failed to get lab regulator");
		goto put_regulator;
	}

	ts->pwr_ibb = regulator_get(&ts->client->dev, "touch_ibb");
	if (IS_ERR_OR_NULL(ts->pwr_ibb)) {
		ret = PTR_ERR(ts->pwr_ibb);
		NVT_ERR("Failed to get ibb regulator");
		goto put_regulator;
	}

	return 0;

put_regulator:
	if (ts->pwr_vdd) {
		regulator_put(ts->pwr_vdd);
		ts->pwr_vdd = NULL;
	}

	if (ts->pwr_lab) {
		regulator_put(ts->pwr_lab);
		ts->pwr_lab = NULL;
	}

	if (ts->pwr_ibb) {
		regulator_put(ts->pwr_ibb);
		ts->pwr_ibb = NULL;
	}

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen driver enable regulator function.

return:
	Executive outcomes. 0---succeed. negative---failed
*******************************************************/
static int32_t nvt_ts_enable_regulator(bool en)
{
	static bool status = false;
	int32_t ret = 0;

	if (status == en) {
		NVT_LOG("Already %s touch regulator", en?"enable":"disable");
		return 0;
	}
	status = en;
	NVT_LOG("%s touch regulator", en?"enable":"disable");

	if (!en) {
		goto disable_ibb_regulator;
	}

	if (ts->pwr_vdd) {
		ret = regulator_enable(ts->pwr_vdd);
		if (ret < 0) {
			NVT_ERR("Failed to enable vdd regulator");
			goto exit;
		}
	}

	if (ts->pwr_lab) {
		ret = regulator_enable(ts->pwr_lab);
		if (ret < 0) {
			NVT_ERR("Failed to enable lab regulator");
			goto disable_vdd_regulator;
		}
	}

	if (ts->pwr_ibb) {
		ret = regulator_enable(ts->pwr_ibb);
		if (ret < 0) {
			NVT_ERR("Failed to enable ibb regulator");
			goto disable_lab_regulator;
		}
	}

	return 0;

disable_ibb_regulator:
	if (ts->pwr_ibb)
		regulator_disable(ts->pwr_ibb);

disable_lab_regulator:
	if (ts->pwr_lab)
		regulator_disable(ts->pwr_lab);

disable_vdd_regulator:
	if (ts->pwr_vdd)
		regulator_disable(ts->pwr_vdd);

exit:
	return ret;
}
#endif

#if LCT_TP_WORK_EN
int lct_nvt_tp_work_callback(bool en)
{
	nvt_irq_enable(en);
	if (!en) {
		mutex_lock(&ts->lock);
		nvt_release_all_fingers();
		mutex_unlock(&ts->lock);
	}
	set_lct_tp_work_status(en);
	NVT_LOG("%s Touchpad\n", en?"Enable":"Disable");
	return 0;
}
#endif

#if LCT_TP_GRIP_AREA_EN
static int lct_tp_get_screen_angle_callback(void)
{
	uint8_t tmp[8] = {0};
	int32_t ret = -EIO;
	uint8_t edge_reject_switch;

	if (!bTouchIsAwake) {
		NVT_ERR("tp is suspended\n");
		return ret;
	}

	NVT_LOG("++\n");

	msleep(35);
	mutex_lock(&ts->lock);
	if (!bTouchIsAwake) {
		mutex_unlock(&ts->lock);
		return -EBUSY;
	}

	//--set xdata index to EVENT_BUF_ADDR ---
	ret = nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HOST_CMD);
	if (ret < 0) {
		NVT_ERR("Set event buffer index fail!\n");
		goto out;
	}

	tmp[0] = 0x5C;
	tmp[1] = 0x00;
	ret = CTP_SPI_READ(ts->client, tmp, 2);
	if (ret < 0) {
		NVT_ERR("Read edge reject switch status fail!\n");
		goto out;
	}

	edge_reject_switch = ((tmp[1] >> 5) & 0x03);
	switch (edge_reject_switch) {
	case 1: ret = 0; break;
	case 2: ret = 270; break;
	case 3: ret = 90; break;
	default: break;
	}
	NVT_LOG("edge_reject_switch = %d, angle = %d\n", edge_reject_switch, ret);

out:
	mutex_unlock(&ts->lock);
	NVT_LOG("--\n");
	return ret;
}

static int lct_tp_set_screen_angle_callback(int angle)
{
	uint8_t tmp[3];
	int ret = -EIO;

	if (!bTouchIsAwake) {
		NVT_ERR("tp is suspended\n");
		return ret;
	}

	NVT_LOG("++\n");

	mutex_lock(&ts->lock);

	//--set xdata index to EVENT_BUF_ADDR ---
	ret = nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HOST_CMD);
	if (ret < 0) {
		NVT_ERR("Set event buffer index fail!\n");
		goto out;
	}

	tmp[0] = EVENT_MAP_HOST_CMD;
	if (angle == 90) {
		tmp[1] = 0xBC;
	} else if (angle == 270) {
		tmp[1] = 0xBB;
	} else {
		tmp[1] = 0xBA;
	}
	ret = CTP_SPI_WRITE(ts->client, tmp, 2);
	if (ret < 0) {
		NVT_LOG("i2c read error!\n");
		goto out;
	}
	ret = 0;

out:
	mutex_unlock(&ts->lock);
	NVT_LOG("--\n");
	return ret;
}
#endif

/*******************************************************
Description:
	Novatek touchscreen driver probe function.

return:
	Executive outcomes. 0---succeed. negative---failed
*******************************************************/
static int32_t nvt_ts_probe(struct spi_device *client)
{
	int32_t ret = 0;
#if ((TOUCH_KEY_NUM > 0) || WAKEUP_GESTURE)
	int32_t retry = 0;
#endif

	NVT_LOG("start\n");

	ts = kzalloc(sizeof(struct nvt_ts_data), GFP_KERNEL);
	if (IS_ERR_OR_NULL(ts)) {
		NVT_ERR("failed to allocated memory for nvt ts data\n");
		return -ENOMEM;
	}

	ts->xbuf = (uint8_t *)kzalloc((NVT_TRANSFER_LEN+1), GFP_KERNEL | GFP_DMA);
	if(IS_ERR_OR_NULL(ts->xbuf)) {
		NVT_ERR("kzalloc for xbuf failed!\n");
		if (ts) {
			kfree(ts);
			ts = NULL;
		}
		return -ENOMEM;
	}

#ifdef CHECK_TOUCH_VENDOR
	ts->touch_vendor_id = touch_vendor_id;
	switch(ts->touch_vendor_id) {
	case TP_VENDOR_DJN:
		memcpy(ts->boot_update_firmware_name, BOOT_UPDATE_DJN_FIRMWARE_NAME, sizeof(BOOT_UPDATE_DJN_FIRMWARE_NAME));
		memcpy(ts->mp_update_firmware_name, MP_UPDATE_DJN_FIRMWARE_NAME, sizeof(MP_UPDATE_DJN_FIRMWARE_NAME));
		break;

	case TP_VENDOR_HLT:
		memcpy(ts->boot_update_firmware_name, BOOT_UPDATE_HLT_FIRMWARE_NAME, sizeof(BOOT_UPDATE_HLT_FIRMWARE_NAME));
		memcpy(ts->mp_update_firmware_name, MP_UPDATE_HLT_FIRMWARE_NAME, sizeof(MP_UPDATE_HLT_FIRMWARE_NAME));
		break;

	case TP_VENDOR_EBBG:
		memcpy(ts->boot_update_firmware_name, BOOT_UPDATE_EBBG_FIRMWARE_NAME, sizeof(BOOT_UPDATE_EBBG_FIRMWARE_NAME));
		memcpy(ts->mp_update_firmware_name, MP_UPDATE_EBBG_FIRMWARE_NAME, sizeof(MP_UPDATE_EBBG_FIRMWARE_NAME));
		break;
	case TP_VENDOR_XNL:
		memcpy(ts->boot_update_firmware_name, BOOT_UPDATE_XNL_FIRMWARE_NAME, sizeof(BOOT_UPDATE_XNL_FIRMWARE_NAME));
		break;



	default:
		goto err_vendor_check;
	}
#else
	memcpy(ts->boot_update_firmware_name, BOOT_UPDATE_FIRMWARE_NAME, sizeof(BOOT_UPDATE_FIRMWARE_NAME));
	memcpy(ts->mp_update_firmware_name, MP_UPDATE_FIRMWARE_NAME, sizeof(MP_UPDATE_FIRMWARE_NAME));
#endif

	ts->client = client;
	spi_set_drvdata(client, ts);

	//---prepare for spi parameter---
	if (ts->client->master->flags & SPI_MASTER_HALF_DUPLEX) {
		NVT_ERR("Full duplex not supported by master\n");
		ret = -EIO;
		goto err_ckeck_full_duplex;
	}
	ts->client->bits_per_word = 8;
	ts->client->mode = SPI_MODE_0;

#ifdef CONFIG_MTK_SPI
    /* old usage of MTK spi API */
    memcpy(&ts->spi_ctrl, &spi_ctrdata, sizeof(struct mt_chip_conf));
    ts->client->controller_data = (void *)&ts->spi_ctrl;
#endif

#ifdef CONFIG_SPI_MT65XX
    /* new usage of MTK spi API */
    memcpy(&ts->spi_ctrl, &spi_ctrdata, sizeof(struct mtk_chip_config));
    ts->client->controller_data = (void *)&ts->spi_ctrl;
#endif
	if (ts->client->max_speed_hz < 10000000) {
		u32 dts_speed_hz = ts->client->max_speed_hz;
		ts->client->max_speed_hz = 10000000;
		ret = spi_setup(ts->client);
		if (ret < 0) {
			ts->client->max_speed_hz = dts_speed_hz;
			ret = spi_setup(ts->client);
		}
	} else {
		ret = spi_setup(ts->client);
	}
	if (ret < 0) {
		NVT_ERR("Failed to perform SPI setup\n");
		goto err_spi_setup;
	}
	NVT_LOG("mode=%d, max_speed_hz=%d\n", ts->client->mode, ts->client->max_speed_hz);

	//---parse dts---
	ret = nvt_parse_dt(&client->dev);
	if (ret) {
		NVT_ERR("device-tree parsing failed (%d)\n", ret);
		goto err_spi_setup;
	}

	//---config regulator---
#if WAKEUP_GESTURE
	ret = nvt_ts_get_regulator(true);
	if (ret < 0) {
		NVT_ERR("Failed to get register\n");
		goto err_get_regulator;
	}

	ret = nvt_ts_enable_regulator(false);//default disable regulator
	if (ret < 0) {
		NVT_ERR("Failed to enable regulator\n");
		goto err_enable_regulator;
	}
#endif

	//---request and config GPIOs---
	ret = nvt_gpio_config(ts);
	if (ret) {
		NVT_ERR("gpio config error!\n");
		goto err_gpio_config_failed;
	}

	mutex_init(&ts->lock);
	mutex_init(&ts->xbuf_lock);

	//---eng reset before TP_RESX high
	nvt_eng_reset();

#if NVT_TOUCH_SUPPORT_HW_RST
	gpio_set_value(ts->reset_gpio, 0);
	usleep_range(1000, 1200);
	gpio_set_value(ts->reset_gpio, 1);
#endif

	// need 10ms delay after POR(power on reset)
	usleep_range(10000, 11000);

	//---check chip version trim---
	ret = nvt_ts_check_chip_ver_trim();
	if (ret) {
		NVT_ERR("chip is not identified\n");
		ret = -EINVAL;
		goto err_chipvertrim_failed;
	}

	ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
	ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;

	//---allocate input device---
	ts->input_dev = input_allocate_device();
	if (ts->input_dev == NULL) {
		NVT_ERR("allocate input device failed\n");
		ret = -ENOMEM;
		goto err_input_dev_alloc_failed;
	}

	ts->max_touch_num = TOUCH_MAX_FINGER_NUM;

#if TOUCH_KEY_NUM > 0
	ts->max_button_num = TOUCH_KEY_NUM;
#endif

	ts->int_trigger_type = INT_TRIGGER_TYPE;


	//---set input device info.---
	ts->input_dev->evbit[0] = BIT_MASK(EV_SYN) | BIT_MASK(EV_KEY) | BIT_MASK(EV_ABS) ;
	ts->input_dev->keybit[BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH);
	ts->input_dev->propbit[0] = BIT(INPUT_PROP_DIRECT);

#if MT_PROTOCOL_B
	input_mt_init_slots(ts->input_dev, ts->max_touch_num, INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
#endif

	input_set_abs_params(ts->input_dev, ABS_MT_PRESSURE, 0, TOUCH_FORCE_NUM, 0, 0);    //pressure = TOUCH_FORCE_NUM

#if TOUCH_MAX_FINGER_NUM > 1
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);    //area = 255

	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_X, 0, ts->abs_x_max - 1, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_Y, 0, ts->abs_y_max - 1, 0, 0);
#if MT_PROTOCOL_B
	// no need to set ABS_MT_TRACKING_ID, input_mt_init_slots() already set it
#else
	input_set_abs_params(ts->input_dev, ABS_MT_TRACKING_ID, 0, ts->max_touch_num, 0, 0);
#endif //MT_PROTOCOL_B
#endif //TOUCH_MAX_FINGER_NUM > 1

#if TOUCH_KEY_NUM > 0
	for (retry = 0; retry < ts->max_button_num; retry++) {
		input_set_capability(ts->input_dev, EV_KEY, touch_key_array[retry]);
	}
#endif

#if WAKEUP_GESTURE
	ts->input_dev->event =nvt_gesture_switch;
	for (retry = 0; retry < ARRAY_SIZE(gesture_key_array); retry++) {
		input_set_capability(ts->input_dev, EV_KEY, gesture_key_array[retry]);
	}
#endif

	strlcpy(ts->phys, "input/ts", sizeof(ts->phys));
	ts->input_dev->name = NVT_TS_NAME;
	ts->input_dev->phys = ts->phys;
	ts->input_dev->id.bustype = BUS_SPI;

	//---register input device---
	ret = input_register_device(ts->input_dev);
	if (ret) {
		NVT_ERR("register input device (%s) failed. ret=%d\n", ts->input_dev->name, ret);
		goto err_input_register_device_failed;
	}

	//---set int-pin & request irq---
#ifdef CONFIG_PM
	ts->dev_pm_suspend = false;
	init_completion(&ts->dev_pm_suspend_completion);
#endif
	client->irq = gpio_to_irq(ts->irq_gpio);
	if (client->irq) {
		NVT_LOG("int_trigger_type=%d\n", ts->int_trigger_type);
		ts->irq_enabled = true;
		ret = request_threaded_irq(client->irq, NULL, nvt_ts_work_func,
				ts->int_trigger_type | IRQF_ONESHOT, NVT_SPI_NAME, ts);
		if (ret != 0) {
			NVT_ERR("request irq failed. ret=%d\n", ret);
			goto err_int_request_failed;
		} else {
			nvt_irq_enable(false);
			NVT_LOG("request irq %d succeed\n", client->irq);
		}
	}

#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 1);
#endif

#if BOOT_UPDATE_FIRMWARE
	nvt_fwu_wq = alloc_workqueue("nvt_fwu_wq", WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
	if (!nvt_fwu_wq) {
		NVT_ERR("nvt_fwu_wq create workqueue failed\n");
		ret = -ENOMEM;
		goto err_create_nvt_fwu_wq_failed;
	}
	INIT_DELAYED_WORK(&ts->nvt_fwu_work, Boot_Update_Firmware);
	// please make sure boot update start after display reset(RESX) sequence
	queue_delayed_work(nvt_fwu_wq, &ts->nvt_fwu_work, msecs_to_jiffies(5000));
#endif

	NVT_LOG("NVT_TOUCH_ESD_PROTECT is %d, NVT_TOUCH_DIFF_CHECK is %d\n", NVT_TOUCH_ESD_PROTECT, NVT_TOUCH_DIFF_CHECK);
#if NVT_TOUCH_DIFF_CHECK
	{
		struct kobject *builtin_mod = kset_find_obj(module_kset, KBUILD_MODNAME);
		struct kobject *mod_parent = builtin_mod ? builtin_mod->parent : kernel_kobj;
		nvt_dm_mod_kobj = kobject_create_and_add("nvt_drift_monitor", mod_parent);
		if (builtin_mod)
			kobject_put(builtin_mod);
	}
	if (nvt_dm_mod_kobj) {
		if (sysfs_create_file(nvt_dm_mod_kobj, &nvt_attr_drift_log.attr))
			NVT_ERR("nvt_drift_monitor: failed to create root drift_log\n");
		if (sysfs_create_file(nvt_dm_mod_kobj, &nvt_attr_info.attr))
			NVT_ERR("nvt_drift_monitor: failed to create info\n");
		if (sysfs_create_file(nvt_dm_mod_kobj, &nvt_attr_adc_stats.attr))
			NVT_ERR("nvt_drift_monitor: failed to create adc_stats\n");
		nvt_dm_params_kobj = kobject_create_and_add("parameters", nvt_dm_mod_kobj);
		if (!nvt_dm_params_kobj || sysfs_create_group(nvt_dm_params_kobj, &nvt_dm_attr_group)) {
			if (nvt_dm_params_kobj) {
				kobject_put(nvt_dm_params_kobj);
				nvt_dm_params_kobj = NULL;
			}
			kobject_put(nvt_dm_mod_kobj);
			nvt_dm_mod_kobj = NULL;
		}
	}
	INIT_DELAYED_WORK(&nvt_diff_check_work, nvt_diff_check_func);
	nvt_diff_check_wq = alloc_workqueue("nvt_diff_check_wq", WQ_MEM_RECLAIM | WQ_HIGHPRI, 1);
	if (!nvt_diff_check_wq) {
		WRITE_ONCE(drift_monitor_enable, false);
		NVT_ERR("nvt_diff_check_wq allocation failed; DIFF monitor disabled\n");
	}
#endif
#if NVT_TOUCH_ESD_PROTECT
	INIT_DELAYED_WORK(&nvt_esd_check_work, nvt_esd_check_func);
	nvt_esd_check_wq = alloc_workqueue("nvt_esd_check_wq", WQ_MEM_RECLAIM, 1);
	if (!nvt_esd_check_wq) {
		NVT_ERR("nvt_esd_check_wq create workqueue failed\n");
		ret = -ENOMEM;
		goto err_create_nvt_esd_check_wq_failed;
	}
	nvt_esd_check_enable(true);
	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
#endif /* #if NVT_TOUCH_ESD_PROTECT */

	//---set device node---
#if NVT_TOUCH_PROC
	ret = nvt_flash_proc_init();
	if (ret != 0) {
		NVT_ERR("nvt flash proc init failed. ret=%d\n", ret);
		goto err_flash_proc_init_failed;
	}
#endif

#if NVT_TOUCH_EXT_PROC
	ret = nvt_extra_proc_init();
	if (ret != 0) {
		NVT_ERR("nvt extra proc init failed. ret=%d\n", ret);
		goto err_extra_proc_init_failed;
	}
#endif

#ifdef CONFIG_TOUCHSCREEN_NT36XXX_HOSTDL_SPI_MP_CTRLRAM
	ret = nvt_mp_proc_init();
	if (ret != 0) {
		NVT_ERR("nvt mp proc init failed. ret=%d\n", ret);
		goto err_mp_proc_init_failed;
	}
#endif

	//create longcheer procfs node
	ret = init_lct_tp_info("[Vendor]unkown,[FW]unkown,[IC]unkown\n", NULL);
	if (ret < 0) {
		NVT_ERR("init_lct_tp_info Failed!\n");
		goto err_init_lct_tp_info_failed;
	} else {
		NVT_LOG("init_lct_tp_info Succeeded!\n");
	}

#if WAKEUP_GESTURE
	ret = init_lct_tp_gesture(lct_nvt_tp_gesture_callback);
	if (ret < 0) {
		NVT_ERR("init_lct_tp_gesture Failed!\n");
		goto err_init_lct_tp_gesture_failed;
	} else {
		NVT_LOG("init_lct_tp_gesture Succeeded!\n");
	}
#endif

#if LCT_TP_GRIP_AREA_EN
	ret = init_lct_tp_grip_area(lct_tp_set_screen_angle_callback, lct_tp_get_screen_angle_callback);
	if (ret < 0) {
		NVT_ERR("init_lct_tp_grip_area Failed!\n");
		goto err_init_lct_tp_grip_area_failed;
	} else {
		NVT_LOG("init_lct_tp_grip_area Succeeded!\n");
	}
#endif

#if LCT_TP_WORK_EN
	ret = init_lct_tp_work(lct_nvt_tp_work_callback);
	if (ret < 0) {
		NVT_ERR("init_lct_tp_work Failed!\n");
		goto err_init_lct_tp_work_failed;
	} else {
		NVT_LOG("init_lct_tp_work Succeeded!\n");
	}
#endif

#if defined(CONFIG_FB)
	ts->workqueue = create_singlethread_workqueue("nvt_ts_workqueue");
	if (!ts->workqueue) {
		NVT_ERR("create nvt_ts_workqueue fail");
		ret = -ENOMEM;
		goto err_create_nvt_ts_workqueue_failed;
	}
	INIT_WORK(&ts->resume_work, nvt_ts_resume_work);
	ts->fb_notif.notifier_call = nvt_fb_notifier_callback;
	ret = fb_register_client(&ts->fb_notif);
	if(ret) {
		NVT_ERR("register fb_notifier failed. ret=%d\n", ret);
		goto err_register_fb_notif_failed;
	}
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	ts->early_suspend.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN + 1;
	ts->early_suspend.suspend = nvt_ts_early_suspend;
	ts->early_suspend.resume = nvt_ts_late_resume;
	ret = register_early_suspend(&ts->early_suspend);
	if(ret) {
		NVT_ERR("register early suspend failed. ret=%d\n", ret);
		goto err_register_early_suspend_failed;
	}
#endif

#if NVT_TOUCH_WDT_RECOVERY
	nvt_wdt_recovery_wq = alloc_workqueue("nvt_wdt_recovery_wq",
					      WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
	if (!nvt_wdt_recovery_wq) {
		NVT_ERR("nvt_wdt_recovery_wq create failed\n");
		ret = -ENOMEM;
		goto err_create_nvt_ts_workqueue_failed;
	}
	INIT_DELAYED_WORK(&nvt_wdt_recovery_work, nvt_wdt_recovery_work_func);
#endif

	bTouchIsAwake = 1;
	INIT_DELAYED_WORK(&nvt_lift_confirm_work, nvt_lift_confirm_work_func);
#if NVT_TOUCH_DIFF_CHECK
	pll_init(&nvt_pll, READ_ONCE(adc_frame_period_us));
	if (nvt_diff_check_wq && READ_ONCE(drift_monitor_enable))
		mod_delayed_work(nvt_diff_check_wq, &nvt_diff_check_work,
				 msecs_to_jiffies(clamp_t(unsigned int, READ_ONCE(idle_interval_ms), 500U, 60000U)));
#endif
	NVT_LOG("end\n");

	nvt_irq_enable(true);


	pm_runtime_enable(&ts->client->dev);

//2019.12.06 longcheer taocheng add for charger mode
#if NVT_USB_PLUGIN
	g_touchscreen_usb_pulgin.event_callback = nvt_ts_usb_event_callback;
#endif


	return 0;

#if defined(CONFIG_FB)
err_create_nvt_ts_workqueue_failed:
	if (ts->workqueue)
		destroy_workqueue(ts->workqueue);
	if (fb_unregister_client(&ts->fb_notif))
		NVT_ERR("Error occurred while unregistering fb_notifier.\n");
err_register_fb_notif_failed:
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&ts->early_suspend);
err_register_early_suspend_failed:
#endif
#if LCT_TP_WORK_EN
err_init_lct_tp_work_failed:
uninit_lct_tp_work();
#endif
#if LCT_TP_GRIP_AREA_EN
err_init_lct_tp_grip_area_failed:
uninit_lct_tp_grip_area();
#endif
#if WAKEUP_GESTURE
err_init_lct_tp_gesture_failed:
uninit_lct_tp_gesture();
#endif
err_init_lct_tp_info_failed:
uninit_lct_tp_info();
#ifdef CONFIG_TOUCHSCREEN_NT36XXX_HOSTDL_SPI_MP_CTRLRAM
nvt_mp_proc_deinit();
err_mp_proc_init_failed:
#endif
#if NVT_TOUCH_EXT_PROC
nvt_extra_proc_deinit();
err_extra_proc_init_failed:
#endif
#if NVT_TOUCH_PROC
nvt_flash_proc_deinit();
err_flash_proc_init_failed:
#endif
#if NVT_TOUCH_DIFF_CHECK
	if (nvt_dm_params_kobj) {
		sysfs_remove_group(nvt_dm_params_kobj, &nvt_dm_attr_group);
		kobject_put(nvt_dm_params_kobj);
		nvt_dm_params_kobj = NULL;
	}
	if (nvt_dm_mod_kobj) {
		kobject_put(nvt_dm_mod_kobj);
		nvt_dm_mod_kobj = NULL;
	}
	if (nvt_diff_check_wq) {
		cancel_delayed_work_sync(&nvt_diff_check_work);
		destroy_workqueue(nvt_diff_check_wq);
		nvt_diff_check_wq = NULL;
	}
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
err_create_nvt_esd_check_wq_failed:
#endif
#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_wq) {
		cancel_delayed_work_sync(&ts->nvt_fwu_work);
		destroy_workqueue(nvt_fwu_wq);
		nvt_fwu_wq = NULL;
	}
err_create_nvt_fwu_wq_failed:
#endif
#if NVT_TOUCH_WDT_RECOVERY
	if (nvt_wdt_recovery_wq) {
		cancel_delayed_work_sync(&nvt_wdt_recovery_work);
		atomic_set(&wdt_recovery_pending, 0);
		wdt_recovery_retry_count = 0;
		destroy_workqueue(nvt_wdt_recovery_wq);
		nvt_wdt_recovery_wq = NULL;
	}
#endif

#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 0);
#endif
	free_irq(client->irq, ts);
err_int_request_failed:
	input_unregister_device(ts->input_dev);
	ts->input_dev = NULL;
err_input_register_device_failed:
	if (ts->input_dev) {
		input_free_device(ts->input_dev);
		ts->input_dev = NULL;
	}
err_input_dev_alloc_failed:
err_chipvertrim_failed:
	mutex_destroy(&ts->xbuf_lock);
	mutex_destroy(&ts->lock);
	nvt_gpio_deconfig(ts);
err_gpio_config_failed:
#if WAKEUP_GESTURE
	nvt_ts_enable_regulator(false);
err_enable_regulator:
	nvt_ts_get_regulator(false);
err_get_regulator:
#endif
err_spi_setup:
err_ckeck_full_duplex:
	spi_set_drvdata(client, NULL);
#ifdef CHECK_TOUCH_VENDOR
err_vendor_check:
#endif
	if (ts->xbuf) {
		kfree(ts->xbuf);
		ts->xbuf = NULL;
	}
	if (ts) {
		kfree(ts);
		ts = NULL;
	}
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen driver release function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_remove(struct spi_device *client)
{
	NVT_LOG("Removing driver...\n");

#if defined(CONFIG_FB)
	if (fb_unregister_client(&ts->fb_notif))
		NVT_ERR("Error occurred while unregistering fb_notifier.\n");
	if (ts->workqueue) {
		cancel_work_sync(&ts->resume_work);
		destroy_workqueue(ts->workqueue);
		ts->workqueue = NULL;
	}
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&ts->early_suspend);
#endif

	//remove longcheer procfs
#if LCT_TP_WORK_EN
	uninit_lct_tp_work();
#endif
#if LCT_TP_GRIP_AREA_EN
	uninit_lct_tp_grip_area();
#endif
#if WAKEUP_GESTURE
	uninit_lct_tp_gesture();
#endif
	uninit_lct_tp_info();

#ifdef CONFIG_TOUCHSCREEN_NT36XXX_HOSTDL_SPI_MP_CTRLRAM
	nvt_mp_proc_deinit();
#endif
#if NVT_TOUCH_EXT_PROC
	nvt_extra_proc_deinit();
#endif
#if NVT_TOUCH_PROC
	nvt_flash_proc_deinit();
#endif

	bTouchIsAwake = 0;
	nvt_irq_enable(false);
	cancel_delayed_work_sync(&nvt_lift_confirm_work);
	free_irq(client->irq, ts);

#if NVT_TOUCH_DIFF_CHECK
	if (nvt_dm_params_kobj) {
		sysfs_remove_group(nvt_dm_params_kobj, &nvt_dm_attr_group);
		kobject_put(nvt_dm_params_kobj);
		nvt_dm_params_kobj = NULL;
	}
	if (nvt_dm_mod_kobj) {
		kobject_put(nvt_dm_mod_kobj);
		nvt_dm_mod_kobj = NULL;
	}
	if (nvt_diff_check_wq) {
		struct workqueue_struct *wq = nvt_diff_check_wq;
		nvt_diff_check_wq = NULL;
		cancel_delayed_work_sync(&nvt_diff_check_work);
		destroy_workqueue(wq);
	}
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		nvt_esd_check_enable(false);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
#endif

#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_wq) {
		cancel_delayed_work_sync(&ts->nvt_fwu_work);
		destroy_workqueue(nvt_fwu_wq);
		nvt_fwu_wq = NULL;
	}
#endif

#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 0);
#endif

#if NVT_TOUCH_WDT_RECOVERY
	if (nvt_wdt_recovery_wq) {
		struct workqueue_struct *wq = nvt_wdt_recovery_wq;
		nvt_wdt_recovery_wq = NULL;
		cancel_delayed_work_sync(&nvt_wdt_recovery_work);
		atomic_set(&wdt_recovery_pending, 0);
		wdt_recovery_retry_count = 0;
		destroy_workqueue(wq);
	}
#endif

	pm_runtime_disable(&ts->client->dev);

	mutex_destroy(&ts->xbuf_lock);
	mutex_destroy(&ts->lock);

#if WAKEUP_GESTURE
	nvt_ts_enable_regulator(false);
	nvt_ts_get_regulator(false);
#endif

	nvt_gpio_deconfig(ts);

	if (ts->input_dev) {
		input_unregister_device(ts->input_dev);
		ts->input_dev = NULL;
	}

	spi_set_drvdata(client, NULL);

	if (ts->xbuf) {
		kfree(ts->xbuf);
		ts->xbuf = NULL;
	}

	if (ts) {
		kfree(ts);
		ts = NULL;
	}

	return 0;
}

static void nvt_ts_shutdown(struct spi_device *client)
{
	NVT_LOG("Shutdown driver...\n");

	nvt_irq_enable(false);

#if defined(CONFIG_FB)
	if (fb_unregister_client(&ts->fb_notif))
		NVT_ERR("Error occurred while unregistering fb_notifier.\n");
	if (ts->workqueue) {
		cancel_work_sync(&ts->resume_work);
		destroy_workqueue(ts->workqueue);
		ts->workqueue = NULL;
	}
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&ts->early_suspend);
#endif

	//remove longcheer procfs
#if LCT_TP_WORK_EN
	uninit_lct_tp_work();
#endif
#if WAKEUP_GESTURE
	uninit_lct_tp_gesture();
#endif
	uninit_lct_tp_info();

#ifdef CONFIG_TOUCHSCREEN_NT36XXX_HOSTDL_SPI_MP_CTRLRAM
	nvt_mp_proc_deinit();
#endif
#if NVT_TOUCH_EXT_PROC
	nvt_extra_proc_deinit();
#endif
#if NVT_TOUCH_PROC
	nvt_flash_proc_deinit();
#endif

	bTouchIsAwake = 0;
	nvt_irq_enable(false);
	cancel_delayed_work_sync(&nvt_lift_confirm_work);

#if NVT_TOUCH_DIFF_CHECK
	if (nvt_dm_params_kobj) {
		sysfs_remove_group(nvt_dm_params_kobj, &nvt_dm_attr_group);
		kobject_put(nvt_dm_params_kobj);
		nvt_dm_params_kobj = NULL;
	}
	if (nvt_dm_mod_kobj) {
		kobject_put(nvt_dm_mod_kobj);
		nvt_dm_mod_kobj = NULL;
	}
	if (nvt_diff_check_wq) {
		struct workqueue_struct *wq = nvt_diff_check_wq;
		nvt_diff_check_wq = NULL;
		cancel_delayed_work_sync(&nvt_diff_check_work);
		destroy_workqueue(wq);
	}
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		nvt_esd_check_enable(false);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_wq) {
		cancel_delayed_work_sync(&ts->nvt_fwu_work);
		destroy_workqueue(nvt_fwu_wq);
		nvt_fwu_wq = NULL;
	}
#endif

#if NVT_TOUCH_WDT_RECOVERY
	if (nvt_wdt_recovery_wq) {
		struct workqueue_struct *wq = nvt_wdt_recovery_wq;
		nvt_wdt_recovery_wq = NULL;
		cancel_delayed_work_sync(&nvt_wdt_recovery_work);
		atomic_set(&wdt_recovery_pending, 0);
		wdt_recovery_retry_count = 0;
		destroy_workqueue(wq);
	}
#endif

#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 0);
#endif
}

/*******************************************************
Description:
	Novatek touchscreen driver suspend function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_suspend(struct device *dev)
{
	uint8_t buf[4] = {0};

	if (!bTouchIsAwake) {
		NVT_LOG("Touch is already suspend\n");
		return 0;
	}
	/* For 1.8v no electricity */
/*
#if defined(CONFIG_TOUCHSCREEN_COMMON)
	if(!tpd_gesture_flag)
		tpd_spi_cs_gpio_output(0);
#endif
*/
#if WAKEUP_GESTURE
	if (!ts->is_gesture_mode) {
		nvt_irq_enable(false);
	}
#else
	nvt_irq_enable(false);
#endif

	mutex_lock(&ts->lock);
	if (!bTouchIsAwake) {
		mutex_unlock(&ts->lock);
		return 0;
	}
	mutex_lock(&nvt_irq_mutex);
	WRITE_ONCE(bTouchIsAwake, 0);
	mutex_unlock(&nvt_irq_mutex);
#if NVT_USB_PLUGIN
	WRITE_ONCE(last_nvt_usb_state, -1);
#endif
	mutex_unlock(&ts->lock);

	/* Close the race with a recovery that re-enabled IRQ just before suspend. */
#if WAKEUP_GESTURE
	if (!ts->is_gesture_mode)
		nvt_irq_enable(false);
#else
	nvt_irq_enable(false);
#endif

#if NVT_TOUCH_DIFF_CHECK
	if (nvt_diff_check_wq)
		cancel_delayed_work_sync(&nvt_diff_check_work);
#endif
	cancel_delayed_work_sync(&nvt_lift_confirm_work);
#if NVT_TOUCH_ESD_PROTECT
	NVT_LOG("cancel delayed work sync\n");
	cancel_delayed_work_sync(&nvt_esd_check_work);
	nvt_esd_check_enable(false);
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if NVT_TOUCH_WDT_RECOVERY
	if (nvt_wdt_recovery_wq) {
		cancel_delayed_work_sync(&nvt_wdt_recovery_work);
		atomic_set(&wdt_recovery_pending, 0);
		wdt_recovery_retry_count = 0;
	}
#endif

	mutex_lock(&ts->lock);
	if (bTouchIsAwake) {
		mutex_unlock(&ts->lock);
		NVT_LOG("Touch is already resume\n");
		return 0;
	}

	NVT_LOG("start\n");

#if WAKEUP_GESTURE
	if (ts->is_gesture_mode) {
		//---write command to enter "wakeup gesture mode"---
		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = 0x13;
		CTP_SPI_WRITE(ts->client, buf, 2);
		enable_irq_wake(ts->client->irq);
		NVT_LOG("Enabled touch wakeup gesture\n");
	} else {
		//---write command to enter "deep sleep mode"---
		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = 0x11;

		CTP_SPI_WRITE(ts->client, buf, 2);
	}
#else // WAKEUP_GESTURE
	//---write command to enter "deep sleep mode"---
	buf[0] = EVENT_MAP_HOST_CMD;
	buf[1] = 0x11;
	CTP_SPI_WRITE(ts->client, buf, 2);
#endif // WAKEUP_GESTURE

	/* release all touches and reset active_fingers counter under ts->lock */
	nvt_release_all_fingers();
	mutex_unlock(&ts->lock);

	msleep(50);

	NVT_LOG("end\n");

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen driver resume function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_resume(struct device *dev)
{
	int32_t ret = 0;

	if (atomic_read(&nvt_fb_is_blanked) || (ts && ts->dev_pm_suspend)) {
		if (READ_ONCE(debug_logs))
			NVT_LOG("Skip touch resume while display is blanked or in pm_suspend\n");
		return 0;
	}

	if (bTouchIsAwake) {
		NVT_LOG("Touch is already resume\n");
		return 0;
	}

	mutex_lock(&ts->lock);

	if (bTouchIsAwake) {
		mutex_unlock(&ts->lock);
		NVT_LOG("Touch is already resume\n");
		return 0;
	}

	NVT_LOG("start\n");

	/* For 1.8v no electricity */
/*
#if defined(CONFIG_TOUCHSCREEN_COMMON)
	if(!tpd_gesture_flag)
		tpd_spi_cs_gpio_output(1);
#endif
*/
	// please make sure display reset(RESX) sequence and mipi dsi cmds sent before this
#if NVT_TOUCH_SUPPORT_HW_RST
	gpio_set_value(ts->reset_gpio, 1);
#endif
	ret = ts->x_num ? nvt_update_firmware_fast(ts->boot_update_firmware_name)
			: nvt_update_firmware(ts->boot_update_firmware_name);
	if (ret) {
		NVT_ERR("download firmware failed (%d), abort resume\n", ret);
		mutex_unlock(&ts->lock);
		return ret;
	}

	nvt_release_all_fingers();
	WRITE_ONCE(bTouchIsAwake, 1);

#if WAKEUP_GESTURE
	if (ts->is_gesture_mode)
		disable_irq_wake(ts->client->irq);
	else
		nvt_irq_enable(true);
#else
	nvt_irq_enable(true);
#endif

#if NVT_TOUCH_DIFF_CHECK
	{
		unsigned long flags;
		spin_lock_irqsave(&nvt_pll_lock, flags);
		pll_reacq(&nvt_pll);
		spin_unlock_irqrestore(&nvt_pll_lock, flags);
	}
	if (nvt_diff_check_wq && READ_ONCE(drift_monitor_enable))
		mod_delayed_work(nvt_diff_check_wq, &nvt_diff_check_work,
				 msecs_to_jiffies(max(2000U, clamp_t(unsigned int, READ_ONCE(idle_interval_ms), 500U, 60000U))));
#endif
#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(true);
	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
#endif

	mutex_unlock(&ts->lock);

#if LCT_TP_WORK_EN
	if (!get_lct_tp_work_status())
		nvt_irq_enable(false);
	else
		nvt_drain_irq_line();
#else
	nvt_drain_irq_line();
#endif

#if WAKEUP_GESTURE
	if (ts->delay_gesture) {
		lct_nvt_tp_gesture_callback(!ts->is_gesture_mode);
		ts->delay_gesture = false;
	}
#endif

//2019.12.06 longcheer taocheng add for charger mode
#if NVT_USB_PLUGIN
	if (g_touchscreen_usb_pulgin.valid && g_touchscreen_usb_pulgin.usb_plugged_in)
		g_touchscreen_usb_pulgin.event_callback();
#endif

	NVT_LOG("end\n");

	return 0;
}

#if WAKEUP_GESTURE
int lct_nvt_tp_gesture_callback(bool flag)
{
	if (!bTouchIsAwake) {
		ts->delay_gesture = true;
		NVT_LOG("The gesture mode will be %s the next time you wakes up.\n", flag?"enabled":"disbaled");
		return 0;
	}
	if (flag) {
		ts->is_gesture_mode = true;
		if(nvt_ts_enable_regulator(true) < 0)
			NVT_ERR("Failed to enable regulator\n");
#if defined(CONFIG_TOUCHSCREEN_COMMON)
			tpd_gesture_flag = true;
#endif
		NVT_LOG("enable gesture mode\n");
	} else {
		ts->is_gesture_mode = false;
		if(nvt_ts_enable_regulator(false) < 0)
			NVT_ERR("Failed to disable regulator\n");
#if defined(CONFIG_TOUCHSCREEN_COMMON)
			tpd_gesture_flag = false;
#endif
		NVT_LOG("disable gesture mode\n");
	}
	return 0;
}
#endif

#if defined(CONFIG_FB)
static void nvt_ts_resume_work(struct work_struct *work)
{
	nvt_ts_resume(&ts->client->dev);
}
void esd_resume(int flag)
{
	if (flag == 1) {
		if (!atomic_read(&nvt_fb_is_blanked) && (!ts || !ts->dev_pm_suspend))
			queue_work(ts->workqueue, &ts->resume_work);
	} else {
		nvt_ts_suspend(&ts->client->dev);
	}
}
static int nvt_fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	int *blank;
	struct nvt_ts_data *ts_data =
		container_of(self, struct nvt_ts_data, fb_notif);

	if (evdata && evdata->data && event == FB_EARLY_EVENT_BLANK) {
		blank = evdata->data;
		if (*blank == FB_BLANK_POWERDOWN) {
			atomic_set(&nvt_fb_is_blanked, 1);
			atomic_set(&nvt_early_unblank_seen, 0);
			NVT_LOG("event=%lu, *blank=%d\n", event, *blank);
			nvt_ts_suspend(&ts_data->client->dev);
		} else if (*blank == FB_BLANK_UNBLANK) {
			atomic_set(&nvt_early_unblank_seen, 1);
		}
	} else if (evdata && evdata->data && event == FB_EVENT_BLANK) {
		blank = evdata->data;
		if (*blank == FB_BLANK_UNBLANK) {
			if (!atomic_read(&nvt_early_unblank_seen) || ts_data->dev_pm_suspend) {
				if (READ_ONCE(debug_logs))
					NVT_LOG("Ignoring spurious FB_EVENT_BLANK UNBLANK during sleep (early=%d, pm_susp=%d)\n",
						atomic_read(&nvt_early_unblank_seen), ts_data->dev_pm_suspend);
				return 0;
			}
			atomic_set(&nvt_fb_is_blanked, 0);
			NVT_LOG("event=%lu, *blank=%d\n", event, *blank);
			nvt_ts_resume(&ts_data->client->dev);
		} else if (*blank == FB_BLANK_POWERDOWN) {
			atomic_set(&nvt_fb_is_blanked, 1);
			atomic_set(&nvt_early_unblank_seen, 0);
			if (bTouchIsAwake)
				nvt_ts_suspend(&ts_data->client->dev);
		}
	}

	return 0;
}
#elif defined(CONFIG_HAS_EARLYSUSPEND)
/*******************************************************
Description:
	Novatek touchscreen driver early suspend function.

return:
	n.a.
*******************************************************/
static void nvt_ts_early_suspend(struct early_suspend *h)
{
	nvt_ts_suspend(ts->client, PMSG_SUSPEND);
}

/*******************************************************
Description:
	Novatek touchscreen driver late resume function.

return:
	n.a.
*******************************************************/
static void nvt_ts_late_resume(struct early_suspend *h)
{
	nvt_ts_resume(ts->client);
}
#endif

#ifdef CONFIG_PM
static int nvt_pm_suspend(struct device *dev)
{
	struct nvt_ts_data *ts_data = dev_get_drvdata(dev);

	ts_data->dev_pm_suspend = true;
	reinit_completion(&ts_data->dev_pm_suspend_completion);
#if NVT_TOUCH_DIFF_CHECK
	if (READ_ONCE(debug_logs))
		NVT_LOG("pm suspend\n");
#endif

	return 0;
}

static int nvt_pm_resume(struct device *dev)
{
	struct nvt_ts_data *ts_data = dev_get_drvdata(dev);

	ts_data->dev_pm_suspend = false;
	complete(&ts_data->dev_pm_suspend_completion);
#if NVT_TOUCH_DIFF_CHECK
	if (READ_ONCE(debug_logs))
		NVT_LOG("pm resume\n");
#endif

	return 0;
}

static const struct dev_pm_ops nvt_dev_pm_ops = {
	.suspend = nvt_pm_suspend,
	.resume = nvt_pm_resume,
};
#endif

static const struct spi_device_id nvt_ts_id[] = {
	{ NVT_SPI_NAME, 0 },
	{ }
};

#ifdef CONFIG_OF
static struct of_device_id nvt_match_table[] = {
	{ .compatible = "novatek,NVT-ts-spi",},
	{ },
};
#endif

static struct spi_driver nvt_spi_driver = {
	.probe		= nvt_ts_probe,
	.remove		= nvt_ts_remove,
	.shutdown	= nvt_ts_shutdown,
	.id_table	= nvt_ts_id,
	.driver = {
		.name	= NVT_SPI_NAME,
#ifdef CONFIG_PM
		.pm = &nvt_dev_pm_ops,
#endif
#ifdef CONFIG_OF
		.of_match_table = nvt_match_table,
#endif
	},
};

/*******************************************************
Description:
	Driver Install function.

return:
	Executive Outcomes. 0---succeed. not 0---failed.
********************************************************/
static int32_t __init nvt_driver_init(void)
{
	int32_t ret = 0;

	NVT_LOG("start\n");

#ifdef CHECK_TOUCH_VENDOR
	//Check TP vendor
	if (IS_ERR_OR_NULL(mtkfb_lcm_name)){
		NVT_ERR("mtkfb_lcm_name ERROR!\n");
		ret = -ENOMEM;
		goto err_driver;
	} else {
		if (strcmp(mtkfb_lcm_name,"nt36525b_vdo_hdp_boe_dijing_drv") == 0) {
			touch_vendor_id = TP_VENDOR_DJN;
			NVT_LOG("TP info: [Vendor]DIJING [IC]nt36525b\n");
		} else if (strcmp(mtkfb_lcm_name,"nt36525b_vdo_hdp_boe_helitai_drv") == 0) {
			touch_vendor_id = TP_VENDOR_HLT;
			NVT_LOG("TP info: [Vendor]HELITAI [IC]nt36525b\n");
		} else if (strcmp(mtkfb_lcm_name,"nt36525b_vdo_hdp_panda_shengchao_drv") == 0) {
			touch_vendor_id = TP_VENDOR_EBBG;
			NVT_LOG("TP info: [Vendor]SHENCHAO [IC]nt36525b\n");
		} else if (strcmp(mtkfb_lcm_name,"nt36525b_vdo_hdp_boe_xinli_drv") == 0) {
			touch_vendor_id = TP_VENDOR_XNL;
			NVT_LOG("TP info: [Vendor]XINLI [IC]nt36525b\n");
		} else {
			touch_vendor_id = TP_VENDOR_UNKNOW;
			NVT_ERR("Unknow Touch\n");
			ret = -ENODEV;
			goto err_driver;
		}
	}

#endif
/*
	//Check android mode

	if (strstr(saved_command_line, "androidboot.mode=charger") != NULL) {
		NVT_LOG("androidboot.mode=charger, doesn't support touch in the charging mode!\n");
		ret = -ENODEV;
		goto err_driver;
	}
*/
	//---add spi driver---
	ret = spi_register_driver(&nvt_spi_driver);
	if (ret) {
		NVT_ERR("failed to add spi driver");
		goto err_driver;
	}

	NVT_LOG("finished\n");

err_driver:
	return ret;
}

/*******************************************************
Description:
	Driver uninstall function.

return:
	n.a.
********************************************************/
static void __exit nvt_driver_exit(void)
{
	NVT_LOG("exit tp driver ...\n");
	spi_unregister_driver(&nvt_spi_driver);
}

bool nvt_is_busy_or_blanked(void)
{
	return atomic_read(&nvt_fb_is_blanked) || atomic_read(&recovery_in_progress);
}

late_initcall(nvt_driver_init);
//module_init(nvt_driver_init);
module_exit(nvt_driver_exit);

MODULE_DESCRIPTION("Novatek Touchscreen Driver");
MODULE_LICENSE("GPL");
