// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT8725 zero-flash SPI touchscreen driver (Moto G Power 2026 / vegas)
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#define FTS_MAX_POINTS		10
#define FTS_TOUCH_BUF_LEN	(2 + FTS_MAX_POINTS * 6)
#define FTS_CHUNK_SIZE		4080
#define FTS_FW_NAME		"focaltech_ts_fw_txd_ft8725.bin"

#define FTS_REG_TOUCH_START	0x01
#define FTS_REG_CHIP_ID		0xA3
#define FTS_REG_FW_VER		0xA6
#define FTS_CMD_BOOT_PREP	0x55
#define FTS_CMD_BOOT_ID		0x90
#define FTS_CMD_PRAM_ADDR	0xAD
#define FTS_CMD_PRAM_DATA	0xAE
#define FTS_CMD_START_APP	0x08
#define FTS_CMD_HID2STD		0xEB
#define FTS_DPRAM_BASE		0xD00000

struct ft8725_ts {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct delayed_work fw_work;
	u8 *tx_buf;
	u8 *rx_buf;
	size_t buf_size;
	int fw_retries;
	bool ready;
	u8 *fw_buf;
	struct firmware cached_fw;
	u32 max_x;
	u32 max_y;
};

static int ft8725_spi_xfer(struct ft8725_ts *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx_buf,
		.rx_buf = ts->rx_buf,
		.len = len,
	};

	if (len > ts->buf_size)
		return -EINVAL;

	return spi_sync_transfer(ts->spi, &xfer, 1);
}

static int ft8725_write(struct ft8725_ts *ts, u8 cmd, const u8 *data, size_t len)
{
	size_t total = len ? (7 + len) : 4;

	if (total > ts->buf_size)
		return -EINVAL;

	memset(ts->tx_buf, 0, total);
	ts->tx_buf[0] = cmd;
	ts->tx_buf[1] = 0x00;
	ts->tx_buf[2] = (len >> 8) & 0xff;
	ts->tx_buf[3] = len & 0xff;
	if (len)
		memcpy(&ts->tx_buf[7], data, len);

	return ft8725_spi_xfer(ts, total);
}

static int ft8725_read(struct ft8725_ts *ts, u8 reg, u8 *data, size_t len)
{
	size_t total = 9 + len;
	int ret;

	if (total > ts->buf_size)
		return -EINVAL;

	memset(ts->tx_buf, 0, total);
	ts->tx_buf[0] = reg;
	ts->tx_buf[1] = 0xA0;
	ts->tx_buf[2] = (len >> 8) & 0xff;
	ts->tx_buf[3] = len & 0xff;

	ret = ft8725_spi_xfer(ts, total);
	if (ret)
		return ret;

	memcpy(data, &ts->rx_buf[7], len);
	return 0;
}

static void ft8725_hw_reset(struct ft8725_ts *ts)
{
	if (!ts->reset_gpio)
		return;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(12);
}

static int ft8725_write_pram(struct ft8725_ts *ts, u32 base, const u8 *data, size_t len)
{
	size_t off;
	int ret;

	for (off = 0; off < len; off += FTS_CHUNK_SIZE) {
		size_t chunk = min_t(size_t, FTS_CHUNK_SIZE, len - off);
		u32 a = base + off;
		u8 addr_buf[3] = { (a >> 16) & 0xff, (a >> 8) & 0xff, a & 0xff };

		ret = ft8725_write(ts, FTS_CMD_PRAM_ADDR, addr_buf, sizeof(addr_buf));
		if (ret)
			return ret;

		ret = ft8725_write(ts, FTS_CMD_PRAM_DATA, data + off, chunk);
		if (ret)
			return ret;
	}
	return 0;
}

static int ft8725_upload_fw(struct ft8725_ts *ts, const struct firmware *fw)
{
	u8 boot_id[2] = { 0 };
	u8 chip_id[2] = { 0 };
	u8 fw_ver = 0;
	size_t app_len, cfg_len;
	int ret;

	if (fw->size < 0x104)
		return -EINVAL;

	app_len = (((size_t)fw->data[0x100] << 8) | fw->data[0x101]) * 2;
	if (!app_len || app_len > fw->size)
		return -EINVAL;

	ft8725_hw_reset(ts);

	ret = ft8725_write(ts, FTS_CMD_BOOT_PREP, NULL, 0);
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	ret = ft8725_read(ts, FTS_CMD_BOOT_ID, boot_id, sizeof(boot_id));
	if (ret)
		return ret;
	if (boot_id[0] != 0x87 || boot_id[1] != 0x25) {
		dev_err(&ts->spi->dev, "unexpected boot ID: %02x %02x\n",
			boot_id[0], boot_id[1]);
		return -ENODEV;
	}

	ret = ft8725_write_pram(ts, 0, fw->data, app_len);
	if (ret)
		return ret;

	/*
	 * Second block (parameter/config RAM), required by the stock driver:
	 * header offset 0x108 holds its length in 16-bit words (big endian),
	 * it follows the application image and is loaded at 0xD00000.
	 * Without it the touch firmware never starts scanning.
	 */
	cfg_len = (((size_t)fw->data[0x108] << 8) | fw->data[0x109]) * 2;
	if (!cfg_len || app_len + cfg_len > fw->size)
		return -EINVAL;
	ret = ft8725_write_pram(ts, FTS_DPRAM_BASE, fw->data + app_len, cfg_len);
	if (ret)
		return ret;

	ret = ft8725_write(ts, FTS_CMD_START_APP, NULL, 0);
	if (ret)
		return ret;
	msleep(150);

	/* switch the controller from HID report mode to the standard protocol */
	{
		static const u8 hid2std[2] = { 0xAA, 0x09 };

		ret = ft8725_write(ts, FTS_CMD_HID2STD, hid2std, sizeof(hid2std));
		if (ret)
			return ret;
		msleep(50);
	}

	ret = ft8725_read(ts, FTS_REG_CHIP_ID, chip_id, sizeof(chip_id));
	if (ret)
		return ret;
	ft8725_read(ts, FTS_REG_FW_VER, &fw_ver, 1);

	dev_info(&ts->spi->dev, "FT8725 ready (boot=%02x%02x chip=%02x%02x fw=0x%02x len=%zu)\n",
		 boot_id[0], boot_id[1], chip_id[0], chip_id[1], fw_ver, app_len);
	return 0;
}

static irqreturn_t ft8725_irq_handler(int irq, void *dev_id)
{
	struct ft8725_ts *ts = dev_id;
	u8 buf[FTS_TOUCH_BUF_LEN];
	int i, npoints, ret;
	bool active_ids[FTS_MAX_POINTS] = { };

	if (!ts->ready)
		return IRQ_HANDLED;

	ret = ft8725_read(ts, FTS_REG_TOUCH_START, buf, sizeof(buf));
	if (ret)
		return IRQ_HANDLED;

	npoints = buf[1] & 0x0f;
	if (npoints > FTS_MAX_POINTS)
		return IRQ_HANDLED;

	for (i = 0; i < npoints; i++) {
		const u8 *p = &buf[2 + i * 6];
		u8 event = (p[0] >> 6) & 0x03;
		u8 id = (p[2] >> 4) & 0x0f;
		u16 x = ((p[0] & 0x0f) << 8) | p[1];
		u16 y = ((p[2] & 0x0f) << 8) | p[3];
		bool down = (event == 0 || event == 2);

		if (id >= FTS_MAX_POINTS)
			continue;

		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, down);
		if (down) {
			input_report_abs(ts->input, ABS_MT_POSITION_X,
					 min_t(u32, x, ts->max_x));
			input_report_abs(ts->input, ABS_MT_POSITION_Y,
					 min_t(u32, y, ts->max_y));
			active_ids[id] = true;
		}
	}

	for (i = 0; i < FTS_MAX_POINTS; i++) {
		if (!active_ids[i]) {
			input_mt_slot(ts->input, i);
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static void ft8725_fw_work(struct work_struct *work)
{
	struct ft8725_ts *ts = container_of(work, struct ft8725_ts, fw_work.work);
	const struct firmware *fw = NULL;
	int ret;

	if (!ts->fw_buf) {
		ret = firmware_request_nowarn(&fw, FTS_FW_NAME, &ts->spi->dev);
		if (ret) {
			if (++ts->fw_retries < 30) {
				schedule_delayed_work(&ts->fw_work,
						      msecs_to_jiffies(1000));
				return;
			}
			dev_err(&ts->spi->dev,
				"failed to load %s after %d retries: %d\n",
				FTS_FW_NAME, ts->fw_retries, ret);
			return;
		}
		ts->fw_buf = devm_kmemdup(&ts->spi->dev, fw->data, fw->size,
					  GFP_KERNEL);
		if (!ts->fw_buf) {
			release_firmware(fw);
			return;
		}
		ts->cached_fw.data = ts->fw_buf;
		ts->cached_fw.size = fw->size;
		release_firmware(fw);
	}

	ret = ft8725_upload_fw(ts, &ts->cached_fw);
	if (ret) {
		dev_err(&ts->spi->dev, "firmware upload failed: %d\n", ret);
		return;
	}

	ts->ready = true;
	enable_irq(ts->spi->irq);
}

static int ft8725_probe(struct spi_device *spi)
{
	struct ft8725_ts *ts;
	struct input_dev *input;
	int ret;

	spi->mode = SPI_MODE_3;
	spi->bits_per_word = 8;
	if (!spi->max_speed_hz)
		spi->max_speed_hz = 6000000;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ts = devm_kzalloc(&spi->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->buf_size = 7 + FTS_CHUNK_SIZE + 16;
	ts->tx_buf = devm_kzalloc(&spi->dev, ts->buf_size, GFP_KERNEL);
	ts->rx_buf = devm_kzalloc(&spi->dev, ts->buf_size, GFP_KERNEL);
	if (!ts->tx_buf || !ts->rx_buf)
		return -ENOMEM;

	ts->max_x = 1079;
	ts->max_y = 2387;
	of_property_read_u32(spi->dev.of_node, "touchscreen-size-x", &ts->max_x);
	of_property_read_u32(spi->dev.of_node, "touchscreen-size-y", &ts->max_y);

	ts->reset_gpio = devm_gpiod_get_optional(&spi->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return PTR_ERR(ts->reset_gpio);

	input = devm_input_allocate_device(&spi->dev);
	if (!input)
		return -ENOMEM;

	input->name = "fts_ts";	/* name the desktop helpers and labwc look for */
	input->id.bustype = BUS_SPI;
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	ret = input_mt_init_slots(input, FTS_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(input);
	if (ret)
		return ret;
	ts->input = input;

	spi_set_drvdata(spi, ts);
	INIT_DELAYED_WORK(&ts->fw_work, ft8725_fw_work);

	ret = devm_request_threaded_irq(&spi->dev, spi->irq, NULL,
					ft8725_irq_handler,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"ft8725-ts", ts);
	if (ret)
		return ret;

	schedule_delayed_work(&ts->fw_work, msecs_to_jiffies(100));
	return 0;
}

static void ft8725_remove(struct spi_device *spi)
{
	struct ft8725_ts *ts = spi_get_drvdata(spi);

	cancel_delayed_work_sync(&ts->fw_work);
}

static int ft8725_suspend(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct ft8725_ts *ts = spi_get_drvdata(spi);

	cancel_delayed_work_sync(&ts->fw_work);
	if (ts->ready) {
		disable_irq(spi->irq);
		ts->ready = false;
	}

	return 0;
}

static int ft8725_resume(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct ft8725_ts *ts = spi_get_drvdata(spi);

	if (ts->fw_buf)
		schedule_delayed_work(&ts->fw_work, msecs_to_jiffies(150));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft8725_pm_ops, ft8725_suspend, ft8725_resume);

static const struct of_device_id ft8725_of_match[] = {
	{ .compatible = "focaltech,ft8725" },
	{ .compatible = "focaltech,fts" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8725_of_match);

static struct spi_driver ft8725_driver = {
	.driver = {
		.name = "focaltech-ft8725",
		.of_match_table = ft8725_of_match,
		.pm = pm_sleep_ptr(&ft8725_pm_ops),
	},
	.probe = ft8725_probe,
	.remove = ft8725_remove,
};
module_spi_driver(ft8725_driver);

MODULE_DESCRIPTION("FocalTech FT8725 zero-flash SPI touchscreen driver");
MODULE_LICENSE("GPL");
