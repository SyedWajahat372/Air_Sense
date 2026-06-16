#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <string.h>
#include <errno.h>

/* ---------- I2C bus ---------- */
#define I2C_NODE DT_NODELABEL(i2c0)
static const struct device *const i2c_dev = DEVICE_DT_GET(I2C_NODE);

/* ---------- Device addresses ---------- */
#define SCD41_ADDR  0x62
#define CCS811_ADDR 0x5A   /* ADDR pin tied to GND */
#define SPS30_ADDR  0x69

/* ---------- SCD41 commands ---------- */
#define SCD41_START_PERIODIC 0x21B1
#define SCD41_READ_MEAS      0xEC05
#define SCD41_GET_READY      0xE4B8
#define SCD41_STOP_PERIODIC  0x3F86

/* ---------- CCS811 registers ---------- */
#define CCS811_STATUS     0x00
#define CCS811_MEAS_MODE  0x01
#define CCS811_ALG_RESULT 0x02
#define CCS811_HW_ID      0x20
#define CCS811_APP_START  0xF4

/* ---------- SPS30 commands ---------- */
#define SPS30_START_MEAS  0x0010
#define SPS30_STOP_MEAS   0x0104
#define SPS30_READ_READY  0x0202
#define SPS30_READ_VALUES 0x0300

/* =====================================================================
 * Sensirion CRC-8 (poly 0x31, init 0xFF) - used by SCD41 and SPS30
 * ===================================================================== */
static uint8_t sensirion_crc(const uint8_t *data, size_t len)
{
	uint8_t crc = 0xFF;

	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31)
					   : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

/* Send a 16-bit command (MSB first) to a Sensirion sensor. */
static int sensirion_send_cmd(uint8_t addr, uint16_t cmd)
{
	uint8_t buf[2] = { (uint8_t)(cmd >> 8), (uint8_t)(cmd & 0xFF) };

	return i2c_write(i2c_dev, buf, sizeof(buf), addr);
}

/* =====================================================================
 * SCD41
 * ===================================================================== */
static int scd41_start(void)
{
	/* Stop any running measurement first, then start a fresh one. */
	sensirion_send_cmd(SCD41_ADDR, SCD41_STOP_PERIODIC);
	k_msleep(500);   /* stop can take up to 500 ms */
	return sensirion_send_cmd(SCD41_ADDR, SCD41_START_PERIODIC);
}

static bool scd41_data_ready(void)
{
	uint8_t rx[3];

	if (sensirion_send_cmd(SCD41_ADDR, SCD41_GET_READY) != 0) {
		return false;
	}
	k_msleep(1);
	if (i2c_read(i2c_dev, rx, sizeof(rx), SCD41_ADDR) != 0) {
		return false;
	}

	uint16_t word = ((uint16_t)rx[0] << 8) | rx[1];

	/* Data is NOT ready when the least-significant 11 bits are all zero. */
	return (word & 0x07FF) != 0;
}

static int scd41_read(uint16_t *co2, float *temp, float *rh)
{
	uint8_t rx[9];

	if (sensirion_send_cmd(SCD41_ADDR, SCD41_READ_MEAS) != 0) {
		return -EIO;
	}
	k_msleep(1);
	if (i2c_read(i2c_dev, rx, sizeof(rx), SCD41_ADDR) != 0) {
		return -EIO;
	}

	/* Each 2-byte word is followed by its CRC. */
	for (int i = 0; i < 9; i += 3) {
		if (sensirion_crc(&rx[i], 2) != rx[i + 2]) {
			return -EBADMSG;
		}
	}

	uint16_t raw_co2 = ((uint16_t)rx[0] << 8) | rx[1];
	uint16_t raw_t   = ((uint16_t)rx[3] << 8) | rx[4];
	uint16_t raw_rh  = ((uint16_t)rx[6] << 8) | rx[7];

	*co2  = raw_co2;
	*temp = -45.0f + 175.0f * ((float)raw_t  / 65535.0f);
	*rh   = 100.0f  * ((float)raw_rh / 65535.0f);
	return 0;
}

/* =====================================================================
 * CCS811
 * ===================================================================== */
static int ccs811_read_reg(uint8_t reg, uint8_t *buf, uint32_t len)
{
	return i2c_write_read(i2c_dev, CCS811_ADDR, &reg, 1, buf, len);
}

static int ccs811_write_reg(uint8_t reg, const uint8_t *buf, uint32_t len)
{
	uint8_t tx[8];

	if (len > sizeof(tx) - 1) {
		return -EINVAL;
	}
	tx[0] = reg;
	memcpy(&tx[1], buf, len);
	return i2c_write(i2c_dev, tx, len + 1, CCS811_ADDR);
}

static int ccs811_init(void)
{
	uint8_t id = 0;

	if (ccs811_read_reg(CCS811_HW_ID, &id, 1) != 0) {
		return -EIO;
	}
	if (id != 0x81) {
		printk("CCS811: unexpected HW_ID 0x%02x (want 0x81)\n", id);
		return -ENODEV;
	}

	/* Switch from bootloader to application firmware:
	 * write to APP_START with NO data bytes.
	 */
	uint8_t app_start = CCS811_APP_START;

	if (i2c_write(i2c_dev, &app_start, 1, CCS811_ADDR) != 0) {
		return -EIO;
	}
	k_msleep(100);

	/* Drive mode 1 = one measurement every second (bits 6:4 = 001). */
	uint8_t mode = 0x10;

	return ccs811_write_reg(CCS811_MEAS_MODE, &mode, 1);
}

static int ccs811_read(uint16_t *eco2, uint16_t *tvoc)
{
	uint8_t rx[8];

	if (ccs811_read_reg(CCS811_ALG_RESULT, rx, sizeof(rx)) != 0) {
		return -EIO;
	}
	*eco2 = ((uint16_t)rx[0] << 8) | rx[1];
	*tvoc = ((uint16_t)rx[2] << 8) | rx[3];
	return 0;
}

/* =====================================================================
 * SPS30
 * ===================================================================== */
static int sps30_start(void)
{
	/* Start measurement, big-endian IEEE-754 float output (arg 0x0300). */
	uint8_t tx[5];

	tx[0] = SPS30_START_MEAS >> 8;
	tx[1] = SPS30_START_MEAS & 0xFF;
	tx[2] = 0x03;
	tx[3] = 0x00;
	tx[4] = sensirion_crc(&tx[2], 2);
	return i2c_write(i2c_dev, tx, sizeof(tx), SPS30_ADDR);
}

static bool sps30_data_ready(void)
{
	uint8_t rx[3];

	if (sensirion_send_cmd(SPS30_ADDR, SPS30_READ_READY) != 0) {
		return false;
	}
	k_msleep(5);
	if (i2c_read(i2c_dev, rx, sizeof(rx), SPS30_ADDR) != 0) {
		return false;
	}
	return rx[1] == 0x01;   /* low byte == 1 -> new data available */
}

/* Two CRC-checked words (6 raw bytes) -> one big-endian float. */
static int sps30_words_to_float(const uint8_t *p, float *out)
{
	if (sensirion_crc(&p[0], 2) != p[2] ||
	    sensirion_crc(&p[3], 2) != p[5]) {
		return -EBADMSG;
	}
	uint32_t u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
		     ((uint32_t)p[3] << 8)  |  (uint32_t)p[4];
	memcpy(out, &u, sizeof(u));
	return 0;
}

/* Reads the 4 mass-concentration values (PM1.0/2.5/4.0/10 in ug/m3).
 * The sensor returns 10 floats in total; we decode the first four.
 */
static int sps30_read(float pm[4])
{
	uint8_t rx[60];   /* 10 floats x 2 words x 3 bytes */

	if (sensirion_send_cmd(SPS30_ADDR, SPS30_READ_VALUES) != 0) {
		return -EIO;
	}
	k_msleep(20);
	if (i2c_read(i2c_dev, rx, sizeof(rx), SPS30_ADDR) != 0) {
		return -EIO;
	}

	for (int i = 0; i < 4; i++) {
		if (sps30_words_to_float(&rx[i * 6], &pm[i]) != 0) {
			return -EBADMSG;
		}
	}
	return 0;
}

/* =====================================================================
 * main
 * ===================================================================== */
int main(void)
{
	printk("\n=== nRF52840 air-quality monitor ===\n");

	if (!device_is_ready(i2c_dev)) {
		printk("I2C bus not ready!\n");
		return 0;
	}

	printk("%s\n", scd41_start()  == 0 ? "SCD41  started"  : "SCD41  start FAILED");
	printk("%s\n", ccs811_init()  == 0 ? "CCS811 started"  : "CCS811 init  FAILED");
	printk("%s\n", sps30_start()  == 0 ? "SPS30  started (fan spinning up, ~30 s for stable PM)"
					   : "SPS30  start FAILED");

	while (1) {
		k_msleep(5000);   /* SCD41 produces one new sample every 5 s */
		printk("\n----------------------------------------\n");

		/* SCD41 */
		if (scd41_data_ready()) {
			uint16_t co2;
			float t, rh;

			if (scd41_read(&co2, &t, &rh) == 0) {
				printk("SCD41 : CO2 %u ppm | T %.2f C | RH %.1f %%\n",
				       co2, (double)t, (double)rh);
			} else {
				printk("SCD41 : read/CRC error\n");
			}
		} else {
			printk("SCD41 : data not ready\n");
		}

		/* CCS811 */
		uint16_t eco2, tvoc;

		if (ccs811_read(&eco2, &tvoc) == 0) {
			printk("CCS811: eCO2 %u ppm | TVOC %u ppb\n", eco2, tvoc);
		} else {
			printk("CCS811: read error\n");
		}

		/* SPS30 */
		if (sps30_data_ready()) {
			float pm[4];

			if (sps30_read(pm) == 0) {
				printk("SPS30 : PM1.0 %.1f | PM2.5 %.1f | PM4.0 %.1f | PM10 %.1f  (ug/m3)\n",
				       (double)pm[0], (double)pm[1], (double)pm[2], (double)pm[3]);
			} else {
				printk("SPS30 : read/CRC error\n");
			}
		} else {
			printk("SPS30 : data not ready\n");
		}
	}
	return 0;
}