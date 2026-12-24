// SPDX-License-Identifier: GPL-2.0-only
/*
 * zte-ux3326 - ZTE G7615 V1 downstream UX3326 GPON OLT BoB control tool.
 *
 * The UX3326 sits on the SoC I2C1 bus (14f04000.i2c) at 7-bit address 0x60.
 * Its factory calibration blob is 1344 bytes: a 40-byte static register
 * block (0x00..0x27), calibration LUTs, eight IEEE-754 little-endian DDM
 * coefficients at 0x4d8..0x517 and a reflected IEEE CRC32 over the first
 * 1336 bytes.  On G7615 V1 the blob lives in the preserved read-only
 * "parameter tags" JFFS2 partition, so this tool only ever mounts that
 * partition read-only and never writes flash.
 *
 * Stock UX3326.ko writes the 40-byte block once at 0x00..0x27 with 1 ms
 * spacing, and bobolt_test decodes the live DDM registers 0x2e..0x35 with
 * the blob's linear calibration coefficients.  Actual 1490 nm emission is
 * additionally gated by the external FPGA GPON TX configuration register
 * dtx_tx_cfg (word 0x4400): clearing pondis_soft (bit 0) and setting txen
 * (bit 1) plus the stock scren/aesen/bit-order bits enables the BOSA bias.
 * That register is accessed through the preserved /dev/peripheral ABI.
 */
#define _GNU_SOURCE

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <mtd/mtd-user.h>
#include <stdbool.h>
#include <stdint.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <time.h>
#include <unistd.h>

#define UX3326_I2C_ADDR		0x60
#define UX3326_CAL_SIZE		1344U
#define UX3326_CAL_CRC_OFF	0x53cU	/* first 1336 bytes covered */
#define UX3326_INIT_LEN		40U	/* registers 0x00..0x27 */
#define UX3326_REG_LAST		0x37U
#define UX3326_REG_SENTINEL1	0x02U
#define UX3326_REG_SENTINEL2	0x08U

#define UX3326_COEFF_BIAS_SLOPE	0x4d8U
#define UX3326_COEFF_BIAS_OFF	0x4e0U
#define UX3326_COEFF_TEMP_SLOPE	0x4e8U
#define UX3326_COEFF_TEMP_OFF	0x4f0U
#define UX3326_COEFF_VOLT_SLOPE	0x4f8U
#define UX3326_COEFF_VOLT_OFF	0x500U
#define UX3326_COEFF_TXP_SLOPE	0x508U
#define UX3326_COEFF_TXP_OFF	0x510U

#define FPGA_REG_OPTICAL_STATE	0x000aU
#define FPGA_REG_DTX_TX_CFG	0x4400U
#define FPGA_IOC_READ		0x35U
#define FPGA_IOC_WRITE		0x36U
#define FPGA_TX_PONDIS_SOFT	(1U << 0)
#define FPGA_TX_TXEN		(1U << 1)
#define FPGA_TX_SCREN		(1U << 2)
#define FPGA_TX_AESEN		(1U << 4)
#define FPGA_TX_BIT_ORDER	(1U << 5)
#define FPGA_TX_ENABLE_BITS	(FPGA_TX_TXEN | FPGA_TX_SCREN | \
				 FPGA_TX_AESEN | FPGA_TX_BIT_ORDER)

#define UX3326_CAL_DIR		"/var/run/zte-ux3326"
#define UX3326_DEFAULT_PERIPH	"/dev/peripheral"

struct ddm_coeffs {
	double bias_slope;
	double bias_offset;
	double temp_slope;
	double temp_offset;
	double volt_slope;
	double volt_offset;
	double txp_slope;
	double txp_offset;
};

struct cal_data {
	bool loaded;
	uint8_t blob[UX3326_CAL_SIZE];
	uint32_t crc32;
	char source[192];
	struct ddm_coeffs coeff;
};

struct ddm_sample {
	bool valid;
	uint16_t raw_temp;
	uint16_t raw_vcc;
	uint16_t raw_bias;
	uint16_t raw_txp;
	double temp_c;
	double vcc_v;
	double bias_ma;
	double tx_power_dbm;
};

struct peripheral_req {
	uint8_t bus;
	uint8_t mode;
	uint8_t addr_hi;
	uint8_t addr_lo;
	uint8_t data[4];
	uint8_t reserved[4];
	uint32_t result;
} __attribute__((packed));

static void msleep(unsigned int ms)
{
	struct timespec ts = {
		.tv_sec = ms / 1000,
		.tv_nsec = (long)(ms % 1000) * 1000000L,
	};

	while (nanosleep(&ts, &ts) == -1 && errno == EINTR)
		;
}

/* Reflected IEEE 802.3 CRC32, same polynomial/init/final as zlib crc32() */
static uint32_t crc32_le(const uint8_t *buf, size_t len)
{
	uint32_t crc = 0xffffffffU;

	for (size_t i = 0; i < len; i++) {
		crc ^= buf[i];
		for (int b = 0; b < 8; b++)
			crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320U : 0U);
	}
	return ~crc;
}

/* JFFS2 node header CRC32 (non-inverted init=0, same as Linux jffs2) */
static uint32_t jffs2_hdr_crc32(const uint8_t *buf, size_t len)
{
	uint32_t crc = 0;

	for (size_t i = 0; i < len; i++) {
		crc ^= buf[i];
		for (int b = 0; b < 8; b++)
			crc = (crc & 1U) ? ((crc >> 1) ^ 0xedb88320U) :
					   (crc >> 1);
	}
	return crc;
}

static bool jffs2_hdr_valid(const uint8_t hdr[12], uint32_t max_totlen)
{
	uint16_t magic = (uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8);
	uint16_t nodetype = (uint16_t)hdr[2] | ((uint16_t)hdr[3] << 8);
	uint32_t totlen = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8) |
			  ((uint32_t)hdr[6] << 16) | ((uint32_t)hdr[7] << 24);
	uint32_t hcrc = (uint32_t)hdr[8] | ((uint32_t)hdr[9] << 8) |
			((uint32_t)hdr[10] << 16) | ((uint32_t)hdr[11] << 24);

	if (magic != 0x1985U || (nodetype & 0x0fffU) == 0U ||
	    nodetype == 0xffffU)
		return false;
	if (totlen < 12U || totlen > max_totlen)
		return false;
	return jffs2_hdr_crc32(hdr, 8U) == hcrc;
}

static bool mtd_has_valid_jffs2(const char *mtd_dev)
{
	struct mtd_info_user mi;
	int fd = open(mtd_dev, O_RDONLY | O_CLOEXEC);

	if (fd < 0)
		return false;
	memset(&mi, 0, sizeof(mi));
	if (ioctl(fd, MEMGETINFO, &mi) != 0 || mi.size < 12U ||
	    mi.erasesize < 4096U) {
		close(fd);
		return false;
	}

	uint32_t limit = mi.size > (16U * 1024U * 1024U) ?
			 (16U * 1024U * 1024U) : mi.size;
	uint32_t wsize = (mi.writesize >= 16U && mi.writesize <= mi.erasesize) ?
			 mi.writesize : 2048U;

	for (uint32_t eb = 0; eb + 12U <= limit; eb += mi.erasesize) {
		__kernel_loff_t bad = (__kernel_loff_t)eb;
		uint8_t hdr[12];

		if (ioctl(fd, MEMGETBADBLOCK, &bad) > 0)
			continue;
		if (pread(fd, hdr, sizeof(hdr), (off_t)eb) ==
		    (ssize_t)sizeof(hdr)) {
			if (jffs2_hdr_valid(hdr, mi.erasesize)) {
				close(fd);
				return true;
			}
			if (wsize + 12U <= mi.erasesize &&
			    pread(fd, hdr, sizeof(hdr),
				  (off_t)(eb + wsize)) == (ssize_t)sizeof(hdr) &&
			    jffs2_hdr_valid(hdr, mi.erasesize)) {
				close(fd);
				return true;
			}
		}
	}
	close(fd);
	return false;
}

static bool find_mtd_by_name(const char *want, char *dev_out, size_t dev_sz,
			     int *idx_out)
{
	FILE *fp = fopen("/proc/mtd", "r");
	char line[256];

	if (!fp)
		return false;
	while (fgets(line, sizeof(line), fp)) {
		char *colon = strchr(line, ':');
		char *q1 = colon ? strchr(colon, '"') : NULL;
		char *q2 = q1 ? strchr(q1 + 1, '"') : NULL;

		if (!colon || strncmp(line, "mtd", 3) != 0 || !q2)
			continue;
		*q2 = '\0';
		if (strcasecmp(q1 + 1, want) == 0) {
			char *endp = NULL;
			long idx;

			*colon = '\0';
			idx = strtol(line + 3, &endp, 10);
			if (!endp || *endp != '\0' || idx < 0 || idx > 255)
				continue;
			if (idx_out)
				*idx_out = (int)idx;
			snprintf(dev_out, dev_sz, "/dev/mtd%d", (int)idx);
			fclose(fp);
			return true;
		}
	}
	fclose(fp);
	return false;
}

static uint32_t read_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static double read_le_double(const uint8_t *p)
{
	double v = 0.0;

	memcpy(&v, p, sizeof(v));
	return v;
}

static bool double_finite(double v)
{
	uint64_t bits = 0;

	memcpy(&bits, &v, sizeof(bits));
	return ((bits >> 52) & 0x7ffU) != 0x7ffU;
}

static bool cal_validate(const uint8_t *blob, struct ddm_coeffs *coeff,
			 uint32_t *crc_out)
{
	struct ddm_coeffs c;
	uint32_t stored = read_le32(blob + UX3326_CAL_CRC_OFF);
	uint32_t calc = crc32_le(blob, UX3326_CAL_CRC_OFF);

	if (stored != calc)
		return false;

	c.bias_slope = read_le_double(blob + UX3326_COEFF_BIAS_SLOPE);
	c.bias_offset = read_le_double(blob + UX3326_COEFF_BIAS_OFF);
	c.temp_slope = read_le_double(blob + UX3326_COEFF_TEMP_SLOPE);
	c.temp_offset = read_le_double(blob + UX3326_COEFF_TEMP_OFF);
	c.volt_slope = read_le_double(blob + UX3326_COEFF_VOLT_SLOPE);
	c.volt_offset = read_le_double(blob + UX3326_COEFF_VOLT_OFF);
	c.txp_slope = read_le_double(blob + UX3326_COEFF_TXP_SLOPE);
	c.txp_offset = read_le_double(blob + UX3326_COEFF_TXP_OFF);

	if (!double_finite(c.bias_slope) || !double_finite(c.bias_offset) ||
	    !double_finite(c.temp_slope) || !double_finite(c.temp_offset) ||
	    !double_finite(c.volt_slope) || !double_finite(c.volt_offset) ||
	    !double_finite(c.txp_slope) || !double_finite(c.txp_offset))
		return false;
	if (c.bias_slope <= 0.0 || c.bias_slope > 1.0e6 ||
	    c.temp_slope <= 0.0 || c.temp_slope > 1.0e6 ||
	    c.volt_slope <= 0.0 || c.volt_slope > 1.0e6 ||
	    c.txp_slope <= 0.0 || c.txp_slope > 1.0e6)
		return false;
	if (c.bias_offset > 1.0e7 || c.bias_offset < -1.0e7 ||
	    c.temp_offset > 1.0e7 || c.temp_offset < -1.0e7 ||
	    c.volt_offset > 1.0e7 || c.volt_offset < -1.0e7 ||
	    c.txp_offset > 1.0e7 || c.txp_offset < -1.0e7)
		return false;

	if (coeff)
		*coeff = c;
	if (crc_out)
		*crc_out = stored;
	return true;
}

static bool cal_try_file(const char *path, struct cal_data *cal,
			 const char *label)
{
	struct stat st;
	uint8_t buf[UX3326_CAL_SIZE];
	ssize_t n;
	int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);

	if (fd < 0)
		return false;
	if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) ||
	    st.st_size != (off_t)UX3326_CAL_SIZE) {
		close(fd);
		return false;
	}
	n = read(fd, buf, sizeof(buf));
	close(fd);
	if (n != (ssize_t)sizeof(buf))
		return false;
	if (!cal_validate(buf, &cal->coeff, &cal->crc32))
		return false;
	memcpy(cal->blob, buf, sizeof(buf));
	cal->loaded = true;
	snprintf(cal->source, sizeof(cal->source), "%s", label);
	return true;
}

static bool ensure_private_dir(const char *path)
{
	struct stat st;

	if (mkdir(path, 0700) != 0 && errno != EEXIST)
		return false;
	if (lstat(path, &st) != 0 || !S_ISDIR(st.st_mode) ||
	    st.st_uid != geteuid())
		return false;
	if ((st.st_mode & 0777) != 0700)
		(void)chmod(path, 0700);
	return true;
}

static bool cal_try_mtd(struct cal_data *cal)
{
	static const char * const parts[] = {
		"parameter tags", "parameter_tags", "tagparam", NULL
	};
	static const char * const rels[] = {
		"bob_ux3326.bin", "BOB_UX3326.bin", "bob/bob_ux3326.bin", NULL
	};

	if (!ensure_private_dir(UX3326_CAL_DIR))
		return false;

	for (int p = 0; parts[p]; p++) {
		char mtd_dev[64], blk_dev[64], src[96], mnt_dir[128];
		struct stat sb;
		int idx = -1;
		bool found = false, mounted = false;

		if (!find_mtd_by_name(parts[p], mtd_dev, sizeof(mtd_dev),
				      &idx) || idx < 0 ||
		    !mtd_has_valid_jffs2(mtd_dev))
			continue;

		snprintf(blk_dev, sizeof(blk_dev), "/dev/mtdblock%d", idx);
		if (stat(blk_dev, &sb) != 0) {
			if (mknod(blk_dev, S_IFBLK | 0600,
				  makedev(31, (unsigned int)idx)) != 0)
				blk_dev[0] = '\0';
		}
		snprintf(mnt_dir, sizeof(mnt_dir), "%s/cal-mnt-%d",
			 UX3326_CAL_DIR, (int)getpid());
		if (mkdir(mnt_dir, 0700) != 0)
			continue;

		if (blk_dev[0] &&
		    mount(blk_dev, mnt_dir, "jffs2", MS_RDONLY, NULL) == 0)
			mounted = true;
		else {
			snprintf(src, sizeof(src), "mtd:%s", parts[p]);
			if (mount(src, mnt_dir, "jffs2", MS_RDONLY, NULL) == 0)
				mounted = true;
		}

		if (mounted) {
			for (int r = 0; rels[r]; r++) {
				char path[320], label[192];

				snprintf(path, sizeof(path), "%s/%s",
					 mnt_dir, rels[r]);
				snprintf(label, sizeof(label),
					 "mtd%d:%s:%s", idx, parts[p], rels[r]);
				if (cal_try_file(path, cal, label)) {
					found = true;
					break;
				}
			}
			(void)umount(mnt_dir);
		}
		(void)rmdir(mnt_dir);
		if (found)
			return true;
	}
	return false;
}

static bool cal_load(struct cal_data *cal, const char *explicit_path)
{
	static const char * const files[] = {
		"/etc/zte/bob_ux3326.bin",
		"/lib/firmware/zte/bob_ux3326.bin",
		"/tagparam/bob_ux3326.bin",
		"/userconfig/bob_ux3326.bin",
		"/etc/BOB_UX3326.bin",
		NULL
	};

	memset(cal, 0, sizeof(*cal));
	if (explicit_path)
		return cal_try_file(explicit_path, cal, explicit_path);

	for (int i = 0; files[i]; i++) {
		if (cal_try_file(files[i], cal, files[i]))
			return true;
	}
	return cal_try_mtd(cal);
}

/* -------------------------------------------------------------------------
 * I2C bus / UX3326 register access
 * ------------------------------------------------------------------------- */

static bool read_be32_file(const char *path, uint32_t *out)
{
	uint8_t b[4];
	int fd = open(path, O_RDONLY | O_CLOEXEC);

	if (fd < 0)
		return false;
	if (read(fd, b, 4) == 4) {
		*out = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
		       ((uint32_t)b[2] << 8) | b[3];
		close(fd);
		return true;
	}
	close(fd);
	return false;
}

static int i2c_find_dt_bus(void)
{
	DIR *d = opendir("/sys/bus/i2c/devices");
	struct dirent *de;
	int found = -1;

	if (!d)
		return -1;
	while ((de = readdir(d)) != NULL) {
		char path[256];
		uint32_t reg = 0;
		int bus = -1;

		if (sscanf(de->d_name, "i2c-%d", &bus) != 1 || bus < 0)
			continue;
		snprintf(path, sizeof(path),
			 "/sys/bus/i2c/devices/i2c-%d/of_node/reg", bus);
		if (read_be32_file(path, &reg) && reg == 0x14f04000U) {
			found = bus;
			break;
		}
	}
	closedir(d);
	return found;
}

static int i2c_open_bus(int bus)
{
	char path[32];

	snprintf(path, sizeof(path), "/dev/i2c-%d", bus);
	return open(path, O_RDWR | O_CLOEXEC);
}

static int i2c_read_reg(int fd, uint8_t reg, uint8_t *val)
{
	struct i2c_msg msgs[2] = {
		{ .addr = UX3326_I2C_ADDR, .flags = 0, .len = 1,
		  .buf = &reg },
		{ .addr = UX3326_I2C_ADDR, .flags = I2C_M_RD, .len = 1,
		  .buf = val },
	};
	struct i2c_rdwr_ioctl_data data = { .msgs = msgs, .nmsgs = 2 };

	if (ioctl(fd, I2C_RDWR, &data) < 0)
		return -errno;
	return 0;
}

static int i2c_write_reg(int fd, uint8_t reg, uint8_t val)
{
	uint8_t buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = UX3326_I2C_ADDR, .flags = 0, .len = 2, .buf = buf
	};
	struct i2c_rdwr_ioctl_data data = { .msgs = &msg, .nmsgs = 1 };

	if (ioctl(fd, I2C_RDWR, &data) < 0)
		return -errno;
	return 0;
}

static int i2c_read_be16(int fd, uint8_t reg, uint16_t *out)
{
	uint8_t hi = 0, lo = 0;
	int rc;

	rc = i2c_read_reg(fd, reg, &hi);
	if (rc)
		return rc;
	rc = i2c_read_reg(fd, (uint8_t)(reg + 1U), &lo);
	if (rc)
		return rc;
	*out = ((uint16_t)hi << 8) | lo;
	return 0;
}

static int i2c_select_bus(int override_bus)
{
	int bus;

	if (override_bus >= 0)
		return override_bus;

	bus = i2c_find_dt_bus();
	if (bus >= 0) {
		char path[32];

		snprintf(path, sizeof(path), "/dev/i2c-%d", bus);
		if (access(path, R_OK | W_OK) == 0)
			return bus;
	}

	if (access("/dev/i2c-1", R_OK | W_OK) == 0)
		return 1;

	for (bus = 0; bus < 16; bus++) {
		char path[32];
		uint8_t v = 0xff;
		int fd;

		snprintf(path, sizeof(path), "/dev/i2c-%d", bus);
		if (access(path, R_OK | W_OK) != 0)
			continue;
		fd = i2c_open_bus(bus);
		if (fd < 0)
			continue;
		if (i2c_read_reg(fd, 0, &v) == 0 && v != 0xff) {
			close(fd);
			return bus;
		}
		close(fd);
	}
	return -1;
}

static int ux3326_wait_alive(int fd)
{
	uint8_t id0 = 0xff;

	for (int i = 0; i < 10; i++) {
		if (i2c_read_reg(fd, 0, &id0) == 0 && id0 != 0xff)
			return 0;
		msleep(20);
	}
	return -ENODEV;
}

static int ux3326_read_init_block(int fd, uint8_t block[UX3326_INIT_LEN])
{
	for (uint8_t r = 0; r < UX3326_INIT_LEN; r++) {
		int rc = i2c_read_reg(fd, r, &block[r]);

		if (rc)
			return rc;
	}
	return 0;
}

static int ux3326_check_init_block(int fd, const struct cal_data *cal,
				   bool *matches, bool *sentinel_ok)
{
	uint8_t cur[UX3326_INIT_LEN];
	int rc;

	rc = ux3326_read_init_block(fd, cur);
	if (rc) {
		*matches = false;
		*sentinel_ok = false;
		return rc;
	}
	*matches = memcmp(cur, cal->blob, UX3326_INIT_LEN) == 0;
	*sentinel_ok = cur[UX3326_REG_SENTINEL1] ==
			       cal->blob[UX3326_REG_SENTINEL1] &&
		       cur[UX3326_REG_SENTINEL2] ==
			       cal->blob[UX3326_REG_SENTINEL2];
	return 0;
}

static int ux3326_program_init_block(int fd, const struct cal_data *cal,
				     bool quiet)
{
	uint8_t cur[UX3326_INIT_LEN];
	int rc;

	if (!quiet)
		printf("programming UX3326 0x00..0x27 from calibration (40 bytes, 1 ms/byte)\n");

	for (uint8_t r = 0; r < UX3326_INIT_LEN; r++) {
		rc = i2c_write_reg(fd, r, cal->blob[r]);
		if (rc) {
			fprintf(stderr, "zte-ux3326: write reg 0x%02x failed: %s\n",
				r, strerror(-rc));
			return rc;
		}
		msleep(1);
	}
	msleep(20);

	rc = ux3326_read_init_block(fd, cur);
	if (rc) {
		fprintf(stderr, "zte-ux3326: readback failed: %s\n",
			strerror(-rc));
		return rc;
	}
	for (uint8_t r = 0; r < UX3326_INIT_LEN; r++) {
		if (cur[r] != cal->blob[r]) {
			fprintf(stderr,
				"zte-ux3326: readback mismatch at reg 0x%02x: got 0x%02x expected 0x%02x\n",
				r, cur[r], cal->blob[r]);
			return -EIO;
		}
	}
	if (cur[UX3326_REG_SENTINEL1] != cal->blob[UX3326_REG_SENTINEL1] ||
	    cur[UX3326_REG_SENTINEL2] != cal->blob[UX3326_REG_SENTINEL2]) {
		fprintf(stderr, "zte-ux3326: sentinel registers did not stick\n");
		return -EIO;
	}
	return 0;
}

static bool ux3326_sample_ddm(int fd, const struct ddm_coeffs *c,
			      struct ddm_sample *s)
{
	memset(s, 0, sizeof(*s));
	if (i2c_read_be16(fd, 0x2e, &s->raw_temp) != 0 ||
	    i2c_read_be16(fd, 0x30, &s->raw_vcc) != 0 ||
	    i2c_read_be16(fd, 0x32, &s->raw_bias) != 0 ||
	    i2c_read_be16(fd, 0x34, &s->raw_txp) != 0)
		return false;
	if (s->raw_temp == 0xffff && s->raw_vcc == 0xffff &&
	    s->raw_bias == 0xffff && s->raw_txp == 0xffff)
		return false;

	s->temp_c = ((double)s->raw_temp * c->temp_slope +
		     c->temp_offset) / 256.0;
	s->vcc_v = ((double)s->raw_vcc * c->volt_slope +
		    c->volt_offset) / 10000.0;
	s->bias_ma = ((double)s->raw_bias * c->bias_slope +
		      c->bias_offset) / 500.0;
	s->tx_power_dbm = ((double)s->raw_txp * c->txp_slope +
			   c->txp_offset) / 1000.0;
	s->valid = true;
	return true;
}

/* -------------------------------------------------------------------------
 * FPGA TX gate through /dev/peripheral ABI (ioctl 0x35 / 0x36)
 * ------------------------------------------------------------------------- */

static void put_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static int fpga_read_reg(const char *path, unsigned int reg, uint32_t *val)
{
	struct peripheral_req req;
	int fd = open(path, O_RDWR | O_CLOEXEC);

	if (fd < 0)
		return -errno;
	memset(&req, 0, sizeof(req));
	req.addr_hi = (uint8_t)((reg >> 8) & 0x7f);
	req.addr_lo = (uint8_t)(reg & 0xff);
	if (ioctl(fd, FPGA_IOC_READ, &req) < 0) {
		int err = -errno;

		close(fd);
		return err;
	}
	close(fd);
	*val = req.result;
	return 0;
}

static int fpga_write_reg(const char *path, unsigned int reg, uint32_t val)
{
	struct peripheral_req req;
	int fd = open(path, O_RDWR | O_CLOEXEC);

	if (fd < 0)
		return -errno;
	memset(&req, 0, sizeof(req));
	req.addr_hi = (uint8_t)(((reg >> 8) & 0x7f) | 0x80);
	req.addr_lo = (uint8_t)(reg & 0xff);
	put_be32(req.data, val);
	if (ioctl(fd, FPGA_IOC_WRITE, &req) < 0) {
		int err = -errno;

		close(fd);
		return err;
	}
	close(fd);
	return 0;
}

static bool fpga_tx_gate_on(uint32_t cfg)
{
	return !(cfg & FPGA_TX_PONDIS_SOFT) && (cfg & FPGA_TX_TXEN);
}

static uint32_t fpga_tx_cfg_enable(uint32_t cfg)
{
	cfg &= ~FPGA_TX_PONDIS_SOFT;
	cfg |= FPGA_TX_ENABLE_BITS;
	return cfg;
}

static uint32_t fpga_tx_cfg_disable(uint32_t cfg)
{
	cfg |= FPGA_TX_PONDIS_SOFT;
	cfg &= ~FPGA_TX_TXEN;
	return cfg;
}

static void fpga_tx_force_off_if_active(const char *periph_path, bool quiet)
{
	uint32_t cfg = 0;

	if (fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &cfg) == 0 &&
	    fpga_tx_gate_on(cfg)) {
		uint32_t off = fpga_tx_cfg_disable(cfg);

		if (fpga_write_reg(periph_path, FPGA_REG_DTX_TX_CFG, off) == 0 &&
		    !quiet)
			printf("disabled active FPGA TX gate before reinit: dtx_tx_cfg 0x%08x -> 0x%08x\n",
			       cfg, off);
	}
}

/* -------------------------------------------------------------------------
 * Commands
 * ------------------------------------------------------------------------- */

static void print_cal_info(const struct cal_data *cal)
{
	if (!cal->loaded) {
		printf("cal_loaded=no\n");
		return;
	}
	printf("cal_loaded=yes source=%s crc32=0x%08x\n",
	       cal->source, cal->crc32);
	printf("init_block=");
	for (size_t i = 0; i < UX3326_INIT_LEN; i++)
		printf("%02x", cal->blob[i]);
	printf("\n");
	printf("bias_slope=%.9f bias_offset=%.9f\n",
	       cal->coeff.bias_slope, cal->coeff.bias_offset);
	printf("temp_slope=%.9f temp_offset=%.9f\n",
	       cal->coeff.temp_slope, cal->coeff.temp_offset);
	printf("volt_slope=%.9f volt_offset=%.9f\n",
	       cal->coeff.volt_slope, cal->coeff.volt_offset);
	printf("txp_slope=%.9f txp_offset=%.9f\n",
	       cal->coeff.txp_slope, cal->coeff.txp_offset);
}

static void print_ddm(const struct ddm_sample *s)
{
	if (!s->valid) {
		printf("ddm=unavailable\n");
		return;
	}
	printf("temp_c=%.3f temp_raw=0x%04x\n", s->temp_c, s->raw_temp);
	printf("vcc_v=%.3f vcc_raw=0x%04x\n", s->vcc_v, s->raw_vcc);
	printf("cal_bias=%.6f bias_ma=%.3f bias_raw=0x%04x\n",
	       s->bias_ma, s->bias_ma, s->raw_bias);
	printf("cal_txpower=%.6f tx_power_dbm=%.3f txp_raw=0x%04x\n",
	       s->tx_power_dbm, s->tx_power_dbm, s->raw_txp);
}

static int cmd_cal(const char *cal_file)
{
	struct cal_data cal;

	if (!cal_load(&cal, cal_file)) {
		fprintf(stderr, "zte-ux3326: calibration blob not found or invalid\n");
		return 1;
	}
	print_cal_info(&cal);
	return 0;
}

static int cmd_init(const char *cal_file, int bus_override,
		    const char *periph_path, bool quiet)
{
	struct cal_data cal;
	bool matches = false, sentinel_ok = false;
	int fd = -1, rc;
	int bus;

	if (!cal_load(&cal, cal_file)) {
		fprintf(stderr, "zte-ux3326: calibration blob not found or invalid\n");
		return 1;
	}
	bus = i2c_select_bus(bus_override);
	if (bus < 0) {
		fprintf(stderr, "zte-ux3326: no I2C bus with UX3326 found\n");
		return 1;
	}
	fd = i2c_open_bus(bus);
	if (fd < 0) {
		fprintf(stderr, "zte-ux3326: open /dev/i2c-%d failed: %s\n",
			bus, strerror(errno));
		return 1;
	}
	rc = ux3326_wait_alive(fd);
	if (rc) {
		fprintf(stderr, "zte-ux3326: UX3326 not responding on /dev/i2c-%d (0x%02x)\n",
			bus, UX3326_I2C_ADDR);
		close(fd);
		return 1;
	}
	rc = ux3326_check_init_block(fd, &cal, &matches, &sentinel_ok);
	if (rc) {
		fprintf(stderr, "zte-ux3326: read init block failed: %s\n",
			strerror(-rc));
		close(fd);
		return 1;
	}
	if (matches) {
		if (!quiet)
			printf("ux3326 already initialized on /dev/i2c-%d (crc32=0x%08x source=%s)\n",
			       bus, cal.crc32, cal.source);
		close(fd);
		return 0;
	}

	fpga_tx_force_off_if_active(periph_path, quiet);
	rc = ux3326_program_init_block(fd, &cal, quiet);
	close(fd);
	if (rc)
		return 1;

	if (!quiet) {
		printf("ux3326 initialized on /dev/i2c-%d (crc32=0x%08x source=%s)\n",
		       bus, cal.crc32, cal.source);
	}
	return 0;
}

static int cmd_status(const char *cal_file, int bus_override,
		      const char *periph_path)
{
	struct cal_data cal;
	struct ddm_sample ddm;
	bool matches = false, sentinel_ok = false, fpga_ok = false;
	uint32_t cfg = 0, opt = 0;
	int bus, fd, rc;

	if (!cal_load(&cal, cal_file)) {
		fprintf(stderr, "zte-ux3326: calibration blob not found or invalid\n");
		return 1;
	}

	bus = i2c_select_bus(bus_override);
	printf("bus=/dev/i2c-%d addr=0x%02x\n",
	       bus >= 0 ? bus : -1, UX3326_I2C_ADDR);
	print_cal_info(&cal);

	if (bus < 0) {
		fprintf(stderr, "zte-ux3326: no I2C bus with UX3326 found\n");
		return 1;
	}
	fd = i2c_open_bus(bus);
	if (fd < 0) {
		fprintf(stderr, "zte-ux3326: open /dev/i2c-%d failed: %s\n",
			bus, strerror(errno));
		return 1;
	}
	rc = ux3326_wait_alive(fd);
	if (rc) {
		fprintf(stderr, "zte-ux3326: UX3326 not responding on /dev/i2c-%d\n",
			bus);
		close(fd);
		return 1;
	}
	rc = ux3326_check_init_block(fd, &cal, &matches, &sentinel_ok);
	if (rc) {
		fprintf(stderr, "zte-ux3326: read init block failed: %s\n",
			strerror(-rc));
		close(fd);
		return 1;
	}
	printf("init_block=%s sentinel_ok=%s\n",
	       matches ? "match" : "mismatch",
	       sentinel_ok ? "yes" : "no");

	memset(&ddm, 0, sizeof(ddm));
	(void)ux3326_sample_ddm(fd, &cal.coeff, &ddm);
	close(fd);

	printf("fpga_tx_status=");
	if (fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &cfg) == 0 &&
	    fpga_read_reg(periph_path, FPGA_REG_OPTICAL_STATE, &opt) == 0) {
		fpga_ok = true;
		printf("ok\n");
		printf("dtx_tx_cfg=0x%08x txen=%u pondis_soft=%u laser_gate=%s\n",
		       cfg, !!(cfg & FPGA_TX_TXEN),
		       !!(cfg & FPGA_TX_PONDIS_SOFT),
		       fpga_tx_gate_on(cfg) ? "on" : "off");
		printf("optical_state=0x%08x pon_absent=%u pon_fault=%u\n",
		       opt, opt & 1U, (opt >> 1) & 1U);
	} else {
		printf("unavailable\n");
	}
	print_ddm(&ddm);
	if (ddm.valid && fpga_ok)
		printf("laser_on=%s\n",
		       (fpga_tx_gate_on(cfg) && ddm.bias_ma > 0.1) ?
		       "yes" : "no");
	return 0;
}

static int cmd_diag(const char *cal_file, int bus_override,
		    const char *periph_path)
{
	struct cal_data cal;
	struct ddm_sample ddm;
	bool matches = false, sentinel_ok = false;
	int bus, fd, rc;
	uint32_t cfg = 0, opt = 0;

	if (!cal_load(&cal, cal_file)) {
		fprintf(stderr, "zte-ux3326: calibration blob not found or invalid\n");
		return 1;
	}
	bus = i2c_select_bus(bus_override);
	printf("bus=/dev/i2c-%d addr=0x%02x\n",
	       bus >= 0 ? bus : -1, UX3326_I2C_ADDR);
	print_cal_info(&cal);
	if (bus < 0)
		return 1;
	fd = i2c_open_bus(bus);
	if (fd < 0) {
		fprintf(stderr, "zte-ux3326: open /dev/i2c-%d failed: %s\n",
			bus, strerror(errno));
		return 1;
	}
	for (uint8_t r = 0; r <= UX3326_REG_LAST; r++) {
		uint8_t v = 0xff;

		if (i2c_read_reg(fd, r, &v) != 0) {
			fprintf(stderr, "zte-ux3326: read reg 0x%02x failed\n", r);
			close(fd);
			return 1;
		}
		printf("reg[0x%02x]=0x%02x\n", r, v);
	}
	rc = ux3326_check_init_block(fd, &cal, &matches, &sentinel_ok);
	if (!rc)
		printf("init_block=%s sentinel_ok=%s\n",
		       matches ? "match" : "mismatch",
		       sentinel_ok ? "yes" : "no");
	memset(&ddm, 0, sizeof(ddm));
	(void)ux3326_sample_ddm(fd, &cal.coeff, &ddm);
	close(fd);
	print_ddm(&ddm);
	if (fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &cfg) == 0)
		printf("dtx_tx_cfg=0x%08x laser_gate=%s\n", cfg,
		       fpga_tx_gate_on(cfg) ? "on" : "off");
	if (fpga_read_reg(periph_path, FPGA_REG_OPTICAL_STATE, &opt) == 0)
		printf("optical_state=0x%08x\n", opt);
	return 0;
}

static int cmd_tx(const char *action, const char *cal_file, int bus_override,
		  const char *periph_path, bool quiet)
{
	struct cal_data cal;
	struct ddm_sample ddm;
	uint32_t cfg = 0, next = 0, readback = 0;
	int rc;

	if (!strcmp(action, "status")) {
		rc = fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &cfg);
		if (rc) {
			fprintf(stderr, "zte-ux3326: read dtx_tx_cfg failed: %s\n",
				strerror(-rc));
			return 1;
		}
		printf("dtx_tx_cfg=0x%08x txen=%u pondis_soft=%u laser_gate=%s\n",
		       cfg, !!(cfg & FPGA_TX_TXEN),
		       !!(cfg & FPGA_TX_PONDIS_SOFT),
		       fpga_tx_gate_on(cfg) ? "on" : "off");
		if (fpga_read_reg(periph_path, FPGA_REG_OPTICAL_STATE, &cfg) == 0)
			printf("optical_state=0x%08x pon_absent=%u pon_fault=%u\n",
			       cfg, cfg & 1U, (cfg >> 1) & 1U);
		return 0;
	}

	if (!strcmp(action, "off")) {
		rc = fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &cfg);
		if (rc) {
			fprintf(stderr, "zte-ux3326: read dtx_tx_cfg failed: %s\n",
				strerror(-rc));
			return 1;
		}
		next = fpga_tx_cfg_disable(cfg);
		rc = fpga_write_reg(periph_path, FPGA_REG_DTX_TX_CFG, next);
		if (rc) {
			fprintf(stderr, "zte-ux3326: write dtx_tx_cfg failed: %s\n",
				strerror(-rc));
			return 1;
		}
		rc = fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &readback);
		if (rc || readback != next) {
			fprintf(stderr, "zte-ux3326: dtx_tx_cfg readback mismatch\n");
			return 1;
		}
		if (!quiet)
			printf("tx off: dtx_tx_cfg 0x%08x -> 0x%08x\n",
			       cfg, readback);
		return 0;
	}

	if (strcmp(action, "on")) {
		fprintf(stderr, "zte-ux3326: tx action must be on, off or status\n");
		return 2;
	}

	if (!cal_load(&cal, cal_file)) {
		fprintf(stderr, "zte-ux3326: calibration blob not found or invalid\n");
		return 1;
	}
	int bus = i2c_select_bus(bus_override);
	if (bus < 0) {
		fprintf(stderr, "zte-ux3326: no I2C bus with UX3326 found\n");
		return 1;
	}
	int fd = i2c_open_bus(bus);
	if (fd < 0) {
		fprintf(stderr, "zte-ux3326: open /dev/i2c-%d failed: %s\n",
			bus, strerror(errno));
		return 1;
	}
	rc = ux3326_wait_alive(fd);
	if (rc) {
		fprintf(stderr, "zte-ux3326: UX3326 not responding\n");
		close(fd);
		return 1;
	}
	bool matches = false, sentinel_ok = false;
	rc = ux3326_check_init_block(fd, &cal, &matches, &sentinel_ok);
	if (rc || !matches || !sentinel_ok) {
		fprintf(stderr,
			"zte-ux3326: UX3326 init block does not match calibration; run 'zte-ux3326 init' first\n");
		close(fd);
		return 1;
	}

	rc = fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &cfg);
	if (rc) {
		fprintf(stderr, "zte-ux3326: read dtx_tx_cfg failed: %s\n",
			strerror(-rc));
		close(fd);
		return 1;
	}
	next = fpga_tx_cfg_enable(cfg);
	rc = fpga_write_reg(periph_path, FPGA_REG_DTX_TX_CFG, next);
	if (rc) {
		fprintf(stderr, "zte-ux3326: write dtx_tx_cfg failed: %s\n",
			strerror(-rc));
		close(fd);
		return 1;
	}
	rc = fpga_read_reg(periph_path, FPGA_REG_DTX_TX_CFG, &readback);
	if (rc || readback != next) {
		fprintf(stderr, "zte-ux3326: dtx_tx_cfg readback mismatch after enable\n");
		close(fd);
		return 1;
	}

	/* Verify that the BOSA bias loop actually came up; fail closed if not. */
	memset(&ddm, 0, sizeof(ddm));
	for (int i = 0; i < 10; i++) {
		msleep(100);
		if (ux3326_sample_ddm(fd, &cal.coeff, &ddm) && ddm.valid &&
		    ddm.bias_ma > 0.5)
			break;
	}
	close(fd);
	if (!ddm.valid || ddm.bias_ma <= 0.5) {
		fprintf(stderr,
			"zte-ux3326: FPGA TX gate enabled but UX3326 bias stayed dark; restoring TX gate off\n");
		(void)fpga_write_reg(periph_path, FPGA_REG_DTX_TX_CFG,
				     fpga_tx_cfg_disable(readback));
		return 1;
	}
	if (!quiet) {
		printf("tx on: dtx_tx_cfg 0x%08x -> 0x%08x\n", cfg, readback);
		print_ddm(&ddm);
	}
	return 0;
}

static void usage(const char *prog)
{
	fprintf(stderr,
		"usage: %s <command> [options]\n"
		"commands:\n"
		"  cal    [--cal-file PATH]                 show calibration metadata\n"
		"  status [--i2c-bus N] [--cal-file PATH]   show BOSA/DDM/FPGA status\n"
		"  init   [--quiet] [--i2c-bus N]           load calibration and init UX3326\n"
		"  diag   [--i2c-bus N]                     dump UX3326 registers and status\n"
		"  tx on|off|status [--peripheral PATH]     control FPGA dtx_tx_cfg gate\n"
		"options:\n"
		"  --quiet            suppress normal output\n"
		"  --cal-file PATH    override calibration blob\n"
		"  --i2c-bus N        override I2C bus number\n"
		"  --peripheral PATH  override /dev/peripheral path\n",
		prog);
}

int main(int argc, char **argv)
{
	const char *cmd, *action = NULL, *cal_file = NULL;
	const char *periph_path = UX3326_DEFAULT_PERIPH;
	int bus_override = -1;
	bool quiet = false;
	int start_arg = 2;

	if (argc < 2 || !strcmp(argv[1], "-h") || !strcmp(argv[1], "help")) {
		usage(argv[0]);
		return argc < 2 ? 2 : 0;
	}
	cmd = argv[1];

	if (!strcmp(cmd, "tx")) {
		if (argc < 3) {
			usage(argv[0]);
			return 2;
		}
		action = argv[2];
		start_arg = 3;
	} else if (strcmp(cmd, "cal") && strcmp(cmd, "status") &&
		   strcmp(cmd, "init") && strcmp(cmd, "diag")) {
		fprintf(stderr, "zte-ux3326: unknown command '%s'\n", cmd);
		usage(argv[0]);
		return 2;
	}

	for (int i = start_arg; i < argc; i++) {
		if (!strcmp(argv[i], "--quiet") || !strcmp(argv[i], "-q")) {
			quiet = true;
		} else if (!strcmp(argv[i], "--cal-file") && i + 1 < argc) {
			cal_file = argv[++i];
		} else if (!strcmp(argv[i], "--i2c-bus") && i + 1 < argc) {
			bus_override = atoi(argv[++i]);
		} else if (!strcmp(argv[i], "--peripheral") && i + 1 < argc) {
			periph_path = argv[++i];
		} else if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
			usage(argv[0]);
			return 0;
		} else {
			fprintf(stderr, "zte-ux3326: unknown option '%s'\n", argv[i]);
			usage(argv[0]);
			return 2;
		}
	}

	if (!strcmp(cmd, "cal"))
		return cmd_cal(cal_file);
	if (!strcmp(cmd, "init"))
		return cmd_init(cal_file, bus_override, periph_path, quiet);
	if (!strcmp(cmd, "status"))
		return cmd_status(cal_file, bus_override, periph_path);
	if (!strcmp(cmd, "diag"))
		return cmd_diag(cal_file, bus_override, periph_path);
	return cmd_tx(action, cal_file, bus_override, periph_path, quiet);
}
