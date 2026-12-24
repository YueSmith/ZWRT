// SPDX-License-Identifier: GPL-2.0-only
/*
 * G7615 V1 external FPGA PON-MAC userspace HAL.
 *
 * Register/table sequences below are the subset recovered from the
 * read-only vendor xpondrv oracle trace that is needed for one GPON ONU:
 * FPP PON-MAC init, discovery/ranging SN windows, T-CONT/GEM tables and
 * downstream/upstream PLOAM.  No PPU/ZFP/ZCAM microcode or writes are used.
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "g7615_hal.h"

static void msleep(unsigned int ms)
{
	struct timespec ts = {
		.tv_sec = ms / 1000U,
		.tv_nsec = (long)(ms % 1000U) * 1000000L,
	};

	while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
		;
}

static void usleep_retry(unsigned int us)
{
	struct timespec ts = {
		.tv_sec = us / 1000000U,
		.tv_nsec = (long)(us % 1000000U) * 1000L,
	};

	while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
		;
}

int g7615_hal_open(void)
{
	int fd = open(G7615_PERIPH_PATH, O_RDWR | O_CLOEXEC);

	if (fd < 0)
		return -errno;
	return fd;
}

void g7615_hal_close(int fd)
{
	if (fd >= 0)
		close(fd);
}

int g7615_hal_reg_read(int fd, uint16_t reg, uint32_t *val)
{
	struct g7615_fpga_req req;
	int ret;

	if (fd < 0)
		return -EBADF;
	memset(&req, 0, sizeof(req));
	req.addr_hi = (uint8_t)((reg >> 8) & 0x7fU);
	req.addr_lo = (uint8_t)(reg & 0xffU);
	ret = ioctl(fd, G7615_IOC_READ, &req);
	if (ret < 0)
		return -errno;
	if (val) {
		uint32_t v = (uint32_t)req.result[0] |
			     ((uint32_t)req.result[1] << 8) |
			     ((uint32_t)req.result[2] << 16) |
			     ((uint32_t)req.result[3] << 24);
		*val = v;
	}
	return 0;
}

int g7615_hal_reg_write(int fd, uint16_t reg, uint32_t val)
{
	struct g7615_fpga_req req;
	int ret;

	if (fd < 0)
		return -EBADF;
	memset(&req, 0, sizeof(req));
	req.addr_hi = (uint8_t)(((reg >> 8) & 0x7fU) | 0x80U);
	req.addr_lo = (uint8_t)(reg & 0xffU);
	req.data[0] = (uint8_t)(val >> 24);
	req.data[1] = (uint8_t)(val >> 16);
	req.data[2] = (uint8_t)(val >> 8);
	req.data[3] = (uint8_t)val;
	ret = ioctl(fd, G7615_IOC_WRITE, &req);
	if (ret < 0)
		return -errno;
	return 0;
}

int g7615_hal_tx_off(int fd)
{
	uint32_t v = 0;
	int rc;

	rc = g7615_hal_reg_write(fd, G7615_REG_DTX_TX_CFG, G7615_DTX_TX_OFF);
	if (rc)
		return rc;
	msleep(1);
	rc = g7615_hal_reg_read(fd, G7615_REG_DTX_TX_CFG, &v);
	if (rc)
		return rc;
	/* txen is bit1; it must be 0 after shutdown. */
	if (v & 0x2U)
		return -EIO;
	return 0;
}

int g7615_hal_tx_on(int fd)
{
	uint32_t v = 0;
	int rc;

	rc = g7615_hal_reg_write(fd, G7615_REG_DTX_TX_CFG, G7615_DTX_TX_ON);
	if (rc)
		return rc;
	msleep(1);
	rc = g7615_hal_reg_read(fd, G7615_REG_DTX_TX_CFG, &v);
	if (rc)
		return rc;
	if ((v & 0x3U) != 0x2U) {
		(void)g7615_hal_reg_write(fd, G7615_REG_DTX_TX_CFG,
					  G7615_DTX_TX_OFF);
		return -EIO;
	}
	return 0;
}

static int poll_done(int fd, uint16_t sta_reg)
{
	uint32_t v = 0;
	int i;

	for (i = 0; i < 100; i++) {
		if (g7615_hal_reg_read(fd, sta_reg, &v) == 0 && (v & 1U))
			return 0;
		usleep_retry(100);
	}
	return -ETIMEDOUT;
}

/* Stock fpp_ponmac_ind_write: cmd first, then data words high to low. */
static int ind_write_n(int fd, uint16_t cmd_reg, uint16_t sta_reg,
		       uint16_t data0_reg, uint32_t cmd,
		       const uint32_t *words, unsigned int n)
{
	int rc;
	unsigned int i;

	rc = g7615_hal_reg_write(fd, cmd_reg, cmd);
	if (rc)
		return rc;
	for (i = n; i-- > 0;) {
		rc = g7615_hal_reg_write(fd, (uint16_t)(data0_reg + i),
					 words[i]);
		if (rc)
			return rc;
	}
	return poll_done(fd, sta_reg);
}

static int dba_tcont_write(int fd, uint16_t alloc, const uint32_t w[7])
{
	uint32_t cmd = (G7615_DBA_MEM_TCONT << 20) | (alloc & 0xfffffU);

	return ind_write_n(fd, G7615_REG_DBA_BWMCMD, G7615_REG_DBA_BWMST,
			   G7615_REG_DBA_BWMDAT0, cmd, w, 7);
}

static int dba_dyn_write(int fd, uint16_t alloc, uint32_t val)
{
	uint32_t cmd = (G7615_DBA_MEM_TCONT_DYN << 20) | (alloc & 0xfffffU);

	return ind_write_n(fd, G7615_REG_DBA_BWMCMD, G7615_REG_DBA_BWMST,
			   G7615_REG_DBA_BWMDAT0, cmd, &val, 1);
}

static int dba_sn_write(int fd, unsigned int addr, uint32_t lo, uint32_t hi)
{
	uint32_t cmd = (G7615_DBA_MEM_SN << 20) | (addr & 0xfffffU);
	uint32_t w[2] = { lo, hi };

	return ind_write_n(fd, G7615_REG_DBA_BWMCMD, G7615_REG_DBA_BWMST,
			   G7615_REG_DBA_BWMDAT0, cmd, w, 2);
}

static int urx_tcont_write(int fd, uint16_t alloc, uint8_t onu_id, bool en)
{
	uint32_t cmd = (G7615_URX_MEM_TCONT << 20) | (alloc & 0xfffffU);
	uint32_t val = (en ? 0x100U : 0U) | onu_id;

	return ind_write_n(fd, G7615_REG_URX_IND_CMD, G7615_REG_URX_IND_STA,
			   G7615_REG_URX_IND_DATA0, cmd, &val, 1);
}

static int ursm_gem_write(int fd, uint16_t gem, uint32_t dest)
{
	uint32_t cmd = (G7615_URSM_MEM_GEM << 20) | (gem & 0x7ffU);

	return ind_write_n(fd, G7615_REG_URSM_IND_CMD, G7615_REG_URSM_IND_STA,
			   G7615_REG_URSM_IND_DATA0, cmd, &dest, 1);
}

static int edtx_write(int fd, unsigned int mem_id, uint16_t addr,
		      uint32_t val)
{
	uint32_t cmd = ((mem_id & 0xfU) << 20) | (addr & 0xfffffU);

	return ind_write_n(fd, G7615_REG_EDTX_IND_CMD, G7615_REG_EDTX_IND_STA,
			   G7615_REG_EDTX_IND_DATA0, cmd, &val, 1);
}

/*
 * First 9 direct writes from the oracle (PON core reset/clock setup), then
 * table clear, then the remaining 42 configuration writes.  The two idle
 * DBA BWmap entries and idle map writes are inserted at the oracle positions.
 */
static const struct {
	uint16_t reg;
	uint32_t val;
} g7615_direct_init[] = {
	{ 0x4030, 0x00000001 }, /* gpon_glrst_hw */
	{ 0x4030, 0x00000000 },
	{ 0x4031, 0x00000001 }, /* gpon_glrst_soft */
	{ 0x4031, 0x00000000 },
	{ 0x4636, 0x00000000 },
	{ 0x4644, 0x00000000 },
	{ 0x2313, 0x00000001 }, /* mopc_en */
	{ 0x0807, 0x00000003 }, /* gii_cfg */
	{ 0x4033, 0x00000000 }, /* gpon_gint_en */
	{ 0x4ac9, 0x0000959c },
	{ 0x4ac8, 0x00012c6c },
	{ 0x4ac9, 0x0000970b },
	{ 0x4a45, 0x00000000 },
	{ 0x4a45, 0x00000000 },
	{ 0x3504, 0x0000000f },
	{ 0x4221, 0x0000000c },
	{ 0x4222, 0x00000349 },
	{ 0x4220, 0x00000002 },
	{ 0x4223, 0x2fab5983 },
	{ 0x4222, 0x00000334 },
	{ 0x422f, 0x00000001 },
	{ 0x4221, 0x0000000c },
	{ 0x428b, 0x00010400 },
	{ 0x4224, 0x0004271e },
	{ 0x4225, 0x962a993c },
	{ 0x2008, 0x00402580 },
	{ 0x200a, 0x000e07bc },
	{ 0x4413, 0x00c00080 },
	{ 0x422d, 0x40000000 },
	{ 0x44ec, 0x00010015 },
	{ 0x421b, 0x00007f80 },
	{ 0x2009, 0x00000008 },
	{ 0x2009, 0x00000008 },
	{ 0x4ac0, 0x00040300 },
	{ 0x4ac1, 0x5528202c },
	{ 0x4ac8, 0x00112c6c },
	{ 0x2009, 0x00000009 }, /* rsm_en0 + crc_err_cpu_en0 */
	{ 0x4ac3, 0x0012fc04 },
	{ 0x4ac7, 0x201fff77 },
	{ 0x4acb, 0x00000001 },
	{ 0x4acc, 0x6411b4c3 },
	{ 0x4ad4, 0x21012100 },
	{ 0x4ad2, 0x00000003 },
	{ 0x4aca, 0x00000000 },
	{ 0x4ad3, 0x00000003 }, /* dba_tcont_en */
	{ 0x4aca, 0x00000001 },
	{ 0x4a44, 0x00010001 },
	{ 0x4aca, 0x00000000 },
	{ 0x4a45, 0x00000000 },
	{ 0x4a45, 0x00000001 },
	{ 0x4a44, 0x00010101 },
};

static int clear_table(int fd, uint16_t cmd_reg, uint16_t sta_reg,
		       uint16_t data0_reg, unsigned int mem_id,
		       unsigned int size, unsigned int words)
{
	uint32_t zero[7] = { 0 };
	unsigned int addr;
	int rc;

	for (addr = 0; addr < size; addr++) {
		uint32_t cmd = ((mem_id & 0xffU) << 20) | addr;

		rc = ind_write_n(fd, cmd_reg, sta_reg, data0_reg, cmd,
				 zero, words);
		if (rc)
			return rc;
	}
	return 0;
}

int g7615_hal_hw_init(int fd)
{
	unsigned int i;
	int rc;

	if (fd < 0)
		return -EBADF;

	rc = g7615_hal_tx_off(fd);
	if (rc)
		return rc;

	/* Reset/clock/global setup first, matching stock FPP order. */
	for (i = 0; i < 9; i++) {
		rc = g7615_hal_reg_write(fd, g7615_direct_init[i].reg,
					 g7615_direct_init[i].val);
		if (rc)
			return rc;
		if (i == 0 || i == 2)
			msleep(10);
		else if (i == 1 || i == 3)
			usleep_retry(500);
	}
	usleep_retry(500);

	/* Clear the PON MAC indirect tables while the laser gate is off. */
	rc = clear_table(fd, G7615_REG_URX_IND_CMD, G7615_REG_URX_IND_STA,
			 G7615_REG_URX_IND_DATA0, G7615_URX_MEM_TCONT,
			 G7615_DBA_TBLSIZE, 1);
	if (rc)
		return rc;
	rc = clear_table(fd, G7615_REG_EDTX_IND_CMD, G7615_REG_EDTX_IND_STA,
			 G7615_REG_EDTX_IND_DATA0, 0,
			 G7615_EDTX_TBLSIZE, 1);
	if (rc)
		return rc;
	rc = clear_table(fd, G7615_REG_URSM_IND_CMD, G7615_REG_URSM_IND_STA,
			 G7615_REG_URSM_IND_DATA0, G7615_URSM_MEM_GEM,
			 G7615_URSM_TBLSIZE, 1);
	if (rc)
		return rc;
	/* The second URSM table (mem_id 17) is cleared by stock init too. */
	rc = clear_table(fd, G7615_REG_URSM_IND_CMD, G7615_REG_URSM_IND_STA,
			 G7615_REG_URSM_IND_DATA0, 17,
			 G7615_URSM_TBLSIZE, 1);
	if (rc)
		return rc;
	rc = clear_table(fd, G7615_REG_DBA_BWMCMD, G7615_REG_DBA_BWMST,
			 G7615_REG_DBA_BWMDAT0, G7615_DBA_MEM_TCONT,
			 G7615_DBA_TBLSIZE, 7);
	if (rc)
		return rc;
	rc = clear_table(fd, G7615_REG_DBA_BWMCMD, G7615_REG_DBA_BWMST,
			 G7615_REG_DBA_BWMDAT0, G7615_DBA_MEM_TCONT_DYN,
			 G7615_DBA_TBLSIZE, 1);
	if (rc)
		return rc;

	for (i = 9; i < sizeof(g7615_direct_init) / sizeof(g7615_direct_init[0]);
	     i++) {
		rc = g7615_hal_reg_write(fd, g7615_direct_init[i].reg,
					 g7615_direct_init[i].val);
		if (rc)
			return rc;
		if (g7615_direct_init[i].reg == 0x4aca &&
		    g7615_direct_init[i].val == 0x00000001) {
			/* BwMapInitToHW: idle map in both banks. */
			uint32_t idle[2] = { 0x00000000, 0x23000000 };

			rc = ind_write_n(fd, G7615_REG_DBA_BWMCMD,
					 G7615_REG_DBA_BWMST,
					 G7615_REG_DBA_BWMDAT0, 0x00000000,
					 idle, 2);
			if (rc)
				return rc;
			rc = ind_write_n(fd, G7615_REG_DBA_BWMCMD,
					 G7615_REG_DBA_BWMST,
					 G7615_REG_DBA_BWMDAT0, 0x00100000,
					 idle, 2);
			if (rc)
				return rc;
		}
		usleep_retry(100);
	}

	/* Keep the downstream TX gate explicitly off after init. */
	return g7615_hal_tx_off(fd);
}

int g7615_hal_ploam_send(int fd, uint8_t onu_id, uint8_t msg_id,
			 const uint8_t data[10], unsigned int times)
{
	uint32_t d0 = ((uint32_t)onu_id << 24) |
		      ((uint32_t)msg_id << 16) |
		      ((uint32_t)data[0] << 8) | data[1];
	uint32_t d1 = ((uint32_t)data[2] << 24) |
		      ((uint32_t)data[3] << 16) |
		      ((uint32_t)data[4] << 8) | data[5];
	uint32_t d2 = ((uint32_t)data[6] << 24) |
		      ((uint32_t)data[7] << 16) |
		      ((uint32_t)data[8] << 8) | data[9];
	uint32_t ctl = 0;
	int rc, i;

	if (fd < 0)
		return -EBADF;
	if (times < 1U || times > 3U)
		times = 3U;

	/* Wait for the previous PLOAM command window to be free. */
	for (i = 0; i < 100; i++) {
		rc = g7615_hal_reg_read(fd, G7615_REG_DPLM_CTL, &ctl);
		if (rc)
			return rc;
		if (!(ctl & 1U))
			break;
		usleep_retry(100);
	}

	rc = g7615_hal_reg_write(fd, G7615_REG_DPLM_DATA0, d0);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DPLM_DATA1, d1);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DPLM_DATA2, d2);
	if (rc)
		return rc;
	/* dplm_times [2:1] + dplm_sta BIT0; stock writes 0x7 (3 copies). */
	rc = g7615_hal_reg_write(fd, G7615_REG_DPLM_CTL,
				 (times << 1) | 1U);
	if (rc)
		return rc;
	/* Give the three 125 us GTC frames time to leave the FIFO. */
	usleep_retry(1200);
	return 0;
}

int g7615_hal_ploam_recv(int fd, uint8_t *onu_id, uint8_t *msg_id,
			 uint8_t data[10], uint32_t *info3, uint32_t *info4)
{
	uint32_t sta = 0, d0 = 0, d1 = 0, d2 = 0, i3 = 0, i4 = 0, i5 = 0;
	int rc;

	if (fd < 0)
		return -EBADF;
	rc = g7615_hal_reg_read(fd, G7615_REG_UPPPFDTS, &sta);
	if (rc)
		return rc;
	if (!(sta & 1U))
		return 0;

	rc = g7615_hal_reg_read(fd, G7615_REG_UPPPFDT0, &d0);
	if (rc)
		return rc;
	rc = g7615_hal_reg_read(fd, G7615_REG_UPPPFDT1, &d1);
	if (rc)
		return rc;
	rc = g7615_hal_reg_read(fd, G7615_REG_UPPPFDT2, &d2);
	if (rc)
		return rc;
	rc = g7615_hal_reg_read(fd, G7615_REG_UPPPFDT3, &i3);
	if (rc)
		return rc;
	rc = g7615_hal_reg_read(fd, G7615_REG_UPPPFDT4, &i4);
	if (rc)
		return rc;
	(void)g7615_hal_reg_read(fd, G7615_REG_UPPPFDT5, &i5);

	/* Pop the FIFO entry (set_gurx_ploamu_state: write 1 to 0x422c). */
	rc = g7615_hal_reg_write(fd, G7615_REG_UPPPFDTS, 1U);
	if (rc)
		return rc;

	if (i3 & (1U << 9)) /* hardware CRC error bit */
		return -EBADMSG;

	if (onu_id)
		*onu_id = (uint8_t)((d0 >> 24) & 0xffU);
	if (msg_id)
		*msg_id = (uint8_t)((d0 >> 16) & 0xffU);
	if (data) {
		data[0] = (uint8_t)((d0 >> 8) & 0xffU);
		data[1] = (uint8_t)(d0 & 0xffU);
		data[2] = (uint8_t)((d1 >> 24) & 0xffU);
		data[3] = (uint8_t)((d1 >> 16) & 0xffU);
		data[4] = (uint8_t)((d1 >> 8) & 0xffU);
		data[5] = (uint8_t)(d1 & 0xffU);
		data[6] = (uint8_t)((d2 >> 24) & 0xffU);
		data[7] = (uint8_t)((d2 >> 16) & 0xffU);
		data[8] = (uint8_t)((d2 >> 8) & 0xffU);
		data[9] = (uint8_t)(d2 & 0xffU);
	}
	if (info3)
		*info3 = i3;
	if (info4)
		*info4 = i4;
	return 1;
}

int g7615_hal_drain_ploam(int fd)
{
	int n = 0;

	while (n < 256) {
		int rc = g7615_hal_ploam_recv(fd, NULL, NULL, NULL, NULL, NULL);

		if (rc == 0)
			break;
		if (rc < 0 && rc != -EBADMSG)
			return rc;
		n++;
	}
	return n;
}

int g7615_hal_sn_window(int fd, bool ranging)
{
	/* 4 x 64-bit BWmap entries for the broadcast/ranging grant window. */
	const uint32_t lo[4] = {
		0x001e4befU, 0x00003778U, 0x37793785U, 0x37864bc8U,
	};
	const uint32_t hi[4] = {
		0x850ff000U, 0x040ff000U, 0xc8001400U, 0x470ff000U,
	};
	uint32_t cc = 0;
	int rc, i;

	if (fd < 0)
		return -EBADF;
	/* Wait until the previous SN/ranging window was taken. */
	for (i = 0; i < 500; i++) {
		rc = g7615_hal_reg_read(fd, G7615_REG_DBA_CPU_CTRL, &cc);
		if (rc)
			return rc;
		if (!(cc & (1U << 4)))
			break;
		usleep_retry(1000);
	}
	if (cc & (1U << 4))
		return -EBUSY;

	for (i = 0; i < 4; i++) {
		uint32_t h = hi[i];

		if (i == 2 && ranging)
			h = 0xc8001400U;
		rc = dba_sn_write(fd, (unsigned int)i, lo[i], h);
		if (rc)
			return rc;
	}
	rc = g7615_hal_reg_read(fd, G7615_REG_DBA_CPU_CTRL, &cc);
	if (rc)
		return rc;
	cc &= ~((0xfffU << 11) | (0x3fU << 5));
	cc |= (1U << 11) | ((4U - 1U) << 5) | (1U << 4);
	return g7615_hal_reg_write(fd, G7615_REG_DBA_CPU_CTRL, cc);
}

int g7615_hal_enable_tcont(int fd, uint16_t alloc, uint8_t onu_id, bool en)
{
	return urx_tcont_write(fd, alloc, onu_id, en);
}

int g7615_hal_stage_omcc(int fd, uint8_t onu_id)
{
	static const uint32_t omcc_pre[7] = {
		0x0000002cU, 0x80002c00U, 0x070fff89U, 0U, 0U, 0U, 0U,
	};
	int rc;

	rc = urx_tcont_write(fd, onu_id, onu_id, true);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_CPU_CTRL, 0x00000864U);
	if (rc)
		return rc;
	rc = dba_tcont_write(fd, onu_id, omcc_pre);
	if (rc)
		return rc;
	rc = dba_dyn_write(fd, onu_id, 0x00000008U);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_SU_CFG1, 0x20000177U);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_NEW_HEADER, 0x1fff1fffU);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_OCFG, 0x00000001U);
	if (rc)
		return rc;
	return g7615_hal_reg_write(fd, G7615_REG_DBA_CPU_CTRL, 0x00000860U);
}

int g7615_hal_stage_data(int fd, uint8_t onu_id, uint16_t alloc_id,
			 uint16_t up_gem, uint8_t omci_dest, uint8_t data_dest)
{
	static const uint32_t omcc_post[7] = {
		0x0000002cU, 0x80002c00U, 0x05008009U, 0U, 0U, 0U, 0U,
	};
	static const uint32_t data_tcont[7] = {
		0x3e800032U, 0x212c4b00U, 0x028fff89U, 0U, 0U,
		0x037fffffU, 0U,
	};
	int rc;

	rc = urx_tcont_write(fd, onu_id, onu_id, true);
	if (rc)
		return rc;
	rc = urx_tcont_write(fd, alloc_id, onu_id, true);
	if (rc)
		return rc;

	rc = ursm_gem_write(fd, onu_id, omci_dest);
	if (rc)
		return rc;
	rc = ursm_gem_write(fd, up_gem, data_dest);
	if (rc)
		return rc;

	rc = edtx_write(fd, 0, onu_id, 0x00000002U);
	if (rc)
		return rc;
	rc = edtx_write(fd, 0, up_gem, 0x00000002U);
	if (rc)
		return rc;

	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_CPU_CTRL, 0x00000864U);
	if (rc)
		return rc;
	rc = dba_tcont_write(fd, onu_id, omcc_post);
	if (rc)
		return rc;
	rc = dba_tcont_write(fd, alloc_id, data_tcont);
	if (rc)
		return rc;
	rc = dba_dyn_write(fd, alloc_id, 0x00000008U);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_SU_CFG1, 0x20000177U);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_NEW_HEADER, 0x1fff0100U);
	if (rc)
		return rc;
	rc = g7615_hal_reg_write(fd, G7615_REG_DBA_OCFG, 0x00000002U);
	if (rc)
		return rc;
	return g7615_hal_reg_write(fd, G7615_REG_DBA_CPU_CTRL, 0x00000860U);
}
