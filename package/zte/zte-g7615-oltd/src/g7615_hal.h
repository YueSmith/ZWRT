/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * G7615 V1 external FPGA / PON MAC userspace hardware access.
 *
 * Uses only the native ZWRT /dev/peripheral 15-bit register ABI (ioctl
 * 0x35/0x36) and 0x0701 mini-olt frame transport in the daemon.  Register
 * addresses and indirect table access were recovered from the read-only
 * vendor xpondrv oracle trace on G7615-2.
 */
#ifndef ZTE_G7615_HAL_H
#define ZTE_G7615_HAL_H

#include <stdbool.h>
#include <stdint.h>

/* /dev/peripheral request, matching drivers/spi/spi-g7615-fpga.c. */
struct g7615_fpga_req {
	uint8_t bus;
	uint8_t mode;
	uint8_t addr_hi;
	uint8_t addr_lo;
	uint8_t data[4];
	uint8_t reserved[4];
	uint8_t result[4]; /* little-endian u32 */
} __attribute__((packed));

#define G7615_PERIPH_PATH	"/dev/peripheral"
#define G7615_IOC_READ		0x35
#define G7615_IOC_WRITE		0x36

/* Frequently used FPGA PON MAC registers (15-bit word addresses). */
#define G7615_REG_RSMCON_0		0x2009
#define G7615_REG_DPLM_CTL		0x44a0
#define G7615_REG_DPLM_DATA0		0x44a1
#define G7615_REG_DPLM_DATA1		0x44a2
#define G7615_REG_DPLM_DATA2		0x44a3
#define G7615_REG_UPPPFDTS		0x422c
#define G7615_REG_UPPPFDT0		0x4226
#define G7615_REG_UPPPFDT1		0x4227
#define G7615_REG_UPPPFDT2		0x4228
#define G7615_REG_UPPPFDT3		0x4229
#define G7615_REG_UPPPFDT4		0x422a
#define G7615_REG_UPPPFDT5		0x422b
#define G7615_REG_URX_IND_CMD		0x4205
#define G7615_REG_URX_IND_STA		0x4206
#define G7615_REG_URX_IND_DATA0		0x4207
#define G7615_REG_URSM_IND_CMD		0x2005
#define G7615_REG_URSM_IND_STA		0x2006
#define G7615_REG_URSM_IND_DATA0		0x2007
#define G7615_REG_DBA_BWMCMD		0x4a05
#define G7615_REG_DBA_BWMST		0x4a06
#define G7615_REG_DBA_BWMDAT0		0x4a07
#define G7615_REG_DBA_BWMDAT1		0x4a08
#define G7615_REG_DBA_BWMDAT2		0x4a09
#define G7615_REG_DBA_BWMDAT3		0x4a0a
#define G7615_REG_DBA_BWMDAT4		0x4a0b
#define G7615_REG_DBA_BWMDAT5		0x4a0c
#define G7615_REG_DBA_BWMDAT6		0x4a0d
#define G7615_REG_DBA_CPU_CTRL		0x4aca
#define G7615_REG_DBA_SU_CFG1		0x4ac7
#define G7615_REG_DBA_NEW_HEADER		0x4acf
#define G7615_REG_DBA_OCFG		0x4ac2
#define G7615_REG_DBA_TCONT_EN		0x4ad3
#define G7615_REG_EDTX_IND_CMD		0x4405
#define G7615_REG_EDTX_IND_STA		0x4406
#define G7615_REG_EDTX_IND_DATA0		0x4407
#define G7615_REG_DTX_TX_CFG		0x4400
#define G7615_REG_OPTICAL_STATE		0x000a
#define G7615_REG_VERSION_DATA		0x0000

#define G7615_DTX_TX_OFF		0x00000035u
#define G7615_DTX_TX_ON		0x00000036u

/* Indirect table memory IDs (FPP PON MAC). */
#define G7615_DBA_MEM_TCONT		2u
#define G7615_DBA_MEM_SN		3u
#define G7615_DBA_MEM_TCONT_DYN	4u
#define G7615_URX_MEM_TCONT		3u
#define G7615_URSM_MEM_GEM		1u

#define G7615_DBA_TBLSIZE		0x0480u
#define G7615_EDTX_TBLSIZE		0x1000u
#define G7615_URSM_TBLSIZE		0x0800u

int g7615_hal_open(void);
void g7615_hal_close(int fd);
int g7615_hal_reg_read(int fd, uint16_t reg, uint32_t *val);
int g7615_hal_reg_write(int fd, uint16_t reg, uint32_t val);
int g7615_hal_tx_off(int fd);
int g7615_hal_tx_on(int fd);
int g7615_hal_hw_init(int fd);

/* Downstream/upstream PLOAM. */
int g7615_hal_ploam_send(int fd, uint8_t onu_id, uint8_t msg_id,
			 const uint8_t data[10], unsigned int times);
int g7615_hal_ploam_recv(int fd, uint8_t *onu_id, uint8_t *msg_id,
			 uint8_t data[10], uint32_t *info3, uint32_t *info4);
int g7615_hal_drain_ploam(int fd);

/* Discovery/ranging SN window (DBA mem_id 3, 4 x 64-bit BWmap entries). */
int g7615_hal_sn_window(int fd, bool ranging);

/* Per-ONU table setup helpers. */
int g7615_hal_enable_tcont(int fd, uint16_t alloc, uint8_t onu_id, bool en);
int g7615_hal_stage_omcc(int fd, uint8_t onu_id);
int g7615_hal_stage_data(int fd, uint8_t onu_id, uint16_t alloc_id,
			 uint16_t up_gem, uint8_t omci_dest, uint8_t data_dest);

#endif
