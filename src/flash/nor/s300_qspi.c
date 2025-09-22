// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   Copyright (C) 2024 OpenOCD Contributors                               *
 *   S300 QSPI Flash Controller Driver                                     *
 *                                                                         *
 *   Based on S300 BSP qspi_cadence driver and OpenOCD flash drivers      *
 ***************************************************************************/

/*
 * S300 QSPI Flash Controller Driver
 * 
 * This driver supports external SPI Flash connected through S300's
 * Cadence QSPI controller using STIG (Software Triggered Instruction
 * Generator) mode for maximum compatibility.
 * 
 * Controller register base: 0x4000D000UL
 * Flash memory mapped base: 0x08000000UL
 * 
 * Supported operations:
 * - Flash identification
 * - Sector/Block erase (4KB, 32KB, 64KB)
 * - Page program (up to 256 bytes)
 * - Fast read
 * - Status register operations
 * - Software reset
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/binarybuffer.h>
#include <helper/bits.h>
#include <helper/time_support.h>
#include <target/algorithm.h>
#include <target/armv7m.h>
#include <inttypes.h>

/* S300 QSPI Controller Register Base */
#define S300_QSPI_REG_BASE      0x4000D000UL
#define S300_QSPI_FLASH_BASE    0x08000000UL

/* Cadence QSPI Register Offsets (key subset for STIG mode) */
#define CQSPI_REG_CONFIG                 0x00u
#define   CQSPI_CFG_ENABLE               (1u << 0)
#define   CQSPI_CFG_CLK_POL              (1u << 1)
#define   CQSPI_CFG_CLK_PHA              (1u << 2)
#define   CQSPI_CFG_DIRECT               (1u << 7)
#define   CQSPI_CFG_CHIPSELECT_LSB       10u
#define   CQSPI_CFG_CHIPSELECT_MASK      0xFu
#define   CQSPI_CFG_BAUD_LSB             19u
#define   CQSPI_CFG_BAUD_MASK            0xFu
#define   CQSPI_CFG_IDLE                 (1u << 31)

#define CQSPI_REG_SIZE                   0x14u
#define   CQSPI_SIZE_ADDR_LSB            0u
#define   CQSPI_SIZE_ADDR_MASK           0xFu
#define   CQSPI_SIZE_PAGE_LSB            4u
#define   CQSPI_SIZE_BLOCK_LSB           16u

#define CQSPI_REG_REMAP                  0x24u

#define CQSPI_REG_IRQSTATUS              0x40u
#define CQSPI_REG_IRQMASK                0x44u

/* STIG Command Control Register */
#define CQSPI_REG_CMDCTRL                0x90u
#define   CQSPI_CMDCTRL_EXECUTE          (1u << 0)
#define   CQSPI_CMDCTRL_INPROGRESS       (1u << 1)
#define   CQSPI_CMDCTRL_MEM_BANK_EN      (1u << 2)
#define   CQSPI_CMDCTRL_DUMMY_LSB        7u
#define   CQSPI_CMDCTRL_DUMMY_MASK       0x1Fu
#define   CQSPI_CMDCTRL_WR_BYTES_LSB     12u
#define   CQSPI_CMDCTRL_WR_BYTES_MASK    0x7u
#define   CQSPI_CMDCTRL_WR_EN_LSB        15u
#define   CQSPI_CMDCTRL_ADD_BYTES_LSB    16u
#define   CQSPI_CMDCTRL_ADD_BYTES_MASK   0x3u
#define   CQSPI_CMDCTRL_MODE_EN          (1u << 18)
#define   CQSPI_CMDCTRL_ADDR_EN_LSB      19u
#define   CQSPI_CMDCTRL_RD_BYTES_LSB     20u
#define   CQSPI_CMDCTRL_RD_BYTES_MASK    0x7u
#define   CQSPI_CMDCTRL_RD_EN_LSB        23u
#define   CQSPI_CMDCTRL_OPCODE_LSB       24u
#define   CQSPI_CMDCTRL_OPCODE_MASK      0xFFu

#define CQSPI_REG_CMDADDRESS             0x94u
#define CQSPI_REG_CMDREADDATALOWER       0xA0u
#define CQSPI_REG_CMDREADDATAUPPER       0xA4u
#define CQSPI_REG_CMDWRITEDATALOWER      0xA8u
#define CQSPI_REG_CMDWRITEDATAUPPER      0xACu

/* Common SPI Flash Commands */
#define W25Q_CMD_RDID         0x9Fu  /* Read JEDEC ID */
#define W25Q_CMD_RDSR1        0x05u  /* Read Status Register 1 */
#define W25Q_CMD_WREN         0x06u  /* Write Enable */
#define W25Q_CMD_WRDI         0x04u  /* Write Disable */
#define W25Q_CMD_PP           0x02u  /* Page Program */
#define W25Q_CMD_READ         0x03u  /* Read Data */
#define W25Q_CMD_FAST         0x0Bu  /* Fast Read */
#define W25Q_CMD_SE_4K        0x20u  /* 4KB Sector Erase */
#define W25Q_CMD_BE_32K       0x52u  /* 32KB Block Erase */
#define W25Q_CMD_BE_64K       0xD8u  /* 64KB Block Erase */
#define W25Q_CMD_CE           0xC7u  /* Chip Erase */
#define W25Q_CMD_RSTEN        0x66u  /* Reset Enable */
#define W25Q_CMD_RST          0x99u  /* Reset Device */

/* Status Register Bits */
#define SR1_BUSY              (1u << 0)  /* Busy bit */
#define SR1_WEL               (1u << 1)  /* Write Enable Latch */

/* Timeout values */
#define QSPI_TIMEOUT_MS       5000
#define ERASE_TIMEOUT_MS      10000
#define PROGRAM_TIMEOUT_MS    5000

/**
 * S300 QSPI Flash Bank private data
 */
struct s300_qspi_flash_bank {
	bool probed;
	uint32_t reg_base;           /* QSPI controller register base */
	uint32_t flash_base;         /* Flash memory mapped base address */
	uint32_t jedec_id;           /* JEDEC ID of the flash */
	uint32_t page_size;          /* Page size (typically 256 bytes) */
	uint32_t sector_size;        /* Sector size (typically 4KB) */
	uint32_t ref_clk_hz;         /* Reference clock frequency */
	uint32_t sclk_hz;            /* SPI clock frequency */
};

/* Forward declarations */
static int s300_qspi_wait_idle(struct flash_bank *bank);
static int s300_qspi_stig_exec(struct flash_bank *bank, uint32_t cmdctrl);
static int s300_qspi_read_id(struct flash_bank *bank, uint32_t *id);
static int s300_qspi_read_status(struct flash_bank *bank, uint8_t *status);
static int s300_qspi_wait_ready(struct flash_bank *bank, uint32_t timeout_ms);
static int s300_qspi_stig_read(struct flash_bank *bank, uint8_t opcode, 
	uint32_t addr, unsigned addr_bytes, unsigned dummy_cycles, 
	void *buffer, uint32_t length);
static int s300_qspi_stig_write(struct flash_bank *bank, uint8_t opcode,
	uint32_t addr, unsigned addr_bytes, const void *buffer, uint32_t length);
static int s300_qspi_enter_xip_mode(struct flash_bank *bank);
static int s300_qspi_exit_xip_mode(struct flash_bank *bank);

/**
 * Decode flash information from JEDEC ID
 */
static int s300_qspi_decode_flash_info(uint32_t jedec_id, uint32_t *capacity, 
	char *name, size_t name_size)
{
	uint8_t manufacturer = jedec_id & 0xFF;         /* Byte 0 */
	uint8_t memory_type = (jedec_id >> 8) & 0xFF;   /* Byte 1 */
	uint8_t capacity_code = (jedec_id >> 16) & 0xFF; /* Byte 2 */
	
	*capacity = 0;
	
	switch (manufacturer) {
	case 0xEF: /* Winbond */
		if (memory_type == 0x40) { /* W25Q series */
			if (capacity_code >= 16 && capacity_code <= 25) {
				*capacity = 1 << capacity_code;
				switch (capacity_code) {
				case 0x14: snprintf(name, name_size, "Winbond W25Q80"); break;
				case 0x15: snprintf(name, name_size, "Winbond W25Q16"); break;
				case 0x16: snprintf(name, name_size, "Winbond W25Q32"); break;
				case 0x17: snprintf(name, name_size, "Winbond W25Q64"); break;
				case 0x18: snprintf(name, name_size, "Winbond W25Q128"); break;
				case 0x19: snprintf(name, name_size, "Winbond W25Q256"); break;
				default: snprintf(name, name_size, "Winbond W25Q series"); break;
				}
				return ERROR_OK;
			}
		}
		break;
	case 0x20: /* Micron/ST */
		if (memory_type == 0xBA || memory_type == 0xBB) { /* N25Q series */
			if (capacity_code >= 16 && capacity_code <= 21) {
				*capacity = 1 << capacity_code;
				snprintf(name, name_size, "Micron N25Q series");
				return ERROR_OK;
			}
		}
		break;
	case 0x1F: /* Atmel/Microchip */
		if (memory_type == 0x47) { /* AT25SF series */
			if (capacity_code >= 16 && capacity_code <= 19) {
				*capacity = 1 << capacity_code;
				snprintf(name, name_size, "Atmel AT25SF series");
				return ERROR_OK;
			}
		}
		break;
	case 0xC2: /* Macronix */
		if (memory_type == 0x20) { /* MX25L series */
			if (capacity_code >= 16 && capacity_code <= 21) {
				*capacity = 1 << capacity_code;
				snprintf(name, name_size, "Macronix MX25L series");
				return ERROR_OK;
			}
		}
		break;
	}
	
	/* Default fallback */
	snprintf(name, name_size, "Unknown Flash (ID: 0x%06" PRIx32 ")", jedec_id);
	*capacity = 16 * 1024 * 1024; /* Default to 16MB */
	return ERROR_FLASH_OPER_UNSUPPORTED;
}

/**
 * Read additional flash information
 */
static int s300_qspi_read_flash_info(struct flash_bank *bank)
{
	uint8_t status_reg;
	uint8_t device_id;
	int retval;
	
	/* Read status register */
	retval = s300_qspi_read_status(bank, &status_reg);
	if (retval == ERROR_OK) {
		LOG_DEBUG("Status register: 0x%02X", status_reg);
		if (status_reg & SR1_BUSY)
			LOG_WARNING("Flash is busy during probe");
	}
	
	/* Try to read device ID (AB command) */
	retval = s300_qspi_stig_read(bank, 0xAB, 0, 3, 0, &device_id, 1);
	if (retval == ERROR_OK) {
		LOG_DEBUG("Device ID: 0x%02X", device_id);
	}
	
	/* Read unique ID if supported */
	uint8_t unique_id[8];
	retval = s300_qspi_stig_read(bank, 0x4B, 0, 4, 0, unique_id, sizeof(unique_id));
	if (retval == ERROR_OK) {
		LOG_DEBUG("Unique ID: %02X%02X%02X%02X%02X%02X%02X%02X",
			unique_id[0], unique_id[1], unique_id[2], unique_id[3],
			unique_id[4], unique_id[5], unique_id[6], unique_id[7]);
	}
	
	return ERROR_OK;
}

/**
 * Read a 32-bit register from QSPI controller
 */
static int s300_qspi_read_reg(struct flash_bank *bank, uint32_t offset, uint32_t *value)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	return target_read_u32(bank->target, s300_info->reg_base + offset, value);
}

/**
 * Write a 32-bit register to QSPI controller
 */
static int s300_qspi_write_reg(struct flash_bank *bank, uint32_t offset, uint32_t value)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	return target_write_u32(bank->target, s300_info->reg_base + offset, value);
}

/**
 * Wait for QSPI controller to become idle
 */
static int s300_qspi_wait_idle(struct flash_bank *bank)
{
	uint32_t config;
	int64_t start = timeval_ms();
	
	do {
		int retval = s300_qspi_read_reg(bank, CQSPI_REG_CONFIG, &config);
		if (retval != ERROR_OK)
			return retval;
		
		if (config & CQSPI_CFG_IDLE)
			return ERROR_OK;
		
		if (timeval_ms() - start > QSPI_TIMEOUT_MS) {
			LOG_ERROR("Timeout waiting for QSPI idle");
			return ERROR_TIMEOUT;
		}
		
		alive_sleep(1);
	} while (1);
}

/**
 * Execute a STIG command and wait for completion
 */
static int s300_qspi_stig_exec(struct flash_bank *bank, uint32_t cmdctrl)
{
	uint32_t status;
	int64_t start;
	int retval;
	
	/* Wait for controller to be idle */
	retval = s300_qspi_wait_idle(bank);
	if (retval != ERROR_OK)
		return retval;
	
	/* Write command control register */
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CMDCTRL, cmdctrl);
	if (retval != ERROR_OK)
		return retval;
	
	/* Execute command */
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CMDCTRL, cmdctrl | CQSPI_CMDCTRL_EXECUTE);
	if (retval != ERROR_OK)
		return retval;
	
	/* Wait for command completion */
	start = timeval_ms();
	do {
		retval = s300_qspi_read_reg(bank, CQSPI_REG_CMDCTRL, &status);
		if (retval != ERROR_OK)
			return retval;
		
		if (!(status & CQSPI_CMDCTRL_INPROGRESS))
			break;
		
		if (timeval_ms() - start > QSPI_TIMEOUT_MS) {
			LOG_ERROR("Timeout waiting for STIG command completion");
			return ERROR_TIMEOUT;
		}
		
		alive_sleep(1);
	} while (1);
	
	/* Clear command control register */
	return s300_qspi_write_reg(bank, CQSPI_REG_CMDCTRL, 0);
}

/**
 * Read JEDEC ID using STIG
 */
static int s300_qspi_read_id(struct flash_bank *bank, uint32_t *id)
{
	uint32_t cmdctrl, data_lower;
	int retval;
	
	LOG_DEBUG("Reading JEDEC ID");
	
	/* Build STIG command for Read JEDEC ID (9Fh) - read 3 bytes */
	cmdctrl = ((uint32_t)W25Q_CMD_RDID << CQSPI_CMDCTRL_OPCODE_LSB) |
	          (1u << CQSPI_CMDCTRL_RD_EN_LSB) |
	          (((3u - 1u) & CQSPI_CMDCTRL_RD_BYTES_MASK) << CQSPI_CMDCTRL_RD_BYTES_LSB);
	
	retval = s300_qspi_stig_exec(bank, cmdctrl);
	if (retval != ERROR_OK) {
		LOG_ERROR("Failed to execute JEDEC ID command");
		return retval;
	}
	
	/* Read the result */
	retval = s300_qspi_read_reg(bank, CQSPI_REG_CMDREADDATALOWER, &data_lower);
	if (retval != ERROR_OK) {
		LOG_ERROR("Failed to read JEDEC ID data");
		return retval;
	}
	
	*id = data_lower & 0x00FFFFFF; /* 3 bytes of JEDEC ID */
	
	LOG_DEBUG("JEDEC ID: 0x%06" PRIx32, *id);
	return ERROR_OK;
}

/**
 * Generic STIG read function with extended support
 */
static int s300_qspi_stig_read(struct flash_bank *bank, uint8_t opcode, 
	uint32_t addr, unsigned addr_bytes, unsigned dummy_cycles, 
	void *buffer, uint32_t length)
{
	uint32_t cmdctrl, data_lower, data_upper;
	uint8_t *buf = (uint8_t *)buffer;
	uint32_t remaining = length;
	uint32_t current_addr = addr;
	int retval;
	
	if (!buffer || length == 0)
		return ERROR_COMMAND_SYNTAX_ERROR;
	
	while (remaining > 0) {
		uint32_t chunk_size = MIN(remaining, 8); /* STIG max 8 bytes */
		
		/* Set address if needed */
		if (addr_bytes > 0) {
			retval = s300_qspi_write_reg(bank, CQSPI_REG_CMDADDRESS, current_addr);
			if (retval != ERROR_OK)
				return retval;
		}
		
		/* Build STIG command */
		cmdctrl = ((uint32_t)opcode << CQSPI_CMDCTRL_OPCODE_LSB) |
		          (1u << CQSPI_CMDCTRL_RD_EN_LSB) |
		          (((chunk_size - 1u) & CQSPI_CMDCTRL_RD_BYTES_MASK) << CQSPI_CMDCTRL_RD_BYTES_LSB);
		
		if (addr_bytes > 0) {
			cmdctrl |= (1u << CQSPI_CMDCTRL_ADDR_EN_LSB) |
			          (((addr_bytes - 1u) & CQSPI_CMDCTRL_ADD_BYTES_MASK) << CQSPI_CMDCTRL_ADD_BYTES_LSB);
		}
		
		if (dummy_cycles > 0) {
			cmdctrl |= ((dummy_cycles & CQSPI_CMDCTRL_DUMMY_MASK) << CQSPI_CMDCTRL_DUMMY_LSB);
		}
		
		/* Execute command */
		retval = s300_qspi_stig_exec(bank, cmdctrl);
		if (retval != ERROR_OK)
			return retval;
		
		/* Read data */
		retval = s300_qspi_read_reg(bank, CQSPI_REG_CMDREADDATALOWER, &data_lower);
		if (retval != ERROR_OK)
			return retval;
		
		retval = s300_qspi_read_reg(bank, CQSPI_REG_CMDREADDATAUPPER, &data_upper);
		if (retval != ERROR_OK)
			return retval;
		
		/* Extract bytes */
		for (uint32_t i = 0; i < chunk_size; i++) {
			if (i < 4)
				buf[i] = (uint8_t)(data_lower >> (i * 8));
			else
				buf[i] = (uint8_t)(data_upper >> ((i - 4) * 8));
		}
		
		buf += chunk_size;
		current_addr += chunk_size;
		remaining -= chunk_size;
		
		keep_alive();
	}
	
	return ERROR_OK;
}

/**
 * Generic STIG write function  
 */
static int s300_qspi_stig_write(struct flash_bank *bank, uint8_t opcode,
	uint32_t addr, unsigned addr_bytes, const void *buffer, uint32_t length)
{
	uint32_t cmdctrl, data_lower, data_upper;
	const uint8_t *buf = (const uint8_t *)buffer;
	int retval;
	
	if (length > 8) {
		LOG_ERROR("STIG write limited to 8 bytes, got %" PRIu32, length);
		return ERROR_COMMAND_SYNTAX_ERROR;
	}
	
	/* Prepare write data */
	data_lower = 0;
	data_upper = 0;
	
	if (buffer && length > 0) {
		for (uint32_t i = 0; i < length; i++) {
			if (i < 4)
				data_lower |= ((uint32_t)buf[i]) << (i * 8);
			else
				data_upper |= ((uint32_t)buf[i]) << ((i - 4) * 8);
		}
	}
	
	/* Set write data registers */
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CMDWRITEDATALOWER, data_lower);
	if (retval != ERROR_OK)
		return retval;
	
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CMDWRITEDATAUPPER, data_upper);
	if (retval != ERROR_OK)
		return retval;
	
	/* Set address if needed */
	if (addr_bytes > 0) {
		retval = s300_qspi_write_reg(bank, CQSPI_REG_CMDADDRESS, addr);
		if (retval != ERROR_OK)
			return retval;
	}
	
	/* Build STIG command */
	cmdctrl = ((uint32_t)opcode << CQSPI_CMDCTRL_OPCODE_LSB);
	
	if (addr_bytes > 0) {
		cmdctrl |= (1u << CQSPI_CMDCTRL_ADDR_EN_LSB) |
		          (((addr_bytes - 1u) & CQSPI_CMDCTRL_ADD_BYTES_MASK) << CQSPI_CMDCTRL_ADD_BYTES_LSB);
	}
	
	if (buffer && length > 0) {
		cmdctrl |= (1u << CQSPI_CMDCTRL_WR_EN_LSB) |
		          (((length - 1u) & CQSPI_CMDCTRL_WR_BYTES_MASK) << CQSPI_CMDCTRL_WR_BYTES_LSB);
	}
	
	/* Execute command */
	return s300_qspi_stig_exec(bank, cmdctrl);
}

/**
 * Read status register
 */
static int s300_qspi_read_status(struct flash_bank *bank, uint8_t *status)
{
	uint32_t cmdctrl, data_lower;
	int retval;
	
	/* Build STIG command for Read Status Register (05h) */
	cmdctrl = ((uint32_t)W25Q_CMD_RDSR1 << CQSPI_CMDCTRL_OPCODE_LSB) |
	          (1u << CQSPI_CMDCTRL_RD_EN_LSB) |
	          (((1u - 1u) & CQSPI_CMDCTRL_RD_BYTES_MASK) << CQSPI_CMDCTRL_RD_BYTES_LSB);
	
	retval = s300_qspi_stig_exec(bank, cmdctrl);
	if (retval != ERROR_OK)
		return retval;
	
	/* Read the result */
	retval = s300_qspi_read_reg(bank, CQSPI_REG_CMDREADDATALOWER, &data_lower);
	if (retval != ERROR_OK)
		return retval;
	
	*status = (uint8_t)(data_lower & 0xFF);
	return ERROR_OK;
}

/**
 * Wait for flash to become ready (not busy)
 */
static int s300_qspi_wait_ready(struct flash_bank *bank, uint32_t timeout_ms)
{
	uint8_t status;
	int64_t start = timeval_ms();
	int retval;
	
	do {
		retval = s300_qspi_read_status(bank, &status);
		if (retval != ERROR_OK)
			return retval;
		
		if (!(status & SR1_BUSY))
			return ERROR_OK;
		
		if (timeval_ms() - start > timeout_ms) {
			LOG_ERROR("Timeout waiting for flash ready");
			return ERROR_TIMEOUT;
		}
		
		alive_sleep(10);
	} while (1);
}

/**
 * Send Write Enable command
 */
static int s300_qspi_write_enable(struct flash_bank *bank)
{
	uint32_t cmdctrl;
	uint8_t status;
	int retval;
	
	/* Build STIG command for Write Enable (06h) */
	cmdctrl = ((uint32_t)W25Q_CMD_WREN << CQSPI_CMDCTRL_OPCODE_LSB);
	
	retval = s300_qspi_stig_exec(bank, cmdctrl);
	if (retval != ERROR_OK)
		return retval;
	
	/* Verify WEL bit is set */
	retval = s300_qspi_read_status(bank, &status);
	if (retval != ERROR_OK)
		return retval;
	
	if (!(status & SR1_WEL)) {
		LOG_ERROR("Write Enable failed - WEL bit not set");
		return ERROR_FAIL;
	}
	
	return ERROR_OK;
}

/**
 * Exit XIP mode and enter STIG mode for programming operations
 */
static int s300_qspi_exit_xip_mode(struct flash_bank *bank)
{
	uint32_t config;
	int retval;
	
	/* Read current configuration */
	retval = s300_qspi_read_reg(bank, CQSPI_REG_CONFIG, &config);
	if (retval != ERROR_OK)
		return retval;
	
	/* Check if already in STIG mode */
	if (!(config & CQSPI_CFG_DIRECT))
		return ERROR_OK;
	
	LOG_DEBUG("Exiting XIP mode, entering STIG mode");
	
	/* Disable direct mode (enter STIG mode) */
	config &= ~CQSPI_CFG_DIRECT;
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CONFIG, config);
	if (retval != ERROR_OK)
		return retval;
	
	/* Wait for controller to be ready */
	return s300_qspi_wait_idle(bank);
}

/**
 * Enter XIP mode for normal CPU execution from flash
 */
static int s300_qspi_enter_xip_mode(struct flash_bank *bank)
{
	uint32_t config;
	int retval;
	
	/* Read current configuration */
	retval = s300_qspi_read_reg(bank, CQSPI_REG_CONFIG, &config);
	if (retval != ERROR_OK)
		return retval;
	
	/* Check if already in XIP mode */
	if (config & CQSPI_CFG_DIRECT)
		return ERROR_OK;
	
	LOG_DEBUG("Entering XIP mode for memory-mapped access");
	
	/* Enable direct mode (enter XIP mode) */
	config |= CQSPI_CFG_DIRECT;
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CONFIG, config);
	if (retval != ERROR_OK)
		return retval;
	
	/* Wait for controller to be ready */
	return s300_qspi_wait_idle(bank);
}

/**
 * Initialize QSPI controller
 */
static int s300_qspi_init(struct flash_bank *bank)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	uint32_t config, size_reg;
	int retval;
	
	LOG_DEBUG("Initializing S300 QSPI controller");
	
	/* Disable controller */
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CONFIG, 0);
	if (retval != ERROR_OK)
		return retval;
	
	/* Basic configuration: enable, CS0, baud rate, enable direct mode (XIP) */
	config = CQSPI_CFG_ENABLE |
	         (0xEu << CQSPI_CFG_CHIPSELECT_LSB) |  /* CS0 active */
	         (0x1u << CQSPI_CFG_BAUD_LSB) |        /* Divide by 4 */
	         CQSPI_CFG_DIRECT;                     /* Enable XIP mode */
	
	retval = s300_qspi_write_reg(bank, CQSPI_REG_CONFIG, config);
	if (retval != ERROR_OK)
		return retval;
	
	/* Configure device size: 3-byte addressing, 256-byte pages, 64KB blocks */
	size_reg = ((3u - 1u) << CQSPI_SIZE_ADDR_LSB) |
	           (s300_info->page_size << CQSPI_SIZE_PAGE_LSB) |
	           (16u << CQSPI_SIZE_BLOCK_LSB);  /* 16 * 4KB = 64KB */
	
	retval = s300_qspi_write_reg(bank, CQSPI_REG_SIZE, size_reg);
	if (retval != ERROR_OK)
		return retval;
	
	/* Set remap address to flash base */
	retval = s300_qspi_write_reg(bank, CQSPI_REG_REMAP, s300_info->flash_base);
	if (retval != ERROR_OK)
		return retval;
	
	/* Disable interrupts */
	retval = s300_qspi_write_reg(bank, CQSPI_REG_IRQMASK, 0);
	if (retval != ERROR_OK)
		return retval;
	
	/* Wait for controller to be ready */
	return s300_qspi_wait_idle(bank);
}

/**
 * Flash bank command handler
 */
FLASH_BANK_COMMAND_HANDLER(s300_qspi_flash_bank_command)
{
	struct s300_qspi_flash_bank *s300_info;
	
	LOG_DEBUG("s300_qspi_flash_bank_command");
	
	if (CMD_ARGC < 6) {
		LOG_ERROR("Usage: flash bank <name> s300_qspi <base> <size> <chip_width> <bus_width> <reg_base> [ref_clk_hz] [sclk_hz]");
		return ERROR_COMMAND_SYNTAX_ERROR;
	}
	
	s300_info = calloc(1, sizeof(struct s300_qspi_flash_bank));
	if (!s300_info) {
		LOG_ERROR("Failed to allocate memory for flash bank");
		return ERROR_FAIL;
	}
	
	bank->driver_priv = s300_info;
	
	/* Parse parameters */
	s300_info->reg_base = S300_QSPI_REG_BASE;
	s300_info->flash_base = S300_QSPI_FLASH_BASE;
	s300_info->page_size = 256;  /* Standard SPI flash page size */
	s300_info->sector_size = 4096;  /* 4KB sectors */
	s300_info->ref_clk_hz = 24000000;   /* Default 24MHz system clock */
	s300_info->sclk_hz = 6000000;       /* Default 6MHz SPI clock (24MHz/4) */
	
	/* Parse optional clock parameters */
	if (CMD_ARGC >= 7)
		COMMAND_PARSE_NUMBER(u32, CMD_ARGV[6], s300_info->ref_clk_hz);
	if (CMD_ARGC >= 8)
		COMMAND_PARSE_NUMBER(u32, CMD_ARGV[7], s300_info->sclk_hz);
	
	LOG_INFO("S300 QSPI: reg_base=0x%08" PRIx32 ", flash_base=0x%08" PRIx32,
		s300_info->reg_base, s300_info->flash_base);
	
	return ERROR_OK;
}

/**
 * Probe the flash device
 */
static int s300_qspi_probe(struct flash_bank *bank)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	uint32_t jedec_id;
	uint32_t capacity;
	char flash_name[64];
	int retval;
	
	LOG_DEBUG("Probing S300 QSPI flash");
	
	if (s300_info->probed)
		free(bank->sectors);
	
	/* Initialize controller */
	retval = s300_qspi_init(bank);
	if (retval != ERROR_OK) {
		LOG_ERROR("Failed to initialize QSPI controller");
		return retval;
	}
	
	/* Read JEDEC ID */
	retval = s300_qspi_read_id(bank, &jedec_id);
	if (retval != ERROR_OK) {
		LOG_ERROR("Failed to read JEDEC ID");
		return retval;
	}
	
	s300_info->jedec_id = jedec_id;
	LOG_INFO("JEDEC ID: 0x%06" PRIx32, jedec_id);
	
	/* Decode flash information */
	retval = s300_qspi_decode_flash_info(jedec_id, &capacity, flash_name, sizeof(flash_name));
	if (retval == ERROR_OK) {
		LOG_INFO("Detected: %s, capacity: %" PRIu32 " KB", flash_name, capacity / 1024);
	} else {
		LOG_WARNING("Unknown flash device, using defaults");
	}
	
	/* Setup flash bank parameters */
	bank->size = capacity;
	bank->num_sectors = capacity / s300_info->sector_size;
	bank->sectors = calloc(bank->num_sectors, sizeof(struct flash_sector));
	if (!bank->sectors) {
		LOG_ERROR("Failed to allocate memory for sectors");
		return ERROR_FAIL;
	}
	
	/* Initialize sector table */
	for (unsigned int i = 0; i < bank->num_sectors; i++) {
		bank->sectors[i].offset = i * s300_info->sector_size;
		bank->sectors[i].size = s300_info->sector_size;
		bank->sectors[i].is_erased = -1;
		bank->sectors[i].is_protected = 0;
	}
	
	/* Read additional flash information */
	s300_qspi_read_flash_info(bank);
	
	s300_info->probed = true;
	
	LOG_INFO("S300 QSPI flash: %" PRIu32 " KB, %" PRIu32 " sectors (%" PRIu32 " KB each)",
		capacity / 1024, bank->num_sectors, s300_info->sector_size / 1024);
	
	return ERROR_OK;
}

/**
 * Auto probe - same as probe
 */
static int s300_qspi_auto_probe(struct flash_bank *bank)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	
	if (s300_info->probed)
		return ERROR_OK;
	
	return s300_qspi_probe(bank);
}

/**
 * Get flash information
 */
static int s300_qspi_get_info(struct flash_bank *bank, struct command_invocation *cmd)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	
	if (!s300_info->probed) {
		command_print_sameline(cmd, "\nS300 QSPI flash not probed yet\n");
		return ERROR_OK;
	}
	
	command_print_sameline(cmd, "\nS300 QSPI flash information:\n");
	command_print_sameline(cmd, "  JEDEC ID: 0x%06" PRIx32 "\n", s300_info->jedec_id);
	command_print_sameline(cmd, "  Capacity: %" PRIu32 " KB\n", bank->size / 1024);
	command_print_sameline(cmd, "  Sectors: %" PRIu32 " x %" PRIu32 " KB\n", 
		bank->num_sectors, s300_info->sector_size / 1024);
	command_print_sameline(cmd, "  Page size: %" PRIu32 " bytes\n", s300_info->page_size);
	
	return ERROR_OK;
}

/**
 * Erase flash sectors with optimized block size selection
 */
static int s300_qspi_erase(struct flash_bank *bank, unsigned int first, unsigned int last)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	int retval;
	
	LOG_DEBUG("Erasing sectors %u to %u", first, last);
	
	if (!s300_info->probed) {
		retval = s300_qspi_probe(bank);
		if (retval != ERROR_OK)
			return retval;
	}
	
	/* Exit XIP mode for STIG operations */
	retval = s300_qspi_exit_xip_mode(bank);
	if (retval != ERROR_OK)
		return retval;
	
	for (unsigned int sector = first; sector <= last; sector++) {
		uint32_t addr = bank->sectors[sector].offset;
		uint32_t sector_size = bank->sectors[sector].size;
		uint8_t erase_cmd;
		uint32_t timeout_ms;
		
		LOG_DEBUG("Erasing sector %u at 0x%08" PRIx32 " (size: %" PRIu32 ")", 
			sector, addr, sector_size);
		
		/* Select appropriate erase command based on sector size and alignment */
		if (sector_size == 4096 || (sector_size > 4096 && (addr % 4096) != 0)) {
			/* Use 4KB sector erase */
			erase_cmd = W25Q_CMD_SE_4K;
			timeout_ms = 2000; /* 4KB erase typically takes 100-400ms */
		} else if (sector_size >= 32768 && (addr % 32768) == 0) {
			/* Use 32KB block erase if properly aligned */
			erase_cmd = W25Q_CMD_BE_32K;
			timeout_ms = 3000;
		} else if (sector_size >= 65536 && (addr % 65536) == 0) {
			/* Use 64KB block erase if properly aligned */
			erase_cmd = W25Q_CMD_BE_64K;
			timeout_ms = 4000;
		} else {
			/* Default to 4KB sector erase */
			erase_cmd = W25Q_CMD_SE_4K;
			timeout_ms = 2000;
		}
		
		LOG_DEBUG("Using erase command 0x%02X with timeout %u ms", erase_cmd, timeout_ms);
		
		/* Send Write Enable */
		retval = s300_qspi_write_enable(bank);
		if (retval != ERROR_OK) {
			LOG_ERROR("Write enable failed for sector %u", sector);
			return retval;
		}
		
		/* Execute erase command using STIG */
		retval = s300_qspi_stig_write(bank, erase_cmd, addr, 3, NULL, 0);
		if (retval != ERROR_OK) {
			LOG_ERROR("Erase command failed for sector %u", sector);
			return retval;
		}
		
		/* Wait for erase completion */
		retval = s300_qspi_wait_ready(bank, timeout_ms);
		if (retval != ERROR_OK) {
			LOG_ERROR("Erase timeout for sector %u", sector);
			return retval;
		}
		
		bank->sectors[sector].is_erased = 1;
		
		keep_alive();
	}
	
	/* Restore XIP mode */
	int xip_retval = s300_qspi_enter_xip_mode(bank);
	if (xip_retval != ERROR_OK)
		LOG_WARNING("Failed to restore XIP mode after erase");
	
	LOG_DEBUG("Erase completed");
	return ERROR_OK;
}

/**
 * Write to flash using STIG page program with optimized chunking
 */
static int s300_qspi_write(struct flash_bank *bank, const uint8_t *buffer,
	uint32_t offset, uint32_t count)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	uint32_t page_addr, page_offset, bytes_to_write;
	int retval;
	
	LOG_DEBUG("Writing %" PRIu32 " bytes at offset 0x%08" PRIx32, count, offset);
	
	if (!s300_info->probed) {
		retval = s300_qspi_probe(bank);
		if (retval != ERROR_OK)
			return retval;
	}
	
	/* Exit XIP mode for STIG operations */
	retval = s300_qspi_exit_xip_mode(bank);
	if (retval != ERROR_OK)
		return retval;
	
	while (count > 0) {
		page_addr = offset & ~(s300_info->page_size - 1);
		page_offset = offset & (s300_info->page_size - 1);
		
		/* Calculate bytes to write in this operation */
		bytes_to_write = MIN(count, s300_info->page_size - page_offset);
		bytes_to_write = MIN(bytes_to_write, 8); /* STIG limit 8 bytes */
		
		LOG_DEBUG("Programming %u bytes at 0x%08" PRIx32 " (page: 0x%08" PRIx32 ", offset: %" PRIu32 ")", 
			bytes_to_write, offset, page_addr, page_offset);
		
		/* Send Write Enable */
		retval = s300_qspi_write_enable(bank);
		if (retval != ERROR_OK) {
			LOG_ERROR("Write enable failed at offset 0x%08" PRIx32, offset);
			return retval;
		}
		
		/* Execute page program using STIG */
		retval = s300_qspi_stig_write(bank, W25Q_CMD_PP, offset, 3, buffer, bytes_to_write);
		if (retval != ERROR_OK) {
			LOG_ERROR("Page program failed at offset 0x%08" PRIx32, offset);
			return retval;
		}
		
		/* Wait for program completion */
		retval = s300_qspi_wait_ready(bank, PROGRAM_TIMEOUT_MS);
		if (retval != ERROR_OK) {
			LOG_ERROR("Program timeout at offset 0x%08" PRIx32, offset);
			return retval;
		}
		
		/* Update pointers and counters */
		buffer += bytes_to_write;
		offset += bytes_to_write;
		count -= bytes_to_write;
		
		/* Mark affected sectors as not erased */
		for (unsigned int i = 0; i < bank->num_sectors; i++) {
			if ((offset - bytes_to_write) >= bank->sectors[i].offset &&
			    (offset - bytes_to_write) < (bank->sectors[i].offset + bank->sectors[i].size)) {
				bank->sectors[i].is_erased = 0;
				break;
			}
		}
		
		keep_alive();
	}
	
	/* Restore XIP mode */
	int xip_retval = s300_qspi_enter_xip_mode(bank);
	if (xip_retval != ERROR_OK)
		LOG_WARNING("Failed to restore XIP mode after write");
	
	LOG_DEBUG("Write completed");
	return ERROR_OK;
}

/**
 * Read from flash using STIG with optimized command selection
 */
static int s300_qspi_read(struct flash_bank *bank, uint8_t *buffer,
	uint32_t offset, uint32_t count)
{
	struct s300_qspi_flash_bank *s300_info = bank->driver_priv;
	int retval;
	
	LOG_DEBUG("Reading %" PRIu32 " bytes from offset 0x%08" PRIx32, count, offset);
	
	if (!s300_info->probed) {
		retval = s300_qspi_probe(bank);
		if (retval != ERROR_OK)
			return retval;
	}
	
	/* Exit XIP mode for STIG operations */
	retval = s300_qspi_exit_xip_mode(bank);
	if (retval != ERROR_OK)
		return retval;
	
	/* Use fast read for better performance - 0x0B with 8 dummy cycles */
	retval = s300_qspi_stig_read(bank, W25Q_CMD_FAST, offset, 3, 8, buffer, count);
	if (retval != ERROR_OK) {
		LOG_WARNING("Fast read failed, trying normal read");
		/* Fallback to normal read - 0x03 with no dummy cycles */
		retval = s300_qspi_stig_read(bank, W25Q_CMD_READ, offset, 3, 0, buffer, count);
	}
	
	/* Restore XIP mode */
	int xip_retval = s300_qspi_enter_xip_mode(bank);
	if (xip_retval != ERROR_OK)
		LOG_WARNING("Failed to restore XIP mode after read");
	
	if (retval != ERROR_OK) {
		LOG_ERROR("Read failed at offset 0x%08" PRIx32, offset);
		return retval;
	}
	
	LOG_DEBUG("Read completed");
	return ERROR_OK;
}

/**
 * Check if sectors are erased
 */
static int s300_qspi_erase_check(struct flash_bank *bank)
{
	/* For now, assume all sectors need to be verified by reading */
	for (unsigned int i = 0; i < bank->num_sectors; i++)
		bank->sectors[i].is_erased = -1;
	
	return ERROR_FLASH_OPERATION_FAILED;  /* Force read-back verification */
}

/**
 * Flash driver structure
 */
const struct flash_driver s300_qspi_flash = {
	.name = "s300_qspi",
	.flash_bank_command = s300_qspi_flash_bank_command,
	.erase = s300_qspi_erase,
	.write = s300_qspi_write,
	.read = s300_qspi_read,
	.probe = s300_qspi_probe,
	.auto_probe = s300_qspi_auto_probe,
	.erase_check = s300_qspi_erase_check,
	.info = s300_qspi_get_info,
	.free_driver_priv = default_flash_free_driver_priv,
};