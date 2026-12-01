/*
 * This file is part of the Black Magic Debug project.
 *
 * Copyright (C) 2026 1BitSquared <info@1bitsquared.com>
 * Written by ALTracer <altracer@noreply.codeberg.org>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * This file implements NIIET K1921VG015 target specific functions
 * for detecting the device, providing the XML memory map
 * and Flash memory programming (TODO).
 *
 * References:
 * K1921VG015 User Manual "UM_K1921VG015.pdf"
 *   https://gitflic.ru/project/niiet/niiet/blob/raw?file=doc%2F%D0%9A1921VG015%2FUM_K1921VG015.pdf&inline=false
 */

#include "general.h"
#include "target.h"
#include "target_internal.h"
#include "riscv_debug.h"
#include "jep106.h"
#include "gdb_packet.h"

/* archid contains 0x136 (310), impl = 6. CloudBEAR BM-310S6. */
#define K1921VG015_BM310_ARCHID 0x806d0136U
#define K1921VG015_BM310_IMPLID 0x6U

#define PMUSYS_CHIPID_K1921VG015 0xdeadbee0U
#define PMUSYS_BASE              0x3000f000U
#define PMUSYS_SERVCTL           (PMUSYS_BASE + 0x104U)
#define PMUSYS_CHIPID            (PMUSYS_BASE + 0x100U)

#define MFLASH_BASE  0x3000d000U
#define MFLASH_ADDR  (MFLASH_BASE + 0x00U)
#define MFLASH_DATA0 (MFLASH_BASE + 0x04U)
#define MFLASH_CMD   (MFLASH_BASE + 0x44U)
#define MFLASH_STAT  (MFLASH_BASE + 0x48U)

#define MFLASH_CMD_WR    (1U << 1U)
#define MFLASH_CMD_ERSEC (1U << 2U)
#define MFLASH_CMD_KEY   0xc0de0000U

#define MFLASH_STAT_BUSY (1U << 0U)

#define K1921VG015_DEBUGROM_BASE 0x00000800U
#define K1921VG015_DEBUGROM_SIZE 0x800U

#define K1921VG015_SRAM0_AHB_BASE 0x40000000U
#define K1921VG015_SRAM1_AHB_BASE 0x10000000U

#define K1921VG015_SRAM0_SIZE 0x40000U
#define K1921VG015_SRAM1_SIZE 0x10000U

#define MFLASH_BANK_ADDR  0x80000000U
#define MFLASH_PAGE_SIZE  4096U
#define MFLASH_PAGE_COUNT 256U

static bool k1921vg015_flash_erase(target_flash_s *flash, target_addr_t addr, size_t len);
static bool k1921vg015_flash_write(target_flash_s *flash, target_addr_t dest, const void *src, size_t len);

static void k1921vg015_add_flash(target_s *const target, const target_addr_t addr, const size_t length)
{
	target_flash_s *flash = calloc(1, sizeof(*flash));
	if (!flash) { /* calloc failed: heap exhaustion */
		DEBUG_ERROR("calloc: failed in %s\n", __func__);
		return;
	}

	flash->start = addr;
	flash->length = length;
	flash->blocksize = MFLASH_PAGE_SIZE;
	flash->erase = k1921vg015_flash_erase;
	flash->write = k1921vg015_flash_write;
	flash->writesize = 16U;
	flash->erased = 0xffU;
	target_add_flash(target, flash);
}

bool niiet_probe(target_s *target)
{
	const riscv_hart_s *hart = (riscv_hart_s *)target->priv;
	/* misa = 0x00103124: RV32IMFCN with User mode */
	if (hart->extensions !=
		(RV_ISA_EXT_INTEGER | RV_ISA_EXT_MUL_DIV_INT | RV_ISA_EXT_SINGLE_FLOAT | RV_ISA_EXT_COMPRESSED |
			RV_ISA_EXT_USER_INTERRUPTS | (1U << 20U)))
		return false;
	if (hart->archid != K1921VG015_BM310_ARCHID && hart->implid != K1921VG015_BM310_IMPLID)
		return false;

	uint32_t chipid = target_mem32_read32(target, PMUSYS_CHIPID);
	chipid &= 0xfffffff0U; /* Mask revision bits */
	if (chipid != PMUSYS_CHIPID_K1921VG015)
		return false;

	target->driver = "K1921VG015";
	/* SRAM0 also has TCM-A & TCM-B alias. */
	target_add_ram32(target, K1921VG015_SRAM0_AHB_BASE, K1921VG015_SRAM0_SIZE);
	target_add_ram32(target, K1921VG015_SRAM1_AHB_BASE, K1921VG015_SRAM1_SIZE);
	/* Debug ROM */
	target_add_rom32(target, K1921VG015_DEBUGROM_BASE, K1921VG015_DEBUGROM_SIZE);
	/* Flash driver: direct register writes */
	k1921vg015_add_flash(target, MFLASH_BANK_ADDR, MFLASH_PAGE_SIZE * MFLASH_PAGE_COUNT);
	return true;
}

static bool k1921vg015_flash_waitdone(target_s *target, platform_timeout_s *const timeout)
{
	uint32_t status = MFLASH_STAT_BUSY;
	while (status & MFLASH_STAT_BUSY) {
		status = target_mem32_read32(target, MFLASH_STAT);
		if (target_check_error(target)) {
			DEBUG_ERROR("Lost communications with target\n");
			return false;
		}
		if (timeout) {
			target_print_progress(timeout);
			if (platform_timeout_is_expired(timeout)) {
				DEBUG_ERROR("Flash timeout\n");
				return false;
			}
		}
	}
	return true;
}

static bool k1921vg015_flash_erase(target_flash_s *flash, target_addr_t addr, size_t len)
{
	(void)len;
	target_s *const target = flash->t;
	const uint32_t page_size = flash->blocksize;
	const uint32_t page = (addr - flash->start) / page_size * page_size;

	target_mem32_write32(target, MFLASH_ADDR, page);
	target_mem32_write32(target, MFLASH_CMD, MFLASH_CMD_KEY | MFLASH_CMD_ERSEC);

	/* Page/mass erase: 160ms */
	platform_delay(50U);
	platform_timeout_s timeout;
	platform_timeout_set(&timeout, 500U);
	return k1921vg015_flash_waitdone(target, &timeout);
}

static bool k1921vg015_flash_write(target_flash_s *flash, target_addr_t dest, const void *src, size_t len)
{
	target_s *target = flash->t;
	target_mem32_write32(target, MFLASH_ADDR, dest);
	target_mem32_write(target, MFLASH_DATA0, src, len);
	target_mem32_write32(target, MFLASH_CMD, MFLASH_CMD_KEY | MFLASH_CMD_WR);

	/* 16-byte write: 16us */
	return k1921vg015_flash_waitdone(target, NULL);
}
