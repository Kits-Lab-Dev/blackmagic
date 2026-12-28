/*
 * This file is part of the Black Magic Debug project.
 * Copyright (C) 2026 1BitSquared <info@1bitsquared.com>
 * Written by Dmitry Rezvanov <dmitry.rezvanov@yandex.ru>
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
 * This file implements support for HC32F4xx devices,
 * providing memory maps and Flash programming routines.
 * Currently only tested on HC32F460JETA.
 *
 * References:
 * HC32F460 Reference Manual
 *   https://oss-nc-beijing-2.cecloudcs.com/doc-rm/RM_HC32F460_F45x_A460SeriesReferenceManual_Rev1.5.pdf
 * HC32F460 Flash Application Note
 *   https://oss-nc-beijing-2.cecloudcs.com/doc-an2/AN_HC32F460系列的嵌入式FLASH%20_Rev1.2.pdf
 */

#include "general.h"
#include "target.h"
#include "target_internal.h"
#include "cortex.h"
#include "buffer_utils.h"

/* Flash memory map */
#define HC32F4_FLASH_BASE        0x00000000U
#define HC32F4_FLASH_SIZE        (512U * 1024U)
#define HC32F4_FLASH_SECTOR_SIZE 0x2000U
#define HC32F4_FLASH_WRITE_SIZE  4U

/* HC32F4 SRAM map: 188 KiB main SRAM and 4 KiB retention SRAM */
#define HC32F4_SRAM_BASE     0x1fff8000U
#define HC32F4_SRAM_SIZE     (188U * 1024U)
#define HC32F4_SRAM_RET_BASE 0x200f0000U
#define HC32F4_SRAM_RET_SIZE (4U * 1024U)

/* EFM controller register map */
#define HC32F4_EFM_BASE  0x40010400U
#define HC32F4_EFM_FAPRT (HC32F4_EFM_BASE + 0x000U)
#define HC32F4_EFM_FSTP  (HC32F4_EFM_BASE + 0x004U)
#define HC32F4_EFM_FRMC  (HC32F4_EFM_BASE + 0x008U)
#define HC32F4_EFM_FWMC  (HC32F4_EFM_BASE + 0x00cU)
#define HC32F4_EFM_FSR   (HC32F4_EFM_BASE + 0x010U)
#define HC32F4_EFM_FSCLR (HC32F4_EFM_BASE + 0x014U)
#define HC32F4_EFM_UQID0 (HC32F4_EFM_BASE + 0x050U)
#define HC32F4_EFM_UQID1 (HC32F4_EFM_BASE + 0x054U)
#define HC32F4_EFM_UQID2 (HC32F4_EFM_BASE + 0x058U)

/* FAPRT key sequence to unlock the EFM register block */
#define HC32F4_EFM_FAPRT_KEY1 0x00000123U
#define HC32F4_EFM_FAPRT_KEY2 0x00003210U
#define HC32F4_EFM_FAPRT_LOCK 0x00000000U

/* FRMC bits */
#define HC32F4_EFM_FRMC_CACHE     (1U << 16U)
#define HC32F4_EFM_FRMC_CRST      (1U << 24U)
#define HC32F4_EFM_FRMC_CACHE_ALL (HC32F4_EFM_FRMC_CACHE | HC32F4_EFM_FRMC_CRST)

/* FWMC bits */
#define HC32F4_EFM_FWMC_PEMODE      (1U << 0U)
#define HC32F4_EFM_FWMC_PEMOD_MASK  (0x7U << 4U)
#define HC32F4_EFM_FWMC_PEMOD_READ  (0x0U << 4U)
#define HC32F4_EFM_FWMC_PEMOD_PGM   (0x1U << 4U)
#define HC32F4_EFM_FWMC_PEMOD_ESEC  (0x4U << 4U)
#define HC32F4_EFM_FWMC_PEMOD_ECHIP (0x5U << 4U)

/* FSR / FSCLR flags */
#define HC32F4_EFM_FSR_PEWERR    (1U << 0U)
#define HC32F4_EFM_FSR_PEPRTERR  (1U << 1U)
#define HC32F4_EFM_FSR_PGSZERR   (1U << 2U)
#define HC32F4_EFM_FSR_PGMISMTCH (1U << 3U)
#define HC32F4_EFM_FSR_OPTEND    (1U << 4U)
#define HC32F4_EFM_FSR_COLERR    (1U << 5U)
#define HC32F4_EFM_FSR_RDY       (1U << 8U)

#define HC32F4_EFM_FSR_ERR_MASK                                                                            \
	(HC32F4_EFM_FSR_PEWERR | HC32F4_EFM_FSR_PEPRTERR | HC32F4_EFM_FSR_PGSZERR | HC32F4_EFM_FSR_PGMISMTCH | \
		HC32F4_EFM_FSR_COLERR)

#define HC32F4_EFM_FSCLR_ALL                                                                               \
	(HC32F4_EFM_FSR_PEWERR | HC32F4_EFM_FSR_PEPRTERR | HC32F4_EFM_FSR_PGSZERR | HC32F4_EFM_FSR_PGMISMTCH | \
		HC32F4_EFM_FSR_OPTEND | HC32F4_EFM_FSR_COLERR)

static bool hc32f4_cmd_uid(target_s *target, int argc, const char **argv);

const command_s hc32f4_cmd_list[] = {
	{"uid", hc32f4_cmd_uid, "Print unique device ID"},
	{NULL, NULL, NULL},
};

static bool hc32f4_enter_flash_mode(target_s *target);
static bool hc32f4_exit_flash_mode(target_s *target);
static bool hc32f4_flash_prepare(target_flash_s *flash);
static bool hc32f4_flash_erase(target_flash_s *flash, target_addr_t addr, size_t len);
static bool hc32f4_flash_write(target_flash_s *flash, target_addr_t dest, const void *src, size_t len);
static bool hc32f4_flash_done(target_flash_s *flash);
static bool hc32f4_mass_erase(target_s *target, platform_timeout_s *print_progress);

static void hc32f4_add_flash(
	target_s *const target, const target_addr_t addr, const size_t length, const size_t pagesize)
{
	if (length == 0U)
		return;

	target_flash_s *flash = calloc(1U, sizeof(*flash));
	if (!flash) {
		DEBUG_ERROR("calloc: failed in %s\n", __func__);
		return;
	}

	flash->start = addr;
	flash->length = length;
	flash->blocksize = pagesize;
	flash->prepare = hc32f4_flash_prepare;
	flash->erase = hc32f4_flash_erase;
	flash->write = hc32f4_flash_write;
	flash->done = hc32f4_flash_done;
	flash->writesize = HC32F4_FLASH_WRITE_SIZE;
	flash->erased = 0xffU;
	target_add_flash(target, flash);
}

bool hc32f4_probe(target_s *const target)
{
	/* HC32F4 is a Cortex-M4 based microcontroller */
	if ((target->cpuid & CORTEX_CPUID_PARTNO_MASK) != CORTEX_M4)
		return false;

	/* Read FSR: on a freshly-attached chip the controller must be ready and not in error */
	const uint32_t fsr = target_mem32_read32(target, HC32F4_EFM_FSR);
	if (target_check_error(target))
		return false;

	if ((fsr & HC32F4_EFM_FSR_RDY) == 0U || (fsr & HC32F4_EFM_FSR_ERR_MASK) != 0U)
		return false;

	/*
	 * Check the EFM unique IDs: HC32F4xx returns programmed factory values, so reading
	 * all-zeros or all-ones across all three words is an indicator that we are talking
	 * to something else.
	 */
	const uint32_t uqid0 = target_mem32_read32(target, HC32F4_EFM_UQID0);
	const uint32_t uqid1 = target_mem32_read32(target, HC32F4_EFM_UQID1);
	const uint32_t uqid2 = target_mem32_read32(target, HC32F4_EFM_UQID2);
	if (target_check_error(target))
		return false;

	if (uqid0 == 0U && uqid1 == 0U && uqid2 == 0U)
		return false;

	if (uqid0 == 0xffffffffU && uqid1 == 0xffffffffU && uqid2 == 0xffffffffU)
		return false;

	/*
	 * Per the Chinese-language HC32F460 Series Reference Manual (rev 1.71;
	 * not described in the English version), UQID1[31:24] and UQID2[31:16]
	 * are reserved fields that must read as all-ones.
	 */
	if ((uqid1 & 0xff000000U) != 0xff000000U || (uqid2 & 0xffff0000U) != 0xffff0000U)
		return false;

	/*
	 * The HC32F4xx is offered with 256 KiB or 512 KiB of program flash. There is no
	 * runtime way to tell variants apart, so configure the largest layout. Writes
	 * beyond the physical end of flash will be rejected by the EFM controller.
	 */
	hc32f4_add_flash(target, HC32F4_FLASH_BASE, HC32F4_FLASH_SIZE, HC32F4_FLASH_SECTOR_SIZE);

	/* Add RAM regions */
	target_add_ram32(target, HC32F4_SRAM_BASE, HC32F4_SRAM_SIZE);
	target_add_ram32(target, HC32F4_SRAM_RET_BASE, HC32F4_SRAM_RET_SIZE);

	target->driver = "HC32F4xx";
	target->mass_erase = hc32f4_mass_erase;
	target->enter_flash_mode = hc32f4_enter_flash_mode;
	target->exit_flash_mode = hc32f4_exit_flash_mode;

	target_add_commands(target, hc32f4_cmd_list, target->driver);

	return true;
}

static void hc32f4_flash_set_mode(target_s *const target, const uint32_t mode)
{
	target_mem32_write32(target, HC32F4_EFM_FWMC, HC32F4_EFM_FWMC_PEMODE | (mode & HC32F4_EFM_FWMC_PEMOD_MASK));
}

static void hc32f4_flash_unlock(target_s *const target)
{
	target_mem32_write32(target, HC32F4_EFM_FAPRT, HC32F4_EFM_FAPRT_KEY1);
	target_mem32_write32(target, HC32F4_EFM_FAPRT, HC32F4_EFM_FAPRT_KEY2);
}

static void hc32f4_flash_lock(target_s *const target)
{
	target_mem32_write32(target, HC32F4_EFM_FAPRT, HC32F4_EFM_FAPRT_LOCK);
}

static bool hc32f4_flash_busy_wait(target_s *const target, platform_timeout_s *const timeout)
{
	/* Read FSR to poll for the operation-end flag */
	uint32_t status = 0U;
	while (!(status & HC32F4_EFM_FSR_OPTEND)) {
		status = target_mem32_read32(target, HC32F4_EFM_FSR);
		if (target_check_error(target)) {
			DEBUG_ERROR("Lost communications with target\n");
			return false;
		}
		if (status & HC32F4_EFM_FSR_ERR_MASK) {
			DEBUG_ERROR("hc32f4 flash error, FSR: 0x%" PRIx32 "\n", status);
			/* Clear sticky error bits so the next operation can proceed */
			target_mem32_write32(target, HC32F4_EFM_FSCLR, HC32F4_EFM_FSCLR_ALL);
			return false;
		}
		if (timeout)
			target_print_progress(timeout);
	}
	/* Clear OPTEND so the next wait starts from a clean slate */
	target_mem32_write32(target, HC32F4_EFM_FSCLR, HC32F4_EFM_FSR_OPTEND);
	return true;
}

static bool hc32f4_enter_flash_mode(target_s *const target)
{
	hc32f4_flash_unlock(target);
	/* Disable the EFM cache during programming, but preserve FLWT (flash wait states) */
	const uint32_t frmc = target_mem32_read32(target, HC32F4_EFM_FRMC);
	target_mem32_write32(target, HC32F4_EFM_FRMC, frmc & ~HC32F4_EFM_FRMC_CACHE_ALL);
	/* Clear any pending status flags */
	target_mem32_write32(target, HC32F4_EFM_FSCLR, HC32F4_EFM_FSCLR_ALL);
	/* Default to read-only with write-enable asserted */
	hc32f4_flash_set_mode(target, HC32F4_EFM_FWMC_PEMOD_READ);
	return true;
}

static bool hc32f4_exit_flash_mode(target_s *const target)
{
	/* Drop write-enable and clear PEMOD */
	target_mem32_write32(target, HC32F4_EFM_FWMC, 0U);
	/* Invalidate the EFM cache RAM but preserve FLWT (flash wait states) */
	uint32_t frmc = target_mem32_read32(target, HC32F4_EFM_FRMC);
	frmc &= ~HC32F4_EFM_FRMC_CACHE_ALL;
	target_mem32_write32(target, HC32F4_EFM_FRMC, frmc | HC32F4_EFM_FRMC_CRST);
	target_mem32_write32(target, HC32F4_EFM_FRMC, frmc);
	hc32f4_flash_lock(target);
	return true;
}

static bool hc32f4_flash_prepare(target_flash_s *const flash)
{
	target_s *const target = flash->t;

	switch (flash->operation) {
	case FLASH_OPERATION_WRITE:
		hc32f4_flash_set_mode(target, HC32F4_EFM_FWMC_PEMOD_PGM);
		break;
	case FLASH_OPERATION_ERASE:
		hc32f4_flash_set_mode(target, HC32F4_EFM_FWMC_PEMOD_ESEC);
		break;
	case FLASH_OPERATION_MASS_ERASE:
		hc32f4_flash_set_mode(target, HC32F4_EFM_FWMC_PEMOD_ECHIP);
		break;
	default:
		DEBUG_WARN("HC32F4: unsupported flash operation %u\n", flash->operation);
		return false;
	}

	/* Make sure the previous operation's status bits don't fool the next wait */
	target_mem32_write32(target, HC32F4_EFM_FSCLR, HC32F4_EFM_FSCLR_ALL);
	return true;
}

static bool hc32f4_flash_erase(target_flash_s *const flash, const target_addr_t addr, const size_t len)
{
	(void)len;
	target_s *const target = flash->t;
	target_mem32_write32(target, addr, 0U);
	return hc32f4_flash_busy_wait(target, NULL);
}

static bool hc32f4_flash_write(
	target_flash_s *const flash, const target_addr_t dest, const void *const src, const size_t len)
{
	(void)len;
	target_s *const target = flash->t;
	uint32_t word = 0U;
	memcpy(&word, src, sizeof(word));
	target_mem32_write32(target, dest, word);
	return hc32f4_flash_busy_wait(target, NULL);
}

static bool hc32f4_flash_done(target_flash_s *const flash)
{
	hc32f4_flash_set_mode(flash->t, HC32F4_EFM_FWMC_PEMOD_READ);
	return true;
}

static bool hc32f4_mass_erase(target_s *const target, platform_timeout_s *const print_progress)
{
	hc32f4_flash_unlock(target);
	target_mem32_write32(target, HC32F4_EFM_FSCLR, HC32F4_EFM_FSCLR_ALL);
	hc32f4_flash_set_mode(target, HC32F4_EFM_FWMC_PEMOD_ECHIP);

	target_mem32_write32(target, HC32F4_FLASH_BASE, 0U);
	const bool ok = hc32f4_flash_busy_wait(target, print_progress);

	hc32f4_flash_set_mode(target, HC32F4_EFM_FWMC_PEMOD_READ);
	hc32f4_flash_lock(target);
	return ok;
}

static bool hc32f4_cmd_uid(target_s *const target, const int argc, const char **const argv)
{
	(void)argc;
	(void)argv;

	char uid_hex[25U] = {0};
	uint8_t uid_bytes[12U] = {0U};

	/* UQID0..UQID2 are three consecutive 32-bit registers */
	if (target_mem32_read(target, uid_bytes, HC32F4_EFM_UQID0, 12U))
		return false;

	for (size_t i = 0U; i < 12U; i += 4U) {
		const uint32_t value = read_le4(uid_bytes, i);
		snprintf(uid_hex + i * 2U, 9U, "%08" PRIX32, value);
	}
	tc_printf(target, "0x%s\n", uid_hex);

	/*
	 * HC32F4xx EFM UQID layout (only documented in the Chinese-language
	 * HC32F460 Series Reference Manual, rev 1.71; not described in the English version):
	 *   bytes [0..5]  : LOT number
	 *   byte  [6]     : wafer number
	 *   byte  [7]     : always 0xff
	 *   byte  [8]     : wafer X coordinate
	 *   byte  [9]     : wafer Y coordinate
	 *   bytes [10..11]: always 0xffff
	 */
	const uint8_t wafer_number = uid_bytes[6U];
	const uint8_t wafer_xcoord = uid_bytes[8U];
	const uint8_t wafer_ycoord = uid_bytes[9U];

	/* Avoid decoding as non-printable characters */
	for (size_t j = 0U; j < 6U; j++) {
		if (uid_bytes[j] < 0x20U || uid_bytes[j] >= 0x7fU)
			return true;
	}

	tc_printf(target, "Wafer coords X=%u, Y=%u, number %u; Lot number %.6s\n", wafer_xcoord, wafer_ycoord, wafer_number,
		uid_bytes);
	return true;
}
