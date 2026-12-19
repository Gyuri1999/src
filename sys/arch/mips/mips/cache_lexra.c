/*	$NetBSD$	*/

/*
 * Cache operations for Lexra/Realtek RLX cores (e.g. RLX5281).
 *
 * The control bits and the "clear then set" sequence were taken from the
 * behaviour of the vendor kernel: bit 1 of CCTL invalidates the I-cache,
 * bit 9 writes back and invalidates the D-cache.  There are no per-line
 * operations here; every request flushes the whole cache, which is slow
 * but always correct.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/types.h>

#include <mips/cpuregs.h>
#include <mips/locore.h>
#include <mips/cache.h>
#include <mips/cache_lexra.h>

static inline void
lexra_cctl_write(uint32_t v)
{

	__asm volatile("mtc0 %0, $20; nop; nop" : : "r"(v));
}

/* Start a cache operation: its bit has to go from 0 to 1. */
static inline uint32_t
lexra_cctl_read(void)
{
	uint32_t v;

	__asm volatile("mfc0 %0, $20; nop" : "=r"(v));
	return v;
}

/*
 * Written-back lines go to DRAM through a write buffer.  After an
 * operation that also invalidates, the next load misses and may read
 * DRAM before the buffer has drained, getting the old contents: a user
 * process then saw values it had just stored to its stack come back
 * stale (a return address from an earlier call), the first time it
 * touched a new text page (which syncs the I-cache).  An uncached read
 * of DRAM queues behind the buffered writes.
 */
static void
lexra_cctl_pulse(uint32_t bit)
{
	const uint32_t sr = mips_cp0_status_read();
	uint32_t cctl;

	mips_cp0_status_write(sr & ~MIPS_SR_INT_IE);
	cctl = lexra_cctl_read() | bit;
	lexra_cctl_write(cctl ^ bit);
	lexra_cctl_write(cctl);
	(void)*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(0);
	(void)*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(0);
	mips_cp0_status_write(sr);
}

/*
 * Never invalidate the D-cache.  On the device every form of D-cache
 * invalidation lost dirty data: the combined write-back-and-invalidate
 * (bit 9), and write-back (bit 8) followed at once by invalidate (bit 0),
 * whose write-back evidently has not finished when the invalidate
 * starts.  User processes then read stale stack values (a return
 * address from an earlier call) right after the kernel flushed.  With
 * write-back alone there were no such crashes.
 *
 * Nothing here needs the invalidate: the drivers that do DMA use
 * uncached (KSEG1) buffers.  A driver that lets a device write into
 * cached memory must not rely on bus_dmamap_sync() to drop stale lines
 * on this core.
 */
static void
lexra_dcache_wbinv(void)
{

	lexra_cctl_pulse(LEXRA_CCTL_DWB);
}

void
lexra_pdcache_wbinv_all(void)
{

	lexra_dcache_wbinv();
}

void
lexra_pdcache_wbinv_range(register_t va, vsize_t size)
{

	lexra_dcache_wbinv();
}

void
lexra_pdcache_wb_range(register_t va, vsize_t size)
{

	lexra_cctl_pulse(LEXRA_CCTL_DWB);
}

void
lexra_icache_sync_all(void)
{

	/*
	 * New instructions may still be sitting in the D-cache: write them
	 * back, but do not invalidate.  With write-back-and-invalidate here,
	 * a process that had just stored to its stack read the old values
	 * back after its first fault on a new text page (see above); with
	 * write-back only it did not.
	 */
	lexra_cctl_pulse(LEXRA_CCTL_DWB);
	lexra_cctl_pulse(LEXRA_CCTL_IINVAL);
}

void
lexra_icache_sync_range(register_t va, vsize_t size)
{

	lexra_icache_sync_all();
}
