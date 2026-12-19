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
 * Write the D-cache back, then invalidate it, as two operations.  The
 * combined write-back-and-invalidate (bit 9) loses dirty lines on this
 * core: with it, user processes read stale stack values right after the
 * kernel flushed the cache (a return address from an earlier call, a
 * spilled register); with write-back (bit 8) alone they did not.
 */
static void
lexra_dcache_wbinv(void)
{
	const uint32_t sr = mips_cp0_status_read();
	uint32_t cctl;

	mips_cp0_status_write(sr & ~MIPS_SR_INT_IE);
	cctl = lexra_cctl_read() & ~(LEXRA_CCTL_DWB | LEXRA_CCTL_DINVAL);
	/*
	 * Both operations back to back, with no store in between: a line
	 * dirtied after the write-back would be dropped by the invalidate.
	 */
	__asm volatile(
		".set push\n\t.set noreorder\n\t"
		"mtc0	%0, $20\n\t"		/* DWB = 0 */
		"nop\n\tnop\n\t"
		"mtc0	%1, $20\n\t"		/* DWB 0->1: write back */
		"nop\n\tnop\n\t"
		"mtc0	%0, $20\n\t"		/* DINVAL = 0 */
		"nop\n\tnop\n\t"
		"mtc0	%2, $20\n\t"		/* DINVAL 0->1: invalidate */
		"nop\n\tnop\n\t"
		"mtc0	%0, $20\n\t"
		"nop\n\tnop\n\t"
		".set pop"
		: : "r"(cctl), "r"(cctl | LEXRA_CCTL_DWB),
		    "r"(cctl | LEXRA_CCTL_DINVAL)
		: "memory");
	(void)*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(0);
	(void)*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(0);
	mips_cp0_status_write(sr);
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
