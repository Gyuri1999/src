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
/*
 * A CCTL operation starts on a 0->1 transition of its bit.  Write 0, then
 * the bit alone, as the vendor (Realtek) kernel does: reading CCTL back
 * and toggling one bit can leave a stale bit set, and then that bit's
 * operation never starts.
 *
 * Written-back lines go to memory through a write buffer.  After an
 * operation that also invalidates, the next load misses and may read
 * DRAM before the buffer has drained, getting the old contents: a user
 * process then saw values it had just stored to its stack come back
 * stale (a return address from an earlier call), the first time it
 * touched a new text page (which syncs the I-cache).  An uncached read
 * from the SoC bus waits for the buffer.
 */
static void
lexra_cctl_op(uint32_t bit)
{
	const uint32_t sr = mips_cp0_status_read();

	mips_cp0_status_write(sr & ~MIPS_SR_INT_IE);
	lexra_cctl_write(0);
	lexra_cctl_write(bit);
	lexra_cctl_write(0);
	(void)*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(0x18003000); /* GIMR */
	mips_cp0_status_write(sr);
}

void
lexra_pdcache_wbinv_all(void)
{

	lexra_cctl_op(LEXRA_CCTL_DWBINVAL);
}

void
lexra_pdcache_wbinv_range(register_t va, vsize_t size)
{

	lexra_cctl_op(LEXRA_CCTL_DWBINVAL);
}

void
lexra_pdcache_wb_range(register_t va, vsize_t size)
{

	lexra_cctl_op(LEXRA_CCTL_DWB);
}

void
lexra_icache_sync_all(void)
{

	/*
	 * New instructions may still be sitting in the D-cache: write them
	 * back, but keep the lines (data the process is using stays valid).
	 */
	lexra_cctl_op(LEXRA_CCTL_DWB);
	lexra_cctl_op(LEXRA_CCTL_IINVAL);
}

void
lexra_icache_sync_range(register_t va, vsize_t size)
{

	lexra_icache_sync_all();
}
