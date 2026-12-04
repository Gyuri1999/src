/*	$NetBSD$	*/

/*
 * Machine-dependent startup for Broadcom BCM63381 boards
 * (ZTE / OTE Speedport Entry 2i).
 *
 * The kernel is started by a loader module from the vendor Linux: the
 * second hardware thread (TP1) has been parked outside the kernel's memory
 * with interrupts off, the image has been copied to its link address and
 * entered on TP0 with interrupts off.  Nothing is passed in registers.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include "opt_ddb.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/boot_flag.h>
#include <sys/bus.h>
#include <sys/cpu.h>
#include <sys/device.h>
#include <sys/kcore.h>
#include <sys/kernel.h>
#include <sys/ksyms.h>
#include <sys/mount.h>
#include <sys/reboot.h>

#include <uvm/uvm_extern.h>

#include <dev/cons.h>

#if defined(DDB)
#include <mips/db_machdep.h>
#include <ddb/db_extern.h>
#endif

#include <mips/cache.h>
#include <mips/locore.h>
#include <mips/cpuregs.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

struct vm_map *phys_map = NULL;

struct bcm63381_config bcm63381_configuration;

int mem_cluster_cnt;
phys_ram_seg_t mem_clusters[VM_PHYSSEG_MAX];

void	mach_init(u_long, u_long, u_long, u_long);

static void
early_cnputc(dev_t dev, int c)
{

	if (c == '\n')
		bcmuart_early_putc('\r');
	bcmuart_early_putc(c);
}

static struct consdev early_console = {
	.cn_putc = early_cnputc,
	.cn_dev = makedev(0, 0),
	.cn_pri = CN_DEAD
};

static void
bcm63381_timers_init(void)
{
	struct cpu_info * const ci = curcpu();
	uint32_t cntfreq;

	ci->ci_cpu_freq = BCM63381_CPU_FREQ;
	cntfreq = ci->ci_cpu_freq;
	/* CP0 Count increments every other clock (vendor: cpu speed / 2). */
	if (mips_options.mips_cpu_flags & CPU_MIPS_DOUBLE_COUNT)
		cntfreq /= 2;
	ci->ci_cctr_freq = cntfreq;
	ci->ci_cycles_per_hz = (cntfreq + hz / 2) / hz;
	ci->ci_divisor_delay = (cntfreq + 500000) / 1000000;
}

void
mach_init(u_long arg0, u_long arg1, u_long arg2, u_long arg3)
{
	struct bcm63381_config *bcp = &bcm63381_configuration;
	vaddr_t kernend;
	extern char edata[], end[];

	/*
	 * Bring-up markers on the raw UART: K = kernel entered, then one
	 * digit after each step, so a hang shows where it is.
	 */
	bcmuart_early_putc('K');

	/* The vendor system may leave the watchdog running. */
	BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_STOP1;
	BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_STOP2;

	/* No peripheral may interrupt either thread until asked to. */
	BCM63381_REG(BCM63381_IRQ_MASK_HI(0)) = 0;
	BCM63381_REG(BCM63381_IRQ_MASK_LO(0)) = 0;
	BCM63381_REG(BCM63381_IRQ_MASK_HI(1)) = 0;
	BCM63381_REG(BCM63381_IRQ_MASK_LO(1)) = 0;
	BCM63381_REG(BCM63381_EXTIRQ_MASK_HI(0)) = 0;
	BCM63381_REG(BCM63381_EXTIRQ_MASK_LO(0)) = 0;
	BCM63381_REG(BCM63381_EXTIRQ_MASK_HI(1)) = 0;
	BCM63381_REG(BCM63381_EXTIRQ_MASK_LO(1)) = 0;

	kernend = mips_round_page(end);
	memset(edata, 0, kernend - (vaddr_t)edata);
	bcmuart_early_putc('1');

	cn_tab = &early_console;
	printf("\nNetBSD/evbmips on BCM63381: mach_init\n");

	cpu_setmodel("ZTE Speedport Entry 2i (Broadcom BCM63381)");

	/* Exception vectors, cache and CPU-specific function vectors. */
	mips_vector_init(NULL, false);
	bcmuart_early_putc('2');

	bcm63381_timers_init();

	/*
	 * On BMIPS4350 the Cause SW0/SW1 bits are the two threads' IPIs.
	 * Find the one that this thread can raise on itself (it reads back)
	 * and run all soft interrupts on it.  Interrupts are still off.
	 */
	{
		const uint32_t c = mips_cp0_cause_read() & ~MIPS_SOFT_INT_MASK;
		uint32_t r0, r1;

		mips_cp0_cause_write(c | MIPS_SOFT_INT_MASK_0);
		r0 = mips_cp0_cause_read();
		mips_cp0_cause_write(c);
		mips_cp0_cause_write(c | MIPS_SOFT_INT_MASK_1);
		r1 = mips_cp0_cause_read();
		mips_cp0_cause_write(c);
		if ((r0 & MIPS_SOFT_INT_MASK_0) == 0 &&
		    (r1 & MIPS_SOFT_INT_MASK_1) != 0)
			mips_softint_bit = MIPS_SOFT_INT_MASK_1;
		printf("BCM63381: Cause SW0 -> %08x, SW1 -> %08x: softints on SW%d\n",
		    r0, r1, mips_softint_bit == MIPS_SOFT_INT_MASK_1);
	}
	bcmuart_early_putc('3');

	uvm_md_init();
	bcmuart_early_putc('4');

	bcm63381_bus_mem_init(&bcp->bc_memt, bcp);
	bcm63381_dma_init(bcp);

	bcmuart_cnattach(BCM63381_UART0_BASE);
	bcmuart_early_putc('5');

	boothowto = RB_AUTOBOOT;
#ifdef BCM63381_BOOT_SINGLE
	boothowto |= RB_SINGLE;
#endif

	/*
	 * Usable RAM as seen by the vendor Linux; the tail above it is
	 * the DSL reservation, where the loader parks TP1.  Page 0 holds
	 * the exception vectors.
	 */
	physmem = btoc(BCM63381_RAM_USABLE);
	mem_clusters[0].start = PAGE_SIZE;
	/* the last usable page holds the loader's TP1 park loop */
	mem_clusters[0].size = BCM63381_TP1_PARK_PA - PAGE_SIZE;
	mem_cluster_cnt = 1;

	mips_page_physload(MIPS_KSEG0_START, kernend,
	    mem_clusters, mem_cluster_cnt, NULL, 0);

	mips_init_msgbuf();
	bcmuart_early_putc('6');
	pmap_bootstrap();
	bcmuart_early_putc('7');
	mips_init_lwp0_uarea();
	bcmuart_early_putc('8');

	printf("BCM63381: %lu MHz CPU, CP0 count %lu Hz, %lu KB RAM\n",
	    (u_long)curcpu()->ci_cpu_freq / 1000000,
	    (u_long)curcpu()->ci_cctr_freq,
	    (u_long)ctob(physmem) / 1024);

#ifdef DDB
	if (boothowto & RB_KDB)
		Debugger();
#endif
}

void
consinit(void)
{

	/* done in mach_init() */
}

void
cpu_startup(void)
{

	cpu_startup_common();
	bcm63381_configuration.bc_mallocsafe = 1;
}

void
cpu_reboot(int howto, char *bootstr)
{
	static int waittime = -1;

	savectx(curpcb);

	if (boothowto & RB_HALT)
		howto |= RB_HALT;
	boothowto = howto;

	if (cold) {
		boothowto |= RB_HALT;
		goto haltsys;
	}

	if ((boothowto & RB_NOSYNC) == 0 && waittime < 0) {
		waittime = 0;
		vfs_shutdown();
	}

	splhigh();

	if (boothowto & RB_DUMP)
		dumpsys();

haltsys:
	doshutdownhooks();

	if (boothowto & RB_HALT) {
		printf("\nThe operating system has halted.\n");
		printf("Please press any key to reboot.\n\n");
		cnpollc(1);
		cngetc();
		cnpollc(0);
	}

	printf("resetting...\n\n");
	delay(100000);

	BCM63381_REG(BCM63381_SOFTRST) = BCM63381_SOFTRST_RESET;

	for (;;)
		continue;
	/* NOTREACHED */
}
