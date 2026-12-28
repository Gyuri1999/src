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

#include <sys/sysctl.h>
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
#include <sys/msgbuf.h>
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

/*
 * The end of the message buffer survives a restart in these places, so that
 * dmesg can show the reason of a panic afterwards.  (The message buffer
 * itself, at the end of RAM, does not: something overwrites it before the
 * kernel starts.)  More than one, because what CFE uses is not known.
 */
#define	LASTWORDS_SIZE	0x2000
#define	LASTWORDS_MAGIC	0x4c573633	/* LW63 */
struct lastwords {
	uint32_t	lw_magic;
	uint32_t	lw_len;
	uint32_t	lw_sum;
	char		lw_text[LASTWORDS_SIZE - 12];
};
CTASSERT(sizeof(struct lastwords) == LASTWORDS_SIZE);
CTASSERT((LASTWORDS_SIZE & (PAGE_SIZE - 1)) == 0);
static const paddr_t lastwords_pa[] = { 0x02800000, 0x04000000, 0x06000000 };

static uint32_t
lastwords_sum(const struct lastwords *lw)
{
	uint32_t sum = lw->lw_len;

	for (uint32_t i = 0; i < lw->lw_len; i++)
		sum = (sum << 1 | sum >> 31) ^ (uint8_t)lw->lw_text[i];
	return sum;
}

static void
lastwords_save(void)
{
	const struct kern_msgbuf *mbp = msgbufp;
	struct lastwords *lw;
	/* after a panic all that fits, else only a sign that this works */
	uint32_t len = panicstr != NULL ? sizeof(lw->lw_text) : 200;
	long x;

	if (!msgbufenabled || mbp->msg_bufs < (long)len)
		return;
	for (size_t i = 0; i < __arraycount(lastwords_pa); i++) {
		lw = (void *)MIPS_PHYS_TO_KSEG0(lastwords_pa[i]);
		x = mbp->msg_bufx - (long)len;
		if (x < 0)
			x += mbp->msg_bufs;
		for (uint32_t j = 0; j < len; j++) {
			lw->lw_text[j] = mbp->msg_bufc[x];
			if (++x >= mbp->msg_bufs)
				x = 0;
		}
		lw->lw_len = len;
		lw->lw_sum = lastwords_sum(lw);
		lw->lw_magic = LASTWORDS_MAGIC;
	}
	mips_dcache_wbinv_all();
}

static void
lastwords_show(void)
{
	bool shown = false;

	for (size_t i = 0; i < __arraycount(lastwords_pa); i++) {
		struct lastwords *lw =
		    (void *)MIPS_PHYS_TO_KSEG0(lastwords_pa[i]);
		const bool ok = lw->lw_magic == LASTWORDS_MAGIC &&
		    lw->lw_len <= sizeof(lw->lw_text) &&
		    lw->lw_sum == lastwords_sum(lw);

		printf("last words at %#" PRIxPADDR ": %s\n", lastwords_pa[i],
		    ok ? "kept" : "none");
		if (ok && !shown) {
			shown = true;
			printf("before> ");
			for (uint32_t j = 0; j < lw->lw_len; j++) {
				const char c = lw->lw_text[j];

				if (c == '\n' && j + 1 < lw->lw_len)
					printf("\nbefore> ");
				else if (c >= ' ' && c < 0x7f)
					printf("%c", c);
			}
			printf("\n");
		}
		lw->lw_magic = 0;
	}
}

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


/*
 * hw.bcm63381.addr / hw.bcm63381.val: read or write one 32-bit SoC
 * register (offset from 0x10000000), for bring-up from the console.
 */
static int bcm63381_dbg_addr;

static int
bcm63381_sysctl_val(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	const u_int off = (u_int)bcm63381_dbg_addr & 0x00fffffc;
	int v, error;

	v = (newp == NULL) ? (int)BCM63381_REG(off) : 0;
	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	BCM63381_REG(off) = (uint32_t)v;
	return 0;
}

/* The watchdog of the first stage: 1 it runs, write 0 to stop it. */
static int
bcm63381_sysctl_watchdog(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	int v, error;

	v = BCM63381_REG(BCM63381_WDT_DEFCOUNT) == BCM63381_WDT_WATCH;
	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (v != 0)
		return EINVAL;
	BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_STOP1;
	BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_STOP2;
	BCM63381_REG(BCM63381_WDT_DEFCOUNT) = 0;
	return 0;
}

SYSCTL_SETUP(sysctl_bcm63381_setup, "sysctl hw.bcm63381 subtree setup")
{
	const struct sysctlnode *node;

	if (sysctl_createv(clog, 0, NULL, &node, 0, CTLTYPE_NODE, "bcm63381",
	    NULL, NULL, 0, NULL, 0, CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "addr", NULL, NULL, 0, &bcm63381_dbg_addr, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL,
	    CTLFLAG_READWRITE | CTLFLAG_HEX, CTLTYPE_INT,
	    "val", NULL, bcm63381_sysctl_val, 0, NULL, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "watchdog", SYSCTL_DESCR("1: resets the system soon; 0 stops it"),
	    bcm63381_sysctl_watchdog, 0, NULL, 0, CTL_CREATE, CTL_EOL);
}

/*
 * Power domains.  The PMC (a small controller with its own firmware) owns
 * the power bus; the host asks it through message queue 0 and reads the
 * answer from queue 1 (Broadcom pmc_drv.c, DQM mode).  The vendor Linux
 * powers the switch and the PCIe core up; CFE leaves both off, and a
 * register access to a block without power is a bus error.
 */
#define	PMC_GPTMR2_CTL		0x002010b4
#define	PMC_DQM_NOTEMPTY	0x00201820
#define	 PMC_DQM_REPLY		0x00000002
#define	PMC_DQM_REQ(w)		(0x00201c00 + 4 * (w))
#define	PMC_DQM_RPL(w)		(0x00201c10 + 4 * (w))
#define	PMC_CMD_READ_BPCM	11
#define	PMC_CMD_POWER_DEV	22
#define	BPCM_ZONE0_CONTROL	16		/* word offset */
#define	 BPCM_ZONE_PWR_ON_STATE	0x04000000

static int
bcm63381_pmc_cmd(u_int cmd, u_int dev, uint32_t p0, uint32_t p1,
    uint32_t *rp)
{
	static u_int msgid = 1;
	uint32_t w0;
	int i;

	/* drop a stale answer */
	if (BCM63381_REG(PMC_DQM_NOTEMPTY) & PMC_DQM_REPLY)
		for (i = 0; i < 4; i++)
			(void)BCM63381_REG(PMC_DQM_RPL(i));

	BCM63381_REG(PMC_DQM_REQ(0)) = (msgid << 16) | cmd;
	BCM63381_REG(PMC_DQM_REQ(1)) = dev << 10;
	BCM63381_REG(PMC_DQM_REQ(2)) = p0;
	BCM63381_REG(PMC_DQM_REQ(3)) = p1;
	for (i = 0; i < 20000; i++) {
		if (BCM63381_REG(PMC_DQM_NOTEMPTY) & PMC_DQM_REPLY)
			break;
		delay(10);
	}
	if (i == 20000)
		return 256;			/* no answer */
	w0 = BCM63381_REG(PMC_DQM_RPL(0));
	(void)BCM63381_REG(PMC_DQM_RPL(1));
	if (rp != NULL)
		*rp = BCM63381_REG(PMC_DQM_RPL(2));
	else
		(void)BCM63381_REG(PMC_DQM_RPL(2));
	(void)BCM63381_REG(PMC_DQM_RPL(3));
	i = (((w0 >> 16) & 0xff) == msgid) ? (int)((w0 >> 8) & 0xff) : 257;
	msgid = (msgid + 1) & 0xff;
	return i;
}

/* Returns 0 when the device has power afterwards. */
int	bcm63381_power_on(u_int, const char *);

int
bcm63381_power_on(u_int dev, const char *name)
{
	uint32_t before = 0, after = 0;
	int e;

	e = bcm63381_pmc_cmd(PMC_CMD_READ_BPCM, dev, BPCM_ZONE0_CONTROL, 0,
	    &before);
	if (e == 0 && (before & BPCM_ZONE_PWR_ON_STATE) != 0)
		return 0;
	if (e == 0)
		e = bcm63381_pmc_cmd(PMC_CMD_POWER_DEV, dev, 0x01000001, 0,
		    NULL);
	if (e == 0) {
		delay(10000);
		e = bcm63381_pmc_cmd(PMC_CMD_READ_BPCM, dev,
		    BPCM_ZONE0_CONTROL, 0, &after);
	}
	printf("BCM63381: %s power was off (%08x), now %08x%s\n", name,
	    before, after,
	    (e == 0 && (after & BPCM_ZONE_PWR_ON_STATE)) ? "" : ": FAILED");
	if (e != 0)
		printf("BCM63381: PMC error %d\n", e);
	return (e == 0 && (after & BPCM_ZONE_PWR_ON_STATE)) ? 0 : 1;
}

void
mach_init(u_long arg0, u_long arg1, u_long arg2, u_long arg3)
{
	struct bcm63381_config *bcp = &bcm63381_configuration;
	vaddr_t kernend;
	extern char edata[], end[];

	/*
	 * The vendor system may leave the watchdog running.  That of our
	 * first stage goes on: it resets a new system that does not come
	 * up, until rc.router turns it off (hw.bcm63381.watchdog).
	 */
	if (BCM63381_REG(BCM63381_WDT_DEFCOUNT) == BCM63381_WDT_WATCH) {
		BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_START1;
		BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_START2;
	} else {
		BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_STOP1;
		BCM63381_REG(BCM63381_WDT_CTL) = BCM63381_WDT_STOP2;
	}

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

	cn_tab = &early_console;
	printf("\nNetBSD/evbmips on BCM63381: mach_init\n");

	cpu_setmodel("ZTE Speedport Entry 2i (Broadcom BCM63381)");

	/* Exception vectors, cache and CPU-specific function vectors. */
	mips_vector_init(NULL, false);

	bcm63381_timers_init();

	/*
	 * On BMIPS4350 the Cause SW0/SW1 bits are the two threads' IPIs.
	 * With the routing both CFE and the vendor Linux leave (cmt_intr
	 * 0x10008001) SW1 is the one this thread raises on itself and SW0
	 * interrupts the other thread, TP1.  Never raise SW0 here: after
	 * CFE, TP1 still sleeps in CFE's wait loop and an interrupt sends
	 * it through the vector at 0x80000000, which is ours by now; it
	 * then runs wild and the system freezes a moment later (it did,
	 * in uvm_init, when this code probed SW0).  Probe SW1 only.
	 */
	{
		const uint32_t c = mips_cp0_cause_read() & ~MIPS_SOFT_INT_MASK;
		uint32_t r1;

		mips_cp0_cause_write(c | MIPS_SOFT_INT_MASK_1);
		r1 = mips_cp0_cause_read();
		mips_cp0_cause_write(c);
		if ((r1 & MIPS_SOFT_INT_MASK_1) != 0)
			mips_softint_bit = MIPS_SOFT_INT_MASK_1;
		printf("BCM63381: Cause SW1 -> %08x: softints on SW%d\n",
		    r1, mips_softint_bit == MIPS_SOFT_INT_MASK_1);
	}

	/* CFE leaves these without power; see bcm63381_power_on(). */
	(void)bcm63381_power_on(0x109, "switch");
	(void)bcm63381_power_on(0x002, "PCIe");

	uvm_md_init();

	bcm63381_bus_mem_init(&bcp->bc_memt, bcp);
	bcm63381_pcie_bus_mem_init(&bcp->bc_pcimemt, bcp);
	bcm63381_dma_init(bcp);

	bcmuart_cnattach(BCM63381_UART0_BASE);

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
	for (size_t i = 0; i < __arraycount(lastwords_pa); i++) {
		mem_clusters[i].size = lastwords_pa[i] - mem_clusters[i].start;
		mem_clusters[i + 1].start = lastwords_pa[i] + LASTWORDS_SIZE;
	}
	/* the last usable page holds the loader's TP1 park loop */
	mem_cluster_cnt = __arraycount(lastwords_pa) + 1;
	mem_clusters[mem_cluster_cnt - 1].size = BCM63381_TP1_PARK_PA -
	    mem_clusters[mem_cluster_cnt - 1].start;

	mips_page_physload(MIPS_KSEG0_START, kernend,
	    mem_clusters, mem_cluster_cnt, NULL, 0);

	mips_init_msgbuf();
	lastwords_show();
	pmap_bootstrap();
	mips_init_lwp0_uarea();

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

	lastwords_save();
	BCM63381_REG(BCM63381_SOFTRST) = BCM63381_SOFTRST_RESET;

	for (;;)
		continue;
	/* NOTREACHED */
}

/*
 * See BOOTMARK in kern/init_main.c.  While the step marked 'j' (uvm_init)
 * runs, the CP0 timer interrupt is on by itself: if the step hangs, the
 * interrupted PC is printed once a second (cpu_intr() calls bootmark_pc).
 */
void	bootmark(int);
void	bootmark_pc(vaddr_t, uint32_t);
int	bootmark_armed;
static uint32_t bootmark_sr;
static volatile int bootmark_nsample;

static void
bootmark_putc(int c)
{
	volatile uint32_t *mctl = (volatile uint32_t *)0xb0000288;
	volatile uint32_t *fifo = (volatile uint32_t *)0xb0000294;

	while (((*mctl >> 24) & 0x1f) >= 14)
		continue;
	*fifo = (uint32_t)c;
}

static void
bootmark_hex(uint32_t v)
{
	int i;

	for (i = 28; i >= 0; i -= 4)
		bootmark_putc("0123456789abcdef"[(v >> i) & 15]);
}

void
bootmark_pc(vaddr_t pc, uint32_t status)
{

	bootmark_putc('\r'); bootmark_putc('\n');
	bootmark_putc('P'); bootmark_putc('C'); bootmark_putc('=');
	bootmark_hex((uint32_t)pc);
	bootmark_putc(' ');
	bootmark_hex(status);
	bootmark_putc(' ');
	bootmark_hex(mips_cp0_cause_read());
	mips3_cp0_compare_write(mips3_cp0_count_read() + 150000000);
	bootmark_nsample++;
}

/* A mark with a value, only while the sampler is armed; at most 60. */
void	bootmark_val(int, uint32_t);
static int bootmark_nval;

void
bootmark_val(int c, uint32_t v)
{

	if (!bootmark_armed || bootmark_nval >= 60)
		return;
	bootmark_nval++;
	bootmark_putc(c);
	bootmark_hex(v);
	bootmark_putc(' ');
}

void
bootmark(int c)
{

	bootmark_putc(c);
	if (c == 'j') {
		bootmark_sr = mips_cp0_status_read();
		mips3_cp0_compare_write(mips3_cp0_count_read() + 150000000);
		bootmark_armed = 1;
		/*
		 * The IPL is IPL_HIGH this early and splhigh() in the
		 * interrupt entry would then leave the timer unmasked
		 * with EXL clear: say IPL_SCHED so that it masks.
		 */
		curcpu()->ci_cpl = IPL_SCHED;
		mips_cp0_status_write(bootmark_sr | MIPS_SR_INT_IE |
		    MIPS_INT_MASK_5);
		/* Prove that the sampler works: wait for its first line. */
		{
			uint32_t t0 = mips3_cp0_count_read();

			while (bootmark_nsample == 0 &&
			    mips3_cp0_count_read() - t0 < 450000000)
				continue;
		}
		bootmark_putc(bootmark_nsample ? '+' : '-');
	} else if (c == 'k') {
		mips_cp0_status_write(bootmark_sr);
		bootmark_armed = 0;
		curcpu()->ci_cpl = IPL_HIGH;
		bootmark_putc('<');
		bootmark_hex(bootmark_sr);
		bootmark_putc('>');
	}
}
