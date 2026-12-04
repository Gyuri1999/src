/*	$NetBSD$	*/

/*
 * Interrupt handling for the BCM63381.
 *
 * The system clock is the CP0 Count/Compare timer on CPU line IP7
 * (MIPS_INT_MASK_5); the generic evbmips cpu_intr() sends it straight to
 * mips3_clockintr().  On-chip peripherals go through the "PERF" block:
 * a 64-bit status word shared by both hardware threads and a 64-bit mask
 * per thread.  Thread 0's peripheral interrupts arrive on IP2
 * (MIPS_INT_MASK_0).  Only thread 0 runs NetBSD; thread 1's mask stays 0.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#define __INTR_PRIVATE

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bitops.h>
#include <sys/cpu.h>
#include <sys/device.h>
#include <sys/intr.h>
#include <sys/kernel.h>
#include <sys/kmem.h>
#include <sys/queue.h>

#include <mips/locore.h>
#include <mips/cpuregs.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

struct intrhand {
	LIST_ENTRY(intrhand) ih_q;
	int (*ih_func)(void *);
	void *ih_arg;
	int ih_irq;
};

static LIST_HEAD(intrlist, intrhand) intrs[BCM63381_NIRQ];
static struct evcnt bcm_irq_ev[BCM63381_NIRQ];
static char bcm_irq_names[BCM63381_NIRQ][8];
static struct evcnt bcm_stray_ev;

/* Software copy of TP0's mask; the hardware registers are not RMW-safe
 * against the vendor's reset state. */
static uint64_t bcm_mask;

static const struct ipl_sr_map bcm63381_ipl_sr_map = {
    .sr_bits = {
	[IPL_NONE] =		0,
	[IPL_SOFTCLOCK] =	MIPS_SOFT_INT_MASK,	/* one-bit softints */
	[IPL_SOFTNET] =		MIPS_SOFT_INT_MASK,
	[IPL_VM] =		MIPS_SOFT_INT_MASK
				| MIPS_INT_MASK_0 | MIPS_INT_MASK_1
				| MIPS_INT_MASK_2 | MIPS_INT_MASK_3
				| MIPS_INT_MASK_4,
	[IPL_SCHED] =		MIPS_INT_MASK,
	[IPL_DDB] =		MIPS_INT_MASK,
	[IPL_HIGH] =		MIPS_INT_MASK,
    },
};

static void
bcm_mask_write(void)
{

	BCM63381_REG(BCM63381_IRQ_MASK_HI(0)) = (uint32_t)(bcm_mask >> 32);
	BCM63381_REG(BCM63381_IRQ_MASK_LO(0)) = (uint32_t)bcm_mask;
}

void
evbmips_intr_init(void)
{
	int i;

	ipl_sr_map = bcm63381_ipl_sr_map;

	bcm_mask = 0;
	bcm_mask_write();

	for (i = 0; i < BCM63381_NIRQ; i++) {
		LIST_INIT(&intrs[i]);
		snprintf(bcm_irq_names[i], sizeof(bcm_irq_names[i]),
		    "irq %d", i + 8);
		evcnt_attach_dynamic(&bcm_irq_ev[i], EVCNT_TYPE_INTR, NULL,
		    "perf", bcm_irq_names[i]);
	}
	evcnt_attach_dynamic(&bcm_stray_ev, EVCNT_TYPE_INTR, NULL,
	    "perf", "stray");
}

void
evbmips_iointr(int ipl, uint32_t ipending, struct clockframe *cf)
{
	uint64_t pending;

	if ((ipending & MIPS_INT_MASK_0) == 0) {
		bcm_stray_ev.ev_count++;
		return;
	}

	pending = ((uint64_t)BCM63381_REG(BCM63381_IRQ_STAT_HI) << 32) |
	    BCM63381_REG(BCM63381_IRQ_STAT_LO);
	pending &= bcm_mask;
	if (pending == 0) {
		bcm_stray_ev.ev_count++;
		return;
	}

	while (pending != 0) {
		const int irq = ffs64(pending) - 1;
		struct intrhand *ih;

		pending &= ~((uint64_t)1 << irq);
		bcm_irq_ev[irq].ev_count++;
		LIST_FOREACH(ih, &intrs[irq], ih_q)
			(*ih->ih_func)(ih->ih_arg);
	}
}

void *
evbmips_intr_establish(int irq, int (*func)(void *), void *arg)
{
	struct intrhand *ih;
	int s;

	if (irq < 0 || irq >= BCM63381_NIRQ) {
		aprint_error("%s: invalid irq %d\n", __func__, irq);
		return NULL;
	}

	ih = kmem_alloc(sizeof(*ih), KM_SLEEP);
	ih->ih_func = func;
	ih->ih_arg = arg;
	ih->ih_irq = irq;

	s = splhigh();
	LIST_INSERT_HEAD(&intrs[irq], ih, ih_q);
	bcm_mask |= (uint64_t)1 << irq;
	bcm_mask_write();
	splx(s);

	return ih;
}

void
evbmips_intr_disestablish(void *cookie)
{
	struct intrhand *ih = cookie;
	int s;

	s = splhigh();
	LIST_REMOVE(ih, ih_q);
	if (LIST_EMPTY(&intrs[ih->ih_irq])) {
		bcm_mask &= ~((uint64_t)1 << ih->ih_irq);
		bcm_mask_write();
	}
	splx(s);

	kmem_free(ih, sizeof(*ih));
}

#ifdef BCM63381_IRQDEBUG
/*
 * Bring-up aid, called from the clock interrupt (so it works even when
 * soft interrupts do not): for the first 15 s, every 5 s, print, with the polled console, what
 * the interrupt system and the console UART are doing.
 */
void	bcm63381_irqdebug_tick(void);

static u_int bcm_dbg_ticks, bcm_dbg_n;

void
bcm63381_irqdebug_tick(void)
{
	struct cpu_info * const ci = curcpu();
	const uint32_t uart = BCM63381_UART0_BASE - BCM63381_IO_BASE;

	if (++bcm_dbg_ticks < 5 * hz || bcm_dbg_n >= 3)
		return;
	bcm_dbg_ticks = 0;
	bcm_dbg_n++;
	printf("irqdbg: ticks %u nintr %" PRIu64 " uart %" PRIu64
	    " stray %" PRIu64 " soft %#x stat %08x:%08x mask %08x:%08x"
	    " uIR %08x uMCTL %08x cause %08x sr %08x\n",
	    getticks(), ci->ci_data.cpu_nintr,
	    bcm_irq_ev[BCM63381_IRQ_UART0].ev_count, bcm_stray_ev.ev_count,
	    ci->ci_softints,
	    BCM63381_REG(BCM63381_IRQ_STAT_HI),
	    BCM63381_REG(BCM63381_IRQ_STAT_LO),
	    BCM63381_REG(BCM63381_IRQ_MASK_HI(0)),
	    BCM63381_REG(BCM63381_IRQ_MASK_LO(0)),
	    BCM63381_REG(uart + UART_IR), BCM63381_REG(uart + UART_MCTL),
	    mips_cp0_cause_read(), mips_cp0_status_read());
}
#endif
