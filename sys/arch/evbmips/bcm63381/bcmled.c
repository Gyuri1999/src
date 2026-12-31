/*	$NetBSD$	*/

/*
 * LEDs and buttons of the ZTE / OTE Speedport Entry 2i, on GPIO pins of
 * the BCM63381.  The pins are those the stock kernel uses; which LED is
 * on which of them is not written anywhere, so they go by pin number:
 *
 *	hw.led.gpioN	-1 as the boot loader left it, 0 off, 1 on,
 *			2 slow, 3 fast blinking
 *	hw.led.buttons	pressed buttons: 1 = pin 37, 2 = 38, 4 = 40; the
 *			only button of the router is on 38
 *
 * All of them are active low.  Nothing is written to a pin before its
 * sysctl is set.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/callout.h>
#include <sys/kernel.h>
#include <sys/sysctl.h>

#include <mips/cpuregs.h>

#include <evbmips/bcm63381/bcm63381reg.h>

#define	SLOW	5		/* tenths of a second on, and off */
#define	FAST	1

static const int bcmled_pin[] = { 31, 32, 33, 34, 35, 39, 42 };
static const int bcmled_button[] = { 37, 38, 40 };
#define	NLED	__arraycount(bcmled_pin)

static int		bcmled_mode[NLED] = { -1, -1, -1, -1, -1, -1, -1 };
static callout_t	bcmled_callout;
static bool		bcmled_ticking, bcmled_ready;
static u_int		bcmled_time;

static void
bcmled_put(int pin, bool on)
{
	const uint32_t bit = 1U << (pin & 31);
	int s;

	s = splhigh();
	if (on)
		BCM63381_REG(BCM63381_GPIO_DATA(pin)) &= ~bit;
	else
		BCM63381_REG(BCM63381_GPIO_DATA(pin)) |= bit;
	BCM63381_REG(BCM63381_GPIO_DIR(pin)) |= bit;
	splx(s);
}

static void
bcmled_tick(void *arg)
{
	bool any = false;

	bcmled_time++;
	for (size_t i = 0; i < NLED; i++) {
		const int half = bcmled_mode[i] == 2 ? SLOW : FAST;

		if (bcmled_mode[i] < 2)
			continue;
		any = true;
		if (bcmled_time % half == 0)
			bcmled_put(bcmled_pin[i],
			    (bcmled_time / half & 1) != 0);
	}
	bcmled_ticking = any;
	if (any)
		callout_schedule(&bcmled_callout, hz / 10);
}

static int
bcmled_sysctl(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	const size_t i = (int *)node.sysctl_data - bcmled_mode;
	int error, s, v = bcmled_mode[i];

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (v < -1 || v > 3)
		return EINVAL;
	s = splsoftclock();
	/*
	 * Not in the setup function: that runs before callout_startup(),
	 * and callout_setfunc() takes a lock that is made there.
	 */
	if (!bcmled_ready) {
		callout_init(&bcmled_callout, 0);
		callout_setfunc(&bcmled_callout, bcmled_tick, NULL);
		bcmled_ready = true;
	}
	if (v != bcmled_mode[i]) {
		bcmled_mode[i] = v;
		if (v >= 0)
			bcmled_put(bcmled_pin[i], v != 0);
		if (v >= 2 && !bcmled_ticking) {
			bcmled_ticking = true;
			callout_schedule(&bcmled_callout, hz / 10);
		}
	}
	splx(s);
	return 0;
}

static int
bcmled_sysctl_buttons(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	int v = 0;

	for (size_t i = 0; i < __arraycount(bcmled_button); i++) {
		const int pin = bcmled_button[i];

		if ((BCM63381_REG(BCM63381_GPIO_DATA(pin)) &
		    (1U << (pin & 31))) == 0)
			v |= 1 << i;
	}
	node.sysctl_data = &v;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

SYSCTL_SETUP(sysctl_bcmled_setup, "sysctl hw.led subtree setup")
{
	const struct sysctlnode *node;
	char name[8];

	if (sysctl_createv(clog, 0, NULL, &node, 0, CTLTYPE_NODE, "led",
	    SYSCTL_DESCR("LEDs and buttons"), NULL, 0, NULL, 0,
	    CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	for (size_t i = 0; i < NLED; i++) {
		snprintf(name, sizeof(name), "gpio%d", bcmled_pin[i]);
		sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE,
		    CTLTYPE_INT, name,
		    SYSCTL_DESCR("-1 untouched, 0 off, 1 on, 2 slow, 3 fast"),
		    bcmled_sysctl, 0, &bcmled_mode[i], 0,
		    CTL_CREATE, CTL_EOL);
	}
	sysctl_createv(clog, 0, &node, NULL, 0,
	    CTLTYPE_INT, "buttons", SYSCTL_DESCR("pressed buttons"),
	    bcmled_sysctl_buttons, 0, NULL, 0, CTL_CREATE, CTL_EOL);
}
