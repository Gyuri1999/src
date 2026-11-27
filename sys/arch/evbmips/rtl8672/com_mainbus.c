/*	$NetBSD$	*/

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/kernel.h>
#include <sys/tty.h>
#include <sys/bus.h>
#include <sys/intr.h>

#include <dev/ic/comreg.h>
#include <dev/ic/comvar.h>

#include <evbmips/rtl8672/autoconf.h>
#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>

struct com_mainbus_softc {
	struct	com_softc sc_com;	/* real "com" softc */
	void	*sc_ih;			/* interrupt handler */
};

static int	com_mainbus_match(device_t, cfdata_t, void *);
static void	com_mainbus_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(com_mainbus, sizeof(struct com_mainbus_softc),
    com_mainbus_match, com_mainbus_attach, NULL, NULL);

static int
com_mainbus_match(device_t parent, cfdata_t match, void *aux)
{
	struct mainbus_attach_args *ma = aux;

	if (strcmp(ma->ma_name, match->cf_name) == 0)
		return (1);

	return (0);
}

static void
com_mainbus_attach(device_t parent, device_t self, void *aux)
{
	struct com_mainbus_softc *msc = device_private(self);
	struct com_softc *sc = &msc->sc_com;
	struct mainbus_attach_args *ma = aux;
	bus_space_handle_t ioh;

	sc->sc_dev = self;
	if (com_is_console(ma->ma_iot, ma->ma_addr, &ioh) == 0 &&
	    bus_space_map(ma->ma_iot, ma->ma_addr,
	    COM_NPORTS << RTL8672_UART_REGSHIFT, 0, &ioh) != 0) {
		aprint_error(": can't map i/o space\n");
		return;
	}
	com_init_regs_stride(&sc->sc_regs, ma->ma_iot, ioh, ma->ma_addr,
	    RTL8672_UART_REGSHIFT);

	sc->sc_frequency = rtl8672_configuration.rc_uart_freq;
	sc->sc_type = COM_TYPE_NORMAL;

	com_attach_subr(sc);

	msc->sc_ih = evbmips_intr_establish(ma->ma_irq, comintr, sc);
	if (msc->sc_ih == NULL) {
		aprint_error_dev(self, "unable to establish interrupt\n");
		return;
	}
}
