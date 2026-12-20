/*	$NetBSD$	*/

/*
 * RTL8672 on-chip USB host: EHCI at 0x18021000 with an OHCI companion
 * at 0x18020000, both on IRQ 10.  Standard little-endian controllers;
 * the USB PHY is programmed through the EHCI vendor register INSNREG05
 * (base + 0xa4) with the data byte staged in system register 0x318.
 * Sequence and PHY values follow the vendor's ehci-hcd for chip 0x6333.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/bus.h>

#include <mips/cpuregs.h>

#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include <dev/usb/usb_mem.h>
#include <dev/usb/ehcireg.h>
#include <dev/usb/ehcivar.h>
#include <dev/usb/ohcireg.h>
#include <dev/usb/ohcivar.h>

#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>
#include <evbmips/rtl8672/autoconf.h>

#define	SYSREG(o)	(*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(0x18000000 + (o)))
#define	EHCI_PA		0x18021000
#define	EHCIRAW(o)	(*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(EHCI_PA + (o)))

static struct mips_bus_space rtlusb_le_memt;
static bool rtlusb_le_ready;

static bus_space_tag_t
rtlusb_le_tag(void)
{
	if (!rtlusb_le_ready) {
		rtl8672le_bus_mem_init(&rtlusb_le_memt, NULL);
		rtlusb_le_ready = true;
	}
	return &rtlusb_le_memt;
}

/* Write USB PHY register `reg' (0xe0..0xf7) of port `port' (0 or 1). */
static void
rtlusb_phy_write(int port, u_int reg, u_int val)
{
	const uint32_t hi_set = port ? 0x500000 : 0x300000;
	const uint32_t hi_clr = port ? 0x400000 : 0x200000;
	const uint32_t lo = reg & 0xf, hi = (reg >> 4) & 0xf;

	SYSREG(0x318) = (SYSREG(0x318) & 0xff00ff00) | ((val & 0xff) << 16);
	DELAY(200);
	EHCIRAW(0xa4) = (lo << 16) | hi_set;  DELAY(200);
	EHCIRAW(0xa4) = (lo << 16) | hi_clr;  DELAY(200);
	EHCIRAW(0xa4) = (lo << 16) | hi_set;  DELAY(200);
	EHCIRAW(0xa4) = (hi << 16) | hi_set;  DELAY(200);
	EHCIRAW(0xa4) = (hi << 16) | hi_clr;  DELAY(200);
	EHCIRAW(0xa4) = (hi << 16) | hi_set;  DELAY(200);
}

static const uint8_t rtlusb_phy6333[][2] = {
	{ 0xe0, 0xc0 }, { 0xe1, 0xa8 }, { 0xe2, 0x9a }, { 0xe3, 0x2d },
	{ 0xe4, 0x03 }, { 0xe5, 0x90 }, { 0xe6, 0x98 }, { 0xe7, 0x00 },
	{ 0xf0, 0xfc }, { 0xf1, 0x88 }, { 0xf2, 0x00 }, { 0xf3, 0x11 },
	{ 0xf4, 0x9b }, { 0xf5, 0x44 }, { 0xf6, 0x02 },
};

static void
rtlusb_hw_init(void)
{
	static bool done;
	size_t i;

	if (done)
		return;
	done = true;

	/* usb_enable_IP: PHY0/PHY1 on, both ports to the host controller. */
	SYSREG(0x30c) = (SYSREG(0x30c) & ~0x10) | 0xe0;
	SYSREG(0x31c) |= 0x00800000;
	SYSREG(0x31c) = (SYSREG(0x31c) & ~0x30) | 0xcf;
	DELAY(1000);

	/* INSNREG01: IN/OUT packet thresholds 0x80 (written as the vendor does). */
	EHCIRAW(0x94) = 0x80008000;

	for (i = 0; i < __arraycount(rtlusb_phy6333); i++)
		rtlusb_phy_write(0, rtlusb_phy6333[i][0], rtlusb_phy6333[i][1]);
	if (SYSREG(0x30c) & 0x40) {
		for (i = 0; i < __arraycount(rtlusb_phy6333); i++)
			rtlusb_phy_write(1, rtlusb_phy6333[i][0],
			    rtlusb_phy6333[i][1]);
	}
	DELAY(10000);
}

/* ---- EHCI ---- */

static int	rtlehci_match(device_t, cfdata_t, void *);
static void	rtlehci_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(ehci_mainbus, sizeof(ehci_softc_t),
    rtlehci_match, rtlehci_attach, NULL, NULL);

static int
rtlehci_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args *ma = aux;

	return strcmp(ma->ma_name, cf->cf_name) == 0;
}

static void
rtlehci_attach(device_t parent, device_t self, void *aux)
{
	struct mainbus_attach_args *ma = aux;
	ehci_softc_t *sc = device_private(self);
	uint32_t hcs;
	int error;

	sc->sc_dev = self;
	sc->iot = rtlusb_le_tag();
	sc->sc_size = 0x1000;
	sc->sc_bus.ub_hcpriv = sc;
	sc->sc_bus.ub_dmatag = ma->ma_dmat;
	sc->sc_bus.ub_revision = USBREV_2_0;

	if (bus_space_map(sc->iot, ma->ma_addr, sc->sc_size, 0, &sc->ioh)) {
		aprint_error(": can't map registers\n");
		return;
	}

	rtlusb_hw_init();

	sc->sc_offs = EREAD1(sc, EHCI_CAPLENGTH);
	hcs = EREAD4(sc, EHCI_HCSPARAMS);
	aprint_normal(": USB 2.0 host, %d port(s)\n", EHCI_HCS_N_PORTS(hcs));

	EOWRITE4(sc, EHCI_USBINTR, 0);

	if (evbmips_intr_establish(ma->ma_irq, ehci_intr, sc) == NULL) {
		aprint_error_dev(self, "can't establish interrupt\n");
		return;
	}

	/* The OHCI companion attaches separately; no hand-off for now. */
	sc->sc_ncomp = 0;

	error = ehci_init(sc);
	if (error) {
		aprint_error_dev(self, "init failed, error %d\n", error);
		return;
	}
	sc->sc_child = config_found(self, &sc->sc_bus, usbctlprint,
	    CFARGS_NONE);
}

/* ---- OHCI (full/low speed companion) ---- */

static int	rtlohci_match(device_t, cfdata_t, void *);
static void	rtlohci_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(ohci_mainbus, sizeof(ohci_softc_t),
    rtlohci_match, rtlohci_attach, NULL, NULL);

static int
rtlohci_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args *ma = aux;

	return strcmp(ma->ma_name, cf->cf_name) == 0;
}

static void
rtlohci_attach(device_t parent, device_t self, void *aux)
{
	struct mainbus_attach_args *ma = aux;
	ohci_softc_t *sc = device_private(self);
	int error;

	sc->sc_dev = self;
	sc->iot = rtlusb_le_tag();
	sc->sc_size = 0x1000;
	sc->sc_bus.ub_hcpriv = sc;
	sc->sc_bus.ub_dmatag = ma->ma_dmat;

	if (bus_space_map(sc->iot, ma->ma_addr, sc->sc_size, 0, &sc->ioh)) {
		aprint_error(": can't map registers\n");
		return;
	}
	rtlusb_hw_init();
	aprint_normal(": USB 1.1 host\n");

	bus_space_write_4(sc->iot, sc->ioh, OHCI_INTERRUPT_DISABLE,
	    OHCI_ALL_INTRS);

	if (evbmips_intr_establish(ma->ma_irq, ohci_intr, sc) == NULL) {
		aprint_error_dev(self, "can't establish interrupt\n");
		return;
	}
	error = ohci_init(sc);
	if (error) {
		aprint_error_dev(self, "init failed, error %d\n", error);
		return;
	}
	sc->sc_child = config_found(self, &sc->sc_bus, usbctlprint,
	    CFARGS_NONE);
}
