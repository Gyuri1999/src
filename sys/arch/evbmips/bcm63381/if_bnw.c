/*	$NetBSD$	*/

/*
 * bnw: Broadcom BCM43217 (and relatives) 802.11 N-PHY wireless, on an AI
 * (BCMA) backplane behind a PCIe host interface.
 *
 * First stage: map BAR0, check PMU/clocks, take the 802.11 core out of
 * reset through its AI wrapper and read the PHY and radio identification.
 * No interface is attached yet.
 *
 * BAR0 (32 KiB): 0x0000 window 1 (backplane address in config 0x80),
 * 0x1000 window 2 (config 0x84).
 * A core in reset answers with an (imprecise) bus error: never touch the
 * 802.11 core before bnw_core_reset().
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/systm.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcidevs.h>

#define	BNW_PCI_BAR0_WIN	0x80
#define	BNW_PCI_BAR0_WIN2	0x84
#define	BNW_WIN1		0x0000
#define	BNW_WIN2		0x1000
#define	BNW_CC			BNW_WIN1	/* while window 1 is on it */

#define	BNW_ADDR_CC		0x18000000
#define	BNW_ADDR_D11		0x18001000
#define	BNW_ADDR_D11_WRAP	0x18101000

/* ChipCommon */
#define	CC_CHIPID		0x000
#define	CC_CLKCTLST		0x1e0
#define	 CC_CLKCTLST_ALPAVAIL	0x00010000
#define	 CC_CLKCTLST_HTAVAIL	0x00020000
#define	CC_PMUCTL		0x600
#define	CC_PMUCAP		0x604
#define	CC_PMUST		0x608
#define	CC_PMU_RES_STATE	0x60c
#define	CC_PMU_MINRES		0x618
#define	CC_PMU_MAXRES		0x61c

/* AI wrapper */
#define	AI_IOCTL		0x408
#define	 AI_IOCTL_CLK		0x0001
#define	 AI_IOCTL_FGC		0x0002
#define	 AI_IOCTL_PHY_CLKEN	0x0004
#define	 AI_IOCTL_PHY_RESET	0x0008
#define	 AI_IOCTL_GMODE		0x2000
#define	AI_IOST			0x500
#define	AI_RESETCTL		0x800
#define	 AI_RESETCTL_RESET	0x0001

/* 802.11 core */
#define	D11_MACCTL		0x120
#define	D11_CLKCTLST		0x1e0
#define	D11_RADIO_CTL		0x3d8
#define	D11_RADIO_DATA		0x3da
#define	D11_PHY_VER		0x3e0

struct bnw_softc {
	device_t		sc_dev;
	pci_chipset_tag_t	sc_pc;
	pcitag_t		sc_tag;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	bus_size_t		sc_size;
	int			sc_x16;		/* address fix for 16-bit */
	bool			sc_swap16;
};

static int	bnw_match(device_t, cfdata_t, void *);
static void	bnw_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(bnw, sizeof(struct bnw_softc),
    bnw_match, bnw_attach, NULL, NULL);

static inline uint32_t
bnw_rd4(struct bnw_softc *sc, bus_size_t o)
{
	return bus_space_read_4(sc->sc_bst, sc->sc_bsh, o);
}

static inline void
bnw_wr4(struct bnw_softc *sc, bus_size_t o, uint32_t v)
{
	bus_space_write_4(sc->sc_bst, sc->sc_bsh, o, v);
}

static inline uint16_t
bnw_rd2(struct bnw_softc *sc, bus_size_t o)
{
	uint16_t v = bus_space_read_2(sc->sc_bst, sc->sc_bsh, o ^ sc->sc_x16);

	return sc->sc_swap16 ? bswap16(v) : v;
}

static inline void
bnw_wr2(struct bnw_softc *sc, bus_size_t o, uint16_t v)
{
	bus_space_write_2(sc->sc_bst, sc->sc_bsh, o ^ sc->sc_x16,
	    sc->sc_swap16 ? bswap16(v) : v);
}

/*
 * The host bridge returns 32-bit values as they are; find out where the
 * 16-bit halves of a register are, using the chip id (low half of
 * ChipCommon register 0).
 */
static bool
bnw_probe_16bit(struct bnw_softc *sc)
{
	const uint16_t want = bnw_rd4(sc, BNW_CC + CC_CHIPID) & 0xffff;

	for (int x = 0; x <= 2; x += 2) {
		for (int s = 0; s <= 1; s++) {
			sc->sc_x16 = x;
			sc->sc_swap16 = s;
			if (bnw_rd2(sc, BNW_CC + CC_CHIPID) == want) {
				aprint_normal_dev(sc->sc_dev, "16-bit access:"
				    " address ^ %d%s\n", x, s ? ", swapped" : "");
				return true;
			}
		}
	}
	return false;
}

/* As Linux bcma_core_enable() + b43_bcma_phy_reset(). */
static void
bnw_core_reset(struct bnw_softc *sc)
{
	const bus_size_t w = BNW_WIN2;
	uint32_t flags = AI_IOCTL_PHY_CLKEN | AI_IOCTL_PHY_RESET |
	    AI_IOCTL_GMODE;

	/* into reset */
	if ((bnw_rd4(sc, w + AI_RESETCTL) & AI_RESETCTL_RESET) == 0) {
		bnw_wr4(sc, w + AI_IOCTL, flags);
		(void)bnw_rd4(sc, w + AI_IOCTL);
		delay(10);
		bnw_wr4(sc, w + AI_RESETCTL, AI_RESETCTL_RESET);
		delay(1000);
	}
	/* and out, with the clock forced on meanwhile */
	bnw_wr4(sc, w + AI_IOCTL, AI_IOCTL_CLK | AI_IOCTL_FGC | flags);
	(void)bnw_rd4(sc, w + AI_IOCTL);
	bnw_wr4(sc, w + AI_RESETCTL, 0);
	(void)bnw_rd4(sc, w + AI_RESETCTL);
	delay(1000);
	bnw_wr4(sc, w + AI_IOCTL, AI_IOCTL_CLK | flags);
	(void)bnw_rd4(sc, w + AI_IOCTL);
	delay(2000);

	/* PHY reset: force clock, release PHY reset, unforce */
	flags = bnw_rd4(sc, w + AI_IOCTL);
	bnw_wr4(sc, w + AI_IOCTL, flags | AI_IOCTL_FGC);
	delay(1);
	flags &= ~AI_IOCTL_PHY_RESET;
	bnw_wr4(sc, w + AI_IOCTL, flags | AI_IOCTL_FGC);
	delay(1);
	bnw_wr4(sc, w + AI_IOCTL, flags);
	(void)bnw_rd4(sc, w + AI_IOCTL);
	delay(2000);
}

static int
bnw_match(device_t parent, cfdata_t cf, void *aux)
{
	struct pci_attach_args *pa = aux;

	if (PCI_VENDOR(pa->pa_id) != PCI_VENDOR_BROADCOM)
		return 0;
	switch (PCI_PRODUCT(pa->pa_id)) {
	case 0xa8db:		/* BCM43217 in BCM63xx routers */
	case 0x4358:		/* BCM43227 */
	case 0x4359:		/* BCM43228 */
		return 1;
	}
	return 0;
}

static void
bnw_attach(device_t parent, device_t self, void *aux)
{
	struct bnw_softc *sc = device_private(self);
	struct pci_attach_args *pa = aux;
	uint32_t chipid, clk, ioctl, iost, rst;
	uint16_t phyver, r[3];
	pcireg_t cmd;

	sc->sc_dev = self;
	sc->sc_pc = pa->pa_pc;
	sc->sc_tag = pa->pa_tag;

	if (pci_mapreg_map(pa, PCI_BAR(0),
	    pci_mapreg_type(pa->pa_pc, pa->pa_tag, PCI_BAR(0)), 0,
	    &sc->sc_bst, &sc->sc_bsh, NULL, &sc->sc_size) != 0) {
		aprint_error(": can't map registers\n");
		return;
	}
	cmd = pci_conf_read(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG);
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    cmd | PCI_COMMAND_MEM_ENABLE);

	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN, BNW_ADDR_CC);
	chipid = bnw_rd4(sc, BNW_CC + CC_CHIPID);
	aprint_normal(": BCM%u rev %u, pkg %u\n", chipid & 0xffff,
	    (chipid >> 16) & 0xf, (chipid >> 20) & 0xf);

	if (!bnw_probe_16bit(sc)) {
		aprint_error_dev(self, "can't find 16-bit register halves\n");
		return;
	}

	clk = bnw_rd4(sc, BNW_CC + CC_CLKCTLST);
	aprint_normal_dev(self, "cc clkctlst 0x%08x pmuctl 0x%08x cap 0x%08x "
	    "st 0x%08x res 0x%08x min 0x%08x max 0x%08x\n", clk,
	    bnw_rd4(sc, BNW_CC + CC_PMUCTL), bnw_rd4(sc, BNW_CC + CC_PMUCAP),
	    bnw_rd4(sc, BNW_CC + CC_PMUST),
	    bnw_rd4(sc, BNW_CC + CC_PMU_RES_STATE),
	    bnw_rd4(sc, BNW_CC + CC_PMU_MINRES),
	    bnw_rd4(sc, BNW_CC + CC_PMU_MAXRES));

	/* window 2 on the 802.11 core's wrapper: always readable */
	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN2,
	    BNW_ADDR_D11_WRAP);
	ioctl = bnw_rd4(sc, BNW_WIN2 + AI_IOCTL);
	iost = bnw_rd4(sc, BNW_WIN2 + AI_IOST);
	rst = bnw_rd4(sc, BNW_WIN2 + AI_RESETCTL);
	aprint_normal_dev(self, "d11 wrapper before: ioctl 0x%08x iost 0x%08x "
	    "resetctl 0x%08x\n", ioctl, iost, rst);

	if ((clk & CC_CLKCTLST_ALPAVAIL) == 0) {
		aprint_error_dev(self, "no backplane clock (ALP), "
		    "802.11 core left in reset\n");
		return;
	}

	bnw_core_reset(sc);
	ioctl = bnw_rd4(sc, BNW_WIN2 + AI_IOCTL);
	iost = bnw_rd4(sc, BNW_WIN2 + AI_IOST);
	rst = bnw_rd4(sc, BNW_WIN2 + AI_RESETCTL);
	aprint_normal_dev(self, "d11 wrapper after:  ioctl 0x%08x iost 0x%08x "
	    "resetctl 0x%08x\n", ioctl, iost, rst);
	if (rst & AI_RESETCTL_RESET) {
		aprint_error_dev(self, "802.11 core stays in reset\n");
		return;
	}

	/* window 1 on the 802.11 core itself */
	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN, BNW_ADDR_D11);
	aprint_normal_dev(self, "reading the 802.11 core...\n");
	aprint_normal_dev(self, "d11 macctl 0x%08x clkctlst 0x%08x\n",
	    bnw_rd4(sc, BNW_WIN1 + D11_MACCTL),
	    bnw_rd4(sc, BNW_WIN1 + D11_CLKCTLST));

	phyver = bnw_rd2(sc, BNW_WIN1 + D11_PHY_VER);
	for (int i = 0; i < 3; i++) {
		bnw_wr2(sc, BNW_WIN1 + D11_RADIO_CTL, i);
		r[i] = bnw_rd2(sc, BNW_WIN1 + D11_RADIO_DATA);
	}
	aprint_normal_dev(self, "PHY analog %u type %u rev %u (0x%04x); "
	    "radio 0x%04x rev %u (%04x %04x %04x)\n",
	    (phyver >> 12) & 0xf, (phyver >> 8) & 0xf, phyver & 0xff, phyver,
	    (r[2] << 8) | r[1], r[0] & 0xf, r[0], r[1], r[2]);
}
