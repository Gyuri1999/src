/*	$NetBSD$	*/

/*
 * BCM63381 PCIe root complex.
 *
 * The board has one PCIe lane with the Broadcom BCM43227 Wi-Fi chip behind
 * it.  The stock Linux (which loads this kernel with spkboot.ko) has
 * already brought up the link and assigned the device's BAR, so this
 * driver only provides configuration space access, the memory window and
 * the interrupt; it does not reset or train the link.
 *
 * Configuration space (from the stock kernel's bcm63xx_pciebios_read):
 *	bus 1 (the root port itself, device 0 only): base + reg
 *	bus 2.. (behind the root port): write bus<<20 | dev<<15 | fn<<12 to
 *	    base + 0x9000, then access base + 0x8000 + reg.
 *	A read of 0xdeaddead means no device answered.
 * Link state: bit 13 of base + 0x1048.
 *
 * Bus numbers follow the stock kernel (root port on bus 1, Wi-Fi on bus 2),
 * because the root port's bus number registers were set up that way.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/intr.h>
#include <sys/mutex.h>
#include <sys/systm.h>

#include <mips/cpuregs.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcidevs.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

#define	PCIE_RC_BUS		1
#define	PCIE_EXT_CFG_DATA	0x8000
#define	PCIE_EXT_CFG_INDEX	0x9000
#define	PCIE_DL_STATUS		0x1048
#define	 PCIE_DL_LINK_UP	0x2000
#define	PCIE_INTR_MASK_CLR	0x940c	/* write 1 to unmask; mask at 0x9404 */
#define	 PCIE_INTR_INTX		0x0000001e	/* INTA to INTD */
#define	PCIE_REG_SIZE		0xa000
#define	MISC_PCIE_CTRL		0x0200	/* SoC miscPCIECtrl */
#define	 MISC_PCIE_CORE_RESET_N	0x00000001

#define	PCIE_NOANSWER		0xdeaddeadU

struct bcmpcie_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	kmutex_t		sc_lock;
	int			sc_irq;
	bool			sc_was_reset;	/* we released the core reset */
	struct mips_pci_chipset	sc_pc;
};

static int	bcmpcie_match(device_t, cfdata_t, void *);
static void	bcmpcie_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(bcmpcie, sizeof(struct bcmpcie_softc),
    bcmpcie_match, bcmpcie_attach, NULL, NULL);

static inline uint32_t
rd(struct bcmpcie_softc *sc, bus_size_t o)
{
	return bus_space_read_4(sc->sc_bst, sc->sc_bsh, o);
}

static inline void
wr(struct bcmpcie_softc *sc, bus_size_t o, uint32_t v)
{
	bus_space_write_4(sc->sc_bst, sc->sc_bsh, o, v);
}

static bool
bcmpcie_link_up(struct bcmpcie_softc *sc)
{
	return (rd(sc, PCIE_DL_STATUS) & PCIE_DL_LINK_UP) != 0;
}

static void
bcmpcie_attach_hook(device_t parent, device_t self,
    struct pcibus_attach_args *pba)
{
}

static int
bcmpcie_bus_maxdevs(void *v, int bus)
{
	/* a PCIe link has one device; the root port bus has only itself */
	return 1;
}

static pcitag_t
bcmpcie_make_tag(void *v, int bus, int dev, int fn)
{
	return (bus << 16) | (dev << 11) | (fn << 8);
}

static void
bcmpcie_decompose_tag(void *v, pcitag_t tag, int *bp, int *dp, int *fp)
{
	if (bp != NULL)
		*bp = (tag >> 16) & 0xff;
	if (dp != NULL)
		*dp = (tag >> 11) & 0x1f;
	if (fp != NULL)
		*fp = (tag >> 8) & 0x7;
}

/* offset of the config register, or -1 if there is nothing to access */
static int
bcmpcie_cfg_off(struct bcmpcie_softc *sc, pcitag_t tag, int reg)
{
	int bus, dev, fn;

	if (reg < 0 || reg >= PCI_EXTCONF_SIZE || (reg & 3) != 0)
		return -1;
	bcmpcie_decompose_tag(sc, tag, &bus, &dev, &fn);
	if (dev != 0 || bus < PCIE_RC_BUS)
		return -1;
	if (bus == PCIE_RC_BUS)
		return reg;
	if (!bcmpcie_link_up(sc))
		return -1;
	wr(sc, PCIE_EXT_CFG_INDEX, (bus << 20) | (dev << 15) | (fn << 12));
	return PCIE_EXT_CFG_DATA + reg;
}

static pcireg_t
bcmpcie_conf_read(void *v, pcitag_t tag, int reg)
{
	struct bcmpcie_softc *sc = v;
	pcireg_t val = 0xffffffff;
	int off;

	mutex_spin_enter(&sc->sc_lock);
	if ((off = bcmpcie_cfg_off(sc, tag, reg)) >= 0) {
		val = rd(sc, off);
		if (val == PCIE_NOANSWER)
			val = 0xffffffff;
	}
	mutex_spin_exit(&sc->sc_lock);
	return val;
}

static void
bcmpcie_conf_write(void *v, pcitag_t tag, int reg, pcireg_t val)
{
	struct bcmpcie_softc *sc = v;
	int off;

	mutex_spin_enter(&sc->sc_lock);
	if ((off = bcmpcie_cfg_off(sc, tag, reg)) >= 0)
		wr(sc, off, val);
	mutex_spin_exit(&sc->sc_lock);
}

static int
bcmpcie_intr_map(const struct pci_attach_args *pa, pci_intr_handle_t *ihp)
{
	struct bcmpcie_softc *sc = pa->pa_pc->pc_intr_v;

	/* everything behind the root port shares the one PCIe interrupt */
	*ihp = sc->sc_irq;
	return 0;
}

static const char *
bcmpcie_intr_string(void *v, pci_intr_handle_t ih, char *buf, size_t len)
{
	snprintf(buf, len, "irq %lu", ih + 8);
	return buf;
}

static const struct evcnt *
bcmpcie_intr_evcnt(void *v, pci_intr_handle_t ih)
{
	return NULL;
}

static void *
bcmpcie_intr_establish(void *v, pci_intr_handle_t ih, int ipl,
    int (*func)(void *), void *arg)
{
	return evbmips_intr_establish((int)ih, func, arg);
}

static void
bcmpcie_intr_disestablish(void *v, void *cookie)
{
	evbmips_intr_disestablish(cookie);
}

static void
bcmpcie_conf_interrupt(void *v, int bus, int dev, int pin, int swiz,
    int *iline)
{
}

/*
 * After a core reset the root port is blank.  Give it what the stock
 * Linux gives it (values read back from a Linux-started board): bridge
 * class, bus numbers 1/2/2, the 0xa0000000 memory window towards the
 * device and RC BAR1 over the RAM for the device's DMA.
 */
static void
bcmpcie_bridge_init(struct bcmpcie_softc *sc)
{

	aprint_normal("bcmpcie: reset state: 4008 %08x 4068 %08x 406c %08x "
	    "0408 %08x 040c %08x 9404 %08x 0188 %08x 40ac %08x\n",
	    rd(sc, 0x4008), rd(sc, 0x4068), rd(sc, 0x406c), rd(sc, 0x0408),
	    rd(sc, 0x040c), rd(sc, 0x9404), rd(sc, 0x0188), rd(sc, 0x40ac));
	wr(sc, PCIE_INTR_MASK_CLR, PCIE_INTR_INTX);
	wr(sc, 0x043c, (rd(sc, 0x043c) & ~0x00ffffffU) | 0x060400);
	wr(sc, 0x400c, 0xa0000000);		/* CPU to PCIe window 0 */
	wr(sc, 0x4070, 0xbff0a000);		/* its base and limit */
	/*
	 * DMA from the device: burst align, write combining and 64 byte
	 * read completions, BAR1 with byte swap, 256 MB of RAM at 0.
	 * Without the access enable in 0x40ac the device can't reach RAM.
	 */
	wr(sc, 0x4008, 0x00080c80);
	wr(sc, 0x0188, (rd(sc, 0x0188) & ~3U) | 2);
	wr(sc, 0x402c, 0x0000000d);
	wr(sc, 0x40ac, 0x00000001);
	wr(sc, 0x0018, 0x00020201);		/* buses 1, 2, 2 */
	wr(sc, 0x0020, 0xa000a000);		/* memory base and limit */
	wr(sc, 0x0024, 0x0001fff1);		/* no prefetchable window */
	wr(sc, 0x0004, rd(sc, 0x0004) | PCI_COMMAND_MEM_ENABLE |
	    PCI_COMMAND_MASTER_ENABLE);
}

/*
 * The device on bus 2 is the Wi-Fi chip: print its ID and BAR0 and stop
 * its DMA.
 */
static void
bcmpcie_probe_wifi(struct bcmpcie_softc *sc)
{
	pcitag_t tag = bcmpcie_make_tag(sc, PCIE_RC_BUS + 1, 0, 0);
	pcireg_t id, bar, win, cmd;

	id = bcmpcie_conf_read(sc, tag, PCI_ID_REG);
	bar = bcmpcie_conf_read(sc, tag, PCI_BAR(0));
	win = bcmpcie_conf_read(sc, tag, 0x80);
	aprint_normal_dev(sc->sc_dev, "bus %d: id 0x%08x bar0 0x%08x "
	    "bar0win 0x%08x\n", PCIE_RC_BUS + 1, id, bar, win);
	if (id != 0xffffffff && sc->sc_was_reset &&
	    PCI_MAPREG_MEM_ADDR(bar) == 0) {
		/* nobody gave the chip an address: use the one Linux uses */
		bcmpcie_conf_write(sc, tag, PCI_BAR(0), 0xa0000004);
		bcmpcie_conf_write(sc, tag, PCI_BAR(1), 0);
		bcmpcie_conf_write(sc, tag, PCI_COMMAND_STATUS_REG,
		    bcmpcie_conf_read(sc, tag, PCI_COMMAND_STATUS_REG) |
		    PCI_COMMAND_MEM_ENABLE);
		bar = bcmpcie_conf_read(sc, tag, PCI_BAR(0));
		aprint_normal_dev(sc->sc_dev, "bar0 set to 0x%08x\n", bar);
	}
	if (id == 0xffffffff || PCI_MAPREG_MEM_ADDR(bar) == 0)
		return;
	/*
	 * The stock wl driver may have left the chip receiving into Linux
	 * buffers; stop its DMA until a NetBSD driver takes it over.
	 */
	cmd = bcmpcie_conf_read(sc, tag, PCI_COMMAND_STATUS_REG);
	bcmpcie_conf_write(sc, tag, PCI_COMMAND_STATUS_REG,
	    (cmd & 0xffff & ~PCI_COMMAND_MASTER_ENABLE) |
	    PCI_COMMAND_MEM_ENABLE);
	aprint_normal_dev(sc->sc_dev, "command 0x%04x, bus master off\n",
	    cmd & 0xffff);
}

static int
bcmpcie_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args *maa = aux;

	return strcmp(maa->ma_name, "bcmpcie") == 0;
}

static void
bcmpcie_attach(device_t parent, device_t self, void *aux)
{
	struct bcmpcie_softc *sc = device_private(self);
	struct mainbus_attach_args *maa = aux;
	struct mips_pci_chipset *pc = &sc->sc_pc;
	struct pcibus_attach_args pba;
	pcireg_t id;

	sc->sc_dev = self;
	sc->sc_bst = maa->ma_iot;
	sc->sc_irq = maa->ma_irq;
	mutex_init(&sc->sc_lock, MUTEX_DEFAULT, IPL_HIGH);

	if (bus_space_map(sc->sc_bst, maa->ma_addr, PCIE_REG_SIZE, 0,
	    &sc->sc_bsh) != 0) {
		aprint_error(": can't map registers\n");
		return;
	}

	pc->pc_conf_v = sc;
	pc->pc_attach_hook = bcmpcie_attach_hook;
	pc->pc_bus_maxdevs = bcmpcie_bus_maxdevs;
	pc->pc_make_tag = bcmpcie_make_tag;
	pc->pc_decompose_tag = bcmpcie_decompose_tag;
	pc->pc_conf_read = bcmpcie_conf_read;
	pc->pc_conf_write = bcmpcie_conf_write;
	pc->pc_intr_v = sc;
	pc->pc_intr_map = bcmpcie_intr_map;
	pc->pc_intr_string = bcmpcie_intr_string;
	pc->pc_intr_evcnt = bcmpcie_intr_evcnt;
	pc->pc_intr_establish = bcmpcie_intr_establish;
	pc->pc_intr_disestablish = bcmpcie_intr_disestablish;
	pc->pc_conf_interrupt = bcmpcie_conf_interrupt;

	/*
	 * CFE leaves the PCIe core in reset (Linux releases it).  Release
	 * it and give the link time to train.
	 */
	if ((BCM63381_REG(MISC_PCIE_CTRL) & MISC_PCIE_CORE_RESET_N) == 0) {
		int i;

		BCM63381_REG(MISC_PCIE_CTRL) |= MISC_PCIE_CORE_RESET_N;
		for (i = 0; i < 500 && !bcmpcie_link_up(sc); i++)
			DELAY(1000);
		sc->sc_was_reset = true;
		DELAY(100000);
	}

	if (sc->sc_was_reset)
		bcmpcie_bridge_init(sc);

	id = bcmpcie_conf_read(sc, bcmpcie_make_tag(sc, PCIE_RC_BUS, 0, 0),
	    PCI_ID_REG);
	aprint_normal(": PCIe root port %04x:%04x, link %s\n",
	    PCI_VENDOR(id), PCI_PRODUCT(id),
	    bcmpcie_link_up(sc) ? "up" : "down");
	if (PCI_VENDOR(id) != PCI_VENDOR_BROADCOM) {
		aprint_error_dev(self, "root port does not answer\n");
		return;
	}

	bcmpcie_probe_wifi(sc);

	memset(&pba, 0, sizeof(pba));
	pba.pba_memt = &bcm63381_configuration.bc_pcimemt;
	pba.pba_iot = &bcm63381_configuration.bc_pcimemt;	/* no I/O space */
	pba.pba_dmat = maa->ma_dmat;
	pba.pba_dmat64 = maa->ma_dmat;
	pba.pba_pc = pc;
	pba.pba_flags = PCI_FLAGS_MEM_OKAY;
	pba.pba_bus = PCIE_RC_BUS;
	pba.pba_bridgetag = NULL;

	config_found(self, &pba, pcibusprint,
	    CFARGS(.iattr = "pcibus"));
}
