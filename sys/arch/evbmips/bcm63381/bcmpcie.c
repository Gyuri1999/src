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
#define	PCIE_REG_SIZE		0xa000

#define	PCIE_NOANSWER		0xdeaddeadU

struct bcmpcie_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	kmutex_t		sc_lock;
	int			sc_irq;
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
 * First look at the device on bus 2 (the Wi-Fi chip): its ID, BAR0, the
 * BAR0 backplane window (config 0x80) and the first word through BAR0,
 * raw and as little-endian, to learn the byte order of the window.
 */
static void
bcmpcie_probe_wifi(struct bcmpcie_softc *sc)
{
	pcitag_t tag = bcmpcie_make_tag(sc, PCIE_RC_BUS + 1, 0, 0);
	pcireg_t id, bar, win, cmd;
	bus_space_tag_t mt = &bcm63381_configuration.bc_pcimemt;
	bus_space_handle_t mh;

	id = bcmpcie_conf_read(sc, tag, PCI_ID_REG);
	bar = bcmpcie_conf_read(sc, tag, PCI_BAR(0));
	win = bcmpcie_conf_read(sc, tag, 0x80);
	aprint_normal_dev(sc->sc_dev, "bus %d: id 0x%08x bar0 0x%08x "
	    "bar0win 0x%08x\n", PCIE_RC_BUS + 1, id, bar, win);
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
	if (bus_space_map(mt, PCI_MAPREG_MEM_ADDR(bar), 0x2000, 0, &mh) != 0) {
		aprint_error_dev(sc->sc_dev, "can't map bar0\n");
		return;
	}
	/*
	 * Only ChipCommon (0x18000000) and the enumeration ROM are read here:
	 * the other backplane cores answer a read with a bus error while
	 * they are in reset, and that bus error arrives late (imprecise).
	 */
	bcmpcie_conf_write(sc, tag, 0x80, 0x18000000);
	uint32_t chipid = bus_space_read_4(mt, mh, 0x00);
	uint32_t caps = bus_space_read_4(mt, mh, 0x04);
	uint32_t chipst = bus_space_read_4(mt, mh, 0x2c);
	uint32_t erom = bus_space_read_4(mt, mh, 0xfc);
	aprint_normal_dev(sc->sc_dev, "chip %u (0x%04x) rev %u pkg %u, "
	    "%u cores, caps 0x%08x, chipstatus 0x%08x, erom 0x%08x\n",
	    chipid & 0xffff, chipid & 0xffff, (chipid >> 16) & 0xf,
	    (chipid >> 20) & 0xf, (chipid >> 24) & 0xf, caps, chipst, erom);
	if ((erom & 0xff000fff) == 0x18000000) {
		bcmpcie_conf_write(sc, tag, 0x80, erom);
		for (u_int i = 0; i < 128; i += 8) {
			uint32_t w[8];
			for (u_int j = 0; j < 8; j++)
				w[j] = bus_space_read_4(mt, mh, (i + j) * 4);
			aprint_normal_dev(sc->sc_dev, "erom %02x: %08x %08x "
			    "%08x %08x %08x %08x %08x %08x\n", i * 4,
			    w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
			bool end = false;
			for (u_int j = 0; j < 8; j++)
				if (w[j] == 0x0000000f)
					end = true;
			if (end)
				break;
		}
	}
	bcmpcie_conf_write(sc, tag, 0x80, win);
	bus_space_unmap(mt, mh, 0x2000);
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
