/*	$NetBSD$	*/

/*
 * PCIe root complex of the RTL8672 (one lane, one device: on the ZTE
 * ZXHN H108N the RTL8192E Wi-Fi chip).
 *
 * The link is brought up the way the stock Linux does it, then a pci(4)
 * bus is attached with the one device on it: bus 1, device 0, function 0,
 * as the hardware numbers it.  No other configuration address is ever
 * touched (a cycle to a missing device may hang the bus).
 *
 * Byte order.  The stock kernel reads the device's 32-bit configuration
 * and memory registers with plain loads and compares them with the
 * numeric values (lw of offset 0 == 0x818b10ec), and it uses plain byte
 * and halfword loads and stores at the registers' own offsets (lbu 0x522,
 * lhu 0x520) without swapping (its ACCESS_SWAP flag is clear on this
 * board).  So the bridge keeps the value of every access of every size:
 * the window can be used like little-endian memory on a little-endian
 * CPU, with no swapping and no address munging.  The ordinary RTL8672
 * bus space does exactly that.  DMA is ordinary little-endian memory as
 * seen by the device: descriptors must be stored with htole32().
 *
 * Interrupt: the stock kernel's Wi-Fi device table gives IRQ 14, which
 * is source 14 of the RTL8672 interrupt controller (IRR1 routes it).
 *
 * The sequence follows the stock kernel (its PCIE_reset_procedure):
 *   - hold the card in reset (GPIO 11 low, output)
 *   - toggle the PCIe block's reset in the system control register
 *   - reset the PCIe PHY, load its parameters over the PHY MDIO port
 *     (the table depends on the chip revision and the clock source)
 *   - release the card, reset the PHY again
 *   - give the device its BARs (I/O at 0x18c00000, memory at
 *     0x19000000) and enable it, enable the root port
 *   - wait for the LTSSM to reach L0 (0x11)
 *
 * Register windows:
 *   0x18b00000  root complex configuration space
 *   0x18b01000  PHY MDIO: (reg << 8) | (val << 16) | 1 to write
 *   0x18b01008  PHY reset: write 1 then 0x81
 *   0x18b00728  link state, LTSSM in bits 4:0
 *   0x18b10000  configuration space of the device (bus 1, dev 0)
 *   0x18c00000  device I/O window, 0x19000000 device memory window
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include "pci.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/intr.h>

#include <mips/cpuregs.h>

#if NPCI > 0
#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#endif

#include <evbmips/rtl8672/autoconf.h>
#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>

#define	PCIE_RC_CFG		0x18b00000
#define	PCIE_PHY_MDIO		0x18b01000
#define	PCIE_PHY_RESET		0x18b01008
#define	PCIE_LINK		0x18b00728
#define	PCIE_EP_CFG		0x18b10000
#define	PCIE_EP_IO		0x18c00000
#define	PCIE_EP_MEM		0x19000000
#define	 LTSSM_L0		0x11
#define	PCIE_EP_CFG_SIZE	0x1000
#define	PCIE_EP_BUS		1
#define	PCIE_IRQ		14	/* interrupt controller source */

#define	SYS_CHIPID		0x18000224	/* revision in 31:16 */
#define	SYS_STRAP		0x18000308	/* bit 23: 40 MHz clock */
#define	SYS_CTRL		0x1800030c	/* bit 9: PCIe block out of reset */
#define	 SYS_CTRL_PCIE		 (1U << 9)

#define	GPIO_DIR		0x18003508	/* port A/B, 1 = output */
#define	GPIO_DATA		0x1800350c
#define	PCIE_RESET_GPIO		11

#define	R(pa)			RTL8672_REG(pa)

/* PHY parameters, from the stock kernel: { reg, value }, by variant. */
struct phyparm {
	uint8_t reg;
	uint16_t val;
};

static const struct phyparm phy_v0[] = {	/* 0x6239/0x412, 25 MHz */
	{0x01,0x0003},{0x02,0x2d18},{0x03,0x6d09},{0x04,0x5000},{0x00,0x1046},
	{0x06,0x0068},{0x05,0x0bcb},{0x07,0x30ff},{0x08,0x18d7},{0x09,0x530c},
	{0x0a,0x00e8},{0x0b,0x0511},{0x0c,0x0828},{0x0d,0x17a6},{0x0e,0x98c5},
	{0x0f,0x0f0f},{0x10,0x000c},{0x11,0x3c00},{0x12,0xfc00},{0x13,0x0c81},
	{0x14,0xde01},{0x19,0xfc20},{0x1a,0xfc00},{0x1b,0xfc00},{0x1c,0xfc00},
	{0x1d,0xa0eb},{0x1e,0xc280},{0x1f,0x05e0},{0xff,0}
};
static const struct phyparm phy_v3[] = {	/* 0x6239/0x412, 40 MHz */
	{0x01,0x0003},{0x02,0x2d18},{0x03,0x4d09},{0x04,0x5000},{0x00,0x1047},
	{0x06,0x9148},{0x05,0x23cb},{0x07,0x31ff},{0x08,0x18d7},{0x09,0x539c},
	{0x0a,0x00e8},{0x0b,0x0711},{0x0c,0x0828},{0x0d,0x17a6},{0x0e,0x98c5},
	{0x0f,0x0f0f},{0x10,0x000c},{0x11,0x3c00},{0x12,0xfc00},{0x13,0x0c81},
	{0x14,0xde01},{0x19,0xfce0},{0x1a,0x7c00},{0x1b,0xfc00},{0x1c,0xfc00},
	{0x1d,0xa0eb},{0x1e,0xc280},{0x1f,0x0600},{0xff,0}
};
static const struct phyparm phy_v2[] = {	/* 0x6239/0x412 variant 2 */
	{0x01,0x0003},{0x02,0x2d18},{0x03,0x4d09},{0x04,0x5c3f},{0x00,0x1046},
	{0x06,0x9048},{0x05,0x2213},{0x07,0x31ff},{0x08,0x18d7},{0x09,0x539c},
	{0x0a,0x00e8},{0x0b,0x0711},{0x0c,0x0828},{0x0d,0x17a6},{0x0e,0x98c5},
	{0x0f,0x0f0f},{0x10,0x000c},{0x11,0x3c00},{0x12,0xfc00},{0x13,0x0c81},
	{0x14,0xde01},{0x19,0xfce0},{0x1a,0x7c00},{0x1b,0xfc00},{0x1c,0xfc00},
	{0x1d,0xa0eb},{0x1e,0xc280},{0x1f,0x0600},{0xff,0}
};
static const struct phyparm phy_v6[] = {	/* 0x6333 */
	{0x01,0x0002},{0x02,0x4300},{0x03,0x0400},{0x04,0x4644},{0x00,0x0000},
	{0x06,0x30c0},{0x05,0x8101},{0x07,0x7440},{0x08,0x901c},{0x09,0x0c9c},
	{0x0a,0x4037},{0x0b,0x2bb0},{0xff,0}
};
static const struct phyparm phy_v8[] = {	/* 0x0562 */
	{0x01,0x06a3},{0x02,0x4300},{0x03,0x0400},{0x04,0xd546},{0x00,0x0000},
	{0x06,0xb880},{0x05,0x8101},{0x07,0x7c40},{0x08,0x901c},{0x09,0x0c9c},
	{0x0a,0x4037},{0x0b,0x03b0},{0x0c,0x0261},{0xff,0}
};
static const struct phyparm phy_v10[] = {	/* 0x????0561 */
	{0x00,0x404c},{0x01,0x16a3},{0x02,0x6340},{0x03,0x370d},{0x04,0x856a},
	{0x05,0x8109},{0x06,0x6081},{0x07,0x5400},{0x08,0x9000},{0x09,0x0ccc},
	{0x0a,0x4437},{0x0b,0x0230},{0x0c,0x0021},{0x0d,0x0000},{0x0e,0x0000},
	{0x1f,0x0000},{0xff,0}
};

struct rtlpcie_softc {
	device_t sc_dev;
	bool sc_link;			/* link reached L0 */
#if NPCI > 0
	struct mips_pci_chipset sc_pc;
#endif
};

static int	rtlpcie_match(device_t, cfdata_t, void *);
static void	rtlpcie_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(rtlpcie, sizeof(struct rtlpcie_softc),
    rtlpcie_match, rtlpcie_attach, NULL, NULL);

static int
rtlpcie_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args *ma = aux;

	return strcmp(ma->ma_name, cf->cf_name) == 0 ? 10 : 0;
}

static void
phy_write(int reg, int val)
{
	R(PCIE_PHY_MDIO) = ((uint32_t)val << 16) | ((reg & 0x1f) << 8) | 1;
	delay(1000);	/* the stock driver spins about this long */
}

static void
phy_reset(void)
{
	R(PCIE_PHY_RESET) = 1;
	R(PCIE_PHY_RESET) = 0x81;
}

/* Same choice as the stock kernel. */
static const struct phyparm *
phy_table(uint32_t chipid, uint32_t strap, const char **name)
{
	uint32_t rev = chipid >> 16;
	bool clk40 = (strap & (1U << 23)) != 0;

	*name = "none";
	if (rev == 0x6239 || rev == 0x412) {
		*name = clk40 ? "v3" : "v2";
		return clk40 ? phy_v3 : phy_v2;
	}
	if (rev == 0x6333) {
		*name = "v6";
		return clk40 ? NULL : phy_v6;	/* v7 is the same table */
	}
	if (rev == 0x562) {
		*name = "v8";
		return phy_v8;			/* v9 is the same table */
	}
	if ((chipid & 0xffff) == 0x561) {
		*name = "v10";
		return phy_v10;
	}
	(void)phy_v0;
	return NULL;
}

#if NPCI > 0
/*
 * pci(4) glue.  One bus, one device; tags are (bus << 16) | (dev << 11) |
 * (func << 8) as usual.
 */
static void
rtlpcie_attach_hook(device_t parent, device_t self,
    struct pcibus_attach_args *pba)
{
}

static int
rtlpcie_bus_maxdevs(void *v, int bus)
{

	return bus == PCIE_EP_BUS ? 1 : 0;
}

static pcitag_t
rtlpcie_make_tag(void *v, int bus, int dev, int func)
{

	return (bus << 16) | (dev << 11) | (func << 8);
}

static void
rtlpcie_decompose_tag(void *v, pcitag_t tag, int *bp, int *dp, int *fp)
{

	if (bp != NULL)
		*bp = (tag >> 16) & 0xff;
	if (dp != NULL)
		*dp = (tag >> 11) & 0x1f;
	if (fp != NULL)
		*fp = (tag >> 8) & 0x7;
}

/* Address of a configuration register of our one device, or 0. */
static paddr_t
rtlpcie_conf_addr(struct rtlpcie_softc *sc, pcitag_t tag, int reg)
{

	if (!sc->sc_link || tag != rtlpcie_make_tag(sc, PCIE_EP_BUS, 0, 0) ||
	    reg < 0 || reg >= PCIE_EP_CFG_SIZE || (reg & 3) != 0)
		return 0;
	return PCIE_EP_CFG + reg;
}

static pcireg_t
rtlpcie_conf_read(void *v, pcitag_t tag, int reg)
{
	paddr_t pa = rtlpcie_conf_addr(v, tag, reg);

	return pa != 0 ? R(pa) : 0xffffffff;
}

static void
rtlpcie_conf_write(void *v, pcitag_t tag, int reg, pcireg_t val)
{
	paddr_t pa = rtlpcie_conf_addr(v, tag, reg);

	if (pa != 0)
		R(pa) = val;
}

static int
rtlpcie_intr_map(const struct pci_attach_args *pa, pci_intr_handle_t *ihp)
{

	*ihp = PCIE_IRQ;
	return 0;
}

static const char *
rtlpcie_intr_string(void *v, pci_intr_handle_t ih, char *buf, size_t len)
{

	snprintf(buf, len, "irq %lu", (u_long)ih);
	return buf;
}

static const struct evcnt *
rtlpcie_intr_evcnt(void *v, pci_intr_handle_t ih)
{

	return NULL;
}

/* Every device interrupt of this port runs at IPL_VM; ipl is ignored. */
static void *
rtlpcie_intr_establish(void *v, pci_intr_handle_t ih, int ipl,
    int (*func)(void *), void *arg)
{

	return evbmips_intr_establish((int)ih, func, arg);
}

static void
rtlpcie_intr_disestablish(void *v, void *cookie)
{

	evbmips_intr_disestablish(cookie);
}

static void
rtlpcie_conf_interrupt(void *v, int bus, int dev, int pin, int swiz,
    int *iline)
{
}

static void
rtlpcie_attach_pci(struct rtlpcie_softc *sc, struct mainbus_attach_args *ma)
{
	struct mips_pci_chipset *pc = &sc->sc_pc;
	struct pcibus_attach_args pba;

	pc->pc_conf_v = sc;
	pc->pc_attach_hook = rtlpcie_attach_hook;
	pc->pc_bus_maxdevs = rtlpcie_bus_maxdevs;
	pc->pc_make_tag = rtlpcie_make_tag;
	pc->pc_decompose_tag = rtlpcie_decompose_tag;
	pc->pc_conf_read = rtlpcie_conf_read;
	pc->pc_conf_write = rtlpcie_conf_write;
	pc->pc_intr_v = sc;
	pc->pc_intr_map = rtlpcie_intr_map;
	pc->pc_intr_string = rtlpcie_intr_string;
	pc->pc_intr_evcnt = rtlpcie_intr_evcnt;
	pc->pc_intr_setattr = NULL;
	pc->pc_intr_establish = rtlpcie_intr_establish;
	pc->pc_intr_disestablish = rtlpcie_intr_disestablish;
	pc->pc_conf_interrupt = rtlpcie_conf_interrupt;

	memset(&pba, 0, sizeof(pba));
	/*
	 * Bus addresses are CPU physical addresses: the memory BAR holds
	 * 0x19000000 and the chip's DMA sees RAM at its physical address.
	 * The I/O BAR is left unused.
	 */
	pba.pba_iot = ma->ma_iot;
	pba.pba_memt = ma->ma_iot;
	pba.pba_dmat = ma->ma_dmat;
	pba.pba_dmat64 = NULL;
	pba.pba_pc = pc;
	pba.pba_flags = PCI_FLAGS_MEM_OKAY;
	pba.pba_bus = PCIE_EP_BUS;
	pba.pba_bridgetag = NULL;

	config_found(sc->sc_dev, &pba, pcibusprint,
	    CFARGS(.iattr = "pcibus"));
}
#endif /* NPCI > 0 */

static void
rtlpcie_attach(device_t parent, device_t self, void *aux)
{
	struct rtlpcie_softc *sc = device_private(self);
	const struct phyparm *p;
	const char *tname;
	uint32_t chipid, strap, id, link;
	int i;

	sc->sc_dev = self;
	chipid = R(SYS_CHIPID);
	strap = R(SYS_STRAP);
	aprint_naive("\n");
	aprint_normal(": PCIe root complex, chip %08x strap %08x\n",
	    chipid, strap);

	/* card in reset: data low, then output */
	R(GPIO_DATA) &= ~(1U << PCIE_RESET_GPIO);
	R(GPIO_DIR) |= 1U << PCIE_RESET_GPIO;
	delay(10000);

	/* reset the PCIe block, then the PHY */
	R(SYS_CTRL) &= ~SYS_CTRL_PCIE;
	R(SYS_CTRL) |= SYS_CTRL_PCIE;
	phy_reset();
	delay(100000);

	p = phy_table(chipid, strap, &tname);
	if (p != NULL)
		for (; p->reg != 0xff; p++)
			phy_write(p->reg, p->val);
	aprint_normal_dev(self, "PHY parameters %s\n", tname);

	/* release the card */
	R(GPIO_DATA) |= 1U << PCIE_RESET_GPIO;
	phy_reset();
	delay(100000);

	/* BARs and enables, as the stock kernel sets them */
	R(PCIE_EP_CFG + 0x10) = PCIE_EP_IO | 1;		/* BAR0: I/O */
	R(PCIE_EP_CFG + 0x18) = PCIE_EP_MEM | 4;	/* BAR2: 64-bit mem */
	R(PCIE_EP_CFG + 0x1c) = 0;			/* ... upper half */
	/*
	 * Device: memory and I/O decoding only; its driver turns bus
	 * mastering on once the chip's DMA rings are set up.
	 * Root port: bus mastering too, as the stock kernel does.  This
	 * DesignWare core returns 0 for every read of the device windows
	 * while the root port's bus master bit is off (writes still go
	 * through), seen on the H108N with the RTL8192EE.
	 */
	R(PCIE_EP_CFG + 0x04) = 0x00180003;		/* command */
	R(PCIE_RC_CFG + 0x04) = 0x00100007;

	for (i = 0; i < 100; i++) {
		link = R(PCIE_LINK);
		if ((link & 0x1f) == LTSSM_L0)
			break;
		delay(10000);
	}
	if ((link & 0x1f) != LTSSM_L0) {
		aprint_error_dev(self, "no link (LTSSM %02x)\n", link & 0x1f);
		return;
	}
	id = R(PCIE_EP_CFG);
	aprint_normal_dev(self, "link up after %d ms, device %08x "
	    "(class %08x)\n", i * 10, id, R(PCIE_EP_CFG + 0x08));
	aprint_normal_dev(self, "BAR0 %08x BAR2 %08x command %08x\n",
	    R(PCIE_EP_CFG + 0x10), R(PCIE_EP_CFG + 0x18),
	    R(PCIE_EP_CFG + 0x04));
	sc->sc_link = true;

#if NPCI > 0
	rtlpcie_attach_pci(sc, aux);
#endif
}
