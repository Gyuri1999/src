/*	$NetBSD$	*/

/*
 * Ethernet for the Broadcom BCM63381: the integrated Robo switch (four
 * internal 10/100 PHYs, CPU on the IMP port) and its iuDMA engine.
 *
 * The CPU sits on the switch's IMP port.  The switch is split with
 * port-based VLANs into a LAN (bcmeth0: every port but the WAN port) and
 * a WAN (wan0: one port, hw.bcmeth0.wan_port, default 3; -1 = all LAN).
 * hw.bcmeth0.lan1_ports (a bit mask, default 0) moves LAN ports to a
 * second LAN, lan1, with its own addresses; with the "ifgw" hook that can
 * be sent to another Internet connection than the first LAN.
 * hw.bcmeth0.pass_ports (a bit mask, default 0) takes two or more LAN
 * ports away from the CPU: they only see each other, like a separate
 * switch, e.g. for a second router and the machines that use it.
 * TX descriptors name the destination ports; RX descriptors carry the
 * source port in the status bits 9:8, which picks the interface.  Frames
 * are copied to and from fixed DMA buffers (no mbuf mapping): simple, and
 * the IP header lands 4-byte aligned.
 *
 * The register sequences follow the vendor driver of the ZTE firmware
 * (bcm_enet.ko for Linux 3.4: robosw_init, bcmeapi_ethsw_init_hw, the RX/TX
 * channel set-up and ethsw_phy_rw_reg), read from its disassembly; the
 * register layout is from the BCM63381 GPL headers (63381_map_part.h).
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/device.h>
#include <sys/intr.h>
#include <sys/kernel.h>
#include <sys/mbuf.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/sysctl.h>

#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/bpf.h>

#include <mips/cache.h>
#include <mips/cpuregs.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

/* Switch registers: base + (page << 8) + register, native big-endian. */
#define	SW_BASE		0x10080000
#define	SW_ADDR(pg, r)	MIPS_PHYS_TO_KSEG1(SW_BASE + ((pg) << 8) + (r))
#define	SW8(pg, r)	(*(volatile uint8_t *)SW_ADDR(pg, r))
#define	SW16(pg, r)	(*(volatile uint16_t *)SW_ADDR(pg, r))
#define	SW32(pg, r)	(*(volatile uint32_t *)SW_ADDR(pg, r))

#define	SW_PORT_CTRL(p)		(p)		/* page 0: RX/TX disable */
#define	 PORT_CTRL_DISABLE	0x03
#define	SW_IMP_CTRL		0x08		/* page 0 */
#define	SW_MODE			0x0b		/* page 0 */
#define	SW_IMP_STATE		0x0e		/* page 0, IMP port state */
#define	 IMP_STATE_OVR		0x80
#define	SW_PORT_OVERRIDE(p)	(0x58 + (p))	/* page 0 */
#define	 OVR_ENABLE		0x40
#define	 OVR_1000		0x08
#define	 OVR_100		0x04
#define	 OVR_FDX		0x02
#define	 OVR_LINK		0x01
#define	SW_MDIO_CTRL		0xb0		/* page 0, 32-bit */
#define	 MDIO_WR		0x80000000
#define	 MDIO_RD		0x40000000
#define	 MDIO_PHY(a)		((uint32_t)(a) << 25)
#define	 MDIO_REG(r)		((uint32_t)(r) << 20)
#define	SW_MDIO_DATA		0xb4		/* page 0, 32-bit */

/* MISC block: EPHY power and reset. */
#define	MISC_ROBOSW_CTRL	0x5094
#define	MISC_EPHY_PHYAD		0x5098
#define	MISC_EPHY_PWR		0x509c
#define	MISC_EPHY_RESET		0x50a0
#define	MISC_EPHY_TESTCTRL	0x50a8
#define	 MISC_EPHY_DLLBYP	0x00000002

/* Switch iuDMA. */
#define	DMA_BASE	0x10088000
#define	DMAR(o)		(*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(DMA_BASE + (o)))
#define	DMA_CTRL		0x000
#define	 DMA_MASTER_EN		0x00000001
#define	DMA_CH_RESET		0x034
#define	DMA_CH_CFG(c)		(0x200 + (c) * 0x10)
#define	 CH_ENABLE		0x00000001
#define	DMA_CH_INTSTAT(c)	(0x204 + (c) * 0x10)
#define	DMA_CH_INTMASK(c)	(0x208 + (c) * 0x10)
#define	 CH_INT_BUFDONE		0x00000001
#define	 CH_INT_DONE		0x00000002
#define	 CH_INT_NODESC		0x00000004
#define	DMA_CH_MAXBURST(c)	(0x20c + (c) * 0x10)
#define	DMA_ST_BASE(c)		(0x400 + (c) * 0x10)
#define	DMA_ST_STATE(c)		(0x404 + (c) * 0x10)
#define	DMA_ST_LENSTAT(c)	(0x408 + (c) * 0x10)
#define	DMA_ST_BUFPTR(c)	(0x40c + (c) * 0x10)

#define	RX_CH		0
#define	TX_CH		1
#define	RX_IRQ		15	/* interrupt controller bit of RX DMA 0 */

/* Descriptor: word 0 = length << 16 | status, word 1 = buffer address. */
struct bcmeth_desc {
	volatile uint32_t	d_ctl;
	volatile uint32_t	d_addr;
};
#define	D_LEN(c)	(((c) >> 16) & 0x0fff)
#define	D_OWN		0x8000
#define	D_EOP		0x4000
#define	D_SOP		0x2000
#define	D_WRAP		0x1000
#define	D_PRIO_SHIFT	10
#define	D_BRCM_TAG	0x0200	/* TX: switch sends to the ports in bits 7:0 */
#define	D_APPEND_CRC	0x0100
#define	D_PORTMAP	0x00ff
#define	D_RXPORT(c)	(((c) >> 8) & 0x3)	/* RX: source port, bits 9:8 */

#define	NRXDESC		64
#define	NTXDESC		64
#define	BUFSZ		2048
#define	RXBUFLEN	1600		/* as the vendor driver */
#define	NPORTS		4

/* BMIPS read-ahead cache: flush after DMA into memory. */
#define	BMIPS_RAC_CR0	(*(volatile uint32_t *)0xff400000)
#define	 RAC_FLH		0x00000100

#define	IF_LAN		0
#define	IF_WAN		1
#define	IF_LAN1		2
#define	IF_MON		3	/* mon0: copies of the pass-through traffic */
#define	NIF		4
#define	SW_PVLAN(p)	(2 * (p))	/* page 0x31: ports p may send to */
#define	SW_PVLAN_PAGE	0x31
#define	IMP_PORT	8
/* management page: port mirroring */
#define	SW_MGMT_PAGE	0x02
#define	SW_MIR_CAPTURE	0x10	/* 16 bit: enable, capture port */
#define	 MIR_ENABLE	0x8000
#define	SW_MIR_INGRESS	0x12	/* 16 bit: mask of ports, frames received */
#define	SW_MIR_EGRESS	0x1c	/* 16 bit: mask of ports, frames sent */

struct bcmeth_softc;

struct bcmeth_if {
	struct ethercom		bi_ec;
	struct ifmedia		bi_media;
	struct bcmeth_softc	*bi_sc;
	int			bi_idx;
};

struct bcmeth_softc {
	device_t		sc_dev;
	struct bcmeth_if	sc_if[NIF];
	bus_dma_tag_t		sc_dmat;

	bus_dmamap_t		sc_dmap;	/* buffers */
	bus_dma_segment_t	sc_dseg, sc_bseg;
	struct bcmeth_desc	*sc_rxd, *sc_txd;	/* uncached */
	paddr_t			sc_rxd_pa, sc_txd_pa;
	uint8_t			*sc_buf;	/* cached */
	paddr_t			sc_buf_pa;

	u_int			sc_rxidx;
	u_int			sc_txprod, sc_txcons, sc_txcnt;
	uint8_t			sc_txif[NTXDESC];	/* sender of each */
	u_int			sc_running;		/* bit per NIF */

	int			sc_phybase;
	int			sc_wanport;		/* -1: none */
	u_int			sc_pass;		/* ports not ours */
	u_int			sc_lan1;		/* ports of lan1 */
	u_int			sc_mirror;		/* ports that are copied */
	int			sc_mirror_to;		/* to this port; -1: off */
	uint8_t			sc_link[NPORTS];
	uint64_t		sc_rxport[16];		/* frames per port */
	struct {
		uint32_t	ctl;
		uint8_t		b[14];		/* bytes 6..19: SA, type, ... */
	}			sc_rxhist[8];		/* last frames, debugging */
	u_int			sc_rxhidx;
	struct callout		sc_tick;
	struct sysctllog	*sc_sysctllog;
	void			*sc_ih;
	bool			sc_rac;
	bool			sc_dumped;
};

#define	IFP(sc, i)	(&(sc)->sc_if[i].bi_ec.ec_if)

#define	RXBUF(sc, i)	((sc)->sc_buf + (i) * BUFSZ)
#define	TXBUF(sc, i)	((sc)->sc_buf + (NRXDESC + (i)) * BUFSZ)
#define	RXBUF_PA(sc, i)	((sc)->sc_buf_pa + (i) * BUFSZ)
#define	TXBUF_PA(sc, i)	((sc)->sc_buf_pa + (NRXDESC + (i)) * BUFSZ)
#define	RXOFF(i)	((i) * BUFSZ)
#define	TXOFF(i)	((NRXDESC + (i)) * BUFSZ)

static int	bcmeth_match(device_t, cfdata_t, void *);
static void	bcmeth_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(bcmeth, sizeof(struct bcmeth_softc),
    bcmeth_match, bcmeth_attach, NULL, NULL);

static int	bcmeth_init(struct ifnet *);
static void	bcmeth_stop(struct ifnet *, int);
static void	bcmeth_start(struct ifnet *);
static int	bcmeth_ioctl(struct ifnet *, u_long, void *);
static int	bcmeth_intr(void *);
static void	bcmeth_tick(void *);
static int	bcmeth_ifflags_cb(struct ethercom *);
static int	bcmeth_mediachange(struct ifnet *);
static void	bcmeth_mediastatus(struct ifnet *, struct ifmediareq *);

static void
bcmeth_rac_flush(struct bcmeth_softc *sc)
{
	uint32_t v;

	if (!sc->sc_rac)
		return;
	v = BMIPS_RAC_CR0;
	BMIPS_RAC_CR0 = v | RAC_FLH;
	(void)BMIPS_RAC_CR0;
}

/* MDIO, as ethsw_phy_rw_reg(): clear, command, wait, data. */
static uint16_t
bcmeth_mdio_read(int phy, int reg)
{

	SW32(0, SW_MDIO_CTRL) = 0;
	SW32(0, SW_MDIO_CTRL) = MDIO_RD | MDIO_PHY(phy) | MDIO_REG(reg);
	DELAY(500);
	return SW32(0, SW_MDIO_DATA) & 0xffff;
}

static void
bcmeth_mdio_write(int phy, int reg, uint16_t val)
{

	SW32(0, SW_MDIO_CTRL) = 0;
	SW32(0, SW_MDIO_CTRL) = MDIO_WR | MDIO_PHY(phy) | MDIO_REG(reg) | val;
	DELAY(500);
}

/* robosw_init(): EPHY power-up and reset, ports off. */
static void
bcmeth_robosw_init(struct bcmeth_softc *sc)
{
	int p;

	/*
	 * EPHY DLL bypass.  Linux leaves it set; CFE does not, and without
	 * it the PHYs never get link and the switch passes no frames.
	 * Set it before the PHY reset below.
	 */
	BCM63381_REG(MISC_EPHY_TESTCTRL) |= MISC_EPHY_DLLBYP;
	DELAY(1000);
	BCM63381_REG(MISC_ROBOSW_CTRL) |= 0x9000;
	if (BCM63381_REG(0x208) & 1)
		BCM63381_REG(0x208) &= ~1U;

	BCM63381_REG(MISC_EPHY_RESET) |= 0x10;
	DELAY(10000);
	BCM63381_REG(MISC_EPHY_RESET) &= ~0x10U;
	DELAY(10000);
	BCM63381_REG(MISC_EPHY_RESET) |= 0x1f;
	DELAY(10000);
	BCM63381_REG(MISC_EPHY_RESET) = 0;
	DELAY(10000);
	BCM63381_REG(MISC_EPHY_PWR) = 0x00318c60;
	DELAY(10000);
	BCM63381_REG(MISC_EPHY_PWR) = 0;
	DELAY(10000);
	BCM63381_REG(MISC_EPHY_RESET) |= 0x10;
	DELAY(10000);
	BCM63381_REG(MISC_EPHY_RESET) = 0;
	DELAY(20000);

	sc->sc_phybase = BCM63381_REG(MISC_EPHY_PHYAD) & 0x1f;

	for (p = 0; p <= 4; p++)
		SW8(0, SW_PORT_CTRL(p)) = PORT_CTRL_DISABLE;
}

/* bcmeapi_ethsw_init_hw(), without the WAN/EEE/QoS-table parts. */
static void
bcmeth_switch_init(struct bcmeth_softc *sc)
{
	static const uint16_t fc[6] = { 29, 45, 61, 160, 208, 255 };
	int p, r, i;

	for (p = 0; p < 8; p++)
		SW8(0, SW_PORT_CTRL(p)) = p < NPORTS ? 0 : PORT_CTRL_DISABLE;
	SW8(0, SW_IMP_CTRL) = 0;

	SW8(0, 0x64) |= 0x80;
	SW8(0, 0x64) |= 0x01;
	SW8(0, SW_MODE) |= 0x03;		/* forwarding, managed */
	SW8(0, SW_IMP_CTRL) = 0xbc;		/* IMP: RX uc/mc/bc */
	SW8(2, 0x00) = 0x8a;			/* global mgmt: IMP on */
	/*
	 * iudma_ctrl.  Bit 0x1000 is needed: without it no frame passes
	 * between the switch and the DMA, in either direction.  The vendor
	 * Linux leaves it set, CFE does not.
	 */
	SW32(0, 0xa8) |= 0x1200;
	/*
	 * The IMP port has no PHY to report its link: force it up, 1000
	 * full duplex.  CFE leaves it at 0x0a, link down, and then no
	 * frame passes either.
	 */
	SW8(0, SW_IMP_STATE) = IMP_STATE_OVR | OVR_1000 | OVR_FDX | OVR_LINK;
	SW8(0x34, 0x07) = 0;
	SW8(0x30, 0x80) = 0x14;
	for (i = 0; i < 4; i++)
		SW8(0x30, 0x81 + i) = 1;	/* class to queue map */
	SW16(0x30, 0x02) = 0;

	SW16(0x0a, 0x0e) = 31;			/* flow control */
	for (r = 0x10; r < 0x18; r += 2)
		for (i = 0; i < 6; i++)
			SW16(0x0a, r + 8 * i) = fc[i];

	SW8(0, 0x21) = 0xc1;			/* port forward control */
	SW16(0, 0x32) = 0x100;
	SW16(0, 0x34) = 0x100;
	SW16(0, 0x36) = 0x100;
	SW32(0, 0xac) = 0x688;			/* rxfilt_ctrl */
	SW32(0, 0x28) = 0x00800100;
	SW16(0, 0x26) = 0x200;			/* WAN port map: none */
	SW16(0, 0x3c) = 0x100;			/* no learning on the IMP */
	SW16(0, 0xd0) = 63;			/* EEE wake times */
	SW16(0, 0xd2) = 35;
	SW8(0, 0x88) = 2;			/* fast aging */
	SW16(0x40, 0x08) = 0x800;

	/* restart autonegotiation on the four PHYs */
	for (p = 0; p < NPORTS; p++)
		bcmeth_mdio_write(sc->sc_phybase + p, 0, 0x1200);
}

static int
bcmeth_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args * const maa = aux;

	return strcmp(maa->ma_name, cf->cf_name) == 0;
}

/* Ports of LAN or WAN, as a bit mask. */
static u_int
bcmeth_portmask(struct bcmeth_softc *sc, int idx)
{
	u_int all = (1U << NPORTS) - 1;
	u_int wan = sc->sc_wanport >= 0 ? 1U << sc->sc_wanport : 0;

	if (idx == IF_WAN)
		return wan;
	if (idx == IF_LAN1)
		return sc->sc_lan1 & ~wan;
	return all & ~wan & ~sc->sc_pass & ~sc->sc_lan1;
}

/* The interface a port belongs to; -1 for a pass-through port. */
static int
bcmeth_portif(struct bcmeth_softc *sc, int p)
{
	if (p == sc->sc_wanport)
		return IF_WAN;
	if (sc->sc_lan1 & (1U << p))
		return IF_LAN1;
	if (sc->sc_pass & (1U << p))
		return -1;
	return IF_LAN;
}

/*
 * Mirroring.  The ports in sc_mirror are copied to the port sc_mirror_to:
 * a LAN port for a computer with Wireshark, or the CPU port.  At the CPU
 * the copies of pass-through ports come out of mon0, those of other
 * ports show up on their own interface (in promiscuous mode).
 *
 * Pass-through ports are copied on reception only: with both ports of
 * a pair in the mask that is every frame of the line, once.  Other ports
 * are copied in both directions.
 */
static void
bcmeth_mirror_setup(struct bcmeth_softc *sc)
{
	if (sc->sc_mirror_to < 0 || sc->sc_mirror == 0) {
		SW16(SW_MGMT_PAGE, SW_MIR_CAPTURE) = 0;
		SW16(SW_MGMT_PAGE, SW_MIR_INGRESS) = 0;
		SW16(SW_MGMT_PAGE, SW_MIR_EGRESS) = 0;
		return;
	}
	SW16(SW_MGMT_PAGE, SW_MIR_INGRESS) = sc->sc_mirror;
	SW16(SW_MGMT_PAGE, SW_MIR_EGRESS) = sc->sc_mirror & ~sc->sc_pass;
	SW16(SW_MGMT_PAGE, SW_MIR_CAPTURE) = MIR_ENABLE | sc->sc_mirror_to;
}

static int
bcmeth_sysctl_mirror(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmeth_softc * const sc = node.sysctl_data;
	int v = (int)sc->sc_mirror, error, s;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (v < 0 || v >= (1 << NPORTS))
		return EINVAL;
	s = splnet();
	sc->sc_mirror = (u_int)v;
	bcmeth_mirror_setup(sc);
	splx(s);
	return 0;
}

static int
bcmeth_sysctl_mirror_to(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmeth_softc * const sc = node.sysctl_data;
	int v = sc->sc_mirror_to, error, s;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (v != -1 && v != IMP_PORT && (v < 0 || v >= NPORTS))
		return EINVAL;
	s = splnet();
	sc->sc_mirror_to = v;
	bcmeth_mirror_setup(sc);
	splx(s);
	aprint_normal_dev(sc->sc_dev, "mirror of ports 0x%x to port %d\n",
	    sc->sc_mirror, v);
	return 0;
}

static const char *
bcmeth_portname(struct bcmeth_softc *sc, int p)
{
	static const char * const names[] = { "LAN", "wan0", "lan1", "mon0" };
	int i = bcmeth_portif(sc, p);

	return i < 0 ? "pass" : names[i];
}

/*
 * Port-based VLANs: the ports of one interface see each other and the
 * CPU; pass-through ports see only each other.
 */
static void
bcmeth_vlan_setup(struct bcmeth_softc *sc)
{
	u_int all = 0;
	int p, i;

	for (p = 0; p < NPORTS; p++) {
		if ((i = bcmeth_portif(sc, p)) < 0)
			SW16(SW_PVLAN_PAGE, SW_PVLAN(p)) = sc->sc_pass;
		else
			SW16(SW_PVLAN_PAGE, SW_PVLAN(p)) = (1U << IMP_PORT) |
			    bcmeth_portmask(sc, i);
	}
	for (i = 0; i < NIF; i++)
		all |= bcmeth_portmask(sc, i);
	SW16(SW_PVLAN_PAGE, SW_PVLAN(IMP_PORT)) = (1U << IMP_PORT) | all;
}

static int
bcmeth_sysctl_wanport(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmeth_softc * const sc = node.sysctl_data;
	int v = sc->sc_wanport, error, s;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (v < -1 || v >= NPORTS)
		return EINVAL;
	s = splnet();
	sc->sc_wanport = v;
	if (v >= 0 && (sc->sc_pass & (1U << v)))
		sc->sc_pass = 0;	/* the WAN port cannot be in the group */
	if (v >= 0)
		sc->sc_lan1 &= ~(1U << v);
	bcmeth_vlan_setup(sc);
	memset(sc->sc_link, 0, sizeof(sc->sc_link));	/* re-announce */
	splx(s);
	aprint_normal_dev(sc->sc_dev, "WAN port %d\n", v);
	return 0;
}

/* hw.bcmeth0.mdio_reg (phy << 8 | register) and mdio_val: PHY access. */
static int bcmeth_dbg_mdio;

static int
bcmeth_sysctl_mdio(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	const int phy = (bcmeth_dbg_mdio >> 8) & 0x1f;
	const int reg = bcmeth_dbg_mdio & 0x1f;
	int v, error, s;

	s = splnet();
	v = (newp == NULL) ? bcmeth_mdio_read(phy, reg) : 0;
	splx(s);
	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	s = splnet();
	bcmeth_mdio_write(phy, reg, (uint16_t)v);
	splx(s);
	return 0;
}

/* Switch pages that answer; others give a bus error. */
static const uint8_t bcmeth_pages[] = {
	0, 1, 2, 3, 4, 5, 0x0a, 0x30, 0x31, 0x32, 0x34, 0x40 };

static bool
bcmeth_page_ok(u_int page)
{
	u_int i;

	for (i = 0; i < __arraycount(bcmeth_pages); i++)
		if (bcmeth_pages[i] == page)
			return true;
	return false;
}

/* hw.bcmeth0.poke: write one byte, page << 16 | register << 8 | value. */
static int
bcmeth_sysctl_poke(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	int v = 0, error, s;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (v < 0 || !bcmeth_page_ok((u_int)v >> 16))
		return EINVAL;
	s = splnet();
	SW8((u_int)v >> 16, (v >> 8) & 0xff) = v & 0xff;
	splx(s);
	return 0;
}

/* hw.bcmeth0.page: print a page of registers, byte by byte. */
static int
bcmeth_sysctl_page(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	int v = 0, error, r, s;
	u_int i, page;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (!bcmeth_page_ok((u_int)v))
		return EINVAL;
	page = (u_int)v;
	for (r = 0; r < 0x100; r += 16) {
		uint8_t b[16];

		s = splnet();
		for (i = 0; i < 16; i++)
			b[i] = SW8(page, r + i);
		splx(s);
		printf("P %02x %02x", page, r);
		for (i = 0; i < 16; i++)
			printf(" %02x", b[i]);
		printf(" Z\n");
	}
	return 0;
}

/* Ports that are switched among themselves only, as a bit mask. */
static int
bcmeth_sysctl_pass(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmeth_softc * const sc = node.sysctl_data;
	int v = (int)sc->sc_pass, error, s;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	/* none, or at least two ports, and never the WAN port */
	if (v < 0 || v >= (1 << NPORTS) || (v != 0 && (v & (v - 1)) == 0) ||
	    (sc->sc_wanport >= 0 && (v & (1 << sc->sc_wanport))) ||
	    (v & sc->sc_lan1) != 0)
		return EINVAL;
	s = splnet();
	sc->sc_pass = (u_int)v;
	bcmeth_vlan_setup(sc);
	splx(s);
	aprint_normal_dev(sc->sc_dev, "pass-through ports 0x%x\n", v);
	return 0;
}

/* Ports of the second LAN, lan1, as a bit mask. */
static int
bcmeth_sysctl_lan1(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmeth_softc * const sc = node.sysctl_data;
	int v = (int)sc->sc_lan1, error, s;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (v < 0 || v >= (1 << NPORTS) || (v & sc->sc_pass) != 0 ||
	    (sc->sc_wanport >= 0 && (v & (1 << sc->sc_wanport))))
		return EINVAL;
	s = splnet();
	sc->sc_lan1 = (u_int)v;
	bcmeth_vlan_setup(sc);
	splx(s);
	aprint_normal_dev(sc->sc_dev, "lan1 ports 0x%x\n", v);
	return 0;
}

/* "100F - - 100F": speed and duplex of each port, "-" without link. */
static int
bcmeth_sysctl_ports(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmeth_softc * const sc = node.sysctl_data;
	char buf[8 * NPORTS], *b = buf;
	int p;

	for (p = 0; p < NPORTS; p++) {
		uint8_t lk = sc->sc_link[p];
		if (lk == 0)
			b += snprintf(b, buf + sizeof(buf) - b, "%s-", p ? " " : "");
		else
			b += snprintf(b, buf + sizeof(buf) - b, "%s%s%c",
			    p ? " " : "", (lk & OVR_100) ? "100" : "10",
			    (lk & OVR_FDX) ? 'F' : 'H');
	}
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

static void
bcmeth_attach_if(struct bcmeth_softc *sc, int idx, const char *name,
    const uint8_t *enaddr)
{
	struct bcmeth_if * const bi = &sc->sc_if[idx];
	struct ifnet * const ifp = &bi->bi_ec.ec_if;

	bi->bi_sc = sc;
	bi->bi_idx = idx;
	strlcpy(ifp->if_xname, name, IFNAMSIZ);
	ifp->if_softc = bi;
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_init = bcmeth_init;
	ifp->if_stop = bcmeth_stop;
	ifp->if_start = bcmeth_start;
	ifp->if_ioctl = bcmeth_ioctl;
	IFQ_SET_MAXLEN(&ifp->if_snd, NTXDESC);
	IFQ_SET_READY(&ifp->if_snd);

	bi->bi_ec.ec_ifmedia = &bi->bi_media;
	ifmedia_init(&bi->bi_media, 0, bcmeth_mediachange,
	    bcmeth_mediastatus);
	ifmedia_add(&bi->bi_media, IFM_ETHER | IFM_AUTO, 0, NULL);
	ifmedia_set(&bi->bi_media, IFM_ETHER | IFM_AUTO);

	if_attach(ifp);
	if_deferred_start_init(ifp, NULL);
	ether_ifattach(ifp, enaddr);
	ether_set_ifflags_cb(&bi->bi_ec, bcmeth_ifflags_cb);
}

static void
bcmeth_attach(device_t parent, device_t self, void *aux)
{
	struct bcmeth_softc * const sc = device_private(self);
	struct mainbus_attach_args * const maa = aux;
	/* locally administered; the vendor MACs live in the CFE NVRAM */
	static const uint8_t lanaddr[ETHER_ADDR_LEN] =
	    { 0x02, 0x63, 0x38, 0x10, 0x00, 0x01 };
	static const uint8_t wanaddr[ETHER_ADDR_LEN] =
	    { 0x02, 0x63, 0x38, 0x10, 0x00, 0x02 };
	static const uint8_t monaddr[ETHER_ADDR_LEN] =
	    { 0x02, 0x63, 0x38, 0x10, 0x00, 0x04 };
	static const uint8_t lan1addr[ETHER_ADDR_LEN] =
	    { 0x02, 0x63, 0x38, 0x10, 0x00, 0x03 };
	const size_t dsize = (NRXDESC + NTXDESC) * sizeof(struct bcmeth_desc);
	const size_t bsize = (NRXDESC + NTXDESC) * BUFSZ;
	const struct sysctlnode *node;
	void *kva;
	int rseg, error;

	sc->sc_dev = self;
	sc->sc_dmat = maa->ma_dmat;
	sc->sc_wanport = 3;

	aprint_naive("\n");
	aprint_normal(": BCM63381 switch, iuDMA\n");

	/* descriptors, uncached */
	if ((error = bus_dmamem_alloc(sc->sc_dmat, dsize, PAGE_SIZE, 0,
	    &sc->sc_dseg, 1, &rseg, BUS_DMA_NOWAIT)) != 0 ||
	    (error = bus_dmamem_map(sc->sc_dmat, &sc->sc_dseg, 1, dsize,
	    &kva, BUS_DMA_NOWAIT | BUS_DMA_COHERENT)) != 0) {
		aprint_error_dev(self, "descriptor memory: %d\n", error);
		return;
	}
	/* no dirty line of the cached alias may be written back over them */
	mips_dcache_wbinv_range(MIPS_PHYS_TO_KSEG0(sc->sc_dseg.ds_addr), dsize);
	memset(kva, 0, dsize);
	sc->sc_rxd = kva;
	sc->sc_txd = sc->sc_rxd + NRXDESC;
	sc->sc_rxd_pa = sc->sc_dseg.ds_addr;
	sc->sc_txd_pa = sc->sc_rxd_pa + NRXDESC * sizeof(struct bcmeth_desc);

	/* buffers, cached, synced with bus_dmamap_sync() */
	if ((error = bus_dmamem_alloc(sc->sc_dmat, bsize, PAGE_SIZE, 0,
	    &sc->sc_bseg, 1, &rseg, BUS_DMA_NOWAIT)) != 0 ||
	    (error = bus_dmamem_map(sc->sc_dmat, &sc->sc_bseg, 1, bsize,
	    &kva, BUS_DMA_NOWAIT)) != 0 ||
	    (error = bus_dmamap_create(sc->sc_dmat, bsize, 1, bsize, 0,
	    BUS_DMA_NOWAIT, &sc->sc_dmap)) != 0 ||
	    (error = bus_dmamap_load(sc->sc_dmat, sc->sc_dmap, kva, bsize,
	    NULL, BUS_DMA_NOWAIT)) != 0) {
		aprint_error_dev(self, "buffer memory: %d\n", error);
		return;
	}
	sc->sc_buf = kva;
	sc->sc_buf_pa = sc->sc_dmap->dm_segs[0].ds_addr;
	sc->sc_rac = true;

	bcmeth_robosw_init(sc);
	bcmeth_switch_init(sc);
	bcmeth_vlan_setup(sc);
	sc->sc_mirror_to = -1;
	bcmeth_mirror_setup(sc);
	aprint_normal_dev(self, "PHYs at MDIO %d..%d, LAN %s, WAN port %d\n",
	    sc->sc_phybase, sc->sc_phybase + NPORTS - 1,
	    device_xname(self), sc->sc_wanport);

	callout_init(&sc->sc_tick, 0);
	callout_setfunc(&sc->sc_tick, bcmeth_tick, sc);

	bcmeth_attach_if(sc, IF_LAN, device_xname(self), lanaddr);
	bcmeth_attach_if(sc, IF_WAN, "wan0", wanaddr);
	bcmeth_attach_if(sc, IF_LAN1, "lan1", lan1addr);
	bcmeth_attach_if(sc, IF_MON, "mon0", monaddr);

	if (sysctl_createv(&sc->sc_sysctllog, 0, NULL, &node, 0,
	    CTLTYPE_NODE, device_xname(self), NULL, NULL, 0, NULL, 0,
	    CTL_HW, CTL_CREATE, CTL_EOL) == 0)
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "wan_port",
		    SYSCTL_DESCR("switch port of wan0 (-1: none)"),
		    bcmeth_sysctl_wanport, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "lan1_ports",
		    SYSCTL_DESCR("mask of ports of the second LAN, lan1"),
		    bcmeth_sysctl_lan1, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "pass_ports",
		    SYSCTL_DESCR("mask of ports switched only among themselves"),
		    bcmeth_sysctl_pass, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "mirror_ports",
		    SYSCTL_DESCR("mask of ports whose traffic is copied"),
		    bcmeth_sysctl_mirror, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "page", NULL,
		    bcmeth_sysctl_page, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "poke", NULL,
		    bcmeth_sysctl_poke, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "mirror_to",
		    SYSCTL_DESCR("port that gets the copies (8: mon0, -1: off)"),
		    bcmeth_sysctl_mirror_to, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE, CTLTYPE_INT, "mdio_reg", NULL,
		    NULL, 0, &bcmeth_dbg_mdio, 0, CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READWRITE | CTLFLAG_HEX, CTLTYPE_INT, "mdio_val",
		    NULL, bcmeth_sysctl_mdio, 0, NULL, 0, CTL_CREATE, CTL_EOL),
		(void)sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
		    CTLFLAG_READONLY, CTLTYPE_STRING, "ports",
		    SYSCTL_DESCR("link of switch ports 0-3"),
		    bcmeth_sysctl_ports, 0, (void *)sc, 0,
		    CTL_CREATE, CTL_EOL);

	sc->sc_ih = evbmips_intr_establish(RX_IRQ, bcmeth_intr, sc);
	if (sc->sc_ih == NULL)
		aprint_error_dev(self, "cannot establish interrupt\n");

	/* poll the links from now on, even before the interface is up */
	callout_schedule(&sc->sc_tick, hz);
}

static void
bcmeth_dma_stop(void)
{

	DMAR(DMA_CH_CFG(RX_CH)) = 0;
	DMAR(DMA_CH_CFG(TX_CH)) = 0;
	DMAR(DMA_CH_INTMASK(RX_CH)) = 0;
	DMAR(DMA_CH_INTMASK(TX_CH)) = 0;
	DMAR(DMA_CH_RESET) = (1U << RX_CH) | (1U << TX_CH);
	DMAR(DMA_CH_RESET) = 0;
}

static void
bcmeth_dma_init(struct bcmeth_softc *sc)
{
	u_int i, c;

	bcmeth_dma_stop();
	for (c = RX_CH; c <= TX_CH; c++) {
		DMAR(DMA_ST_BASE(c)) = 0;
		DMAR(DMA_ST_STATE(c)) = 0;
		DMAR(DMA_ST_LENSTAT(c)) = 0;
		DMAR(DMA_ST_BUFPTR(c)) = 0;
		DMAR(DMA_CH_CFG(c)) = 0;
		DMAR(DMA_CH_MAXBURST(c)) = 8;
		DMAR(DMA_CH_INTMASK(c)) = 0;
		DMAR(DMA_CH_INTSTAT(c)) = 7;
	}

	bus_dmamap_sync(sc->sc_dmat, sc->sc_dmap, 0, NRXDESC * BUFSZ,
	    BUS_DMASYNC_PREREAD);
	for (i = 0; i < NRXDESC; i++) {
		sc->sc_rxd[i].d_addr = RXBUF_PA(sc, i);
		sc->sc_rxd[i].d_ctl = (RXBUFLEN << 16) | D_OWN |
		    (i == NRXDESC - 1 ? D_WRAP : 0);
	}
	for (i = 0; i < NTXDESC; i++) {
		sc->sc_txd[i].d_addr = 0;
		sc->sc_txd[i].d_ctl = i == NTXDESC - 1 ? D_WRAP : 0;
	}
	sc->sc_rxidx = 0;
	sc->sc_txprod = sc->sc_txcons = sc->sc_txcnt = 0;

	DMAR(DMA_ST_BASE(RX_CH)) = sc->sc_rxd_pa;
	DMAR(DMA_ST_BASE(TX_CH)) = sc->sc_txd_pa;
	DMAR(DMA_CTRL) |= DMA_MASTER_EN;
	DMAR(DMA_CH_INTMASK(RX_CH)) = CH_INT_BUFDONE | CH_INT_DONE;
	DMAR(DMA_CH_CFG(RX_CH)) = CH_ENABLE;
}

/* Both interfaces share the DMA; it runs while either is up. */
static int
bcmeth_init(struct ifnet *ifp)
{
	struct bcmeth_if * const bi = ifp->if_softc;
	struct bcmeth_softc * const sc = bi->bi_sc;
	int s;

	s = splnet();
	if (sc->sc_running == 0)
		bcmeth_dma_init(sc);
	sc->sc_running |= 1U << bi->bi_idx;
	ifp->if_flags |= IFF_RUNNING;
	splx(s);
	return 0;
}

static void
bcmeth_stop(struct ifnet *ifp, int disable)
{
	struct bcmeth_if * const bi = ifp->if_softc;
	struct bcmeth_softc * const sc = bi->bi_sc;
	int s;

	s = splnet();
	ifp->if_flags &= ~IFF_RUNNING;
	sc->sc_running &= ~(1U << bi->bi_idx);
	if (sc->sc_running == 0)
		bcmeth_dma_stop();
	splx(s);
}

static void
bcmeth_txeof(struct bcmeth_softc *sc)
{

	bcmeth_rac_flush(sc);
	while (sc->sc_txcnt > 0 &&
	    (sc->sc_txd[sc->sc_txcons].d_ctl & D_OWN) == 0) {
		if_statinc(IFP(sc, sc->sc_txif[sc->sc_txcons]), if_opackets);
		sc->sc_txcons = (sc->sc_txcons + 1) % NTXDESC;
		sc->sc_txcnt--;
	}
}

static void
bcmeth_start(struct ifnet *ifp)
{
	struct bcmeth_if * const bi = ifp->if_softc;
	struct bcmeth_softc * const sc = bi->bi_sc;
	struct mbuf *m;
	u_int idx, len, p, mask, pmap;
	int s;

	if ((ifp->if_flags & IFF_RUNNING) == 0)
		return;

	/*
	 * As the vendor driver: the switch puts the frame out on the ports
	 * in the descriptor.  Send to every port of this interface with a
	 * link (or to all of them while none has one).
	 */
	mask = bcmeth_portmask(sc, bi->bi_idx);
	pmap = 0;
	for (p = 0; p < NPORTS; p++)
		if ((mask & (1U << p)) && sc->sc_link[p] != 0)
			pmap |= 1U << p;
	if (pmap == 0)
		pmap = mask;
	if (pmap == 0) {		/* no port at all (WAN off) */
		IFQ_PURGE(&ifp->if_snd);
		return;
	}

	s = splnet();
	bcmeth_txeof(sc);
	while (sc->sc_txcnt < NTXDESC - 1) {
		IFQ_DEQUEUE(&ifp->if_snd, m);
		if (m == NULL)
			break;
		len = m->m_pkthdr.len;
		if (len > ETHER_MAX_LEN - ETHER_CRC_LEN) {
			if_statinc(ifp, if_oerrors);
			m_freem(m);
			continue;
		}
		idx = sc->sc_txprod;
		m_copydata(m, 0, len, TXBUF(sc, idx));
		if (len < ETHER_MIN_LEN - ETHER_CRC_LEN) {
			memset(TXBUF(sc, idx) + len, 0,
			    ETHER_MIN_LEN - ETHER_CRC_LEN - len);
			len = ETHER_MIN_LEN - ETHER_CRC_LEN;
		}
		bpf_mtap(ifp, m, BPF_D_OUT);
		m_freem(m);

		bus_dmamap_sync(sc->sc_dmat, sc->sc_dmap, TXOFF(idx), len,
		    BUS_DMASYNC_PREWRITE);
		sc->sc_txif[idx] = bi->bi_idx;
		sc->sc_txd[idx].d_addr = TXBUF_PA(sc, idx);
		sc->sc_txd[idx].d_ctl = (len << 16) | D_OWN | D_SOP | D_EOP |
		    D_APPEND_CRC | D_BRCM_TAG | pmap |
		    (idx == NTXDESC - 1 ? D_WRAP : 0);
		sc->sc_txprod = (idx + 1) % NTXDESC;
		sc->sc_txcnt++;
		DMAR(DMA_CH_CFG(TX_CH)) = CH_ENABLE;
	}
	splx(s);
}

static void
bcmeth_rxeof(struct bcmeth_softc *sc)
{
	struct bcmeth_desc *d;
	struct ifnet *ifp;
	struct mbuf *m;
	uint32_t ctl;
	u_int idx, len, port;
	int i;

	/* the read-ahead cache must not hand us an old descriptor or frame */
	bcmeth_rac_flush(sc);
	for (;;) {
		idx = sc->sc_rxidx;
		d = &sc->sc_rxd[idx];
		ctl = d->d_ctl;
		if (ctl & D_OWN)
			break;

		bus_dmamap_sync(sc->sc_dmat, sc->sc_dmap, RXOFF(idx), BUFSZ,
		    BUS_DMASYNC_POSTREAD);
		len = D_LEN(ctl);
		port = D_RXPORT(ctl);
		sc->sc_rxport[port]++;
		sc->sc_rxhist[sc->sc_rxhidx].ctl = ctl;
		memcpy(sc->sc_rxhist[sc->sc_rxhidx].b, RXBUF(sc, idx) + 6, 14);
		sc->sc_rxhidx = (sc->sc_rxhidx + 1) % __arraycount(sc->sc_rxhist);
		if (port >= NPORTS)
			goto next;
		if ((i = bcmeth_portif(sc, (int)port)) < 0) {
			/* a mirrored pass-through frame, or nothing of ours */
			if (sc->sc_mirror_to != IMP_PORT)
				goto next;
			i = IF_MON;
		}
		ifp = IFP(sc, i);

		if ((ifp->if_flags & IFF_RUNNING) == 0)
			goto next;
		if ((ctl & (D_SOP | D_EOP)) != (D_SOP | D_EOP) ||
		    len < ETHER_HDR_LEN + ETHER_CRC_LEN ||
		    len > RXBUFLEN) {
			if_statinc(ifp, if_ierrors);
			goto next;
		}
		len -= ETHER_CRC_LEN;

		MGETHDR(m, M_DONTWAIT, MT_DATA);
		if (m != NULL && len + ETHER_ALIGN > MHLEN) {
			MCLGET(m, M_DONTWAIT);
			if ((m->m_flags & M_EXT) == 0) {
				m_freem(m);
				m = NULL;
			}
		}
		if (m == NULL) {
			if_statinc(ifp, if_ierrors);
			goto next;
		}
		m->m_data += ETHER_ALIGN;
		memcpy(mtod(m, void *), RXBUF(sc, idx), len);
		m->m_len = m->m_pkthdr.len = len;
		m_set_rcvif(m, ifp);
		/*
		 * mon0 is for bpf only, and so are frames for somebody
		 * else (mirror copies, flooded unicast): ether_input() drops
		 * frames marked like this after bpf has seen them.  Without
		 * the mark it would take them for ours and forward them.
		 */
		if (i == IF_MON || ((mtod(m, uint8_t *)[0] & 1) == 0 &&
		    memcmp(mtod(m, void *), CLLADDR(ifp->if_sadl),
		    ETHER_ADDR_LEN) != 0))
			m->m_flags |= M_PROMISC;
		if_percpuq_enqueue(ifp->if_percpuq, m);
next:
		bus_dmamap_sync(sc->sc_dmat, sc->sc_dmap, RXOFF(idx), BUFSZ,
		    BUS_DMASYNC_PREREAD);
		d->d_ctl = (RXBUFLEN << 16) | D_OWN |
		    (idx == NRXDESC - 1 ? D_WRAP : 0);
		sc->sc_rxidx = (idx + 1) % NRXDESC;
	}
	/* restart the channel if it ran out of descriptors */
	DMAR(DMA_CH_CFG(RX_CH)) = CH_ENABLE;
}

static void
bcmeth_kick(struct bcmeth_softc *sc)
{
	int i;

	for (i = 0; i < NIF; i++)
		if (IFP(sc, i)->if_flags & IFF_RUNNING)
			if_schedule_deferred_start(IFP(sc, i));
}

static int
bcmeth_intr(void *arg)
{
	struct bcmeth_softc * const sc = arg;
	uint32_t st;

	st = DMAR(DMA_CH_INTSTAT(RX_CH));
	DMAR(DMA_CH_INTSTAT(RX_CH)) = st;
	if (sc->sc_running == 0)
		return 1;
	bcmeth_rxeof(sc);
	bcmeth_txeof(sc);
	bcmeth_kick(sc);
	return 1;
}

/* "ifconfig bcmeth0 link0": print the DMA and switch state once. */
static void
bcmeth_dump(struct bcmeth_softc *sc)
{
	const char *xn = device_xname(sc->sc_dev);
	u_int i, own = 0;
	int c, pg;

	bcmeth_rac_flush(sc);
	for (i = 0; i < NRXDESC; i++)
		own += (sc->sc_rxd[i].d_ctl & D_OWN) != 0;
	printf("%s: rxidx %u (%u of %u owned by DMA), tx prod %u cons %u "
	    "cnt %u\n", xn, sc->sc_rxidx, own, NRXDESC, sc->sc_txprod,
	    sc->sc_txcons, sc->sc_txcnt);
	printf("%s: rx frames by source port:", xn);
	for (i = 0; i < 16; i++)
		if (sc->sc_rxport[i] != 0)
			printf(" %u:%llu", i,
			    (unsigned long long)sc->sc_rxport[i]);
	printf("\n");
	printf("%s: dma ctrl %08x %08x %08x %08x rst %08x\n", xn,
	    DMAR(0x00), DMAR(0x04), DMAR(0x08), DMAR(0x0c), DMAR(DMA_CH_RESET));
	for (c = RX_CH; c <= TX_CH; c++)
		printf("%s: ch%d cfg %08x ist %08x imk %08x | base %08x "
		    "state %08x ls %08x ptr %08x\n", xn, c,
		    DMAR(DMA_CH_CFG(c)), DMAR(DMA_CH_INTSTAT(c)),
		    DMAR(DMA_CH_INTMASK(c)), DMAR(DMA_ST_BASE(c)),
		    DMAR(DMA_ST_STATE(c)), DMAR(DMA_ST_LENSTAT(c)),
		    DMAR(DMA_ST_BUFPTR(c)));
	printf("%s: sw ptctl %02x %02x %02x %02x imp %02x mode %02x "
	    "ovr %02x %02x %02x %02x 64 %02x pvlan %03x %03x %03x %03x "
	    "imp %03x\n", xn,
	    SW8(0, 0), SW8(0, 1), SW8(0, 2), SW8(0, 3), SW8(0, SW_IMP_CTRL),
	    SW8(0, SW_MODE), SW8(0, 0x58), SW8(0, 0x59), SW8(0, 0x5a),
	    SW8(0, 0x5b), SW8(0, 0x64),
	    SW16(SW_PVLAN_PAGE, 0), SW16(SW_PVLAN_PAGE, 2),
	    SW16(SW_PVLAN_PAGE, 4), SW16(SW_PVLAN_PAGE, 6),
	    SW16(SW_PVLAN_PAGE, SW_PVLAN(IMP_PORT)));
	for (i = 0; i < __arraycount(sc->sc_rxhist); i++) {
		const uint8_t *b = sc->sc_rxhist[i].b;
		printf("%s: rxhist %u: ctl %08x sa %02x:%02x:%02x:%02x:%02x:%02x"
		    " %02x%02x %02x%02x %02x%02x %02x%02x\n", xn, i,
		    sc->sc_rxhist[i].ctl, b[0], b[1], b[2], b[3], b[4], b[5],
		    b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13]);
	}
	printf("%s: p2: %02x %02x %02x %02x\n", xn,
	    SW8(2, 0), SW8(2, 1), SW8(2, 2), SW8(2, 3));
	/* MIB counters of the four ports and of the IMP port */
	for (pg = 0x20; pg <= 0x28; pg++)
		for (i = 0; i < 0xc0; i += 0x20)
			if (pg <= 0x23 || pg == 0x28)
			printf("%s: mib %02x/%02x: %08x %08x %08x %08x "
			    "%08x %08x %08x %08x\n", xn, pg, i,
			    SW32(pg, i), SW32(pg, i + 4), SW32(pg, i + 8),
			    SW32(pg, i + 12), SW32(pg, i + 16),
			    SW32(pg, i + 20), SW32(pg, i + 24),
			    SW32(pg, i + 28));
}

static int
bcmeth_ifflags_cb(struct ethercom *ec)
{

	/* LINK0 only asks for a dump (in the tick); no reset needed */
	return 0;
}

static void
bcmeth_tick(void *arg)
{
	struct bcmeth_softc * const sc = arg;
	uint16_t bmsr, lpa;
	uint8_t ovr;
	bool up, fdx, s100;
	u_int mask;
	int i, p, phy, s;

	for (p = 0; p < NPORTS; p++) {
		phy = sc->sc_phybase + p;
		(void)bcmeth_mdio_read(phy, 1);		/* latched */
		bmsr = bcmeth_mdio_read(phy, 1);
		up = (bmsr & 0x0004) != 0;
		if (up == (sc->sc_link[p] != 0))
			continue;
		if (up) {
			lpa = bcmeth_mdio_read(phy, 4) &
			    bcmeth_mdio_read(phy, 5);
			s100 = (lpa & 0x0180) != 0;
			fdx = (lpa & 0x0100) != 0 ||
			    (!s100 && (lpa & 0x0040) != 0);
			ovr = OVR_ENABLE | OVR_LINK | (fdx ? OVR_FDX : 0) |
			    (s100 ? OVR_100 : 0);
			SW8(0, SW_PORT_OVERRIDE(p)) = ovr;
			sc->sc_link[p] = ovr;
			aprint_normal_dev(sc->sc_dev,
			    "port %d (%s) link up, %s %s duplex\n", p,
			    bcmeth_portname(sc, p),
			    s100 ? "100" : "10", fdx ? "full" : "half");
		} else {
			SW8(0, SW_PORT_OVERRIDE(p)) &= ~OVR_LINK;
			sc->sc_link[p] = 0;
			aprint_normal_dev(sc->sc_dev, "port %d (%s) link down\n",
			    p, bcmeth_portname(sc, p));
		}
	}

	s = splnet();
	if ((IFP(sc, IF_LAN)->if_flags & IFF_LINK0) == 0)
		sc->sc_dumped = false;
	else if (!sc->sc_dumped) {
		sc->sc_dumped = true;
		bcmeth_dump(sc);
	}
	if (sc->sc_running) {
		/* catch frames if an interrupt went missing */
		bcmeth_rxeof(sc);
		bcmeth_txeof(sc);
		bcmeth_kick(sc);
	}
	splx(s);

	for (i = 0; i < NIF; i++) {
		mask = bcmeth_portmask(sc, i);
		up = false;
		for (p = 0; p < NPORTS; p++)
			if ((mask & (1U << p)) && sc->sc_link[p] != 0)
				up = true;
		/*
		 * The address of the LAN is on bcmeth0, and the access
		 * point is bridged with it.  With the last cable out, a
		 * link that is down would mark that address as detached:
		 * no ARP and no answers for those on the Wi-Fi either.
		 * hw.bcmeth0.ports tells about the cables.
		 */
		if (i == IF_LAN)
			up = true;
		if_link_state_change(IFP(sc, i),
		    up ? LINK_STATE_UP : LINK_STATE_DOWN);
	}

	callout_schedule(&sc->sc_tick, hz);
}

static int
bcmeth_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	int s, error;

	s = splnet();
	error = ether_ioctl(ifp, cmd, data);
	if (error == ENETRESET)
		error = 0;	/* the switch forwards all multicast to us */
	splx(s);
	return error;
}

static int
bcmeth_mediachange(struct ifnet *ifp)
{

	return 0;
}

static void
bcmeth_mediastatus(struct ifnet *ifp, struct ifmediareq *ifmr)
{
	struct bcmeth_if * const bi = ifp->if_softc;
	struct bcmeth_softc * const sc = bi->bi_sc;
	u_int mask = bcmeth_portmask(sc, bi->bi_idx);
	int p;

	ifmr->ifm_status = IFM_AVALID;
	ifmr->ifm_active = IFM_ETHER;
	for (p = 0; p < NPORTS; p++) {
		if ((mask & (1U << p)) == 0 || sc->sc_link[p] == 0)
			continue;
		ifmr->ifm_status |= IFM_ACTIVE;
		ifmr->ifm_active |=
		    ((sc->sc_link[p] & OVR_100) ? IFM_100_TX : IFM_10_T) |
		    ((sc->sc_link[p] & OVR_FDX) ? IFM_FDX : IFM_HDX);
		break;
	}
}
