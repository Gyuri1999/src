/*	$NetBSD$	*/

/*-
 * Copyright (c) 2026 The NetBSD Foundation, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Driver for the CPU interface of the switch core in the Realtek RTL8672
 * family: the four LAN ports of the ZTE ZXHN H108N.  (The SoC's other
 * MAC, rtle(4) here, is for an internal PHY that this board leaves off.)
 *
 * The switch itself (ports, VLANs, PHYs) is used as the stock firmware
 * configured it before NetBSD was loaded; only the CPU port's DMA is
 * taken over.  Every frame we send carries an explicit destination port
 * mask, so it does not depend on the switch's address tables.
 *
 * Like the first rtle(4), this version polls from a callout, and all
 * descriptors and buffers live in one physically contiguous block that is
 * only accessed through KSEG1, so the data cache never gets in the way.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/kernel.h>
#include <sys/callout.h>
#include <sys/mbuf.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <sys/errno.h>
#include <sys/bus.h>
#include <sys/sysctl.h>

#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/bpf.h>

#include <mips/cpuregs.h>
#include <mips/locore.h>

#include <evbmips/rtl8672/autoconf.h>
#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>
#include <evbmips/rtl8672/if_rtswreg.h>

#define	RTSW_NRX	32		/* rx pkthdrs = rx mbufs = clusters */
#define	RTSW_NTX	16		/* tx ring 0 */
#define	RTSW_NTX1	2		/* tx ring 1, never used */
#define	RTSW_BUFSZ	2048
#define	RTSW_NHDR	(RTSW_NRX + RTSW_NTX + RTSW_NTX1 + 1)	/* +1 dummy */

/* Layout of the DMA block. */
#define	RTSW_RXPD_OFF	0x000		/* rx pkthdr ring 0 */
#define	RTSW_RXMB_OFF	0x080		/* rx mbuf ring */
#define	RTSW_TX0_OFF	0x100		/* tx pkthdr ring 0 */
#define	RTSW_TX1_OFF	0x140		/* tx pkthdr ring 1 */
#define	RTSW_IDLE_OFF	0x180		/* one-entry ring we keep: rx 1..5 */
#define	RTSW_PH_OFF	0x200		/* pkthdrs */
#define	RTSW_MB_OFF	(RTSW_PH_OFF + RTSW_NHDR * sizeof(struct rtsw_pkthdr))
#define	RTSW_RXB_OFF	0x1000		/* rx clusters */
#define	RTSW_TXB_OFF	(RTSW_RXB_OFF + RTSW_NRX * RTSW_BUFSZ)
#define	RTSW_DMASIZE	(RTSW_TXB_OFF + RTSW_NTX * RTSW_BUFSZ)

/* pkthdr/mbuf header numbering: rx first, then tx ring 0, tx ring 1, dummy */
#define	HDR_RX(i)	(i)
#define	HDR_TX(i)	(RTSW_NRX + (i))
#define	HDR_TX1(i)	(RTSW_NRX + RTSW_NTX + (i))
#define	HDR_IDLE	(RTSW_NHDR - 1)

#define	RTSW_MINFRAME	(ETHER_MIN_LEN - ETHER_CRC_LEN)		/* 60 */
#define	RTSW_MAXFRAME	(ETHER_MAX_LEN - ETHER_CRC_LEN)		/* 1514 */

struct rtsw_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_st;
	bus_space_handle_t	sc_sh;
	bus_dma_tag_t		sc_dmat;

	struct ethercom		sc_ec;
	struct ifmedia		sc_media;
	uint8_t			sc_enaddr[ETHER_ADDR_LEN];
	callout_t		sc_tick;

	bus_dma_segment_t	sc_seg;
	int			sc_nseg;
	paddr_t			sc_pa;		/* physical base of the block */
	vaddr_t			sc_va;		/* the same, through KSEG1 */

	volatile uint32_t	*sc_rxpd;	/* rx pkthdr ring */
	volatile uint32_t	*sc_rxmb;	/* rx mbuf ring */
	volatile uint32_t	*sc_tx;		/* tx pkthdr ring 0 */

	int			sc_rxhead;	/* next rx pkthdr to check */
	int			sc_rxmbhead;	/* next rx mbuf to give back */
	int			sc_txhead;	/* oldest descriptor in flight */
	int		sc_txstall;	/* ticks without tx progress */
	int		sc_txresets;
	int			sc_txtail;	/* next descriptor to fill */
	int			sc_txcnt;	/* descriptors in flight */

	/*
	 * WAN port: one switch port split off into a VLAN of its own and
	 * shown as a second interface (rtsw1); -1 when every port is LAN.
	 */
	struct ethercom		sc_wec;
	struct ifmedia		sc_wmedia;
	uint8_t			sc_wenaddr[ETHER_ADDR_LEN];
	int			sc_wanport;
	int			sc_wanvtag;	/* tx: put the WAN VLAN in ph_vlan */
	uint32_t		sc_vlanword;	/* LAN VLAN entry at attach */
	int			sc_lanvid;
	uint32_t		sc_rxport[8];	/* frames per source port */
	char			sc_rxportstr[96];

	int			sc_dbgticks;	/* bring-up diagnostics */
	int			sc_dbgprints;
	int			sc_dbgrx;
};

/* Bring-up diagnostics on the console; to be removed once it works. */
#define	RTSW_DEBUG	0
#define	RTSW_DBG_PERIOD	300		/* ticks between periodic dumps */
#define	RTSW_DBG_MAX	6		/* periodic dumps per init */

#define	CSR_READ_4(sc, r)	bus_space_read_4((sc)->sc_st, (sc)->sc_sh, (r))
#define	CSR_WRITE_2(sc, r, v)	bus_space_write_2((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define	CSR_WRITE_4(sc, r, v)	bus_space_write_4((sc)->sc_st, (sc)->sc_sh, (r), (v))

/* Address the switch is given for an offset into the DMA block. */
#define	RTSW_DMAADDR(sc, off)	((uint32_t)MIPS_PHYS_TO_KSEG1((sc)->sc_pa + (off)))
#define	RTSW_KVA(sc, off)	((uint8_t *)((sc)->sc_va + (off)))
#define	RTSW_PH(sc, n)		((struct rtsw_pkthdr *)RTSW_KVA(sc, \
				    RTSW_PH_OFF + (n) * sizeof(struct rtsw_pkthdr)))
#define	RTSW_MB(sc, n)		((struct rtsw_mbuf *)RTSW_KVA(sc, \
				    RTSW_MB_OFF + (n) * sizeof(struct rtsw_mbuf)))
#define	RTSW_PHADDR(sc, n)	RTSW_DMAADDR(sc, \
				    RTSW_PH_OFF + (n) * sizeof(struct rtsw_pkthdr))
#define	RTSW_MBADDR(sc, n)	RTSW_DMAADDR(sc, \
				    RTSW_MB_OFF + (n) * sizeof(struct rtsw_mbuf))

static int	rtsw_match(device_t, cfdata_t, void *);
static void	rtsw_attach(device_t, device_t, void *);

static int	rtsw_init(struct ifnet *);
static void	rtsw_stop(struct ifnet *, int);
static void	rtsw_start(struct ifnet *);
static int	rtsw_ioctl(struct ifnet *, u_long, void *);
static void	rtsw_tick(void *);
static void	rtsw_rxeof(struct rtsw_softc *);
static void	rtsw_txeof(struct rtsw_softc *);
static void	rtsw_quiesce(struct rtsw_softc *);
static void	*rtsw_hw2kva(struct rtsw_softc *, uint32_t, size_t);
static void	rtsw_dump(struct rtsw_softc *, const char *);
static int	rtsw_mediachange(struct ifnet *);
static int	rtsw_set_wanport(struct rtsw_softc *, int);
static void	rtsw_sysctl_setup(struct rtsw_softc *);
static int	rtsw_winit(struct ifnet *);
static void	rtsw_wstop(struct ifnet *, int);
static void	rtsw_mediastatus(struct ifnet *, struct ifmediareq *);

CFATTACH_DECL_NEW(rtsw, sizeof(struct rtsw_softc),
    rtsw_match, rtsw_attach, NULL, NULL);

static int
rtsw_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args *ma = aux;

	/* Beat the generic evbmips cpu attachment, which matches with 1. */
	return strcmp(ma->ma_name, cf->cf_name) == 0 ? 10 : 0;
}

/*
 * PHY and port control in the switch core (0xbb804000).  When the boot
 * loader starts an image from flash it first powers down the PHYs of
 * ports 1-4 (BMCR power-down) and sets bit 25 / clears bit 0 of their
 * port control registers (PCRP1-4); the stock kernel undoes that.  The
 * RAM boot path (tftpm) never touches them, so they were fine there.
 * Values read at the loader console: PCRPn = (n << 26) | 0x007f003f,
 * BMCR = 0x1000 (autonegotiation on).
 */
#define	RTSW_SWCORE		MIPS_PHYS_TO_KSEG1(0x1b804000)
#define	RTSW_MDIO_CMD		0x004	/* 1<<31 write, phy<<24, reg<<16, data */
#define	RTSW_MDIO_STAT		0x008	/* 1<<31 busy, data in 15:0 */
#define	RTSW_PCRP(n)		(0x104 + 4 * (n))
#define	 PCRP_LOADER_OFF	 (1U << 25)
#define	 PCRP_LOADER_ON		 (1U << 0)
#define	SWCORE_REG(o)		(*(volatile uint32_t *)(RTSW_SWCORE + (o)))

/* VLANs (RTL865xC layout; values seen live on the H108N). */
#define	RTSW_PVCR(port)		(0xa08 + 4 * ((port) / 2))	/* PVID, 12 bits per port */
#define	RTSW_SWTACR		0xd00	/* table access: 1 start, 4<<1 force */
#define	 SWTACR_START		 1U
#define	 SWTACR_FORCE		 (4U << 1)
#define	RTSW_SWTASR		0xd04	/* table access status: 1 failed */
#define	RTSW_SWTAA		0xd08	/* table entry address */
#define	RTSW_TCR(n)		(0xd20 + 4 * (n))	/* table entry data */
#define	RTSW_TBL(type, idx)	(0x1b000000U + ((type) << 16) + (idx) * 32)
#define	RTSW_VLANADDR(vid)	MIPS_PHYS_TO_KSEG1(RTSW_TBL(6, vid))
#define	RTSW_VLANTBL(vid)	(*(volatile uint32_t *)RTSW_VLANADDR(vid))

static int
rtsw_mdio_wait(void)
{
	int i;

	for (i = 0; i < 100000; i++)
		if ((SWCORE_REG(RTSW_MDIO_STAT) & (1U << 31)) == 0)
			return 0;
	return -1;
}

static int
rtsw_phy_read(int phy, int reg)
{
	SWCORE_REG(RTSW_MDIO_CMD) = (phy << 24) | (reg << 16);
	delay(10);
	if (rtsw_mdio_wait() != 0)
		return -1;
	return SWCORE_REG(RTSW_MDIO_STAT) & 0xffff;
}

static void
rtsw_phy_write(int phy, int reg, int val)
{
	SWCORE_REG(RTSW_MDIO_CMD) = (1U << 31) | (phy << 24) | (reg << 16) |
	    (val & 0xffff);
	(void)rtsw_mdio_wait();
}

static void
rtsw_ports_on(struct rtsw_softc *sc)
{
	int port, bmcr;

	for (port = 1; port <= 4; port++) {
		uint32_t v = SWCORE_REG(RTSW_PCRP(port));
		SWCORE_REG(RTSW_PCRP(port)) =
		    (v & ~PCRP_LOADER_OFF) | PCRP_LOADER_ON;
		bmcr = rtsw_phy_read(port, 0);
		if (bmcr < 0) {
			aprint_error_dev(sc->sc_dev, "phy %d: MDIO timeout\n",
			    port);
			continue;
		}
		if (bmcr & 0x0800)	/* BMCR_PDOWN */
			rtsw_phy_write(port, 0,
			    (bmcr & ~0x0800) | 0x1000 | 0x0200); /* AN, restart */
		if (RTSW_DEBUG || (bmcr & 0x0800) || (v & PCRP_LOADER_OFF))
			aprint_normal_dev(sc->sc_dev,
			    "port %d: pcr %08x bmcr %04x -> on\n", port, v, bmcr);
	}
}

static void
rtsw_attach(device_t parent, device_t self, void *aux)
{
	struct rtsw_softc *sc = device_private(self);
	struct mainbus_attach_args *ma = aux;
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	/*
	 * The station address lives in the switch's interface table; until
	 * that is read, use a fixed locally administered one.  (The PRNG is
	 * not running yet at autoconf time.)
	 */
	static const uint8_t enaddr[ETHER_ADDR_LEN] =
	    { 0x02, 0x00, 0x86, 0x72, 0x00, 0x01 };
	int error;

	sc->sc_dev = self;
	sc->sc_st = ma->ma_iot;
	sc->sc_dmat = ma->ma_dmat;
	memcpy(sc->sc_enaddr, enaddr, sizeof(sc->sc_enaddr));

	if (bus_space_map(sc->sc_st, ma->ma_addr, RTSW_REGSIZE, 0,
	    &sc->sc_sh) != 0) {
		aprint_error(": can't map registers\n");
		return;
	}

	aprint_naive("\n");
	aprint_normal(": RTL8672 switch core CPU port, address %s\n",
	    ether_sprintf(sc->sc_enaddr));

	if (RTSW_DEBUG)
		rtsw_dump(sc, "attach");

	/* The boot loader stopped it already; make sure. */
	rtsw_quiesce(sc);
	rtsw_ports_on(sc);

	error = bus_dmamem_alloc(sc->sc_dmat, RTSW_DMASIZE, PAGE_SIZE, 0,
	    &sc->sc_seg, 1, &sc->sc_nseg, BUS_DMA_NOWAIT);
	if (error != 0 || sc->sc_nseg != 1) {
		aprint_error_dev(self, "can't allocate DMA memory (%d)\n",
		    error);
		goto fail;
	}
	sc->sc_pa = sc->sc_seg.ds_addr;
	sc->sc_va = MIPS_PHYS_TO_KSEG1(sc->sc_pa);
	sc->sc_rxpd = (volatile uint32_t *)RTSW_KVA(sc, RTSW_RXPD_OFF);
	sc->sc_rxmb = (volatile uint32_t *)RTSW_KVA(sc, RTSW_RXMB_OFF);
	sc->sc_tx = (volatile uint32_t *)RTSW_KVA(sc, RTSW_TX0_OFF);

	callout_init(&sc->sc_tick, 0);
	callout_setfunc(&sc->sc_tick, rtsw_tick, sc);

	strlcpy(ifp->if_xname, device_xname(self), IFNAMSIZ);
	ifp->if_softc = sc;
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_ioctl = rtsw_ioctl;
	ifp->if_start = rtsw_start;
	ifp->if_init = rtsw_init;
	ifp->if_stop = rtsw_stop;
	IFQ_SET_MAXLEN(&ifp->if_snd, RTSW_NTX * 2);
	IFQ_SET_READY(&ifp->if_snd);

	sc->sc_ec.ec_ifmedia = &sc->sc_media;
	ifmedia_init(&sc->sc_media, 0, rtsw_mediachange, rtsw_mediastatus);
	ifmedia_add(&sc->sc_media, IFM_ETHER | IFM_AUTO, 0, NULL);
	ifmedia_set(&sc->sc_media, IFM_ETHER | IFM_AUTO);

	if_attach(ifp);
	if_deferred_start_init(ifp, NULL);
	ether_ifattach(ifp, sc->sc_enaddr);

	/* The WAN side: no port of its own until hw.rtsw0.wanport is set. */
	sc->sc_wanport = -1;
	sc->sc_lanvid = SWCORE_REG(RTSW_PVCR(0)) & 0xfff;
	sc->sc_vlanword = RTSW_VLANTBL(sc->sc_lanvid);
	memcpy(sc->sc_wenaddr, sc->sc_enaddr, sizeof(sc->sc_wenaddr));
	sc->sc_wenaddr[ETHER_ADDR_LEN - 1] = 0x02;
	ifp = &sc->sc_wec.ec_if;
	snprintf(ifp->if_xname, IFNAMSIZ, "rtsw%d", device_unit(self) + 1);
	ifp->if_softc = sc;
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_ioctl = rtsw_ioctl;
	ifp->if_start = rtsw_start;
	ifp->if_init = rtsw_winit;
	ifp->if_stop = rtsw_wstop;
	IFQ_SET_MAXLEN(&ifp->if_snd, RTSW_NTX * 2);
	IFQ_SET_READY(&ifp->if_snd);
	sc->sc_wec.ec_ifmedia = &sc->sc_wmedia;
	ifmedia_init(&sc->sc_wmedia, 0, rtsw_mediachange, rtsw_mediastatus);
	ifmedia_add(&sc->sc_wmedia, IFM_ETHER | IFM_AUTO, 0, NULL);
	ifmedia_set(&sc->sc_wmedia, IFM_ETHER | IFM_AUTO);
	if_attach(ifp);
	if_deferred_start_init(ifp, NULL);
	ether_ifattach(ifp, sc->sc_wenaddr);
	aprint_normal_dev(self, "LAN VLAN %d (entry %08x); %s is the WAN port "
	    "interface, off until hw.%s.wanport is set\n", sc->sc_lanvid,
	    sc->sc_vlanword, ifp->if_xname, device_xname(self));

	rtsw_sysctl_setup(sc);
	return;

fail:
	bus_space_unmap(sc->sc_st, sc->sc_sh, RTSW_REGSIZE);
}

/*
 * Stop the CPU port's DMA.  Clearing TXCMD and RXCMD also makes the switch
 * forget its position in the rings ("reset all descriptors" in the vendor
 * driver).
 */
static void
rtsw_quiesce(struct rtsw_softc *sc)
{

	CSR_WRITE_4(sc, RTSW_CPUIIMR, 0);
	/* only the enables, as the vendor driver does */
	CSR_WRITE_4(sc, RTSW_CPUICR, CSR_READ_4(sc, RTSW_CPUICR) &
	    ~(CPUICR_TXCMD | CPUICR_RXCMD));
	DELAY(100);
}

/*
 * Map an address the switch wrote back (a KSEG1 address, possibly with
 * descriptor flags) to our KVA, refusing anything outside the DMA block.
 */
static void *
rtsw_hw2kva(struct rtsw_softc *sc, uint32_t hw, size_t len)
{
	paddr_t pa = (paddr_t)(hw & RTSW_DESC_ADDR & 0x1fffffff);

	if (pa < sc->sc_pa || pa + len > sc->sc_pa + RTSW_DMASIZE)
		return NULL;
	return (void *)MIPS_PHYS_TO_KSEG1(pa);
}

static int
rtsw_init(struct ifnet *ifp)
{
	struct rtsw_softc *sc = ifp->if_softc;
	struct rtsw_pkthdr *ph;
	struct rtsw_mbuf *mb;
	volatile uint32_t *ring;
	uint32_t wrap;
	int i, s;

	s = splnet();
	rtsw_stop(ifp, 0);

	memset(RTSW_KVA(sc, 0), 0, RTSW_RXB_OFF);

	/* Receive: every pkthdr and every cluster belongs to the switch. */
	for (i = 0; i < RTSW_NRX; i++) {
		ph = RTSW_PH(sc, HDR_RX(i));
		mb = RTSW_MB(sc, HDR_RX(i));
		ph->ph_mbuf = RTSW_MBADDR(sc, HDR_RX(i));
		ph->ph_flags = PH_FLAGS_USED | PH_FLAGS_INCOMING;
		mb->mb_pkthdr = RTSW_PHADDR(sc, HDR_RX(i));
		mb->mb_flags = M_FLAGS_USED | M_FLAGS_EXT | M_FLAGS_PKTHDR |
		    M_FLAGS_EOR;
		/* 2 bytes in, so the IP header is 4-byte aligned */
		mb->mb_extbuf = mb->mb_data =
		    RTSW_DMAADDR(sc, RTSW_RXB_OFF + i * RTSW_BUFSZ + 2);
		mb->mb_extsize = RTSW_BUFSZ;

		wrap = (i == RTSW_NRX - 1) ? RTSW_DESC_WRAP : 0;
		sc->sc_rxpd[i] = RTSW_PHADDR(sc, HDR_RX(i)) | wrap |
		    RTSW_DESC_SWCORE;
		sc->sc_rxmb[i] = RTSW_MBADDR(sc, HDR_RX(i)) | wrap |
		    RTSW_DESC_SWCORE;
	}

	/* Transmit: everything belongs to us. */
	for (i = 0; i < RTSW_NTX + RTSW_NTX1; i++) {
		int n = (i < RTSW_NTX) ? HDR_TX(i) : HDR_TX1(i - RTSW_NTX);

		ph = RTSW_PH(sc, n);
		mb = RTSW_MB(sc, n);
		ph->ph_mbuf = RTSW_MBADDR(sc, n);
		ph->ph_flags = PH_FLAGS_USED | PH_FLAGS_OUTGOING;
		mb->mb_pkthdr = RTSW_PHADDR(sc, n);
		mb->mb_flags = M_FLAGS_USED | M_FLAGS_EXT | M_FLAGS_PKTHDR |
		    M_FLAGS_EOR;
		if (i < RTSW_NTX) {
			ring = sc->sc_tx;
			wrap = (i == RTSW_NTX - 1) ? RTSW_DESC_WRAP : 0;
			ring[i] = RTSW_PHADDR(sc, n) | wrap;
		} else {
			ring = (volatile uint32_t *)RTSW_KVA(sc, RTSW_TX1_OFF);
			wrap = (i == RTSW_NTX + RTSW_NTX1 - 1) ?
			    RTSW_DESC_WRAP : 0;
			ring[i - RTSW_NTX] = RTSW_PHADDR(sc, n) | wrap;
		}
	}

	/*
	 * Receive rings 1..5 are not used, but the stock firmware may have
	 * mapped queues to them.  Point them all at a one-entry ring that we
	 * own, so the switch can never write anywhere through them.
	 */
	ring = (volatile uint32_t *)RTSW_KVA(sc, RTSW_IDLE_OFF);
	ring[0] = RTSW_PHADDR(sc, HDR_IDLE) | RTSW_DESC_WRAP;
	wbflush();

	sc->sc_rxhead = sc->sc_rxmbhead = 0;
	sc->sc_txhead = sc->sc_txtail = sc->sc_txcnt = 0;
	sc->sc_txstall = 0;

	CSR_WRITE_4(sc, RTSW_CPURPDCR(0), RTSW_DMAADDR(sc, RTSW_RXPD_OFF));
	for (i = 1; i < RTSW_NRXRING; i++)
		CSR_WRITE_4(sc, RTSW_CPURPDCR(i),
		    RTSW_DMAADDR(sc, RTSW_IDLE_OFF));
	CSR_WRITE_4(sc, RTSW_CPURMDCR0, RTSW_DMAADDR(sc, RTSW_RXMB_OFF));
	CSR_WRITE_4(sc, RTSW_CPUTPDCR(0), RTSW_DMAADDR(sc, RTSW_TX0_OFF));
	CSR_WRITE_4(sc, RTSW_CPUTPDCR(1), RTSW_DMAADDR(sc, RTSW_TX1_OFF));
	for (i = 0; i < RTSW_NRXRING; i++)
		CSR_WRITE_2(sc, RTSW_CPUQDM(i), 0);	/* every queue: ring 0 */
	CSR_WRITE_4(sc, RTSW_CPUICR, CPUICR_TXCMD | CPUICR_RXCMD |
	    CPUICR_BURST32 | CPUICR_MBUF2048);

	if (RTSW_DEBUG) {
		printf("%s: DMA block pa %#lx size %#x\n",
		    device_xname(sc->sc_dev), (u_long)sc->sc_pa,
		    (unsigned)RTSW_DMASIZE);
		rtsw_dump(sc, "init");
		sc->sc_dbgticks = 0;
		sc->sc_dbgprints = 0;
		sc->sc_dbgrx = 0;
	}

	ifp->if_flags |= IFF_RUNNING;
	callout_schedule(&sc->sc_tick, 1);
	splx(s);

	return 0;
}

static void
rtsw_stop(struct ifnet *ifp, int disable)
{
	struct rtsw_softc *sc = ifp->if_softc;

	callout_stop(&sc->sc_tick);
	rtsw_quiesce(sc);
	sc->sc_txcnt = 0;
	ifp->if_flags &= ~IFF_RUNNING;
}

static void
rtsw_start(struct ifnet *ifp)
{
	struct rtsw_softc *sc0 = ifp->if_softc;
	const bool wan = (ifp == &sc0->sc_wec.ec_if);
	const uint8_t wbit = sc0->sc_wanport >= 0 ? 1U << sc0->sc_wanport : 0;
	const uint8_t ports = wan ? wbit : (RTSW_ALL_PORTS & ~wbit);
	struct rtsw_softc *sc = ifp->if_softc;
	struct rtsw_pkthdr *ph;
	struct rtsw_mbuf *mb;
	struct mbuf *m;
	uint8_t *buf;
	int i, len, queued = 0;

	if ((ifp->if_flags & IFF_RUNNING) == 0)
		return;
	if (ports == 0) {		/* WAN interface without a port */
		IFQ_PURGE(&ifp->if_snd);
		return;
	}
	if ((sc->sc_ec.ec_if.if_flags & IFF_RUNNING) == 0)
		return;			/* the CPU port's DMA is off */

	rtsw_txeof(sc);

	/* one slot stays empty, as in the vendor driver */
	while (sc->sc_txcnt < RTSW_NTX - 1) {
		IFQ_DEQUEUE(&ifp->if_snd, m);
		if (m == NULL)
			break;

		len = m->m_pkthdr.len;
		if (len > RTSW_MAXFRAME) {
			m_freem(m);
			if_statinc(ifp, if_oerrors);
			continue;
		}

		i = sc->sc_txtail;
		buf = RTSW_KVA(sc, RTSW_TXB_OFF + i * RTSW_BUFSZ);
		m_copydata(m, 0, len, buf);
		if (len < RTSW_MINFRAME) {
			memset(buf + len, 0, RTSW_MINFRAME - len);
			len = RTSW_MINFRAME;
		}
		bpf_mtap(ifp, m, BPF_D_OUT);
		m_freem(m);

		/* the switch counts the CRC it appends */
		ph = RTSW_PH(sc, HDR_TX(i));
		mb = RTSW_MB(sc, HDR_TX(i));
		ph->ph_len = len + ETHER_CRC_LEN;
		ph->ph_info1 = 0;
		ph->ph_info2 = 0;
		ph->ph_flags = PH_FLAGS_USED | PH_FLAGS_OUTGOING;
		ph->ph_portlist = ports;
		ph->ph_vlan = (wan && sc->sc_wanvtag) ? sc->sc_lanvid + 1 : 0;
		ph->ph_flags2 = 0;
		mb->mb_len = mb->mb_extsize = len + ETHER_CRC_LEN;
		mb->mb_data = mb->mb_extbuf =
		    RTSW_DMAADDR(sc, RTSW_TXB_OFF + i * RTSW_BUFSZ);
		wbflush();

		/* the ownership flag goes last */
		sc->sc_tx[i] |= RTSW_DESC_SWCORE;

		sc->sc_txtail = (i + 1) % RTSW_NTX;
		sc->sc_txcnt++;
		queued++;
	}

	if (queued) {
		wbflush();
		CSR_WRITE_4(sc, RTSW_CPUICR,
		    CSR_READ_4(sc, RTSW_CPUICR) | CPUICR_TXFD);
	}
}

static void
rtsw_txeof(struct rtsw_softc *sc)
{
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	int i;

	while (sc->sc_txcnt > 0) {
		i = sc->sc_txhead;
		if (sc->sc_tx[i] & RTSW_DESC_SWCORE)
			break;
		if_statinc(ifp, if_opackets);
		sc->sc_txhead = (i + 1) % RTSW_NTX;
		sc->sc_txcnt--;
	}
}

static void
rtsw_rxeof(struct rtsw_softc *sc)
{
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	struct rtsw_pkthdr *ph;
	struct rtsw_mbuf *mb;
	struct mbuf *m;
	const uint8_t *data;
	uint32_t isr;
	int i, len, n;

	for (n = 0; n < RTSW_NRX; n++) {
		i = sc->sc_rxhead;
		if (sc->sc_rxpd[i] & RTSW_DESC_SWCORE)
			break;

		ph = rtsw_hw2kva(sc, sc->sc_rxpd[i],
		    sizeof(struct rtsw_pkthdr));
		mb = ph ? rtsw_hw2kva(sc, ph->ph_mbuf,
		    sizeof(struct rtsw_mbuf)) : NULL;
		/*
		 * The frame always starts 2 bytes into a word (the cluster
		 * was set up that way), but the switch writes the data
		 * pointer back rounded down to the word.  Use the word.
		 */
		data = mb ? rtsw_hw2kva(sc, mb->mb_data & ~3U,
		    RTSW_MAXFRAME + ETHER_ALIGN) : NULL;
		len = ph ? (int)ph->ph_len - ETHER_CRC_LEN : 0;
		if (data == NULL || len < ETHER_HDR_LEN ||
		    len > RTSW_MAXFRAME) {
			if (RTSW_DEBUG)
				printf("%s: bad rx desc %d: %08x ph %p mb %p "
				    "len %d\n", device_xname(sc->sc_dev), i,
				    sc->sc_rxpd[i], (void *)ph, (void *)mb, len);
			if_statinc(ifp, if_ierrors);
			goto next;
		}

		MGETHDR(m, M_DONTWAIT, MT_DATA);
		if (m == NULL) {
			if_statinc(ifp, if_ierrors);
			goto next;
		}
		if (len + ETHER_ALIGN > MHLEN) {
			MCLGET(m, M_DONTWAIT);
			if ((m->m_flags & M_EXT) == 0) {
				m_freem(m);
				if_statinc(ifp, if_ierrors);
				goto next;
			}
		}
		/*
		 * Copy from the word boundary into a word-aligned mbuf, so
		 * source and destination are both aligned, then skip the 2
		 * bytes: the IP header ends up 4-byte aligned.
		 */
		memcpy(mtod(m, void *), data, len + ETHER_ALIGN);
		m->m_data += ETHER_ALIGN;
		m->m_pkthdr.len = m->m_len = len;
		if (RTSW_DEBUG && sc->sc_dbgrx < 6) {
			const uint8_t *d = mtod(m, const uint8_t *);
			sc->sc_dbgrx++;
			printf("%s: rx len %d src %p: %02x%02x%02x%02x%02x%02x "
			    "%02x%02x%02x%02x%02x%02x %02x%02x | mbuf %p: "
			    "%02x%02x%02x%02x%02x%02x %02x%02x\n",
			    device_xname(sc->sc_dev), len, (const void *)data,
			    data[0], data[1], data[2], data[3], data[4],
			    data[5], data[6], data[7], data[8], data[9],
			    data[10], data[11], data[12], data[13],
			    (const void *)d, d[0], d[1], d[2], d[3], d[4],
			    d[5], d[12], d[13]);
		}
		{
			struct ifnet *rifp = ifp;
			int src = ph->ph_portlist & 7;

			sc->sc_rxport[src]++;
			if (sc->sc_wanport >= 0 && src == sc->sc_wanport) {
				rifp = &sc->sc_wec.ec_if;
				if ((rifp->if_flags & IFF_RUNNING) == 0) {
					m_freem(m);
					goto next;
				}
			}
			m_set_rcvif(m, rifp);
			if_percpuq_enqueue(rifp->if_percpuq, m);
		}

	next:
		/* give the pkthdr and the next mbuf back to the switch */
		sc->sc_rxpd[i] |= RTSW_DESC_SWCORE;
		sc->sc_rxmb[sc->sc_rxmbhead] |= RTSW_DESC_SWCORE;
		wbflush();
		sc->sc_rxhead = (i + 1) % RTSW_NRX;
		sc->sc_rxmbhead = (sc->sc_rxmbhead + 1) % RTSW_NRX;
	}

	/* clear "descriptors ran out" and friends so reception resumes */
	isr = CSR_READ_4(sc, RTSW_CPUIISR);
	if (isr != 0)
		CSR_WRITE_4(sc, RTSW_CPUIISR, isr);
}

static void
rtsw_tick(void *arg)
{
	struct rtsw_softc *sc = arg;
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	int s;

	s = splnet();
	if (RTSW_DEBUG && sc->sc_dbgprints < RTSW_DBG_MAX &&
	    ++sc->sc_dbgticks >= RTSW_DBG_PERIOD) {
		sc->sc_dbgticks = 0;
		sc->sc_dbgprints++;
		rtsw_dump(sc, "tick");
		printf("%s:   rxpd0=%08x rxmb0=%08x tx0=%08x txcnt=%d "
		    "txhead=%d txtail=%d rxhead=%d\n",
		    device_xname(sc->sc_dev), sc->sc_rxpd[0], sc->sc_rxmb[0],
		    sc->sc_tx[0], sc->sc_txcnt, sc->sc_txhead, sc->sc_txtail,
		    sc->sc_rxhead);
	}
	rtsw_rxeof(sc);
	{
		int head = sc->sc_txhead, cnt = sc->sc_txcnt;

		rtsw_txeof(sc);
		if (cnt > 0 && sc->sc_txhead == head)
			sc->sc_txstall++;
		else
			sc->sc_txstall = 0;
	}
	/*
	 * The switch sometimes stops taking transmit descriptors (seen
	 * from the first packet of a boot, and after a while under load).
	 * After a second without progress, say what the CPU port looked
	 * like and set it up again.
	 */
	if (sc->sc_txstall >= hz) {
		if (sc->sc_txresets++ < 10)
			printf("%s: transmit stalled: icr %08x isr %08x "
			    "tx[%d] %08x txcnt %d; resetting\n",
			    device_xname(sc->sc_dev),
			    CSR_READ_4(sc, RTSW_CPUICR),
			    CSR_READ_4(sc, RTSW_CPUIISR), sc->sc_txhead,
			    sc->sc_tx[sc->sc_txhead], sc->sc_txcnt);
		sc->sc_txstall = 0;
		if_statinc(ifp, if_oerrors);
		splx(s);
		rtsw_init(ifp);		/* reschedules the tick */
		return;
	}
	if (!IFQ_IS_EMPTY(&ifp->if_snd))
		rtsw_start(ifp);
	if (!IFQ_IS_EMPTY(&sc->sc_wec.ec_if.if_snd))
		rtsw_start(&sc->sc_wec.ec_if);
	splx(s);

	if (ifp->if_flags & IFF_RUNNING)
		callout_schedule(&sc->sc_tick, 1);
}

static int
rtsw_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	int s, error;

	s = splnet();
	error = ether_ioctl(ifp, cmd, data);
	if (error == ENETRESET) {
		/* nothing to filter in hardware: we take what the switch gives */
		error = 0;
	}
	splx(s);

	return error;
}

static int
rtsw_mediachange(struct ifnet *ifp)
{

	return 0;
}

static void
rtsw_mediastatus(struct ifnet *ifp, struct ifmediareq *ifmr)
{

	/* The port links are the switch's business; the CPU port is up. */
	ifmr->ifm_status = IFM_AVALID | IFM_ACTIVE;
	ifmr->ifm_active = IFM_ETHER | IFM_100_TX | IFM_FDX;
}

static void
rtsw_dump(struct rtsw_softc *sc, const char *where)
{

	printf("%s: [%s] ICR=%08x IIMR=%08x IISR=%08x RMDCR=%08x\n",
	    device_xname(sc->sc_dev), where,
	    CSR_READ_4(sc, RTSW_CPUICR), CSR_READ_4(sc, RTSW_CPUIIMR),
	    CSR_READ_4(sc, RTSW_CPUIISR), CSR_READ_4(sc, RTSW_CPURMDCR0));
	printf("%s:   RPDCR0=%08x RPDCR1=%08x TPDCR0=%08x TPDCR1=%08x "
	    "QDM=%08x\n", device_xname(sc->sc_dev),
	    CSR_READ_4(sc, RTSW_CPURPDCR(0)), CSR_READ_4(sc, RTSW_CPURPDCR(1)),
	    CSR_READ_4(sc, RTSW_CPUTPDCR(0)), CSR_READ_4(sc, RTSW_CPUTPDCR(1)),
	    CSR_READ_4(sc, RTSW_CPUQDM(0)));
}

/*
 * The WAN interface shares the CPU port's DMA with rtsw0: bringing it up
 * only marks it running (and starts the DMA if rtsw0 is down).
 */
static int
rtsw_winit(struct ifnet *ifp)
{
	struct rtsw_softc *sc = ifp->if_softc;
	int error = 0;

	if ((sc->sc_ec.ec_if.if_flags & IFF_RUNNING) == 0)
		error = rtsw_init(&sc->sc_ec.ec_if);
	if (error == 0)
		ifp->if_flags |= IFF_RUNNING;
	return error;
}

static void
rtsw_wstop(struct ifnet *ifp, int disable)
{

	ifp->if_flags &= ~IFF_RUNNING;
	IFQ_PURGE(&ifp->if_snd);
}

/*
 * Switch tables (VLAN, interface, ...) of this RTL865xC-style core are
 * readable at 0xbb000000 + (type << 16) + index * 32 but only written
 * through the table access registers: data in TCR0.., the entry address
 * in SWTAA, then a command in SWTACR.
 */
static int
rtsw_table_write(bus_addr_t addr, const uint32_t *w, int nwords)
{
	int i;

	for (i = 0; i < 100000 && (SWCORE_REG(RTSW_SWTACR) & 1); i++)
		continue;
	for (i = 0; i < 8; i++)
		SWCORE_REG(RTSW_TCR(i)) = i < nwords ? w[i] : 0;
	SWCORE_REG(RTSW_SWTAA) = addr;
	SWCORE_REG(RTSW_SWTACR) = SWTACR_START | SWTACR_FORCE;
	for (i = 0; i < 100000 && (SWCORE_REG(RTSW_SWTACR) & 1); i++)
		continue;
	return (SWCORE_REG(RTSW_SWTASR) & 1) ? EIO : 0;
}

/* VLAN entry word 0: member ports in bits 0-8, untagged ports in 9-17. */
#define	VLAN_MEMBERS(w)		((w) & 0x1ff)
#define	VLAN_UNTAG(w)		(((w) >> 9) & 0x1ff)
#define	VLAN_WORD(w, mem, untag) \
	(((w) & ~0x3ffffU) | ((mem) & 0x1ff) | (((untag) & 0x1ff) << 9))

static void
rtsw_set_pvid(int port, int vid)
{
	uint32_t v = SWCORE_REG(RTSW_PVCR(port));
	int sh = (port & 1) * 16;

	SWCORE_REG(RTSW_PVCR(port)) = (v & ~(0xfffU << sh)) | (vid << sh);
}

/*
 * Move one port into a VLAN of its own (LAN VLAN + 1), or (port -1) put
 * every port back into the LAN VLAN as the stock firmware left them.
 */
static int
rtsw_set_wanport(struct rtsw_softc *sc, int port)
{
	uint32_t lan = sc->sc_vlanword, wan;
	const int wvid = sc->sc_lanvid + 1;
	int error, s;

	if (port < -1 || port > 4 || (port >= 0 &&
	    (VLAN_MEMBERS(lan) & (1U << port)) == 0))
		return EINVAL;
	s = splnet();
	if (sc->sc_wanport >= 0)
		rtsw_set_pvid(sc->sc_wanport, sc->sc_lanvid);
	if (port >= 0) {
		const uint32_t bit = 1U << port;

		wan = VLAN_WORD(lan, bit, bit);
		lan = VLAN_WORD(lan, VLAN_MEMBERS(lan) & ~bit,
		    VLAN_UNTAG(lan) & ~bit);
		error = rtsw_table_write(RTSW_VLANADDR(wvid), &wan, 1);
		if (error == 0)
			error = rtsw_table_write(RTSW_VLANADDR(sc->sc_lanvid),
			    &lan, 1);
		if (error == 0)
			rtsw_set_pvid(port, wvid);
	} else {
		error = rtsw_table_write(RTSW_VLANADDR(sc->sc_lanvid),
		    &lan, 1);
	}
	if (error == 0)
		sc->sc_wanport = port;
	splx(s);
	aprint_normal_dev(sc->sc_dev, "WAN port %d: LAN VLAN %08x, WAN VLAN "
	    "%08x%s\n", port, RTSW_VLANTBL(sc->sc_lanvid), RTSW_VLANTBL(wvid),
	    error ? " (table write failed)" : "");
	return error;
}

static int
rtsw_sysctl_wanport(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct rtsw_softc *sc = node.sysctl_data;
	int port = sc->sc_wanport, error;

	node.sysctl_data = &port;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	return rtsw_set_wanport(sc, port);
}

static int
rtsw_sysctl_rxports(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct rtsw_softc *sc = node.sysctl_data;
	char *p = sc->sc_rxportstr;
	size_t left = sizeof(sc->sc_rxportstr);
	int i, n;

	for (i = 0; i < 8; i++) {
		n = snprintf(p, left, "%s%u", i ? " " : "", sc->sc_rxport[i]);
		if (n < 0 || (size_t)n >= left)
			break;
		p += n;
		left -= n;
	}
	node.sysctl_data = sc->sc_rxportstr;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

static void
rtsw_sysctl_setup(struct rtsw_softc *sc)
{
	const struct sysctlnode *rnode;

	if (sysctl_createv(NULL, 0, NULL, &rnode, 0, CTLTYPE_NODE,
	    device_xname(sc->sc_dev), SYSCTL_DESCR("switch CPU port"),
	    NULL, 0, NULL, 0, CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(NULL, 0, &rnode, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "wanport", SYSCTL_DESCR("switch port of the WAN interface (-1: none)"),
	    rtsw_sysctl_wanport, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(NULL, 0, &rnode, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "wanvtag", SYSCTL_DESCR("tx: WAN VLAN id in the packet header"),
	    NULL, 0, &sc->sc_wanvtag, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(NULL, 0, &rnode, NULL, CTLFLAG_READONLY, CTLTYPE_STRING,
	    "rxports", SYSCTL_DESCR("received frames per source port"),
	    rtsw_sysctl_rxports, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
}
