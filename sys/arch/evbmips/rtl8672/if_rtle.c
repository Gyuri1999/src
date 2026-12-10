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
 * Driver for the on-chip Fast Ethernet MAC of the Realtek RTL8672
 * (ZTE ZXHN H108N).
 *
 * This first version is deliberately simple.  It polls from a callout
 * instead of taking interrupts, so it does not depend on the interrupt
 * routing, which is only copied from the vendor kernel.  Descriptors and
 * packet buffers live in one physically contiguous block that is only
 * ever accessed through KSEG1, so the NIC and the CPU never disagree
 * because of the (write-back, Lexra-controlled) data cache; frames are
 * copied between those buffers and mbufs.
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
#include <evbmips/rtl8672/if_rtlereg.h>

#define	RTLE_NTXDESC	32		/* power of two */
#define	RTLE_NRXDESC	16		/* must match RTLE_RXRINGSZ = 0 */
#define	RTLE_BUFSZ	2048
#define	RTLE_TXMASK	(RTLE_NTXDESC - 1)
#define	RTLE_RXMASK	(RTLE_NRXDESC - 1)

/* Layout of the DMA block; the rings need 256-byte alignment. */
#define	RTLE_TXD_OFF	0
#define	RTLE_RXD_OFF	(RTLE_TXD_OFF + RTLE_NTXDESC * sizeof(struct rtle_desc))
#define	RTLE_TXB_OFF	2048
#define	RTLE_RXB_OFF	(RTLE_TXB_OFF + RTLE_NTXDESC * RTLE_BUFSZ)
#define	RTLE_DMASIZE	(RTLE_RXB_OFF + RTLE_NRXDESC * RTLE_BUFSZ)

#define	RTLE_MINFRAME	(ETHER_MIN_LEN - ETHER_CRC_LEN)		/* 60 */
#define	RTLE_MAXFRAME	(ETHER_MAX_LEN - ETHER_CRC_LEN)		/* 1514 */

struct rtle_softc {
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

	struct rtle_desc	*sc_txd;
	struct rtle_desc	*sc_rxd;

	int			sc_txhead;	/* oldest descriptor in flight */
	int			sc_txtail;	/* next descriptor to fill */
	int			sc_txcnt;	/* descriptors in flight */
	int			sc_rxtail;	/* next descriptor to check */

	int			sc_dbgticks;	/* bring-up diagnostics */
	int			sc_dbgprints;
};

/* Bring-up diagnostics on the console; to be removed once the MAC works. */
#define	RTLE_DEBUG	1
#define	RTLE_DBG_PERIOD	200		/* ticks between periodic dumps */
#define	RTLE_DBG_MAX	8		/* periodic dumps per init */

#define	CSR_READ_1(sc, r)	bus_space_read_1((sc)->sc_st, (sc)->sc_sh, (r))
#define	CSR_READ_2(sc, r)	bus_space_read_2((sc)->sc_st, (sc)->sc_sh, (r))
#define	CSR_READ_4(sc, r)	bus_space_read_4((sc)->sc_st, (sc)->sc_sh, (r))
#define	CSR_WRITE_1(sc, r, v)	bus_space_write_1((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define	CSR_WRITE_2(sc, r, v)	bus_space_write_2((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define	CSR_WRITE_4(sc, r, v)	bus_space_write_4((sc)->sc_st, (sc)->sc_sh, (r), (v))

/* Address the NIC is given for an offset into the DMA block. */
#define	RTLE_DMAADDR(sc, off)	((uint32_t)MIPS_PHYS_TO_KSEG1((sc)->sc_pa + (off)))
#define	RTLE_KVA(sc, off)	((uint8_t *)((sc)->sc_va + (off)))

static int	rtle_match(device_t, cfdata_t, void *);
static void	rtle_attach(device_t, device_t, void *);

static int	rtle_init(struct ifnet *);
static void	rtle_stop(struct ifnet *, int);
static void	rtle_start(struct ifnet *);
static int	rtle_ioctl(struct ifnet *, u_long, void *);
static void	rtle_tick(void *);
static void	rtle_rxeof(struct rtle_softc *);
static void	rtle_txeof(struct rtle_softc *);
static void	rtle_reset(struct rtle_softc *);
static void	rtle_set_filter(struct rtle_softc *);
static void	rtle_phy_fixup(struct rtle_softc *);
static void	rtle_dump(struct rtle_softc *, const char *);
static int	rtle_mediachange(struct ifnet *);
static void	rtle_mediastatus(struct ifnet *, struct ifmediareq *);

CFATTACH_DECL_NEW(rtle, sizeof(struct rtle_softc),
    rtle_match, rtle_attach, NULL, NULL);

static int
rtle_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args *ma = aux;

	/*
	 * The generic evbmips cpu attachment matches anything on the
	 * mainbus with priority 1, so a plain match would lose to it and
	 * attach a phantom cpu1 instead of us.
	 */
	return strcmp(ma->ma_name, cf->cf_name) == 0 ? 10 : 0;
}

static void
rtle_attach(device_t parent, device_t self, void *aux)
{
	struct rtle_softc *sc = device_private(self);
	struct mainbus_attach_args *ma = aux;
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	static const uint8_t fallback[ETHER_ADDR_LEN] =
	    { 0x02, 0x00, 0x86, 0x72, 0x00, 0x01 };
	const char *note = "";
	uint32_t id0, id1;
	int error;

	sc->sc_dev = self;
	sc->sc_st = ma->ma_iot;
	sc->sc_dmat = ma->ma_dmat;

	if (bus_space_map(sc->sc_st, ma->ma_addr, RTLE_REGSIZE, 0,
	    &sc->sc_sh) != 0) {
		aprint_error(": can't map registers\n");
		return;
	}

	if (RTLE_DEBUG)
		rtle_dump(sc, "attach");

	/*
	 * The vendor firmware programmed the station address before we
	 * took over; read it before a reset gets a chance to clear it.
	 */
	id0 = CSR_READ_4(sc, RTLE_IDR0);
	id1 = CSR_READ_4(sc, RTLE_IDR1);
	sc->sc_enaddr[0] = id0 >> 24;
	sc->sc_enaddr[1] = id0 >> 16;
	sc->sc_enaddr[2] = id0 >> 8;
	sc->sc_enaddr[3] = id0;
	sc->sc_enaddr[4] = id1 >> 24;
	sc->sc_enaddr[5] = id1 >> 16;
	if ((id0 == 0 && (id1 >> 16) == 0) || (sc->sc_enaddr[0] & 0x01)) {
		/*
		 * Nothing usable.  The PRNG is not running yet at autoconf
		 * time (cprng_fast_init() comes after configure()), so use a
		 * fixed locally administered address instead.
		 */
		memcpy(sc->sc_enaddr, fallback, sizeof(sc->sc_enaddr));
		note = " (fallback)";
	}

	aprint_naive("\n");
	aprint_normal(": RTL8672 Fast Ethernet, address %s%s\n",
	    ether_sprintf(sc->sc_enaddr), note);

	/* Make sure nothing is being received into memory we don't own. */
	rtle_reset(sc);
	rtle_phy_fixup(sc);
	if (RTLE_DEBUG)
		rtle_dump(sc, "after reset");

	error = bus_dmamem_alloc(sc->sc_dmat, RTLE_DMASIZE, PAGE_SIZE, 0,
	    &sc->sc_seg, 1, &sc->sc_nseg, BUS_DMA_NOWAIT);
	if (error != 0 || sc->sc_nseg != 1) {
		aprint_error_dev(self, "can't allocate DMA memory (%d)\n",
		    error);
		goto fail;
	}
	sc->sc_pa = sc->sc_seg.ds_addr;
	sc->sc_va = MIPS_PHYS_TO_KSEG1(sc->sc_pa);
	sc->sc_txd = (struct rtle_desc *)RTLE_KVA(sc, RTLE_TXD_OFF);
	sc->sc_rxd = (struct rtle_desc *)RTLE_KVA(sc, RTLE_RXD_OFF);

	callout_init(&sc->sc_tick, 0);
	callout_setfunc(&sc->sc_tick, rtle_tick, sc);

	strlcpy(ifp->if_xname, device_xname(self), IFNAMSIZ);
	ifp->if_softc = sc;
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_ioctl = rtle_ioctl;
	ifp->if_start = rtle_start;
	ifp->if_init = rtle_init;
	ifp->if_stop = rtle_stop;
	IFQ_SET_MAXLEN(&ifp->if_snd, RTLE_NTXDESC * 2);
	IFQ_SET_READY(&ifp->if_snd);

	sc->sc_ec.ec_ifmedia = &sc->sc_media;
	ifmedia_init(&sc->sc_media, 0, rtle_mediachange, rtle_mediastatus);
	ifmedia_add(&sc->sc_media, IFM_ETHER | IFM_AUTO, 0, NULL);
	ifmedia_set(&sc->sc_media, IFM_ETHER | IFM_AUTO);

	if_attach(ifp);
	if_deferred_start_init(ifp, NULL);
	ether_ifattach(ifp, sc->sc_enaddr);
	return;

fail:
	bus_space_unmap(sc->sc_st, sc->sc_sh, RTLE_REGSIZE);
}

/*
 * Reset the MAC and leave it quiet: no DMA, no interrupts.
 */
static void
rtle_reset(struct rtle_softc *sc)
{
	int i;

	CSR_WRITE_2(sc, RTLE_IMR, 0);
	CSR_WRITE_4(sc, RTLE_IOCMD, 0);
	CSR_WRITE_1(sc, RTLE_CR, CR_RESET);
	for (i = 0; i < 1000; i++) {
		if ((CSR_READ_1(sc, RTLE_CR) & CR_RESET) == 0)
			break;
		DELAY(10);
	}
	if (i == 1000)
		aprint_error_dev(sc->sc_dev, "reset timed out\n");
	CSR_WRITE_1(sc, RTLE_CR, CR_RXCHKSUM);
	CSR_WRITE_2(sc, RTLE_ISR, 0xffff);
}

/*
 * The vendor writes these on every boot: a fix-up of the internal PHY
 * (page 3, register 9) and the LED configuration.
 */
static void
rtle_phy_fixup(struct rtle_softc *sc)
{

	CSR_WRITE_4(sc, RTLE_MIIAR, 0x841f0003);	/* page 3 */
	delay(5000);
	CSR_WRITE_4(sc, RTLE_MIIAR, 0x84093871);	/* reg 9 */
	delay(5000);
	CSR_WRITE_4(sc, RTLE_MIIAR, 0x841f0000);	/* back to page 0 */
	delay(5000);
	CSR_WRITE_4(sc, RTLE_LEDCR, 0x00047777);
	delay(5000);
}

static int
rtle_init(struct ifnet *ifp)
{
	struct rtle_softc *sc = ifp->if_softc;
	uint8_t *ea = sc->sc_enaddr;
	uint32_t eor;
	int i, s;

	s = splnet();
	rtle_stop(ifp, 0);

	/* Transmit ring: everything belongs to us. */
	for (i = 0; i < RTLE_NTXDESC; i++) {
		eor = (i == RTLE_NTXDESC - 1) ? DESC_EOR : 0;
		sc->sc_txd[i].d_dataptr =
		    RTLE_DMAADDR(sc, RTLE_TXB_OFF + i * RTLE_BUFSZ);
		sc->sc_txd[i].d_vlan = 0;
		sc->sc_txd[i].d_reserved = 0;
		sc->sc_txd[i].d_stslen = eor;
	}

	/* Receive ring: everything belongs to the NIC. */
	for (i = 0; i < RTLE_NRXDESC; i++) {
		eor = (i == RTLE_NRXDESC - 1) ? DESC_EOR : 0;
		sc->sc_rxd[i].d_dataptr =
		    RTLE_DMAADDR(sc, RTLE_RXB_OFF + i * RTLE_BUFSZ);
		sc->sc_rxd[i].d_vlan = 0;
		sc->sc_rxd[i].d_reserved = 0;
		sc->sc_rxd[i].d_stslen = DESC_OWN | eor | RTLE_BUFSZ;
	}
	wbflush();

	sc->sc_txhead = sc->sc_txtail = sc->sc_txcnt = 0;
	sc->sc_rxtail = 0;

	CSR_WRITE_4(sc, RTLE_RXFDP, RTLE_DMAADDR(sc, RTLE_RXD_OFF));
	CSR_WRITE_2(sc, RTLE_RXCDO, 0);
	CSR_WRITE_4(sc, RTLE_TXFDP, RTLE_DMAADDR(sc, RTLE_TXD_OFF));
	CSR_WRITE_2(sc, RTLE_TXCDO, 0);

	CSR_WRITE_4(sc, RTLE_IDR0, ((uint32_t)ea[0] << 24) |
	    ((uint32_t)ea[1] << 16) | ((uint32_t)ea[2] << 8) | ea[3]);
	CSR_WRITE_4(sc, RTLE_IDR1,
	    ((uint32_t)ea[4] << 24) | ((uint32_t)ea[5] << 16));
	rtle_set_filter(sc);

	CSR_WRITE_4(sc, RTLE_TCR, (TCR_IFG_DEFAULT << TCR_IFG_SHIFT) |
	    (TCR_MODE_NORMAL << TCR_MODE_SHIFT));
	CSR_WRITE_1(sc, RTLE_RXPSETHR, 8);
	CSR_WRITE_1(sc, RTLE_RXCPUDESC, RTLE_NRXDESC - 1);
	CSR_WRITE_1(sc, RTLE_RXRINGSZ, 0);		/* 16 descriptors */
	CSR_WRITE_1(sc, RTLE_MSR,
	    CSR_READ_1(sc, RTLE_MSR) & ~(MSR_TXFCE | MSR_RXFCE));
	CSR_WRITE_4(sc, RTLE_IOCMD, IOCMD_CONFIG);

	if (RTLE_DEBUG) {
		printf("%s: DMA block pa %#lx, tx ring %#x, rx ring %#x\n",
		    device_xname(sc->sc_dev), (u_long)sc->sc_pa,
		    RTLE_DMAADDR(sc, RTLE_TXD_OFF),
		    RTLE_DMAADDR(sc, RTLE_RXD_OFF));
		rtle_dump(sc, "init");
		sc->sc_dbgticks = 0;
		sc->sc_dbgprints = 0;
	}

	ifp->if_flags |= IFF_RUNNING;
	callout_schedule(&sc->sc_tick, 1);
	splx(s);

	return 0;
}

static void
rtle_stop(struct ifnet *ifp, int disable)
{
	struct rtle_softc *sc = ifp->if_softc;

	callout_stop(&sc->sc_tick);
	rtle_reset(sc);
	sc->sc_txcnt = 0;
	ifp->if_flags &= ~IFF_RUNNING;
}

static void
rtle_set_filter(struct rtle_softc *sc)
{
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	uint32_t rcr;

	/*
	 * No multicast hash filter is known, so take all multicast and let
	 * the stack sort it out.
	 */
	rcr = RCR_AB | RCR_AM | RCR_APM;
	if (ifp->if_flags & IFF_PROMISC)
		rcr |= RCR_AAP;
	CSR_WRITE_4(sc, RTLE_RCR, rcr);
}

static void
rtle_start(struct ifnet *ifp)
{
	struct rtle_softc *sc = ifp->if_softc;
	struct mbuf *m;
	uint8_t *buf;
	uint32_t eor;
	int i, len, queued = 0;

	if ((ifp->if_flags & IFF_RUNNING) == 0)
		return;

	rtle_txeof(sc);

	while (sc->sc_txcnt < RTLE_NTXDESC) {
		IFQ_DEQUEUE(&ifp->if_snd, m);
		if (m == NULL)
			break;

		len = m->m_pkthdr.len;
		if (len > RTLE_MAXFRAME) {
			m_freem(m);
			if_statinc(ifp, if_oerrors);
			continue;
		}

		i = sc->sc_txtail;
		buf = RTLE_KVA(sc, RTLE_TXB_OFF + i * RTLE_BUFSZ);
		m_copydata(m, 0, len, buf);
		if (len < RTLE_MINFRAME) {
			memset(buf + len, 0, RTLE_MINFRAME - len);
			len = RTLE_MINFRAME;
		}
		bpf_mtap(ifp, m, BPF_D_OUT);
		m_freem(m);

		/* The status word goes last: DESC_OWN hands it over. */
		eor = (i == RTLE_NTXDESC - 1) ? DESC_EOR : 0;
		wbflush();
		sc->sc_txd[i].d_stslen = DESC_OWN | DESC_FS | DESC_LS |
		    DESC_TXCMD | eor | len;

		sc->sc_txtail = (i + 1) & RTLE_TXMASK;
		sc->sc_txcnt++;
		queued++;
	}

	if (queued) {
		wbflush();
		CSR_WRITE_4(sc, RTLE_IOCMD,
		    CSR_READ_4(sc, RTLE_IOCMD) | IOCMD_TXPOLL);
	}
}

static void
rtle_txeof(struct rtle_softc *sc)
{
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	int i;

	while (sc->sc_txcnt > 0) {
		i = sc->sc_txhead;
		if (sc->sc_txd[i].d_stslen & DESC_OWN)
			break;
		if_statinc(ifp, if_opackets);
		sc->sc_txhead = (i + 1) & RTLE_TXMASK;
		sc->sc_txcnt--;
	}
}

static void
rtle_rxeof(struct rtle_softc *sc)
{
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	struct mbuf *m;
	uint32_t st, eor;
	int i, len, n;

	/* Clear "descriptor unavailable" and friends so reception resumes. */
	CSR_WRITE_2(sc, RTLE_ISR, 0xffff);

	for (n = 0; n < RTLE_NRXDESC; n++) {
		i = sc->sc_rxtail;
		st = sc->sc_rxd[i].d_stslen;
		if (st & DESC_OWN)
			break;

		len = (int)(st & DESC_LENMASK) - ETHER_CRC_LEN;
		if (len < ETHER_HDR_LEN || len > RTLE_MAXFRAME) {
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
		/* keep the IP header 4-byte aligned: no unaligned loads here */
		m->m_data += ETHER_ALIGN;
		memcpy(mtod(m, void *),
		    RTLE_KVA(sc, RTLE_RXB_OFF + i * RTLE_BUFSZ), len);
		m->m_pkthdr.len = m->m_len = len;
		m_set_rcvif(m, ifp);
		if_percpuq_enqueue(ifp->if_percpuq, m);

	next:
		/* give the descriptor back to the NIC */
		eor = (i == RTLE_NRXDESC - 1) ? DESC_EOR : 0;
		sc->sc_rxd[i].d_stslen = DESC_OWN | eor | RTLE_BUFSZ;
		wbflush();
		CSR_WRITE_1(sc, RTLE_RXCPUDESC, i);
		sc->sc_rxtail = (i + 1) & RTLE_RXMASK;
	}
}

static void
rtle_tick(void *arg)
{
	struct rtle_softc *sc = arg;
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	int s;

	s = splnet();
	/* before rtle_rxeof() clears ISR, so the dump shows what accumulated */
	if (RTLE_DEBUG && sc->sc_dbgprints < RTLE_DBG_MAX &&
	    ++sc->sc_dbgticks >= RTLE_DBG_PERIOD) {
		sc->sc_dbgticks = 0;
		sc->sc_dbgprints++;
		rtle_dump(sc, "tick");
		printf("%s: txd0=%08x rxd0=%08x txcnt=%d head=%d tail=%d "
		    "rxtail=%d\n", device_xname(sc->sc_dev),
		    sc->sc_txd[0].d_stslen, sc->sc_rxd[0].d_stslen,
		    sc->sc_txcnt, sc->sc_txhead, sc->sc_txtail, sc->sc_rxtail);
	}
	rtle_rxeof(sc);
	rtle_txeof(sc);
	if (!IFQ_IS_EMPTY(&ifp->if_snd))
		rtle_start(ifp);
	splx(s);

	if (ifp->if_flags & IFF_RUNNING)
		callout_schedule(&sc->sc_tick, 1);
}

static int
rtle_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	struct rtle_softc *sc = ifp->if_softc;
	int s, error;

	s = splnet();
	error = ether_ioctl(ifp, cmd, data);
	if (error == ENETRESET) {
		/* flags or multicast list changed */
		if (ifp->if_flags & IFF_RUNNING)
			rtle_set_filter(sc);
		error = 0;
	}
	splx(s);

	return error;
}

static int
rtle_mediachange(struct ifnet *ifp)
{

	/* Only autonegotiation is supported. */
	return 0;
}

static void
rtle_mediastatus(struct ifnet *ifp, struct ifmediareq *ifmr)
{
	struct rtle_softc *sc = ifp->if_softc;
	uint8_t msr;

	ifmr->ifm_status = IFM_AVALID;
	ifmr->ifm_active = IFM_ETHER;

	msr = CSR_READ_1(sc, RTLE_MSR);
	if (msr & MSR_LINK) {
		ifmr->ifm_status |= IFM_ACTIVE;
		ifmr->ifm_active |= (msr & MSR_SP100) ? IFM_100_TX : IFM_10_T;
	} else
		ifmr->ifm_active |= IFM_NONE;
}

static void
rtle_dump(struct rtle_softc *sc, const char *where)
{

	printf("%s: [%s] CR=%02x MSR=%02x IMR=%04x ISR=%04x IOCMD=%08x\n",
	    device_xname(sc->sc_dev), where,
	    CSR_READ_1(sc, RTLE_CR), CSR_READ_1(sc, RTLE_MSR),
	    CSR_READ_2(sc, RTLE_IMR), CSR_READ_2(sc, RTLE_ISR),
	    CSR_READ_4(sc, RTLE_IOCMD));
	printf("%s:   RCR=%08x TCR=%08x TXFDP=%08x TXCDO=%04x "
	    "RXFDP=%08x RXCDO=%04x\n", device_xname(sc->sc_dev),
	    CSR_READ_4(sc, RTLE_RCR), CSR_READ_4(sc, RTLE_TCR),
	    CSR_READ_4(sc, RTLE_TXFDP), CSR_READ_2(sc, RTLE_TXCDO),
	    CSR_READ_4(sc, RTLE_RXFDP), CSR_READ_2(sc, RTLE_RXCDO));
	printf("%s:   RXRING=%02x RXCPU=%02x IDR=%08x:%08x MIIAR=%08x\n",
	    device_xname(sc->sc_dev),
	    CSR_READ_1(sc, RTLE_RXRINGSZ), CSR_READ_1(sc, RTLE_RXCPUDESC),
	    CSR_READ_4(sc, RTLE_IDR0), CSR_READ_4(sc, RTLE_IDR1),
	    CSR_READ_4(sc, RTLE_MIIAR));
}
