/*	$NetBSD$	*/

/*
 * bnw: Broadcom BCM43217 (and relatives) 802.11 N-PHY wireless, on an AI
 * (BCMA) backplane behind a PCIe host interface.
 *
 * Stage 1: map BAR0, check PMU/clocks, take the 802.11 core out of
 * reset through its AI wrapper and read the PHY and radio identification.
 * Stage 2 (after root is mounted): load the b43 microcode
 * (/libdata/firmware/bnw/ucode30_mimo.fw, cut from Broadcom's wl driver
 * with b43-fwcutter) into the core and start it.
 * Stage 3: hand the chip to the b43 PHY code (sys/external/gpl2/b43):
 * SPROM image, initial values, PHY and radio init, channel.
 * Stage 4: DMA rings, interrupt and a net80211 interface (station and
 * monitor mode).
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
#include <sys/callout.h>
#include <sys/device.h>
#include <sys/endian.h>
#include <sys/intr.h>
#include <sys/kernel.h>
#include <sys/mbuf.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/bpf.h>
#include <netinet/in.h>
#include <netinet/ip.h>

#include <net80211/ieee80211_var.h>
#include <net80211/ieee80211_amrr.h>

#include <mips/cache.h>
#include <mips/cpuregs.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcidevs.h>

#include <dev/firmload.h>

#include <external/gpl2/b43/bnw_phy.h>

#define	BNW_PCI_BAR0_WIN	0x80
#define	BNW_PCI_BAR0_WIN2	0xac	/* not 0x84: that is the BAR1 window */
#define	BNW_PCI_IRQMASK		0x94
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
#define	 AI_IOCTL_PHY_BW_20MHZ	0x0040	/* 20 MHz channel, 80 MHz PHY clock */
#define	 AI_IOCTL_GMODE		0x2000
#define	AI_IOST			0x500
#define	AI_RESETCTL		0x800
#define	 AI_RESETCTL_RESET	0x0001

/* 802.11 core */
#define	D11_MACCTL		0x120
#define	 D11_MACCTL_PSM_RUN	0x00000002
#define	 D11_MACCTL_PSM_JMP0	0x00000004
#define	 D11_MACCTL_IHR_EN	0x00000400
#define	 D11_MACCTL_GMODE	0x80000000
#define	D11_IRQ_REASON		0x128
#define	 D11_IRQ_MAC_SUSPENDED	0x00000001
#define	D11_IRQ_MASK		0x12c
#define	D11_SHM_CTL		0x160
#define	D11_SHM_DATA		0x164
#define	D11_SHM_DATA_UNAL	0x166
#define	D11_CLKCTLST		0x1e0
#define	 D11_CLKCTLST_FORCEHT	0x00000002
#define	 D11_CLKCTLST_PLLREQ	0x00000300	/* 802.11 + PHY PLL */
#define	 D11_CLKCTLST_HTAVAIL	0x00020000
#define	 D11_CLKCTLST_PLLST	0x03000000

/* shared memory routing */
#define	SHM_UCODE		0x0000
#define	SHM_SHARED		0x0001
#define	SHM_SCRATCH		0x0002
#define	SHM_AUTOINC_W		0x0100
#define	SHM_SH_UCODEREV		0x0000
#define	SHM_SH_UCODEPATCH	0x0002
#define	SHM_SH_UCODEDATE	0x0004
#define	SHM_SH_UCODETIME	0x0006

#define	BNW_FW_UCODE		"ucode30_mimo.fw"
#define	BNW_FW_INITVALS		"n16initvals30.fw"
#define	BNW_FW_BSINITVALS	"n16bsinitvals30.fw"
#define	BNW_FW_SPROM		"sprom.bin"
#define	 D11_MACCTL_SHM_EN	0x00000100
#define	 D11_MACCTL_INFRA	0x00020000
#define	D11_RADIO_CTL		0x3d8
#define	D11_RADIO_DATA		0x3da
#define	D11_PHY_VER		0x3e0

#define	BNW_NSLOTS		64
#define	BNW_NGROUPKEYS		4	/* chip key slots 0-3: default keys */
#define	BNW_NKEYS		(BNW_NGROUPKEYS + 50)
/*
 * Received A-MPDUs: at most 16 frames and 16 KB, a quarter of the receive
 * ring, and 8 us between the frames as in brcmsmac.
 */
#define	BNW_BA_RXWIN		16
#define	BNW_AMPDU_PARAMS	(1 | 6 << 2)
#define	BNW_NMCS		8	/* one spatial stream */
/* sent A-MPDUs */
#define	BNW_BA_TXWIN		64	/* window, a power of two */
#define	BNW_BA_TXMAX		32	/* frames in one */
#define	BNW_BA_TXQLEN		128	/* frames that wait for the window */
#define	BNW_BA_TXTRIES		10
#define	BNW_ALGO_AES		3	/* b43 B43_SEC_ALGO_AES */

/* copy of a chip key slot; the chip forgets them at every bnw_init() */
struct bnw_hwkey {
	bool		hk_used;	/* slot allocated */
	uint8_t		hk_algo;	/* 0: nothing in the chip */
	uint8_t		hk_key[16];
	uint8_t		hk_mac[IEEE80211_ADDR_LEN];
};

/* Block Ack agreement for what we send to a station */
struct bnw_txba {
	enum { BNW_BA_OFF, BNW_BA_ASKED, BNW_BA_ON } ba_state;
	uint8_t			ba_dialog, ba_tries;
	uint8_t			ba_wait;	/* seconds until the next try */
	uint8_t			ba_win;
	uint8_t			ba_inflight;	/* A-MPDUs in the ring */
	bool			ba_want;	/* there is traffic */
	bool			ba_bar, ba_tim;
	uint16_t		ba_gen;		/* counts agreements */
	uint16_t		ba_start, ba_next;	/* sequence numbers */
	struct mbuf		*ba_m[BNW_BA_TXWIN];
	uint8_t			ba_try[BNW_BA_TXWIN];
	uint8_t			ba_st[BNW_BA_TXWIN];
#define	BNW_BA_FREE	0
#define	BNW_BA_WAIT	1		/* to be sent */
#define	BNW_BA_SENT	2		/* in the ring */
#define	BNW_BA_DONE	3		/* but an earlier one is not */
	struct ifqueue		ba_txq;
};

struct bnw_node {
	struct ieee80211_node	bn_ni;		/* must be first */
	struct ieee80211_amrr_node bn_amn;
	uint8_t			bn_mcs;		/* 802.11n: transmit rate */
	uint8_t			bn_maxmcs;
	uint8_t			bn_htseq;	/* counts frames, for probes */
	/* by MCS: frames, those acknowledged at once, their share in 1/256 */
	uint16_t		bn_htcnt[8], bn_htok[8];
	uint16_t		bn_htprob[8];	/* 0: not known */
	struct bnw_txba		bn_ba;
	TAILQ_ENTRY(bnw_node)	bn_balist;	/* while BNW_BA_ON */
};

/*
 * Sets of receive gains, see bnw_nphy_rxgain().  Set 3 is better for a weak
 * access point; a strong one saturates the receiver with it (at -20 dBm
 * 0.7 Mb/s instead of 7).  The signal strength is only right with set 0.
 */
#define	BNW_RXGAIN_NEAR		0
#define	BNW_RXGAIN_FAR		3
#define	BNW_RXGAIN_AUTO		4	/* sysctl: choose between the two */
#define	BNW_RXGAIN_VENDOR	5	/* as the vendor driver: the default */
#define	BNW_RXGAIN_WEAK		(-38)	/* dBm: below, the far set */
#define	BNW_RXGAIN_STRONG	(-33)	/* dBm: from here on, back again */
#define	BNW_RXGAIN_FRAMES	5	/* to know the signal */
#define	BNW_RXGAIN_DEAF		3	/* s without them */
#define	BNW_RXGAIN_AGAIN	60	/* s between two looks */

struct bnw_softc {
	device_t		sc_dev;
	pci_chipset_tag_t	sc_pc;
	pcitag_t		sc_tag;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	bus_size_t		sc_size;
	int			sc_x16;		/* address fix for 16-bit */
	bool			sc_swap16;
	bool			sc_core_up;
	uint16_t		sc_fwrev, sc_fwpatch;
	uint32_t		sc_chipid;
	uint32_t		sc_win2;	/* backplane address of window 2 */
	uint8_t			sc_d11rev;
	struct bnw_phy		*sc_phy;
	bus_dma_tag_t		sc_dmat;

	struct ethercom		sc_ec;
#define	sc_if			sc_ec.ec_if
	struct ieee80211com	sc_ic;
	int			(*sc_newstate)(struct ieee80211com *,
				    enum ieee80211_state, int);
	/*
	 * bnw1: an access point next to bnw0 as a station (repeater), on
	 * the channel and with the address of bnw0.  sc_apon: it is on the
	 * air, that is, both are in the RUN state.
	 */
	struct ethercom		sc_apec;
#define	sc_apif			sc_apec.ec_if
	struct ieee80211com	sc_apic;
	bool			sc_apon;
	pci_intr_handle_t	sc_pih;
	bool			sc_intr_ok;
	void			*sc_ih;
	void			*sc_sih;
	struct callout		sc_scan_ch;
	struct callout		sc_tick_ch;
	bool			sc_running;
	u_int			sc_nstray;
	int			sc_curchan;
	bus_dma_segment_t	sc_rxseg, sc_txseg, sc_mcseg;
	uint8_t			*sc_rxkva, *sc_txkva, *sc_mckva;
	/* multicast FIFO: frames the chip sends after a DTIM beacon */
	int			sc_mcidx, sc_mcused;
	bool			sc_mcbusy[BNW_NSLOTS];
	u_int			sc_nmcast, sc_mcdrop;
	int			sc_rxidx;
	int			sc_txidx, sc_txused, sc_tx_timer;
	bool			sc_txbusy[BNW_NSLOTS], sc_txnoack[BNW_NSLOTS];
	struct ieee80211_node	*sc_txni[BNW_NSLOTS];
	bool			sc_txrc[BNW_NSLOTS];	/* counts for AMRR */
	int8_t			sc_txmcs[BNW_NSLOTS];	/* -1: not 802.11n */
	uint8_t			sc_txagg[BNW_NSLOTS];	/* in an A-MPDU */
#define	BNW_AGG_MORE	1
#define	BNW_AGG_LAST	2
	uint16_t		sc_txseq[BNW_NSLOTS], sc_txgen[BNW_NSLOTS];
	TAILQ_HEAD(, bnw_node)	sc_balist;
	int			sc_ampdutx;	/* sysctl */
	struct {
		u_int		asked, agreed, refused;
		u_int		ampdus, frames, again, lost;
		u_int		noba, supr, bar, qdrop, nostat;
	} sc_bs;
	/* 802.11n; frames sent, sent without a retry, received, by MCS */
	int			sc_ht, sc_htmcs;	/* sysctl */
	int			sc_httest;	/* sysctl, BNW_HTTEST_* */
	u_int			sc_nmcstx[BNW_NMCS], sc_nmcsok[BNW_NMCS];
	u_int			sc_nmcsrx[BNW_NMCS * 2 + 1];
	/* station: data frames to us by rate code of the PLCP header */
	u_int			sc_nstarx[2][16], sc_nstaretry[2][16];
	int			sc_rxgain;	/* set of receive gains */
	bool			sc_rxgain_done;	/* it is in the chip */
	bool			sc_rxmanual;	/* set by sysctl, stays */
	bool			sc_rxfar;	/* far set chosen for this AP */
	int			sc_rxwait;	/* s until the next look */
	int			sc_rxlook;	/* s of this look */
	int			sc_rxsum, sc_rxn;	/* signal, set 0 */
	time_t			sc_lastap;	/* last frame of our access point */
	u_int			sc_naplost;	/* times it was gone */
	int			sc_starate;	/* highest rate, Mb/s; 0 = all */
	int			sc_stacap;	/* BNW_STACAP_*, HT capabilities */
	int			sc_txset;	/* BNW_TXSET_* */
	u_int			sc_namsdu;
	u_int			sc_nrxform[6];	/* bnw_rxforms */
	int			sc_rxdbm;	/* last frame of a station */
	int			sc_rxchain[2];	/* the same for each chain */
	int			sc_txant;	/* BNW_TXANT_*, sysctl */
	int			sc_txpower;	/* limit in dBm, 0 = none */
	int			sc_regaddr;	/* sysctl, bring-up aid */
	struct sysctllog	*sc_sysctllog;
	struct ieee80211_amrr	sc_amrr;
	struct bnw_hwkey	sc_hwkey[BNW_NKEYS];
	u_int			sc_nrxnodec;
	u_int			sc_txmax, sc_txfull;	/* debug */
	u_int			sc_amrrtick;
	u_int			sc_nintr, sc_nrx, sc_ntx, sc_ntxack;
	int			sc_dbgtick;
	int			sc_txcal;
	int			sc_txcalchan;	/* calibrated for this channel */
	struct mbuf		*sc_beacon;	/* access point mode */
	struct ieee80211com	*sc_bcnic;	/* whose beacon it is */
	struct ieee80211_beacon_offsets sc_bo;
	bool			sc_beacon_dirty;
	void			(*sc_set_tim)(struct ieee80211_node *, int);
};

static int	bnw_match(device_t, cfdata_t, void *);
static void	bnw_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(bnw, sizeof(struct bnw_softc),
    bnw_match, bnw_attach, NULL, NULL);

static void	bnw_ap_on(struct bnw_softc *);
static void	bnw_ap_off(struct bnw_softc *);
static int	bnw_ap_init(struct ifnet *);
static void	bnw_ap_stop(struct ifnet *, int);

static inline struct ieee80211com *
bnw_ifp2ic(struct bnw_softc *sc, const struct ifnet *ifp)
{
	return ifp == &sc->sc_apif ? &sc->sc_apic : &sc->sc_ic;
}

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

/* 802.11 core registers and backplane access for the PHY code */
uint16_t
bnw_reg_read2(void *v, uint16_t o)
{
	return bnw_rd2(v, BNW_WIN1 + o);
}

void
bnw_reg_write2(void *v, uint16_t o, uint16_t val)
{
	bnw_wr2(v, BNW_WIN1 + o, val);
}

uint32_t
bnw_reg_read4(void *v, uint16_t o)
{
	return bnw_rd4(v, BNW_WIN1 + o);
}

void
bnw_reg_write4(void *v, uint16_t o, uint32_t val)
{
	bnw_wr4(v, BNW_WIN1 + o, val);
}

static bus_size_t
bnw_win2(struct bnw_softc *sc, uint32_t addr)
{
	const uint32_t base = addr & ~0xfffU;

	if (sc->sc_win2 != base) {
		pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN2, base);
		sc->sc_win2 = base;
	}
	return BNW_WIN2 + (addr & 0xfff);
}

uint32_t
bnw_bp_read4(void *v, uint32_t addr)
{
	struct bnw_softc *sc = v;

	return bnw_rd4(sc, bnw_win2(sc, addr));
}

void
bnw_bp_write4(void *v, uint32_t addr, uint32_t val)
{
	struct bnw_softc *sc = v;

	bnw_wr4(sc, bnw_win2(sc, addr), val);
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
	    AI_IOCTL_PHY_BW_20MHZ | AI_IOCTL_GMODE;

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

static void
bnw_shm_ctl(struct bnw_softc *sc, uint16_t routing, uint16_t off)
{
	bnw_wr4(sc, D11_SHM_CTL, ((uint32_t)routing << 16) | off);
}

static uint16_t
bnw_shm_read2(struct bnw_softc *sc, uint16_t routing, uint16_t off)
{
	if (routing == SHM_SHARED) {
		if (off & 3) {
			bnw_shm_ctl(sc, routing, off >> 2);
			return bnw_rd2(sc, D11_SHM_DATA_UNAL);
		}
		off >>= 2;
	}
	bnw_shm_ctl(sc, routing, off);
	return bnw_rd2(sc, D11_SHM_DATA);
}

static void
bnw_shm_write2(struct bnw_softc *sc, uint16_t routing, uint16_t off,
    uint16_t v)
{
	if (routing == SHM_SHARED) {
		if (off & 3) {
			bnw_shm_ctl(sc, routing, off >> 2);
			bnw_wr2(sc, D11_SHM_DATA_UNAL, v);
			return;
		}
		off >>= 2;
	}
	bnw_shm_ctl(sc, routing, off);
	bnw_wr2(sc, D11_SHM_DATA, v);
}

/* A b43 firmware file: 8 byte header, then big-endian words. */
struct bnw_fw_hdr {
	uint8_t		type;		/* 'u' ucode, 'p' pcm, 'i' initvals */
	uint8_t		ver;		/* 1 */
	uint8_t		pad[2];
	uint32_t	size;		/* big-endian; bytes for 'u' */
} __packed;

static int
bnw_fw_load(struct bnw_softc *sc, const char *name, char type,
    uint8_t **bufp, size_t *lenp)
{
	firmware_handle_t fh;
	struct bnw_fw_hdr *h;
	uint8_t *buf;
	size_t len;
	int error;

	if ((error = firmware_open("bnw", name, &fh)) != 0) {
		aprint_error_dev(sc->sc_dev, "can't open firmware %s (%d)\n",
		    name, error);
		return error;
	}
	len = firmware_get_size(fh);
	if (len <= sizeof(*h) || len > 1024 * 1024) {
		firmware_close(fh);
		return EINVAL;
	}
	buf = firmware_malloc(len);
	error = firmware_read(fh, 0, buf, len);
	firmware_close(fh);
	h = (struct bnw_fw_hdr *)buf;
	if (error == 0 && (h->type != type || h->ver != 1 ||
	    (type == 'u' && (be32toh(h->size) != len - sizeof(*h) ||
	    (len & 3) != 0)))) {
		aprint_error_dev(sc->sc_dev, "firmware %s: bad header\n", name);
		error = EINVAL;
	}
	if (error != 0) {
		firmware_free(buf, len);
		return error;
	}
	*bufp = buf;
	*lenp = len;
	return 0;
}

/* As Linux b43_upload_microcode(). */
static int
bnw_ucode_start(struct bnw_softc *sc)
{
	uint8_t *fw;
	size_t fwlen, n;
	uint32_t macctl, irq = 0;
	uint16_t date, time;
	int error, i;

	if ((error = bnw_fw_load(sc, BNW_FW_UCODE, 'u', &fw, &fwlen)) != 0)
		return error;

	/* fast clock, PLLs for MAC and PHY */
	bnw_wr4(sc, D11_CLKCTLST, bnw_rd4(sc, D11_CLKCTLST) |
	    D11_CLKCTLST_FORCEHT | D11_CLKCTLST_PLLREQ);
	for (i = 0; i < 1500; i++) {
		if ((bnw_rd4(sc, D11_CLKCTLST) & (D11_CLKCTLST_HTAVAIL |
		    D11_CLKCTLST_PLLST)) == (D11_CLKCTLST_HTAVAIL |
		    D11_CLKCTLST_PLLST))
			break;
		delay(10);
	}
	aprint_normal_dev(sc->sc_dev, "d11 clkctlst 0x%08x\n",
	    bnw_rd4(sc, D11_CLKCTLST));

	bnw_wr4(sc, D11_IRQ_MASK, 0);
	macctl = bnw_rd4(sc, D11_MACCTL);
	macctl &= ~D11_MACCTL_PSM_RUN;
	macctl |= D11_MACCTL_GMODE | D11_MACCTL_IHR_EN | D11_MACCTL_SHM_EN |
	    D11_MACCTL_INFRA | D11_MACCTL_PSM_JMP0;
	bnw_wr4(sc, D11_MACCTL, macctl);

	for (i = 0; i < 64; i++)
		bnw_shm_write2(sc, SHM_SCRATCH, i, 0);
	for (i = 0; i < 4096; i += 2)
		bnw_shm_write2(sc, SHM_SHARED, i, 0);

	bnw_shm_ctl(sc, SHM_UCODE | SHM_AUTOINC_W, 0);
	for (n = sizeof(struct bnw_fw_hdr); n < fwlen; n += 4) {
		bnw_wr4(sc, D11_SHM_DATA, be32dec(fw + n));
		delay(10);
	}
	firmware_free(fw, fwlen);

	bnw_wr4(sc, D11_IRQ_REASON, 0xffffffff);
	macctl = bnw_rd4(sc, D11_MACCTL);
	bnw_wr4(sc, D11_MACCTL,
	    (macctl & ~D11_MACCTL_PSM_JMP0) | D11_MACCTL_PSM_RUN);

	for (i = 0; i < 100; i++) {
		irq = bnw_rd4(sc, D11_IRQ_REASON);
		if (irq == D11_IRQ_MAC_SUSPENDED)
			break;
		delay(10000);
	}
	if (irq != D11_IRQ_MAC_SUSPENDED) {
		aprint_error_dev(sc->sc_dev, "microcode does not respond "
		    "(irq reason 0x%08x, macctl 0x%08x)\n", irq,
		    bnw_rd4(sc, D11_MACCTL));
		macctl = bnw_rd4(sc, D11_MACCTL);
		bnw_wr4(sc, D11_MACCTL,
		    (macctl & ~D11_MACCTL_PSM_RUN) | D11_MACCTL_PSM_JMP0);
		return ENXIO;
	}
	(void)bnw_rd4(sc, D11_IRQ_REASON);

	sc->sc_fwrev = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODEREV);
	sc->sc_fwpatch = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODEPATCH);
	date = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODEDATE);
	time = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODETIME);
	aprint_normal_dev(sc->sc_dev, "microcode %u.%u (20%02u-%02u-%02u "
	    "%02u:%02u:%02u) running after %d ms\n", sc->sc_fwrev,
	    sc->sc_fwpatch, (date >> 12) & 0xf, (date >> 8) & 0xf,
	    date & 0xff, (time >> 11) & 0x1f, (time >> 5) & 0x3f,
	    time & 0x1f, i * 10);
	return 0;
}

/* a file without b43 header (the SPROM image) */
static int
bnw_file_load(struct bnw_softc *sc, const char *name, uint8_t **bufp,
    size_t *lenp)
{
	firmware_handle_t fh;
	int error;

	if ((error = firmware_open("bnw", name, &fh)) != 0) {
		aprint_error_dev(sc->sc_dev, "can't open %s (%d)\n", name,
		    error);
		return error;
	}
	*lenp = firmware_get_size(fh);
	if (*lenp == 0 || *lenp > 4096) {
		firmware_close(fh);
		return EINVAL;
	}
	*bufp = firmware_malloc(*lenp);
	error = firmware_read(fh, 0, *bufp, *lenp);
	firmware_close(fh);
	if (error != 0)
		firmware_free(*bufp, *lenp);
	return error;
}

/*
 * Network interface.
 *
 * Receive: one 64-bit DMA ring on FIFO 0.  Each buffer gets the receive
 * header of firmware >= 598, then at offset 38 (plus 2 if the header
 * says so) the PLCP header and the frame with its FCS.
 * Transmit: one ring on FIFO 1; each buffer holds the 118 byte transmit
 * header, as Linux b43_generate_txhdr() fills it, and the frame.
 * Both use fixed uncached buffers and copy, which is slow but simple.
 * PCI DMA addresses are physical addresses; the high address word is
 * 0x80000000 (client mode translation).
 */
#define	D11_DMA0_REASON		0x020
#define	D11_IRQ_REASON		0x128
#define	D11_IRQ_MASK		0x12c
#define	 D11_IRQ_DMA		0x00008000
#define	 D11_IRQ_TX_OK		0x20000000
#define	 BNW_IRQ_MASK		(D11_IRQ_DMA | D11_IRQ_TX_OK | 0x00000040)
#define	D11_XMITSTAT0		0x170
#define	D11_XMITSTAT1		0x174

#define	D11_DMA_RX		0x200		/* FIFO 0 */
#define	D11_DMA_TX		0x240		/* FIFO 1 */
#define	D11_DMA_MC		0x300		/* FIFO 4: after DTIM */
#define	DMA64_TXCTL		0x00
#define	DMA64_TXINDEX		0x04
#define	DMA64_TXRINGLO		0x08
#define	DMA64_TXRINGHI		0x0c
#define	DMA64_TXSTATUS		0x10
#define	DMA64_RXCTL		0x20
#define	DMA64_RXINDEX		0x24
#define	DMA64_RXRINGLO		0x28
#define	DMA64_RXRINGHI		0x2c
#define	DMA64_RXSTATUS		0x30
#define	 DMA64_ENABLE		0x00000001
#define	 DMA64_PARITYDIS	0x00000800
#define	 DMA64_STATE		0xf0000000
#define	DMA64_CTL0_TABLEEND	0x10000000
#define	DMA64_CTL0_IRQ		0x20000000
#define	DMA64_CTL0_FRAMEEND	0x40000000
#define	DMA64_CTL0_FRAMESTART	0x80000000
#define	DMA64_ADDRHI_CMT	0x80000000

#define	BNW_RINGSIZE		8192
#define	BNW_BUFSIZE		4096
#define	BNW_DMASIZE		(BNW_RINGSIZE + BNW_NSLOTS * BNW_BUFSIZE)
#define	BNW_RX_FRAMEOFF		38
#define	BNW_RXH_MACSTAT		16
#define	 BNW_RXH_FCSERR		0x1
#define	 BNW_RXH_PADDING	0x4
#define	 BNW_RXH_DEC		0x8	/* decryption attempted */
#define	 BNW_RXH_DECERR		0x10
#define	BNW_RXH_MACTIME		20

/*
 * hw.bnw0.stacap: what we say about ourselves when we join a network.  The
 * low 16 bits are the HT capabilities.
 */
#define	BNW_STACAP_HT		0x0ffff
#define	BNW_STACAP_2STREAMS	0x10000
#define	BNW_STACAP_LONGPRE	0x20000	/* no short 802.11b preamble */
#define	BNW_STACAP_ALL		0x3ffff

/* forms of received frames that hw.bnw0.htstats counts */
static const char * const bnw_rxforms[] =
    { "sgi", "stbc", "ldpc", "wide", "type3", "shortpre" };
#define	BNW_PLCP_LEN		6
#define	BNW_TXH_LEN		118
#define	BNW_TXH_AMPDU_FIRST	0x0200		/* in the first word */
#define	BNW_TXH_AMPDU_MIDDLE	0x0400
#define	BNW_TXH_AMPDU_LAST	0x0600		/* also a single frame */
#define	BNW_TX_COOKIE		0x2000		/* (FIFO + 1) << 12 */
#define	BNW_MC_COOKIE		0x5000

#define	BNW_BUF(kva, i)		((kva) + BNW_RINGSIZE + (i) * BNW_BUFSIZE)

static void	bnw_start(struct ifnet *);
static void	bnw_stop(struct ifnet *, int);
static void	bnw_beacon_upload(struct bnw_softc *);
static void	bnw_ba_run(struct bnw_softc *);
static void	bnw_ba_tick(struct bnw_softc *, struct bnw_node *);
static void	bnw_ba_txdone(struct bnw_softc *, int, bool, int, uint64_t);

static int
bnw_dma_alloc(struct bnw_softc *sc, bus_dma_segment_t *seg, uint8_t **kvap)
{
	void *kva;
	int rseg, error;

	if ((error = bus_dmamem_alloc(sc->sc_dmat, BNW_DMASIZE, BNW_RINGSIZE,
	    0, seg, 1, &rseg, BUS_DMA_NOWAIT)) != 0)
		return error;
	if ((error = bus_dmamem_map(sc->sc_dmat, seg, 1, BNW_DMASIZE, &kva,
	    BUS_DMA_NOWAIT | BUS_DMA_COHERENT)) != 0) {
		bus_dmamem_free(sc->sc_dmat, seg, rseg);
		return error;
	}
	mips_dcache_wbinv_range(MIPS_PHYS_TO_KSEG0(seg->ds_addr), BNW_DMASIZE);
	memset(kva, 0, BNW_DMASIZE);
	*kvap = kva;
	return 0;
}

static void
bnw_dma_stop(struct bnw_softc *sc)
{
	int i;

	bnw_reg_write4(sc, D11_DMA_RX + DMA64_RXCTL, 0);
	bnw_reg_write4(sc, D11_DMA_TX + DMA64_TXCTL, 0);
	bnw_reg_write4(sc, D11_DMA_MC + DMA64_TXCTL, 0);
	for (i = 0; i < 100; i++) {
		if ((bnw_reg_read4(sc, D11_DMA_RX + DMA64_RXSTATUS) &
		    DMA64_STATE) == 0 &&
		    (bnw_reg_read4(sc, D11_DMA_TX + DMA64_TXSTATUS) &
		    DMA64_STATE) == 0 &&
		    (bnw_reg_read4(sc, D11_DMA_MC + DMA64_TXSTATUS) &
		    DMA64_STATE) == 0)
			break;
		delay(100);
	}
}

static void
bnw_dma_start(struct bnw_softc *sc)
{
	uint32_t *d;
	int i;

	bnw_dma_stop(sc);

	d = (uint32_t *)sc->sc_rxkva;
	for (i = 0; i < BNW_NSLOTS; i++) {
		d[i * 4 + 0] = htole32(i == BNW_NSLOTS - 1 ?
		    DMA64_CTL0_TABLEEND : 0);
		d[i * 4 + 1] = htole32(BNW_BUFSIZE);
		d[i * 4 + 2] = htole32(sc->sc_rxseg.ds_addr + BNW_RINGSIZE +
		    i * BNW_BUFSIZE);
		d[i * 4 + 3] = htole32(DMA64_ADDRHI_CMT);
		memset(BNW_BUF(sc->sc_rxkva, i), 0, 32);
	}
	sc->sc_rxidx = 0;
	bnw_reg_write4(sc, D11_DMA_RX + DMA64_RXCTL, (BNW_RX_FRAMEOFF << 1) |
	    DMA64_ENABLE | DMA64_PARITYDIS);
	bnw_reg_write4(sc, D11_DMA_RX + DMA64_RXRINGLO, sc->sc_rxseg.ds_addr);
	bnw_reg_write4(sc, D11_DMA_RX + DMA64_RXRINGHI, DMA64_ADDRHI_CMT);
	/*
	 * The index register names the first descriptor the chip may not
	 * use.  Keep it one behind sc_rxidx, so that a full ring (chip
	 * stopped at index - 1) is never taken for an empty one.
	 */
	bnw_reg_write4(sc, D11_DMA_RX + DMA64_RXINDEX, (BNW_NSLOTS - 1) * 16);

	memset(sc->sc_txkva, 0, BNW_RINGSIZE);
	sc->sc_txidx = sc->sc_txused = 0;
	bnw_reg_write4(sc, D11_DMA_TX + DMA64_TXCTL, DMA64_ENABLE |
	    DMA64_PARITYDIS);
	bnw_reg_write4(sc, D11_DMA_TX + DMA64_TXRINGLO, sc->sc_txseg.ds_addr);
	bnw_reg_write4(sc, D11_DMA_TX + DMA64_TXRINGHI, DMA64_ADDRHI_CMT);

	memset(sc->sc_mckva, 0, BNW_RINGSIZE);
	sc->sc_mcidx = sc->sc_mcused = 0;
	memset(sc->sc_mcbusy, 0, sizeof(sc->sc_mcbusy));
	bnw_reg_write4(sc, D11_DMA_MC + DMA64_TXCTL, DMA64_ENABLE |
	    DMA64_PARITYDIS);
	bnw_reg_write4(sc, D11_DMA_MC + DMA64_TXRINGLO, sc->sc_mcseg.ds_addr);
	bnw_reg_write4(sc, D11_DMA_MC + DMA64_TXRINGHI, DMA64_ADDRHI_CMT);
}

static void
bnw_set_chan(struct bnw_softc *sc, struct ieee80211_channel *c)
{
	struct ieee80211com *ic = &sc->sc_ic;
	int chan;

	if (c == NULL || c == IEEE80211_CHAN_ANYC)
		return;
	chan = ieee80211_chan2ieee(ic, c);
	if (chan < 1 || chan > 14 || chan == sc->sc_curchan)
		return;
	if (bnw_phy_set_channel(sc->sc_phy, chan) != 0)
		aprint_error_dev(sc->sc_dev, "can't set channel %d\n", chan);
	else
		sc->sc_curchan = chan;
}

/*
 * Station and access point at once: whose frame is it?  Both have the same
 * address, so go by the direction and by the sender.
 */
static struct ieee80211com *
bnw_rx_ic(struct bnw_softc *sc, const struct ieee80211_frame_min *wh)
{
	const uint8_t type = wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK;

	if (!sc->sc_apon)
		return &sc->sc_ic;
	if (type == IEEE80211_FC0_TYPE_DATA) {
		switch (wh->i_fc[1] & IEEE80211_FC1_DIR_MASK) {
		case IEEE80211_FC1_DIR_TODS:
			return &sc->sc_apic;
		case IEEE80211_FC1_DIR_FROMDS:
			return &sc->sc_ic;
		}
	} else if (type == IEEE80211_FC0_TYPE_MGT) {
		switch (wh->i_fc[0] & IEEE80211_FC0_SUBTYPE_MASK) {
		case IEEE80211_FC0_SUBTYPE_ASSOC_REQ:
		case IEEE80211_FC0_SUBTYPE_REASSOC_REQ:
		case IEEE80211_FC0_SUBTYPE_PROBE_REQ:
			return &sc->sc_apic;
		case IEEE80211_FC0_SUBTYPE_ASSOC_RESP:
		case IEEE80211_FC0_SUBTYPE_REASSOC_RESP:
		case IEEE80211_FC0_SUBTYPE_PROBE_RESP:
		case IEEE80211_FC0_SUBTYPE_BEACON:
			return &sc->sc_ic;
		}
	}
	return IEEE80211_ADDR_EQ(wh->i_addr2, sc->sc_ic.ic_bss->ni_bssid) ?
	    &sc->sc_ic : &sc->sc_apic;
}

/* Index of a received rate: 0 to 3 are the CCK rates, or the OFDM code. */
static int
bnw_plcp_code(int ofdm, uint8_t plcp)
{
	if (ofdm)
		return plcp & 0xf;
	return plcp == 0x0a ? 0 : plcp == 0x14 ? 1 : plcp == 0x37 ? 2 : 3;
}

static void
bnw_rxeof(struct bnw_softc *sc)
{
	struct ieee80211com *ic;
	struct ifnet *ifp = &sc->sc_if;
	struct ieee80211_node *ni;
	struct mbuf *m;
	uint32_t macst;
	uint8_t *b, fc0;
	int cur, len, flen, pad, i, rssi, align;

	cur = (bnw_reg_read4(sc, D11_DMA_RX + DMA64_RXSTATUS) & 0x1fff) / 16;
	if (cur >= BNW_NSLOTS)
		return;
	while (sc->sc_rxidx != cur) {
		b = BNW_BUF(sc->sc_rxkva, sc->sc_rxidx);
		len = le16dec(b);
		for (i = 0; len == 0 && i < 5; i++) {
			delay(2);
			len = le16dec(b);
		}
		macst = le32dec(b + BNW_RXH_MACSTAT);
		pad = (macst & BNW_RXH_PADDING) ? 2 : 0;
		flen = len - pad - BNW_PLCP_LEN;
		if (len == 0 || (macst & (BNW_RXH_FCSERR | BNW_RXH_DECERR)) ||
		    flen < (int)sizeof(struct ieee80211_frame_min) +
		    IEEE80211_CRC_LEN ||
		    len > BNW_BUFSIZE - BNW_RX_FRAMEOFF) {
			if_statinc(ifp, if_ierrors);
			goto next;
		}
		/*
		 * With "keep control frames" the chip also hands up every
		 * ACK, RTS and CTS; only PS-Poll and Block Ack Request are
		 * of use to net80211.
		 */
		fc0 = b[BNW_RX_FRAMEOFF + pad + BNW_PLCP_LEN];
		if ((fc0 & IEEE80211_FC0_TYPE_MASK) == IEEE80211_FC0_TYPE_CTL &&
		    (fc0 & IEEE80211_FC0_SUBTYPE_MASK) !=
		    IEEE80211_FC0_SUBTYPE_PS_POLL &&
		    (fc0 & IEEE80211_FC0_SUBTYPE_MASK) !=
		    IEEE80211_FC0_SUBTYPE_BAR &&
		    sc->sc_ic.ic_opmode != IEEE80211_M_MONITOR)
			goto next;
		/* the QoS header is 26 bytes: keep the IP header aligned */
		align = (fc0 & (IEEE80211_FC0_TYPE_MASK |
		    IEEE80211_FC0_SUBTYPE_QOS)) == (IEEE80211_FC0_TYPE_DATA |
		    IEEE80211_FC0_SUBTYPE_QOS) ? 2 : 0;
		MGETHDR(m, M_DONTWAIT, MT_DATA);
		if (m != NULL && align + flen > MHLEN) {
			if (align + flen <= MCLBYTES)
				MCLGET(m, M_DONTWAIT);
			else {
				/* A-MSDU, up to 3839 bytes */
				MEXTMALLOC(m, align + flen, M_NOWAIT);
				sc->sc_namsdu++;
			}
			if ((m->m_flags & M_EXT) == 0) {
				m_freem(m);
				m = NULL;
			}
		}
		if (m == NULL) {
			if_statinc(ifp, if_ierrors);
			goto next;
		}
		m->m_data += align;
		memcpy(mtod(m, void *), b + BNW_RX_FRAMEOFF + pad +
		    BNW_PLCP_LEN, flen);
		m->m_len = m->m_pkthdr.len = flen - IEEE80211_CRC_LEN;
		ic = bnw_rx_ic(sc, mtod(m, struct ieee80211_frame_min *));
		m_set_rcvif(m, ic->ic_ifp);
		/* N-PHY: received power of the two chains in dBm */
		rssi = MAX((int8_t)b[6], (int8_t)b[7]) + 95;
		rssi = MAX(0, MIN(rssi, 127));
		sc->sc_nrx++;
		/* PHY status: 802.11n frame; its PLCP header starts with MCS */
		if ((b[4] & 3) == 2)
			sc->sc_nmcsrx[MIN(b[BNW_RX_FRAMEOFF + pad] & 0x7f,
			    BNW_NMCS * 2)]++;
		if ((b[4] & 3) == 2) {
			/* HT-SIG: 40 MHz; STBC, LDPC, short guard interval */
			const uint8_t *sig = b + BNW_RX_FRAMEOFF + pad;

			sc->sc_nrxform[0] += (sig[3] & 0x80) != 0;
			sc->sc_nrxform[1] += (sig[3] & 0x30) != 0;
			sc->sc_nrxform[2] += (sig[3] & 0x40) != 0;
			sc->sc_nrxform[3] += (sig[0] & 0x80) != 0;
		} else if ((b[4] & 3) == 3)
			sc->sc_nrxform[4]++;
		else if ((b[4] & 3) == 0 && (b[4] & 0x80) != 0)
			sc->sc_nrxform[5]++;
		if (ic == &sc->sc_ic && (b[4] & 3) < 2 &&
		    ic->ic_opmode == IEEE80211_M_STA &&
		    (fc0 & IEEE80211_FC0_TYPE_MASK) ==
		    IEEE80211_FC0_TYPE_DATA &&
		    IEEE80211_ADDR_EQ(mtod(m,
		    struct ieee80211_frame_min *)->i_addr1, ic->ic_myaddr)) {
			const int c = bnw_plcp_code(b[4] & 3,
			    b[BNW_RX_FRAMEOFF + pad]);

			sc->sc_nstarx[b[4] & 3][c]++;
			if (mtod(m, struct ieee80211_frame_min *)->i_fc[1] &
			    IEEE80211_FC1_RETRY)
				sc->sc_nstaretry[b[4] & 3][c]++;
		}
		if (ic == &sc->sc_ic && ic->ic_opmode == IEEE80211_M_STA &&
		    IEEE80211_ADDR_EQ(mtod(m,
		    struct ieee80211_frame_min *)->i_addr2,
		    ic->ic_bss->ni_bssid)) {
			sc->sc_lastap = time_uptime;
			if (sc->sc_rxgain == BNW_RXGAIN_NEAR &&
			    sc->sc_rxn < 1000) {
				sc->sc_rxsum += rssi - 95;
				sc->sc_rxn++;
			}
		}
		ni = ieee80211_find_rxnode(ic,
		    mtod(m, struct ieee80211_frame_min *));
		/*
		 * A protected frame from a station whose key is in the chip
		 * arrives decrypted (IV and MIC still in place).  If the
		 * chip did not try, net80211 cannot decrypt it either.
		 */
		if ((mtod(m, struct ieee80211_frame_min *)->i_fc[1] &
		    IEEE80211_FC1_WEP) && !(macst & BNW_RXH_DEC) &&
		    ni->ni_ucastkey.wk_cipher->ic_cipher ==
		    IEEE80211_CIPHER_AES_CCM &&
		    !(ni->ni_ucastkey.wk_flags & IEEE80211_KEY_SWCRYPT)) {
			sc->sc_nrxnodec++;
			if_statinc(ifp, if_ierrors);
			ieee80211_free_node(ni);
			m_freem(m);
			goto next;
		}
		if (ni->ni_associd != 0) {
			sc->sc_rxdbm = rssi - 95;
			sc->sc_rxchain[0] = (int8_t)b[6];
			sc->sc_rxchain[1] = (int8_t)b[7];
		}
		ieee80211_input(ic, m, ni, rssi, le16dec(b + BNW_RXH_MACTIME));
		ieee80211_free_node(ni);
next:
		memset(b, 0, 32);
		sc->sc_rxidx = (sc->sc_rxidx + 1) % BNW_NSLOTS;
	}
	bnw_reg_write4(sc, D11_DMA_RX + DMA64_RXINDEX,
	    ((sc->sc_rxidx + BNW_NSLOTS - 1) % BNW_NSLOTS) * 16);
}

/* One ring for both interfaces; each goes first in turn. */
static void
bnw_start_both(struct bnw_softc *sc)
{
	const bool apfirst = sc->sc_apon && (sc->sc_ntx & 1) != 0;

	if (apfirst)
		bnw_start(&sc->sc_apif);
	bnw_start(&sc->sc_if);
	if (sc->sc_apon && !apfirst)
		bnw_start(&sc->sc_apif);
}

static void
bnw_txeof(struct bnw_softc *sc)
{
	struct ifnet *ifp = &sc->sc_if;
	uint32_t v0, v1, w0 = 0, w1;
	uint64_t bitmap;
	int slot, i, done = 0;

	while ((v0 = bnw_reg_read4(sc, D11_XMITSTAT0)) & 1) {
		v1 = bnw_reg_read4(sc, D11_XMITSTAT1);
		slot = (v0 >> 16) & 0xfff;
		if (v0 & 0x60) {
			/*
			 * For an A-MPDU, under the cookie of its first frame.
			 * If a Block Ack came, a second status follows with
			 * the rest of its bitmap.
			 */
			if ((v0 & 0x40) == 0 ||
			    ((v0 >> 16) & 0xf000) != BNW_TX_COOKIE ||
			    slot >= BNW_NSLOTS || !sc->sc_txbusy[slot] ||
			    sc->sc_txagg[slot] == 0)
				continue;
			bitmap = 0;
			if (v0 & 2) {
				for (i = 0; i < 20; i++) {
					w0 = bnw_reg_read4(sc, D11_XMITSTAT0);
					if (w0 & 1)
						break;
					DELAY(1);
				}
				if (w0 & 1) {
					w1 = bnw_reg_read4(sc, D11_XMITSTAT1);
					bitmap = (uint64_t)w1 << 32 |
					    (w0 & 0xffffff00) |
					    (w0 & 0x1e) << 3 |
					    (v0 >> 12 & 0xf);
				} else {
					sc->sc_bs.nostat++;
					bitmap = v0 >> 12 & 0xf;
				}
			} else if (v0 & 0x1c)
				sc->sc_bs.supr++;
			bnw_ba_txdone(sc, slot, (v0 & 2) != 0,
			    (v1 & 0xffff) >> IEEE80211_SEQ_SEQ_SHIFT, bitmap);
			done = 1;
			continue;
		}
		if (((v0 >> 16) & 0xf000) == BNW_MC_COOKIE) {
			if (slot < BNW_NSLOTS && sc->sc_mcbusy[slot]) {
				sc->sc_mcbusy[slot] = false;
				sc->sc_mcused--;
				if_statinc(ifp, if_opackets);
			}
			continue;
		}
		if (((v0 >> 16) & 0xf000) != BNW_TX_COOKIE ||
		    slot >= BNW_NSLOTS || !sc->sc_txbusy[slot] ||
		    sc->sc_txagg[slot] != 0)
			continue;
		sc->sc_txbusy[slot] = false;
		struct ifnet *oifp = ifp;	/* bnw0 or bnw1 */
		if (sc->sc_txni[slot] != NULL) {
			oifp = sc->sc_txni[slot]->ni_ic->ic_ifp;
			if (sc->sc_txrc[slot]) {
				struct bnw_node *bn =
				    (struct bnw_node *)sc->sc_txni[slot];

				/* bits 12-15: number of transmissions */
				bn->bn_amn.amn_txcnt++;
				if (sc->sc_txmcs[slot] >= 0)
					bn->bn_htcnt[sc->sc_txmcs[slot]]++;
				if (!(v0 & 2) || ((v0 >> 12) & 0xf) > 1)
					bn->bn_amn.amn_retrycnt++;
				else if (sc->sc_txmcs[slot] >= 0) {
					sc->sc_nmcsok[sc->sc_txmcs[slot]]++;
					bn->bn_htok[sc->sc_txmcs[slot]]++;
				}
			}
			ieee80211_free_node(sc->sc_txni[slot]);
			sc->sc_txni[slot] = NULL;
		}
		if ((v0 & 2) || sc->sc_txnoack[slot]) {
			if_statinc(oifp, if_opackets);
			if (v0 & 2)
				sc->sc_ntxack++;
		} else
			if_statinc(oifp, if_oerrors);
		sc->sc_txused--;
		done = 1;
	}
	if (done) {
		sc->sc_tx_timer = sc->sc_txused ? 5 : 0;
		ifp->if_flags &= ~IFF_OACTIVE;
		sc->sc_apif.if_flags &= ~IFF_OACTIVE;
		bnw_start_both(sc);
	}
}

static void
bnw_softintr(void *arg)
{
	struct bnw_softc *sc = arg;
	uint32_t reason, dma;
	int s;

	s = splnet();
	if (sc->sc_running) {
		reason = bnw_reg_read4(sc, D11_IRQ_REASON);
		if (reason != 0)
			bnw_reg_write4(sc, D11_IRQ_REASON, reason);
		dma = bnw_reg_read4(sc, D11_DMA0_REASON);
		if (dma != 0)
			bnw_reg_write4(sc, D11_DMA0_REASON, dma);
		if (reason & 0x00000040)	/* PMQ entries */
			bnw_phy_pmq_drain(sc->sc_phy);
		bnw_rxeof(sc);
		bnw_txeof(sc);
		/* a PS-Poll puts the frame it releases on the send queue */
		if (!IFQ_IS_EMPTY(&sc->sc_if.if_snd))
			bnw_start(&sc->sc_if);
		if (sc->sc_apon && !IFQ_IS_EMPTY(&sc->sc_apif.if_snd))
			bnw_start(&sc->sc_apif);
		bnw_ba_run(sc);		/* a station may have woken up */
		if (sc->sc_beacon_dirty)
			bnw_beacon_upload(sc);
		bnw_reg_write4(sc, D11_IRQ_MASK, BNW_IRQ_MASK);
	}
	splx(s);
}

static int
bnw_intr(void *arg)
{
	struct bnw_softc *sc = arg;
	uint32_t reason;

	if (!sc->sc_running)
		return 0;
	reason = bnw_reg_read4(sc, D11_IRQ_REASON);
	if (reason == 0xffffffff)
		return 0;
	if ((reason & BNW_IRQ_MASK) == 0 &&
	    bnw_reg_read4(sc, D11_DMA0_REASON) == 0) {
		if (sc->sc_nstray++ == 1000)
			aprint_error_dev(sc->sc_dev, "stray interrupts, reason "
			    "0x%08x rx status 0x%08x\n", reason,
			    bnw_reg_read4(sc, D11_DMA_RX + DMA64_RXSTATUS));
		return 0;
	}
	bnw_reg_write4(sc, D11_IRQ_MASK, 0);
	if (sc->sc_nintr++ == 0)
		aprint_normal_dev(sc->sc_dev, "first interrupt, reason "
		    "0x%08x\n", reason);
	softint_schedule(sc->sc_sih);
	return 1;
}

static void	bnw_amrr_node(void *, struct ieee80211_node *);

/*
 * Until an interrupt has been seen, poll every tick; afterwards this
 * only catches a lost one.
 */
/*
 * The chip does not tell when the access point is gone (switched off, out of
 * range, or it has forgotten us), and without this the station would stay
 * associated with nothing for ever.  Twice a second: ask it after 5 s
 * without any frame, give up after 9 s.
 */
#define	BNW_AP_ASK	5
#define	BNW_AP_GONE	9

static void
bnw_ap_check(struct bnw_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	time_t quiet;

	if (ic->ic_opmode != IEEE80211_M_STA ||
	    ic->ic_state != IEEE80211_S_RUN ||
	    (ic->ic_flags & IEEE80211_F_SCAN) != 0)
		return;
	quiet = time_uptime - sc->sc_lastap;
	if (quiet < BNW_AP_ASK)
		return;
	/*
	 * Do not leave the counting to net80211: beacons of other networks
	 * set its count back as well.
	 */
	if (quiet < BNW_AP_GONE)
		ic->ic_bmiss_count = 0;			/* probe request */
	else {
		sc->sc_naplost++;
		printf("%s: no frame from the access point for %d s\n",
		    device_xname(sc->sc_dev), (int)quiet);
		sc->sc_lastap = time_uptime;
		ic->ic_bmiss_count = ic->ic_bmiss_max;	/* scan */
	}
	ieee80211_beacon_miss(ic);
}

static void
bnw_rxgain_use(struct bnw_softc *sc, int set)
{

	sc->sc_rxsum = sc->sc_rxn = sc->sc_rxlook = 0;
	if (sc->sc_rxgain != set && bnw_phy_rxgain(sc->sc_phy, set) == 0)
		sc->sc_rxgain = set;
}

/*
 * Once a second: the set of receive gains for the access point that we are
 * a station of.  With the far set the signal is not known, so go back to the
 * other one for a moment from time to time.
 */
static void
bnw_rxgain_auto(struct bnw_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	int dbm;
	bool far;

	if (sc->sc_rxmanual)
		return;
	if (ic->ic_opmode != IEEE80211_M_STA ||
	    ic->ic_state != IEEE80211_S_RUN) {
		/* stations of our own access point are near; scan with it too */
		sc->sc_rxfar = false;
		sc->sc_rxwait = 0;
		bnw_rxgain_use(sc, BNW_RXGAIN_NEAR);
		return;
	}
	if (sc->sc_rxgain != BNW_RXGAIN_NEAR) {
		if (sc->sc_rxwait > 0)
			sc->sc_rxwait--;
		else
			bnw_rxgain_use(sc, BNW_RXGAIN_NEAR);
		return;
	}
	sc->sc_rxlook++;
	if (sc->sc_rxn >= BNW_RXGAIN_FRAMES) {
		dbm = sc->sc_rxsum / sc->sc_rxn;
		far = dbm < (sc->sc_rxfar ? BNW_RXGAIN_STRONG :
		    BNW_RXGAIN_WEAK);
	} else if (sc->sc_rxlook >= BNW_RXGAIN_DEAF) {
		dbm = 0;
		far = true;
	} else
		return;
	if (far != sc->sc_rxfar) {
		sc->sc_rxfar = far;
		printf("%s: receive gains for a %s access point (%d dBm)\n",
		    device_xname(sc->sc_dev), far ? "far" : "near", dbm);
	}
	if (far)
		sc->sc_rxwait = BNW_RXGAIN_AGAIN;
	bnw_rxgain_use(sc, far ? BNW_RXGAIN_FAR : BNW_RXGAIN_NEAR);
}

static void
bnw_tick(void *arg)
{
	struct bnw_softc *sc = arg;

	if (!sc->sc_running)
		return;
	softint_schedule(sc->sc_sih);
	if (sc->sc_nintr != 0 && ++sc->sc_amrrtick >= 2) {
		int s = splnet();

		sc->sc_amrrtick = 0;
		if (sc->sc_ic.ic_opmode == IEEE80211_M_STA)
			bnw_amrr_node(sc, sc->sc_ic.ic_bss);
		else
			ieee80211_iterate_nodes(&sc->sc_ic.ic_sta,
			    bnw_amrr_node, sc);
		if (sc->sc_apon)
			ieee80211_iterate_nodes(&sc->sc_apic.ic_sta,
			    bnw_amrr_node, sc);
		bnw_ap_check(sc);
		bnw_rxgain_auto(sc);
		splx(s);
	}
	if ((sc->sc_if.if_flags & IFF_DEBUG) && ++sc->sc_dbgtick >= 10) {
		sc->sc_dbgtick = 0;
		printf("%s: tx %u acked %u rx %u undecrypted %u; ring max %u "
		    "full %u, queue %d drops %" PRIu64 "; after-DTIM %u "
		    "(waiting %d, dropped %u)\n",
		    device_xname(sc->sc_dev), sc->sc_ntx, sc->sc_ntxack,
		    sc->sc_nrx, sc->sc_nrxnodec, sc->sc_txmax, sc->sc_txfull,
		    sc->sc_if.if_snd.ifq_len, sc->sc_if.if_snd.ifq_drops,
		    sc->sc_nmcast, sc->sc_mcused, sc->sc_mcdrop);
		sc->sc_txmax = 0;
		bnw_phy_debug(sc->sc_phy, device_xname(sc->sc_dev));
	}
	callout_schedule(&sc->sc_tick_ch, sc->sc_nintr != 0 ? hz / 2 : 1);
}

static void
bnw_next_scan(void *arg)
{
	struct bnw_softc *sc = arg;
	struct ieee80211com *ic = &sc->sc_ic;
	int s;

	s = splnet();
	if (ic->ic_state == IEEE80211_S_SCAN)
		ieee80211_next_scan(ic);
	splx(s);
}

static bool
bnw_rate_is_ofdm(int rate)
{
	return rate != 2 && rate != 4 && rate != 11 && rate != 22;
}

/* SIFS and an ACK at the control rate for this rate, in microseconds */
static int
bnw_ack_dur(int rate)
{
	if (!bnw_rate_is_ofdm(rate))
		return 10 + 192 + (14 * 8 * 2 + 1) / (rate <= 2 ? 2 : 4);
	if (rate >= 48)
		return 10 + 28 + 6;
	if (rate >= 24)
		return 10 + 32 + 6;
	return 10 + 44 + 6;
}

/* Linux b43_generate_plcp_hdr(); rate in 500 kb/s, octets with the FCS */
static void
bnw_plcp(uint8_t *p, int octets, int rate)
{
	static const uint8_t ofdm[] = { 0xb, 0xf, 0xa, 0xe, 0x9, 0xd, 0x8, 0xc };
	static const uint8_t ofdmrate[] = { 12, 18, 24, 36, 48, 72, 96, 108 };
	uint32_t plen;
	int i;

	memset(p, 0, BNW_PLCP_LEN);
	if (bnw_rate_is_ofdm(rate)) {
		for (i = 0; i < 7 && ofdmrate[i] != rate; i++)
			continue;
		le32enc(p, ofdm[i] | (octets << 5));
		return;
	}
	plen = octets * 16 / rate;
	p[1] = 0x04;
	if (octets * 16 % rate > 0) {
		plen++;
		if (rate == 22 && octets * 8 % 11 < 4)
			p[1] = 0x84;
	}
	p[0] = rate * 5;	/* 0x0a, 0x14, 0x37, 0x6e */
	le16enc(p + 2, plen);
}

/* PHY TX control word 1: 20 MHz, SISO, coding rate and modulation */
static uint16_t
bnw_phy_ctl1(int rate)
{
	switch (rate) {
	case 12:	return 0x0002;			/* 1/2 BPSK */
	case 18:	return 0x0002 | 0x0200;		/* 3/4 BPSK */
	case 24:	return 0x0002 | 0x0800;		/* 1/2 QPSK */
	case 36:	return 0x0002 | 0x0200 | 0x0800;
	case 48:	return 0x0002 | 0x1000;		/* 1/2 QAM16 */
	case 72:	return 0x0002 | 0x0200 | 0x1000;
	case 96:	return 0x0002 | 0x0100 | 0x1800;	/* 2/3 QAM64 */
	case 108:	return 0x0002 | 0x0200 | 0x1800;
	default:	return 0x0002;			/* CCK */
	}
}

/*
 * hw.bnw0.txant: chains that send data frames.  Both with the same signal
 * worked best in tests; cyclic delay diversity (CDD), which Broadcom's
 * driver uses with two chains, was the worst here.
 */
#define	BNW_TXANT_0		1
#define	BNW_TXANT_1		2
#define	BNW_TXANT_BOTH		3
#define	BNW_TXANT_CDD		4

static uint16_t
bnw_txant_phyctl(const struct bnw_softc *sc)
{
	return MIN(sc->sc_txant, BNW_TXANT_BOTH) << 6;
}

/* transmission mode for PHY TX control word 1, not for CCK */
static uint16_t
bnw_txant_ctl1(const struct bnw_softc *sc)
{
	return sc->sc_txant == BNW_TXANT_CDD ? 0x0008 : 0;
}

/* hw.bnw0.httest: to find why stations do not use what we send at an MCS */
#define	BNW_HTTEST_LEGACY	1	/* 24 Mb/s 11g to 802.11n stations */
#define	BNW_HTTEST_SWCRYPT	2	/* and encrypt for them in software */

/* 802.11n at 20 MHz with the long guard interval, one stream */
static const struct bnw_mcs {
	uint16_t	ctl1;		/* as bnw_phy_ctl1() */
	uint16_t	ndbps;		/* data bits in a symbol of 4 us */
	uint8_t		ref;		/* 11g rate that decides the ACK rate */
} bnw_mcs[BNW_NMCS] = {
	{ 0x0002,			 26, 12 },	/* 1/2 BPSK */
	{ 0x0002 | 0x0800,		 52, 24 },	/* 1/2 QPSK */
	{ 0x0002 | 0x0200 | 0x0800,	 78, 36 },	/* 3/4 QPSK */
	{ 0x0002 | 0x1000,		104, 48 },	/* 1/2 QAM16 */
	{ 0x0002 | 0x0200 | 0x1000,	156, 72 },	/* 3/4 QAM16 */
	{ 0x0002 | 0x0100 | 0x1800,	208, 96 },	/* 2/3 QAM64 */
	{ 0x0002 | 0x0200 | 0x1800,	234, 108 },	/* 3/4 QAM64 */
	{ 0x0002 | 0x0400 | 0x1800,	260, 108 },	/* 5/6 QAM64 */
};

/* brcmsmac brcms_c_compute_mimo_plcp(); octets with the FCS */
static void
bnw_plcp_ht(uint8_t *p, int octets, int mcs)
{
	memset(p, 0, BNW_PLCP_LEN);
	p[0] = mcs;
	le16enc(p + 1, octets);
	p[3] = 0x07;		/* smoothing, not sounding, reserved bit */
}

/*
 * brcmsmac brcms_c_calc_lsig_len(): the length that the 11g part of a
 * mixed mode header announces, so that older stations wait long enough.
 */
static int
bnw_lsig_len(int octets, int mcs)
{
	int nsym = howmany(16 + 8 * octets + 6, bnw_mcs[mcs].ndbps);

	/* two symbols of HT-SIG, one HT-STF and one HT-LTF */
	return 3 * (nsym + 4) - 3;
}

/*
 * Do we send 802.11n frames to it?  To an access point we do not (yet), only
 * receive them.
 */
static bool
bnw_ht_tx(const struct ieee80211_node *ni)
{
	return (ni->ni_flags & IEEE80211_NODE_HT) != 0 &&
	    ni->ni_ic->ic_opmode == IEEE80211_M_HOSTAP;
}

/*
 * Rate control for 802.11n stations.  AMRR goes down when a third of the
 * frames need a retry; in busy air that happens at every rate, and slow
 * frames are hit most.  So compare what the rates would deliver: every 16th
 * frame tries the rate above or below, and once a second the rate with the
 * best product of speed and success wins.
 */
static int
bnw_ht_next(struct bnw_node *bn)
{
	const u_int n = ++bn->bn_htseq;

	if ((n & 31) == 8 && bn->bn_mcs < bn->bn_maxmcs)
		return bn->bn_mcs + 1;
	if ((n & 31) == 24 && bn->bn_mcs > 0)
		return bn->bn_mcs - 1;
	return bn->bn_mcs;
}

/* Expected speed: a 1500 byte frame plus 150 us for gaps, preamble, ACK. */
static u_int
bnw_ht_speed(const struct bnw_node *bn, int mcs)
{

	return bn->bn_htprob[mcs] * 1000 /
	    (150 + 12000 * 4 / bnw_mcs[mcs].ndbps);
}

static void
bnw_ht_choose(struct bnw_node *bn)
{
	const int old = bn->bn_mcs;
	int i, best = old;
	u_int p;

	for (i = 0; i <= bn->bn_maxmcs; i++) {
		if (bn->bn_htcnt[i] < 4)
			continue;
		p = MAX(1, bn->bn_htok[i] * 256 / bn->bn_htcnt[i]);
		bn->bn_htprob[i] = bn->bn_htprob[i] == 0 ? p :
		    MAX(1, (bn->bn_htprob[i] * 3 + p) / 4);
		bn->bn_htcnt[i] = bn->bn_htok[i] = 0;
	}
	/* hardly anything gets through: do not compare, go down */
	if (old > 0 && bn->bn_htprob[old] != 0 && bn->bn_htprob[old] < 26) {
		bn->bn_mcs = old - 1;
		return;
	}
	/* only to a neighbour, whose share is fresh, and if 1/16 better */
	for (i = MAX(old - 1, 0); i <= MIN(old + 1, bn->bn_maxmcs); i++) {
		if (i != old && bn->bn_htprob[i] >= 26 &&
		    bnw_ht_speed(bn, i) > bnw_ht_speed(bn, best) +
		    (best == old ? bnw_ht_speed(bn, old) / 16 : 0))
			best = i;
	}
	bn->bn_mcs = best;
}

static void
bnw_tx_desc(uint8_t *kva, bus_addr_t pa, int slot, int len)
{
	uint32_t *d = (uint32_t *)kva + slot * 4, ctl0;

	ctl0 = DMA64_CTL0_FRAMESTART | DMA64_CTL0_FRAMEEND | DMA64_CTL0_IRQ;
	if (slot == BNW_NSLOTS - 1)
		ctl0 |= DMA64_CTL0_TABLEEND;
	d[0] = htole32(ctl0);
	d[1] = htole32(BNW_TXH_LEN + len);
	d[2] = htole32(pa + BNW_RINGSIZE + slot * BNW_BUFSIZE);
	d[3] = htole32(DMA64_ADDRHI_CMT);
}

/* Queue one frame; takes the mbuf and the node reference. */
static void
bnw_tx(struct bnw_softc *sc, struct mbuf *m, struct ieee80211_node *ni,
    struct ieee80211_key *k)
{
	struct ieee80211com *ic = ni != NULL ? ni->ni_ic : &sc->sc_ic;
	struct ifnet *ifp = ic->ic_ifp;
	struct ieee80211_frame *wh;
	uint8_t *h;
	uint32_t macctl;
	uint8_t *kva = sc->sc_txkva;
	bus_addr_t pa = sc->sc_txseg.ds_addr;
	int slot = sc->sc_txidx, len = m->m_pkthdr.len, rate, fb, plen, hl;
	int mcs = -1;
	bool mcast, afterdtim = false;

	if (len < (int)sizeof(struct ieee80211_frame_min) ||
	    len > BNW_BUFSIZE - BNW_TXH_LEN - IEEE80211_CRC_LEN) {
		m_freem(m);
		if (ni != NULL)
			ieee80211_free_node(ni);
		if_statinc(ifp, if_oerrors);
		return;
	}
	/*
	 * While a station sleeps, group-addressed frames go to the FIFO
	 * that the chip empties right after a DTIM beacon; the microcode
	 * announces them in the TIM element.
	 */
	if (ic->ic_opmode == IEEE80211_M_HOSTAP && ic->ic_ps_sta > 0 &&
	    m->m_len >= (int)sizeof(struct ieee80211_frame_min) &&
	    IEEE80211_IS_MULTICAST(mtod(m, struct ieee80211_frame *)->i_addr1)) {
		if (sc->sc_mcused >= BNW_NSLOTS - 1 ||
		    sc->sc_mcbusy[sc->sc_mcidx]) {
			m_freem(m);
			if (ni != NULL)
				ieee80211_free_node(ni);
			sc->sc_mcdrop++;
			if_statinc(ifp, if_oerrors);
			return;
		}
		afterdtim = true;
		kva = sc->sc_mckva;
		pa = sc->sc_mcseg.ds_addr;
		slot = sc->sc_mcidx;
	}
	h = BNW_BUF(kva, slot);
	wh = (struct ieee80211_frame *)(h + BNW_TXH_LEN);
	m_copydata(m, 0, len, wh);
	m_freem(m);
	mcast = IEEE80211_IS_MULTICAST(wh->i_addr1);

	rate = 2;
	if (!afterdtim) {
		sc->sc_txrc[slot] = false;
		sc->sc_txmcs[slot] = -1;
	}
	if ((wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK) ==
	    IEEE80211_FC0_TYPE_DATA && !mcast && ni != NULL &&
	    ni->ni_rates.rs_nrates > 0) {
		if (ic->ic_fixed_rate != -1 &&
		    ic->ic_fixed_rate < ni->ni_rates.rs_nrates)
			rate = ni->ni_rates.rs_rates[ic->ic_fixed_rate];
		else if (bnw_ht_tx(ni) && (sc->sc_httest & BNW_HTTEST_LEGACY))
			rate = 48;
		else if (bnw_ht_tx(ni)) {
			struct bnw_node *bn = (struct bnw_node *)ni;

			mcs = sc->sc_htmcs >= 0 ? MIN(sc->sc_htmcs,
			    bn->bn_maxmcs) : bnw_ht_next(bn);
			rate = bnw_mcs[mcs].ref;
			if (!afterdtim) {
				sc->sc_txrc[slot] = true;
				sc->sc_txmcs[slot] = mcs;
				sc->sc_nmcstx[mcs]++;
			}
		} else {
			rate = ni->ni_rates.rs_rates[ni->ni_txrate];
			if (!afterdtim)
				sc->sc_txrc[slot] = true;
		}
		rate &= IEEE80211_RATE_VAL;
		if (rate == 0)
			rate = 2;
	}
	fb = bnw_rate_is_ofdm(rate) ? 12 : 2;
	if (!mcast && len >= (int)sizeof(struct ieee80211_frame))
		le16enc(wh->i_dur, bnw_ack_dur(rate));

	memset(h, 0, BNW_TXH_LEN);
	macctl = 0x8 /* start of MSDU */ | (mcast ? 0 : 0x1 /* ACK */);
	plen = len + IEEE80211_CRC_LEN;
	if (k != NULL && !(k->wk_flags & IEEE80211_KEY_SWCRYPT) &&
	    k->wk_cipher->ic_cipher == IEEE80211_CIPHER_AES_CCM &&
	    k->wk_keyix < BNW_NKEYS && sc->sc_hwkey[k->wk_keyix].hk_algo != 0) {
		/*
		 * The chip encrypts: key slot and algorithm, a copy of the
		 * CCMP header, and room on the air for the MIC it appends.
		 */
		hl = ieee80211_hdrspace(ic, wh);
		if (len >= hl + 8) {
			macctl |= (uint32_t)k->wk_keyix << 20 |
			    BNW_ALGO_AES << 16;
			memcpy(h + 22, (uint8_t *)wh + hl, 8);
			plen += IEEE80211_WEP_MICLEN;
		}
	}
	le32enc(h + 0, macctl);
	h[4] = wh->i_fc[0];
	h[5] = wh->i_fc[1];
	if (mcs >= 0) {
		/* 802.11n, mixed mode */
		le16enc(h + 8, 2 | bnw_txant_phyctl(sc));
		le16enc(h + 10, bnw_mcs[mcs].ctl1 | bnw_txant_ctl1(sc));
		le16enc(h + 62, bnw_lsig_len(plen, mcs));
		bnw_plcp_ht(h + 112, plen, mcs);
		h[18] = mcs;
		/*
		 * The fallback rate must be an MCS too.  The microcode takes
		 * the length for the encryption of an 802.11n frame from the
		 * fallback PLCP header, and reads it as an 802.11n one unless
		 * the fallback is CCK.  With 11g OFDM there it gets an eighth
		 * of the length, and stations drop the frame.
		 */
		le16enc(h + 12, bnw_mcs[0].ctl1 | bnw_txant_ctl1(sc));
		h[20] = 0x02;
		bnw_plcp_ht(h + 54, plen, 0);
		le16enc(h + 60, bnw_ack_dur(bnw_mcs[0].ref));
		le16enc(h + 64, bnw_lsig_len(plen, 0));
	} else {
		le16enc(h + 8, (bnw_rate_is_ofdm(rate) ? 1 : 0) |
		    bnw_txant_phyctl(sc));
		le16enc(h + 10, bnw_phy_ctl1(rate) |
		    (bnw_rate_is_ofdm(rate) ? bnw_txant_ctl1(sc) : 0));
		bnw_plcp(h + 112, plen, rate);
		h[18] = bnw_rate_is_ofdm(rate) ? (h[112] & 0xf) : h[112];
		le16enc(h + 12, bnw_phy_ctl1(fb) |
		    (bnw_rate_is_ofdm(fb) ? bnw_txant_ctl1(sc) : 0));
		h[20] = bnw_rate_is_ofdm(fb) ? 0x01 : 0x00;
		bnw_plcp(h + 54, plen, fb);
		memcpy(h + 60, wh->i_dur, 2);
	}
	h[21] = sc->sc_curchan;
	memcpy(h + 38, wh->i_addr1, 6);
	le16enc(h + 76, (afterdtim ? BNW_MC_COOKIE : BNW_TX_COOKIE) | slot);

	bnw_tx_desc(kva, pa, slot, len);

	if (afterdtim) {
		if (ni != NULL)
			ieee80211_free_node(ni);
		sc->sc_mcbusy[slot] = true;
		sc->sc_mcused++;
		sc->sc_nmcast++;
		sc->sc_ntx++;
		sc->sc_mcidx = (slot + 1) % BNW_NSLOTS;
		bnw_phy_mcast_cookie(sc->sc_phy, BNW_MC_COOKIE | slot);
		bnw_reg_write4(sc, D11_DMA_MC + DMA64_TXINDEX,
		    sc->sc_mcidx * 16);
		return;
	}
	sc->sc_txbusy[slot] = true;
	sc->sc_txnoack[slot] = mcast;
	sc->sc_txagg[slot] = 0;
	sc->sc_txni[slot] = ni;
	if (++sc->sc_txused > sc->sc_txmax)
		sc->sc_txmax = sc->sc_txused;
	sc->sc_ntx++;
	sc->sc_txidx = (slot + 1) % BNW_NSLOTS;
	bnw_reg_write4(sc, D11_DMA_TX + DMA64_TXINDEX, sc->sc_txidx * 16);
	sc->sc_tx_timer = 5;
	sc->sc_if.if_timer = 1;
}

/*
 * A-MPDU transmission (hw.bnw0.ampdutx: most frames in one, 0 = off).
 *
 * One Block Ack agreement for each station, for best effort (TID 0), which
 * is nearly all traffic.  Frames wait in ba_txq as they came; within the
 * window they get their sequence number and CCMP header, and stay in ba_m
 * until the station has acknowledged them.  An A-MPDU is a run of transmit
 * slots, marked first, middle and last as in brcmsmac.  The chip sends it
 * once and reports, for the first slot, the bitmap of the Block Ack; what
 * is missing goes into the next A-MPDU.  Two of them may be in the ring.
 */
#define	BA_MASK(n)	((n) & 0xfff)
#define	BA_IDX(seq)	((seq) & (BNW_BA_TXWIN - 1))

/*
 * Empty delimiters after a frame of len octets with the FCS, so that the
 * next one does not start sooner than the station (or 8 us, as brcmsmac)
 * allows.  Density in units of the A-MPDU parameters: 1 is 1/4 us.
 */
static int
bnw_ba_ndelim(int len, int mcs, int density)
{
	const int min = howmany((1 << (MAX(density, 6) - 1)) *
	    bnw_mcs[mcs].ndbps, 128);

	len = roundup(len, 4) + 4;
	return len < min ? howmany(min - len, 4) : 0;
}

/* longest A-MPDU: what the station takes, and 4 ms on the air */
static int
bnw_ba_maxlen(int mcs, int param)
{
	return MIN((8192 << (param & IEEE80211_AMPDU_PARAM_MAXLEN)) - 1,
	    bnw_mcs[mcs].ndbps * 125);
}

/* SIFS and a Block Ack at the control rate, in microseconds */
static int
bnw_ba_dur(int ref)
{
	return 10 + (ref >= 48 ? 32 : ref >= 24 ? 44 : 68) + 6;
}

static bool
bnw_ba_allowed(struct bnw_softc *sc, struct ieee80211_node *ni)
{
	const struct ieee80211_key *k = &ni->ni_ucastkey;

	if (sc->sc_ampdutx == 0 || sc->sc_httest != 0 ||
	    (ni->ni_flags & (IEEE80211_NODE_HT | IEEE80211_NODE_QOS)) !=
	    (IEEE80211_NODE_HT | IEEE80211_NODE_QOS) || ni->ni_associd == 0 ||
	    ni->ni_ic->ic_opmode != IEEE80211_M_HOSTAP)
		return false;
	if ((ni->ni_ic->ic_flags & IEEE80211_F_PRIVACY) == 0)
		return true;
	return !(k->wk_flags & IEEE80211_KEY_SWCRYPT) &&
	    k->wk_cipher->ic_cipher == IEEE80211_CIPHER_AES_CCM &&
	    k->wk_keyix < BNW_NKEYS && sc->sc_hwkey[k->wk_keyix].hk_algo != 0;
}

/* the frame with this number needs nothing more */
static void
bnw_ba_done(struct bnw_txba *ba, int seq)
{
	const int i = BA_IDX(seq);

	if (ba->ba_m[i] != NULL)
		m_freem(ba->ba_m[i]);
	ba->ba_m[i] = NULL;
	ba->ba_st[i] = BNW_BA_DONE;
	while (ba->ba_start != ba->ba_next &&
	    ba->ba_st[BA_IDX(ba->ba_start)] == BNW_BA_DONE) {
		ba->ba_st[BA_IDX(ba->ba_start)] = BNW_BA_FREE;
		ba->ba_start = BA_MASK(ba->ba_start + 1);
	}
}

/*
 * Forget the agreement.  With requeue the station is still there: frames
 * that have no sequence number yet go back to the send queue.
 */
static void
bnw_ba_reset(struct bnw_softc *sc, struct bnw_node *bn, bool requeue)
{
	struct bnw_txba *ba = &bn->bn_ba;
	struct mbuf *m;
	int i;

	if (ba->ba_state == BNW_BA_ON) {
		TAILQ_REMOVE(&sc->sc_balist, bn, bn_balist);
		for (i = 0; i < BNW_BA_TXWIN; i++) {
			if (ba->ba_m[i] != NULL)
				m_freem(ba->ba_m[i]);
			ba->ba_m[i] = NULL;
			ba->ba_st[i] = BNW_BA_FREE;
		}
		for (;;) {
			IF_DEQUEUE(&ba->ba_txq, m);
			if (m == NULL)
				break;
			if (requeue)
				IF_ENQUEUE(&sc->sc_if.if_snd, m);
			else
				m_freem(m);
		}
	}
	ba->ba_state = BNW_BA_OFF;
	ba->ba_gen++;		/* statuses still to come are not for us */
	ba->ba_inflight = 0;
	ba->ba_bar = ba->ba_tim = ba->ba_want = false;
	ba->ba_wait = 2;
}

/* Once a second: ask for an agreement, or end one that is not wanted. */
static void
bnw_ba_tick(struct bnw_softc *sc, struct bnw_node *bn)
{
	struct bnw_txba *ba = &bn->bn_ba;
	struct ieee80211_node *ni = &bn->bn_ni;

	if (ba->ba_state == BNW_BA_ON) {
		if (!bnw_ba_allowed(sc, ni)) {
			bnw_ba_reset(sc, bn, true);
			ieee80211_send_delba(ni->ni_ic, ni, 0,
			    IEEE80211_DELBA_REASON_END);
		}
		return;
	}
	if (ba->ba_wait > 0 && --ba->ba_wait > 0)
		return;
	ba->ba_state = BNW_BA_OFF;	/* no answer */
	if (!ba->ba_want || ba->ba_tries >= 4 || !bnw_ba_allowed(sc, ni) ||
	    (ni->ni_flags & IEEE80211_NODE_PWR_MGT))
		return;
	ba->ba_want = false;
	ba->ba_tries++;
	ba->ba_wait = 2;
	ba->ba_state = BNW_BA_ASKED;
	sc->sc_bs.asked++;
	/*
	 * Until the answer, frames go out one by one from this number on;
	 * the station passes them up in order either way.
	 */
	ieee80211_send_addba_req(ni->ni_ic, ni, ++ba->ba_dialog, 0,
	    BNW_BA_TXWIN, BA_MASK(ni->ni_txseqs[0]));
}

static void
bnw_ba_resp(struct ieee80211_node *ni, int tid, int dialog, int status,
    int win)
{
	struct bnw_softc *sc = ni->ni_ic->ic_ifp->if_softc;
	struct bnw_node *bn = (struct bnw_node *)ni;
	struct bnw_txba *ba = &bn->bn_ba;
	int s = splnet();

	if (tid == 0 && ba->ba_state == BNW_BA_ASKED &&
	    dialog == ba->ba_dialog) {
		if (status != 0) {
			sc->sc_bs.refused++;
			ba->ba_state = BNW_BA_OFF;
		} else {
			sc->sc_bs.agreed++;
			ba->ba_state = BNW_BA_ON;
			ba->ba_tries = 0;
			ba->ba_win = win > 0 ? MIN(win, BNW_BA_TXWIN) :
			    BNW_BA_TXWIN;
			ba->ba_start = ba->ba_next = BA_MASK(ni->ni_txseqs[0]);
			ba->ba_txq.ifq_maxlen = BNW_BA_TXQLEN;
			TAILQ_INSERT_TAIL(&sc->sc_balist, bn, bn_balist);
		}
	}
	splx(s);
}

/* net80211: the station ended it (TID), or is leaving or new (-1) */
static void
bnw_ba_stop(struct ieee80211_node *ni, int tid)
{
	struct bnw_softc *sc = ni->ni_ic->ic_ifp->if_softc;
	int s;

	if (tid > 0)
		return;
	s = splnet();
	bnw_ba_reset(sc, (struct bnw_node *)ni, tid == 0);
	splx(s);
}

/* frames in the window have the packet numbers of the old key */
static void
bnw_ba_newkey(struct ieee80211_node *ni)
{
	struct bnw_softc *sc = ni->ni_ic->ic_ifp->if_softc;
	struct bnw_node *bn = (struct bnw_node *)ni;
	int s = splnet();

	if (bn->bn_ba.ba_state == BNW_BA_ON) {
		bnw_ba_reset(sc, bn, true);
		ieee80211_send_delba(ni->ni_ic, ni, 0,
		    IEEE80211_DELBA_REASON_END);
	}
	splx(s);
}

/* The next sequence number went to a frame that is not in the window. */
static void
bnw_ba_skip(struct bnw_txba *ba)
{
	const int seq = ba->ba_next;

	ba->ba_next = BA_MASK(seq + 1);
	bnw_ba_done(ba, seq);
}

static int
bnw_ba_used(const struct bnw_txba *ba)
{
	return BA_MASK(ba->ba_next - ba->ba_start);
}

/* Give waiting frames their place in the window. */
static void
bnw_ba_fill(struct bnw_softc *sc, struct bnw_node *bn)
{
	struct bnw_txba *ba = &bn->bn_ba;
	struct ieee80211_node *ni = &bn->bn_ni;
	struct ieee80211com *ic = ni->ni_ic;
	struct ifnet *ifp = ic->ic_ifp;
	struct ieee80211_frame *wh;
	struct mbuf *m;
	int i;

	while (bnw_ba_used(ba) < ba->ba_win) {
		IF_DEQUEUE(&ba->ba_txq, m);
		if (m == NULL)
			break;
		bpf_mtap(ifp, m, BPF_D_OUT);
		m = ieee80211_encap(ic, m, ni);
		if (m != NULL) {
			bpf_mtap3(ic->ic_rawbpf, m, BPF_D_OUT);
			wh = mtod(m, struct ieee80211_frame *);
			if ((wh->i_fc[1] & IEEE80211_FC1_WEP) &&
			    ieee80211_crypto_encap(ic, ni, m) == NULL) {
				m_freem(m);
				m = NULL;
			}
		}
		if (m != NULL && m->m_pkthdr.len > BNW_BUFSIZE - BNW_TXH_LEN -
		    IEEE80211_CRC_LEN) {
			m_freem(m);
			m = NULL;
		}
		if (m == NULL) {
			if_statinc(ifp, if_oerrors);
			if (BA_MASK(ni->ni_txseqs[0]) != ba->ba_next) {
				bnw_ba_skip(ba);
				ba->ba_bar = true;
			}
			continue;
		}
		i = BA_IDX(ba->ba_next);
		ba->ba_m[i] = m;
		ba->ba_st[i] = BNW_BA_WAIT;
		ba->ba_try[i] = 0;
		ba->ba_next = BA_MASK(ba->ba_next + 1);
	}
}

/* Tell the station not to wait for frames that we gave up. */
static void
bnw_ba_send_bar(struct bnw_softc *sc, struct bnw_node *bn)
{
	struct bnw_txba *ba = &bn->bn_ba;
	struct ieee80211_frame_bar *bar;
	struct mbuf *m;

	if (sc->sc_txused >= BNW_NSLOTS - 1 || sc->sc_txbusy[sc->sc_txidx])
		return;
	MGETHDR(m, M_DONTWAIT, MT_DATA);
	if (m == NULL)
		return;
	bar = mtod(m, struct ieee80211_frame_bar *);
	bar->i_fc[0] = IEEE80211_FC0_VERSION_0 | IEEE80211_FC0_TYPE_CTL |
	    IEEE80211_FC0_SUBTYPE_BAR;
	bar->i_fc[1] = IEEE80211_FC1_DIR_NODS;
	le16enc(bar->i_dur, 10 + 192 + 32 * 8);	/* Block Ack at 1 Mb/s */
	IEEE80211_ADDR_COPY(bar->i_ra, bn->bn_ni.ni_macaddr);
	IEEE80211_ADDR_COPY(bar->i_ta, bn->bn_ni.ni_ic->ic_myaddr);
	le16enc(bar->i_ctl, 0x0004);		/* compressed bitmap, TID 0 */
	le16enc(bar->i_seq, ba->ba_start << IEEE80211_SEQ_SEQ_SHIFT);
	m->m_pkthdr.len = m->m_len = sizeof(*bar);
	ba->ba_bar = false;
	sc->sc_bs.bar++;
	ieee80211_ref_node(&bn->bn_ni);
	bnw_tx(sc, m, &bn->bn_ni, NULL);
}

/* Copy one frame of an A-MPDU to a transmit slot. */
static void
bnw_ba_slot(struct bnw_softc *sc, struct bnw_node *bn, int slot, int seq,
    int mcs, int mark, int ndelim, int total)
{
	struct bnw_txba *ba = &bn->bn_ba;
	struct ieee80211com *ic = bn->bn_ni.ni_ic;
	const struct ieee80211_key *k = &bn->bn_ni.ni_ucastkey;
	struct mbuf *m = ba->ba_m[BA_IDX(seq)];
	const int len = m->m_pkthdr.len;
	uint8_t *h = BNW_BUF(sc->sc_txkva, slot);
	struct ieee80211_frame *wh =
	    (struct ieee80211_frame *)(h + BNW_TXH_LEN);
	const bool first = total != 0;
	int plen = len + IEEE80211_CRC_LEN, hl;
	uint32_t macctl;

	m_copydata(m, 0, len, wh);
	if (ba->ba_try[BA_IDX(seq)] != 0)
		wh->i_fc[1] |= IEEE80211_FC1_RETRY;
	le16enc(wh->i_dur, bnw_ba_dur(bnw_mcs[mcs].ref));

	memset(h, 0, BNW_TXH_LEN);
	macctl = 0x1 /* wants an answer */ | mark |
	    (first ? 0x8 /* start of MSDU */ : 0);
	if (wh->i_fc[1] & IEEE80211_FC1_WEP) {
		hl = ieee80211_hdrspace(ic, wh);
		macctl |= (uint32_t)k->wk_keyix << 20 | BNW_ALGO_AES << 16;
		memcpy(h + 22, (uint8_t *)wh + hl, 8);
		plen += IEEE80211_WEP_MICLEN;
	}
	le32enc(h + 0, macctl);
	h[4] = wh->i_fc[0];
	h[5] = wh->i_fc[1];
	le16enc(h + 8, 2 | bnw_txant_phyctl(sc));
	le16enc(h + 10, bnw_mcs[mcs].ctl1 | bnw_txant_ctl1(sc));
	le16enc(h + 12, bnw_mcs[mcs].ctl1 | bnw_txant_ctl1(sc));
	h[18] = mcs;
	h[20] = 0x02;
	h[21] = sc->sc_curchan;
	memcpy(h + 38, wh->i_addr1, 6);
	h[51] = ndelim;
	/*
	 * The microcode takes the length of this frame, for its delimiter
	 * and its encryption, from the fallback PLCP header; the main one
	 * of the first frame is for the whole A-MPDU.
	 */
	bnw_plcp_ht(h + 54, plen, mcs);
	bnw_plcp_ht(h + 112, first ? total : plen, mcs);
	if (first)
		h[115] |= 0x08;		/* aggregation */
	le16enc(h + 60, bnw_ba_dur(bnw_mcs[mcs].ref));
	le16enc(h + 62, bnw_lsig_len(first ? total : plen, mcs));
	le16enc(h + 64, bnw_lsig_len(first ? total : plen, mcs));
	le16enc(h + 76, BNW_TX_COOKIE | slot);

	bnw_tx_desc(sc->sc_txkva, sc->sc_txseg.ds_addr, slot, len);

	sc->sc_txbusy[slot] = true;
	sc->sc_txnoack[slot] = false;
	sc->sc_txrc[slot] = false;
	sc->sc_txmcs[slot] = mcs;
	sc->sc_txni[slot] = ieee80211_ref_node(&bn->bn_ni);
	sc->sc_txagg[slot] = mark == BNW_TXH_AMPDU_LAST ? BNW_AGG_LAST :
	    BNW_AGG_MORE;
	sc->sc_txseq[slot] = seq;
	sc->sc_txgen[slot] = ba->ba_gen;
	ba->ba_st[BA_IDX(seq)] = BNW_BA_SENT;
}

/* Build one A-MPDU; false if there is nothing to send now. */
static bool
bnw_ba_send(struct bnw_softc *sc, struct bnw_node *bn)
{
	struct bnw_txba *ba = &bn->bn_ba;
	struct ieee80211_node *ni = &bn->bn_ni;
	uint16_t seqs[BNW_BA_TXMAX];
	uint8_t nd[BNW_BA_TXMAX];
	const int density = (ni->ni_ampdu_param &
	    IEEE80211_AMPDU_PARAM_SPACING) >> 2;
	int i, l, n, seq, mcs, max, total, pad, maxlen, waiting = 0;
	bool wep;

	if (ba->ba_inflight >= 2)
		return false;
	bnw_ba_fill(sc, bn);
	if (ba->ba_bar)
		bnw_ba_send_bar(sc, bn);
	for (seq = ba->ba_start; seq != ba->ba_next; seq = BA_MASK(seq + 1))
		if (ba->ba_st[BA_IDX(seq)] == BNW_BA_WAIT)
			waiting++;
	/* keep some slots for other frames */
	max = MIN(MIN(sc->sc_ampdutx, BNW_BA_TXMAX),
	    BNW_NSLOTS - 5 - sc->sc_txused);
	for (i = 0; i < max; i++)
		if (sc->sc_txbusy[(sc->sc_txidx + i) % BNW_NSLOTS])
			max = i;
	if (waiting == 0 || max <= 0)
		return false;
	/* while one is on its way, wait until the next is worth it */
	if (ba->ba_inflight > 0 && waiting < (sc->sc_ampdutx + 1) / 2)
		return false;

	mcs = sc->sc_htmcs >= 0 ? MIN(sc->sc_htmcs, bn->bn_maxmcs) :
	    bnw_ht_next(bn);
	maxlen = bnw_ba_maxlen(mcs, ni->ni_ampdu_param);
	total = pad = n = 0;
	for (seq = ba->ba_start; seq != ba->ba_next && n < max;
	    seq = BA_MASK(seq + 1)) {
		i = BA_IDX(seq);
		if (ba->ba_st[i] != BNW_BA_WAIT)
			continue;
		wep = (mtod(ba->ba_m[i], struct ieee80211_frame *)->i_fc[1] &
		    IEEE80211_FC1_WEP) != 0;
		l = ba->ba_m[i]->m_pkthdr.len + IEEE80211_CRC_LEN +
		    (wep ? IEEE80211_WEP_MICLEN : 0);
		if (n > 0 && total + pad + 4 + l > maxlen)
			break;
		/* no padding or empty delimiters after the last one */
		total += pad + 4 + l;
		nd[n] = bnw_ba_ndelim(l, mcs, density);
		pad = roundup(l, 4) - l + nd[n] * 4;
		seqs[n++] = seq;
	}
	for (i = 0; i < n; i++) {
		bnw_ba_slot(sc, bn, sc->sc_txidx, seqs[i], mcs,
		    i == n - 1 ? BNW_TXH_AMPDU_LAST :
		    i == 0 ? BNW_TXH_AMPDU_FIRST : BNW_TXH_AMPDU_MIDDLE,
		    i == n - 1 ? 0 : nd[i], i == 0 ? total : 0);
		sc->sc_txidx = (sc->sc_txidx + 1) % BNW_NSLOTS;
	}
	/* the chip must not start before all of it is there */
	bnw_reg_write4(sc, D11_DMA_TX + DMA64_TXINDEX, sc->sc_txidx * 16);
	sc->sc_txused += n;
	if (sc->sc_txused > sc->sc_txmax)
		sc->sc_txmax = sc->sc_txused;
	sc->sc_ntx += n;
	sc->sc_nmcstx[mcs] += n;
	sc->sc_bs.ampdus++;
	sc->sc_bs.frames += n;
	ba->ba_inflight++;
	sc->sc_tx_timer = 5;
	sc->sc_if.if_timer = 1;
	return true;
}

/*
 * The station sleeps: new frames go to net80211's queue for it; those in
 * the window stay, but it has to know that there is something.
 */
static void
bnw_ba_sleep(struct bnw_softc *sc, struct bnw_node *bn)
{
	struct bnw_txba *ba = &bn->bn_ba;
	struct ieee80211com *ic = bn->bn_ni.ni_ic;
	struct mbuf *m;

	for (;;) {
		IF_DEQUEUE(&ba->ba_txq, m);
		if (m == NULL)
			break;
		ieee80211_pwrsave(ic, &bn->bn_ni, m);
	}
	if (!ba->ba_tim && ba->ba_start != ba->ba_next) {
		ba->ba_tim = true;
		(*ic->ic_set_tim)(&bn->bn_ni, 1);
	}
}

static void
bnw_ba_run(struct bnw_softc *sc)
{
	struct bnw_node *bn;

	TAILQ_FOREACH(bn, &sc->sc_balist, bn_balist) {
		if (bn->bn_ni.ni_ic != &sc->sc_ic && !sc->sc_apon)
			continue;	/* bnw1 waits for bnw0 */
		if (bn->bn_ni.ni_flags & IEEE80211_NODE_PWR_MGT) {
			bnw_ba_sleep(sc, bn);
			continue;
		}
		bn->bn_ba.ba_tim = false;
		while (bnw_ba_send(sc, bn))
			continue;
	}
	/* another station first the next time */
	if ((bn = TAILQ_FIRST(&sc->sc_balist)) != NULL) {
		TAILQ_REMOVE(&sc->sc_balist, bn, bn_balist);
		TAILQ_INSERT_TAIL(&sc->sc_balist, bn, bn_balist);
	}
}

/*
 * The chip is done with the A-MPDU that starts at this slot.  Without a
 * Block Ack (acked false) none of its frames arrived, as far as we know.
 */
static void
bnw_ba_txdone(struct bnw_softc *sc, int slot, bool acked, int ssn,
    uint64_t bitmap)
{
	struct bnw_node *bn = (struct bnw_node *)sc->sc_txni[slot];
	struct bnw_txba *ba = &bn->bn_ba;
	const bool ours = ba->ba_state == BNW_BA_ON &&
	    ba->ba_gen == sc->sc_txgen[slot];
	const int mcs = sc->sc_txmcs[slot];
	struct ifnet *ifp = bn->bn_ni.ni_ic->ic_ifp;
	int n = 0, ok = 0, seq, i;
	bool last, got;

	do {
		last = sc->sc_txagg[slot] == BNW_AGG_LAST;
		seq = sc->sc_txseq[slot];
		i = BA_IDX(seq);
		got = acked && BA_MASK(seq - ssn) < 64 &&
		    (bitmap >> BA_MASK(seq - ssn) & 1) != 0;
		n++;
		if (got)
			ok++;
		if (ours && ba->ba_st[i] == BNW_BA_SENT) {
			if (got) {
				if_statinc(ifp, if_opackets);
				bnw_ba_done(ba, seq);
			} else if (++ba->ba_try[i] >= BNW_BA_TXTRIES) {
				if_statinc(ifp, if_oerrors);
				sc->sc_bs.lost++;
				ba->ba_bar = true;
				bnw_ba_done(ba, seq);
			} else {
				sc->sc_bs.again++;
				ba->ba_st[i] = BNW_BA_WAIT;
			}
		}
		sc->sc_txbusy[slot] = false;
		sc->sc_txagg[slot] = 0;
		sc->sc_txused--;
		if (!last)
			ieee80211_free_node(sc->sc_txni[slot]);
		sc->sc_txni[slot] = NULL;
		slot = (slot + 1) % BNW_NSLOTS;
	} while (!last);

	if (!acked)
		sc->sc_bs.noba++;
	sc->sc_ntxack += ok;
	sc->sc_nmcsok[mcs] += ok;
	bn->bn_htcnt[mcs] += n;
	bn->bn_htok[mcs] += ok;
	if (ours)
		ba->ba_inflight--;
	ieee80211_free_node(&bn->bn_ni);
}
/* end of A-MPDU transmission */

static void
bnw_start(struct ifnet *ifp)
{
	struct bnw_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = bnw_ifp2ic(sc, ifp);
	struct ieee80211_node *ni;
	struct ieee80211_frame *wh;
	struct ether_header *eh;
	struct ieee80211_key *k;
	struct bnw_txba *ba;
	struct mbuf *m;
	int hl;

	if ((ifp->if_flags & (IFF_RUNNING | IFF_OACTIVE)) != IFF_RUNNING)
		return;
	if (ic == &sc->sc_apic && !sc->sc_apon) {
		/* off the air: nobody would hear it, or on another channel */
		for (;;) {
			IF_DEQUEUE(&ic->ic_mgtq, m);
			if (m == NULL)
				break;
			ni = M_GETCTX(m, struct ieee80211_node *);
			M_CLEARCTX(m);
			if (ni != NULL)
				ieee80211_free_node(ni);
			m_freem(m);
		}
		IFQ_PURGE(&ifp->if_snd);
		return;
	}
	for (;;) {
		if (sc->sc_txused >= BNW_NSLOTS - 1 ||
		    sc->sc_txbusy[sc->sc_txidx]) {
			ifp->if_flags |= IFF_OACTIVE;
			sc->sc_txfull++;
			break;
		}
		IF_DEQUEUE(&ic->ic_mgtq, m);
		if (m != NULL) {
			ni = M_GETCTX(m, struct ieee80211_node *);
			M_CLEARCTX(m);
		} else {
			if (ic->ic_state != IEEE80211_S_RUN)
				break;
			IFQ_DEQUEUE(&ifp->if_snd, m);
			if (m == NULL)
				break;
			/* ieee80211_classify() reads the IP header too */
			hl = MIN(m->m_pkthdr.len,
			    (int)(sizeof(*eh) + sizeof(struct ip)));
			if (m->m_len < hl && (m = m_pullup(m, hl)) == NULL) {
				if_statinc(ifp, if_oerrors);
				continue;
			}
			eh = mtod(m, struct ether_header *);
			ni = ieee80211_find_txnode(ic, eh->ether_dhost);
			if (ni == NULL) {
				m_freem(m);
				if_statinc(ifp, if_oerrors);
				continue;
			}
			if ((ni->ni_flags & IEEE80211_NODE_PWR_MGT) &&
			    (m->m_flags & M_PWR_SAV) == 0) {
				ieee80211_pwrsave(ic, ni, m);
				ieee80211_free_node(ni);
				continue;
			}
			if (ieee80211_classify(ic, m, ni)) {
				m_freem(m);
				ieee80211_free_node(ni);
				if_statinc(ifp, if_oerrors);
				continue;
			}
			ba = NULL;
			if (ni != ic->ic_bss &&
			    M_WME_GETAC(m) == WME_AC_BE &&
			    (ni->ni_flags & IEEE80211_NODE_QOS) &&
			    mtod(m, struct ether_header *)->ether_type !=
			    htons(ETHERTYPE_PAE))
				ba = &((struct bnw_node *)ni)->bn_ba;
			if (ba != NULL && ba->ba_state == BNW_BA_ON) {
				if ((ni->ni_flags & IEEE80211_NODE_PWR_MGT) ==
				    0 || bnw_ba_used(ba) >= ba->ba_win) {
					if (IF_QFULL(&ba->ba_txq)) {
						sc->sc_bs.qdrop++;
						if_statinc(ifp, if_oerrors);
						m_freem(m);
					} else
						IF_ENQUEUE(&ba->ba_txq, m);
					ieee80211_free_node(ni);
					continue;
				}
				/*
				 * The answer to a PS-Poll: send it alone, and
				 * only leave its number out of the window.
				 */
			} else if (ba != NULL)
				ba->ba_want = true;
			bpf_mtap(ifp, m, BPF_D_OUT);
			m = ieee80211_encap(ic, m, ni);
			if (ba != NULL && ba->ba_state == BNW_BA_ON &&
			    BA_MASK(ni->ni_txseqs[0]) != ba->ba_next)
				bnw_ba_skip(ba);
			if (m == NULL) {
				ieee80211_free_node(ni);
				if_statinc(ifp, if_oerrors);
				continue;
			}
		}
		bpf_mtap3(ic->ic_rawbpf, m, BPF_D_OUT);
		wh = mtod(m, struct ieee80211_frame *);
		k = NULL;
		if ((wh->i_fc[1] & IEEE80211_FC1_WEP) &&
		    (k = ieee80211_crypto_encap(ic, ni, m)) == NULL) {
			m_freem(m);
			if (ni != NULL)
				ieee80211_free_node(ni);
			if_statinc(ifp, if_oerrors);
			continue;
		}
		if (k != NULL && (sc->sc_httest & BNW_HTTEST_SWCRYPT) &&
		    ni != NULL && (ni->ni_flags & IEEE80211_NODE_HT) &&
		    k == &ni->ni_ucastkey &&
		    !(k->wk_flags & IEEE80211_KEY_SWCRYPT) &&
		    k->wk_cipher->ic_cipher == IEEE80211_CIPHER_AES_CCM) {
			if (!ieee80211_ccmp_swencrypt(ic, k, m)) {
				m_freem(m);
				ieee80211_free_node(ni);
				if_statinc(ifp, if_oerrors);
				continue;
			}
			k = NULL;	/* nothing left for the chip */
		}
		bnw_tx(sc, m, ni, k);
	}
	bnw_ba_run(sc);
}

static void
bnw_txflush(struct bnw_softc *sc)
{
	struct bnw_node *bn;
	int i;

	while ((bn = TAILQ_FIRST(&sc->sc_balist)) != NULL)
		bnw_ba_reset(sc, bn, false);
	for (i = 0; i < BNW_NSLOTS; i++) {
		if (sc->sc_txni[i] != NULL)
			ieee80211_free_node(sc->sc_txni[i]);
		sc->sc_txni[i] = NULL;
		sc->sc_txbusy[i] = false;
		sc->sc_txagg[i] = 0;
		sc->sc_mcbusy[i] = false;
	}
	sc->sc_txused = sc->sc_mcused = 0;
	sc->sc_tx_timer = 0;
}

static void
bnw_watchdog(struct ifnet *ifp)
{
	struct bnw_softc *sc = ifp->if_softc;

	ifp->if_timer = 0;
	if (ifp == &sc->sc_apif) {
		if (ifp->if_flags & IFF_RUNNING) {
			ieee80211_watchdog(&sc->sc_apic);
			ifp->if_timer = 1;
		}
		return;
	}
	if (!sc->sc_running)
		return;
	if (sc->sc_tx_timer > 0 && --sc->sc_tx_timer == 0) {
		aprint_error_dev(sc->sc_dev, "transmit timeout: %d frames "
		    "queued, tx status 0x%08x, irq 0x%08x\n", sc->sc_txused,
		    bnw_reg_read4(sc, D11_DMA_TX + DMA64_TXSTATUS),
		    bnw_reg_read4(sc, D11_IRQ_REASON));
		if_statinc(ifp, if_oerrors);
		if (!TAILQ_EMPTY(&sc->sc_balist)) {
			aprint_error_dev(sc->sc_dev, "A-MPDUs off\n");
			sc->sc_ampdutx = 0;
		}
		bnw_txflush(sc);
		ifp->if_flags &= ~IFF_OACTIVE;
		sc->sc_apif.if_flags &= ~IFF_OACTIVE;
	}
	ieee80211_watchdog(&sc->sc_ic);
	ifp->if_timer = 1;
}

static int
bnw_init(struct ifnet *ifp)
{
	static const uint8_t zero[IEEE80211_ADDR_LEN];
	struct bnw_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;

	bnw_stop(ifp, 0);
	if (ic->ic_opmode != IEEE80211_M_STA &&
	    (sc->sc_apif.if_flags & IFF_RUNNING) != 0) {
		aprint_error_dev(sc->sc_dev, "not a station any more: %s "
		    "stops\n", sc->sc_apif.if_xname);
		bnw_ap_stop(&sc->sc_apif, 1);
	}

	IEEE80211_ADDR_COPY(ic->ic_myaddr, CLLADDR(ifp->if_sadl));
	bnw_dma_start(sc);
	bnw_phy_set_addrs(sc->sc_phy, ic->ic_myaddr, zero);
	bnw_phy_set_opmode(sc->sc_phy, ic->ic_opmode == IEEE80211_M_HOSTAP,
	    (ifp->if_flags & IFF_PROMISC) != 0 ||
	    ic->ic_opmode == IEEE80211_M_MONITOR, 1);
	bnw_reg_write4(sc, D11_IRQ_REASON, bnw_reg_read4(sc, D11_IRQ_REASON));
	bnw_reg_write4(sc, D11_DMA0_REASON, bnw_reg_read4(sc, D11_DMA0_REASON));
	while (bnw_reg_read4(sc, D11_XMITSTAT0) & 1)
		(void)bnw_reg_read4(sc, D11_XMITSTAT1);
	bnw_phy_mac_enable(sc->sc_phy);
	sc->sc_running = true;
	if (!sc->sc_rxgain_done) {
		/* the PHY is set up once, at the start; this stays after it */
		sc->sc_rxgain_done = true;
		if (bnw_phy_rxgain(sc->sc_phy, BNW_RXGAIN_VENDOR) == 0) {
			sc->sc_rxgain = BNW_RXGAIN_VENDOR;
			sc->sc_rxmanual = true;
		}
		if (bnw_phy_txset(sc->sc_phy,
		    BNW_TXSET_TAIL | BNW_TXSET_CCK1) == 0)
			sc->sc_txset = BNW_TXSET_TAIL | BNW_TXSET_CCK1;
	}
	bnw_set_chan(sc, ic->ic_curchan);
	bnw_reg_write4(sc, D11_IRQ_MASK, BNW_IRQ_MASK);

	ifp->if_flags |= IFF_RUNNING;
	ifp->if_flags &= ~IFF_OACTIVE;
	ifp->if_timer = 1;
	callout_schedule(&sc->sc_tick_ch, 1);

	if (ic->ic_opmode == IEEE80211_M_MONITOR)
		ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
	else if (ic->ic_roaming != IEEE80211_ROAMING_MANUAL)
		ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
	return 0;
}

static void
bnw_stop(struct ifnet *ifp, int disable)
{
	struct bnw_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;

	callout_stop(&sc->sc_scan_ch);
	callout_stop(&sc->sc_tick_ch);
	ieee80211_new_state(ic, IEEE80211_S_INIT, -1);
	ifp->if_flags &= ~(IFF_RUNNING | IFF_OACTIVE);
	ifp->if_timer = 0;
	if (!sc->sc_running)
		return;
	bnw_ap_off(sc);
	sc->sc_running = false;
	bnw_reg_write4(sc, D11_IRQ_MASK, 0);
	bnw_phy_mac_suspend(sc->sc_phy);
	bnw_dma_stop(sc);
	bnw_txflush(sc);
}

/*
 * Access point: give the microcode the current beacon.  It is called
 * again when the TIM changes, or when both templates were busy.
 */
static void
bnw_beacon_upload(struct bnw_softc *sc)
{
	struct ieee80211com *ic = sc->sc_bcnic;
	uint8_t buf[0x200];
	int len;

	if (sc->sc_beacon == NULL || !sc->sc_running ||
	    (ic == &sc->sc_apic && !sc->sc_apon))
		return;
	ieee80211_beacon_update(ic, ic->ic_bss, &sc->sc_bo, sc->sc_beacon, 0);
	len = MIN(sc->sc_beacon->m_pkthdr.len, (int)sizeof(buf) - 6);
	m_copydata(sc->sc_beacon, 0, len, buf);
	sc->sc_beacon_dirty =
	    bnw_phy_beacon_set(sc->sc_phy, buf, len) == EBUSY;
}

static void
bnw_set_tim(struct ieee80211_node *ni, int set)
{
	struct bnw_softc *sc = ni->ni_ic->ic_ifp->if_softc;

	(*sc->sc_set_tim)(ni, set);
	sc->sc_beacon_dirty = true;
	bnw_beacon_upload(sc);
}

/*
 * Keys in the chip.  Slots 0-3 hold the default (group) keys, indexed by
 * key ID; the others hold one pairwise key each, which the chip finds by
 * the station address.  Only AES-CCM is done by the chip; any other cipher
 * stays in net80211 (the key is flagged IEEE80211_KEY_SWCRYPT for it).
 */
static int
bnw_key_alloc(struct ieee80211com *ic, const struct ieee80211_key *k,
    ieee80211_keyix *keyix, ieee80211_keyix *rxkeyix)
{
	struct bnw_softc *sc = ic->ic_ifp->if_softc;
	int i;

	/*
	 * The chip decrypts group frames of our access point with slots
	 * 0-3.  bnw1 only sends with its group keys: any other slot does.
	 */
	if (ic == &sc->sc_ic && k >= &ic->ic_nw_keys[0] &&
	    k < &ic->ic_nw_keys[IEEE80211_WEP_NKID])
		i = k - ic->ic_nw_keys;
	else {
		for (i = BNW_NGROUPKEYS; i < BNW_NKEYS &&
		    sc->sc_hwkey[i].hk_used; i++)
			continue;
		if (i == BNW_NKEYS)
			return 0;	/* net80211 falls back to software */
	}
	sc->sc_hwkey[i].hk_used = true;
	*keyix = *rxkeyix = i;
	return 1;
}

static void
bnw_key_write(struct bnw_softc *sc, int i)
{
	struct bnw_hwkey *hk = &sc->sc_hwkey[i];
	int s = splnet();

	bnw_phy_key_write(sc->sc_phy, i, hk->hk_algo,
	    hk->hk_algo != 0 ? hk->hk_key : NULL,
	    hk->hk_algo != 0 ? hk->hk_mac : NULL);
	splx(s);
}

static int
bnw_key_delete(struct ieee80211com *ic, const struct ieee80211_key *k)
{
	struct bnw_softc *sc = ic->ic_ifp->if_softc;

	if (k->wk_keyix >= BNW_NKEYS)
		return 1;
	memset(&sc->sc_hwkey[k->wk_keyix], 0, sizeof(sc->sc_hwkey[0]));
	bnw_key_write(sc, k->wk_keyix);
	return 1;
}

static int
bnw_key_set(struct ieee80211com *ic, const struct ieee80211_key *k,
    const uint8_t mac[IEEE80211_ADDR_LEN])
{
	struct bnw_softc *sc = ic->ic_ifp->if_softc;
	struct bnw_hwkey *hk;

	if (k->wk_keyix >= BNW_NKEYS)
		return (k->wk_flags & IEEE80211_KEY_SWCRYPT) != 0;
	hk = &sc->sc_hwkey[k->wk_keyix];
	hk->hk_used = true;
	if ((k->wk_flags & IEEE80211_KEY_SWCRYPT) ||
	    k->wk_cipher->ic_cipher != IEEE80211_CIPHER_AES_CCM ||
	    k->wk_keylen != 16) {
		hk->hk_algo = 0;
		bnw_key_write(sc, k->wk_keyix);
		return (k->wk_flags & IEEE80211_KEY_SWCRYPT) != 0;
	}
	hk->hk_algo = BNW_ALGO_AES;
	memcpy(hk->hk_key, k->wk_key, 16);
	IEEE80211_ADDR_COPY(hk->hk_mac, mac);
	bnw_key_write(sc, k->wk_keyix);
	if (sc->sc_if.if_flags & IFF_DEBUG)
		printf("%s: AES-CCM key in chip slot %d\n",
		    device_xname(sc->sc_dev), k->wk_keyix);
	return 1;
}

static struct ieee80211_node *
bnw_node_alloc(struct ieee80211_node_table *nt)
{
	struct bnw_node *bn;

	bn = malloc(sizeof(*bn), M_80211_NODE, M_NOWAIT | M_ZERO);
	return bn != NULL ? &bn->bn_ni : NULL;
}

/* AMRR: once a second, move each station's rate by its retry ratio */
static void
bnw_amrr_node(void *arg, struct ieee80211_node *ni)
{
	struct bnw_softc *sc = arg;
	struct bnw_node *bn = (struct bnw_node *)ni;
	int old = ni->ni_txrate;

	if (ni->ni_rates.rs_nrates == 0 ||
	    bn->bn_amn.amn_success_threshold == 0)
		return;
	if (bnw_ht_tx(ni)) {
		bnw_ba_tick(sc, bn);
		old = bn->bn_mcs;
		bnw_ht_choose(bn);
		if (bn->bn_mcs != old && (sc->sc_if.if_flags & IFF_DEBUG))
			printf("%s: %s MCS %d -> %d\n",
			    device_xname(sc->sc_dev),
			    ether_sprintf(ni->ni_macaddr), old, bn->bn_mcs);
		return;
	}
	ieee80211_amrr_choose(&sc->sc_amrr, ni, &bn->bn_amn);
	if (ni->ni_txrate != old && (sc->sc_if.if_flags & IFF_DEBUG))
		printf("%s: %s rate %d -> %d (x 500 kb/s)\n",
		    device_xname(sc->sc_dev), ether_sprintf(ni->ni_macaddr),
		    ni->ni_rates.rs_rates[old] & IEEE80211_RATE_VAL,
		    ni->ni_rates.rs_rates[ni->ni_txrate] & IEEE80211_RATE_VAL);
}

/* Start at 24 Mb/s or the best rate below it; AMRR takes it from there. */
static void
bnw_newassoc(struct ieee80211_node *ni, int isnew)
{
	struct bnw_softc *sc = ni->ni_ic->ic_ifp->if_softc;
	struct bnw_node *bn = (struct bnw_node *)ni;
	int i;

	ieee80211_amrr_node_init(&sc->sc_amrr, &bn->bn_amn);
	if (ni->ni_flags & IEEE80211_NODE_HT) {
		/* MCS 0 to 7 without gaps; start at MCS 3, 26 Mb/s */
		for (i = 0; i < BNW_NMCS - 1 &&
		    (ni->ni_rxmcs[0] & (2 << i)) != 0; i++)
			continue;
		bn->bn_ba.ba_tries = 0;
		bn->bn_maxmcs = i;
		bn->bn_mcs = MIN(3, i);
		memset(bn->bn_htcnt, 0, sizeof(bn->bn_htcnt));
		memset(bn->bn_htok, 0, sizeof(bn->bn_htok));
		memset(bn->bn_htprob, 0, sizeof(bn->bn_htprob));
	}

	for (i = ni->ni_rates.rs_nrates - 1; i > 0 &&
	    (ni->ni_rates.rs_rates[i] & IEEE80211_RATE_VAL) > 48; i--)
		continue;
	ni->ni_txrate = MAX(i, 0);
	if (ni != ni->ni_ic->ic_bss)
		printf("%s: station %s %sassociated, aid %d, %d rates, "
		    "start %d.%d Mb/s\n", ni->ni_ic->ic_ifp->if_xname,
		    ether_sprintf(ni->ni_macaddr), isnew ? "" : "re",
		    IEEE80211_AID(ni->ni_associd), ni->ni_rates.rs_nrates,
		    (ni->ni_rates.rs_rates[ni->ni_txrate] &
		    IEEE80211_RATE_VAL) / 2,
		    (ni->ni_rates.rs_rates[ni->ni_txrate] & 1) * 5);
	if (ni->ni_flags & IEEE80211_NODE_HT)
		printf("%s: 802.11n, up to MCS %d, start MCS %d, "
		    "capabilities 0x%04x, A-MPDU 0x%02x\n",
		    ni->ni_ic->ic_ifp->if_xname, bn->bn_maxmcs, bn->bn_mcs,
		    ni->ni_htcaps, ni->ni_ampdu_param);
}

/*
 * WMM parameters are only for the stations: this driver sends everything
 * through one FIFO, which keeps the parameters of the initial values.
 */
static int
bnw_wme_update(struct ieee80211com *ic)
{
	return 0;
}

static void
bnw_updateslot(struct ifnet *ifp)
{
	struct bnw_softc *sc = ifp->if_softc;

	if (sc->sc_running)
		bnw_phy_set_slot(sc->sc_phy,
		    (sc->sc_ic.ic_flags & IEEE80211_F_SHSLOT) != 0 &&
		    (!sc->sc_apon ||
		    (sc->sc_apic.ic_flags & IEEE80211_F_SHSLOT) != 0));
}

/*
 * The rates we say we understand when we join a network.  Some access
 * points stay at a rate that does not get through to us; without the high
 * rates in the association request they cannot.  11 stands for 802.11b
 * only: without 6 and 9 Mb/s, which are OFDM.
 */
static void
bnw_sta_rates(struct bnw_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	const struct ieee80211_rateset *all = &ieee80211_std_rateset_11g;
	struct ieee80211_rateset *rs = &ic->ic_sup_rates[IEEE80211_MODE_11G];
	const int max = ic->ic_opmode == IEEE80211_M_STA ? sc->sc_starate : 0;
	int i, n = 0, r;

	for (i = 0; i < all->rs_nrates; i++) {
		r = all->rs_rates[i] & IEEE80211_RATE_VAL;
		if (max == 0 || (r <= max * 2 &&
		    (max != 11 || (r != 12 && r != 18))))
			rs->rs_rates[n++] = all->rs_rates[i];
	}
	rs->rs_nrates = n;
	/* a limit is for the old rates only, so without 802.11n */
	if (ic->ic_opmode == IEEE80211_M_STA) {
		if (max == 0 && (sc->sc_apic.ic_flags_ext & IEEE80211_FEXT_HT))
			ic->ic_flags_ext |= IEEE80211_FEXT_HT;
		else
			ic->ic_flags_ext &= ~IEEE80211_FEXT_HT;
		ic->ic_htcaps = sc->sc_stacap & BNW_STACAP_HT;
		ic->ic_sup_mcs[1] =
		    (sc->sc_stacap & BNW_STACAP_2STREAMS) ? 0xff : 0;
		if (sc->sc_stacap & BNW_STACAP_LONGPRE) {
			ic->ic_caps &= ~IEEE80211_C_SHPREAMBLE;
			ic->ic_flags &= ~IEEE80211_F_SHPREAMBLE;
		} else
			ic->ic_caps |= IEEE80211_C_SHPREAMBLE;
	}
}

static int
bnw_newstate(struct ieee80211com *ic, enum ieee80211_state nstate, int arg)
{
	static const uint8_t zero[IEEE80211_ADDR_LEN];
	struct bnw_softc *sc = ic->ic_ifp->if_softc;
	int error;

	if (nstate == IEEE80211_S_INIT || nstate == IEEE80211_S_SCAN)
		bnw_sta_rates(sc);
	callout_stop(&sc->sc_scan_ch);
	/* it follows us to the next channel, see below */
	bnw_ap_off(sc);
	if (nstate != IEEE80211_S_INIT && sc->sc_running) {
		bnw_set_chan(sc, ic->ic_curchan);
		bnw_phy_set_addrs(sc->sc_phy, ic->ic_myaddr,
		    nstate == IEEE80211_S_SCAN ? zero : ic->ic_bss->ni_bssid);
	}
	if (sc->sc_beacon != NULL && sc->sc_bcnic == ic) {
		m_freem(sc->sc_beacon);
		sc->sc_beacon = NULL;
	}
	error = (*sc->sc_newstate)(ic, nstate, arg);
	if (nstate == IEEE80211_S_SCAN && sc->sc_running)
		callout_schedule(&sc->sc_scan_ch, hz / 5);
	if (nstate == IEEE80211_S_RUN)
		sc->sc_lastap = time_uptime;
	if (nstate == IEEE80211_S_RUN && sc->sc_running) {
		if (sc->sc_txcalchan != sc->sc_curchan) {
			int s = splnet();

			/* on failure the transmitter works uncalibrated */
			sc->sc_txcal = bnw_phy_txcal(sc->sc_phy, 1) == 0;
			sc->sc_txcalchan = sc->sc_curchan;
			splx(s);
		}
		bnw_newassoc(ic->ic_bss, 1);
		bnw_updateslot(ic->ic_ifp);
		if (ic->ic_opmode == IEEE80211_M_HOSTAP) {
			sc->sc_bcnic = ic;
			sc->sc_beacon = ieee80211_beacon_alloc(ic, ic->ic_bss,
			    &sc->sc_bo);
			if (sc->sc_beacon == NULL)
				aprint_error_dev(sc->sc_dev, "no beacon\n");
			bnw_phy_beacon_interval(sc->sc_phy,
			    ic->ic_bss->ni_intval, 0);
			bnw_beacon_upload(sc);
		}
		bnw_ap_on(sc);
	}
	return error;
}

/*
 * bnw1.  The microcode does both roles in access point mode: it answers
 * whatever is sent to our address, passes up group frames from the BSSID
 * in its address filter (that of the network bnw0 is in), and does not
 * take over the clock from beacons.  There is one radio, so bnw1 is on the
 * air only while bnw0 is associated, and on that channel.
 */
static void
bnw_ap_on(struct bnw_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_apic;
	struct ieee80211_channel *c;
	uint32_t clock;
	int i;

	if (sc->sc_apon || !sc->sc_running ||
	    sc->sc_ic.ic_opmode != IEEE80211_M_STA ||
	    sc->sc_ic.ic_state != IEEE80211_S_RUN ||
	    (sc->sc_apif.if_flags & IFF_RUNNING) == 0 ||
	    ic->ic_state != IEEE80211_S_RUN)
		return;
	c = &ic->ic_channels[sc->sc_curchan];
	ic->ic_curchan = ic->ic_ibss_chan = ic->ic_des_chan = c;
	ic->ic_bss->ni_chan = c;

	if (sc->sc_beacon != NULL)
		m_freem(sc->sc_beacon);
	sc->sc_bcnic = ic;
	sc->sc_beacon = ieee80211_beacon_alloc(ic, ic->ic_bss, &sc->sc_bo);
	if (sc->sc_beacon == NULL) {
		aprint_error_ifnet(&sc->sc_apif, "no beacon\n");
		return;
	}
	ic->ic_flags |= IEEE80211_F_TIMUPDATE;
	/* bnw0 may have been down in between */
	for (i = BNW_NGROUPKEYS; i < BNW_NKEYS; i++)
		if (sc->sc_hwkey[i].hk_algo != 0)
			bnw_key_write(sc, i);
	sc->sc_apon = true;
	bnw_beacon_upload(sc);
	bnw_updateslot(&sc->sc_apif);
	/* from here on the clock is not set by the other network any more */
	bnw_phy_set_opmode(sc->sc_phy, 1,
	    (sc->sc_if.if_flags & IFF_PROMISC) != 0, 1);
	clock = bnw_phy_beacon_interval(sc->sc_phy, ic->ic_bss->ni_intval, 1);
	aprint_normal_ifnet(&sc->sc_apif, "on the air, channel %d, clock 0x%08x\n",
	    sc->sc_curchan, clock);
}

static void
bnw_ap_off(struct bnw_softc *sc)
{
	if (!sc->sc_apon)
		return;
	sc->sc_apon = false;
	if (sc->sc_running) {
		bnw_phy_set_opmode(sc->sc_phy, 0,
		    (sc->sc_if.if_flags & IFF_PROMISC) != 0, 1);
		bnw_updateslot(&sc->sc_if);
	}
	aprint_normal_ifnet(&sc->sc_apif, "off the air\n");
}

static int
bnw_ap_newstate(struct ieee80211com *ic, enum ieee80211_state nstate, int arg)
{
	struct bnw_softc *sc = ic->ic_ifp->if_softc;
	int error;

	/* at the end, the stations are told first */
	if (nstate != IEEE80211_S_INIT)
		bnw_ap_off(sc);
	error = (*sc->sc_newstate)(ic, nstate, arg);
	/*
	 * With its channel given, "scan" goes on to "run" in the call above.
	 * All is done then; do not take it off the air again.
	 */
	if (ic->ic_state != nstate)
		return error;
	bnw_ap_off(sc);
	if (sc->sc_beacon != NULL && sc->sc_bcnic == ic) {
		m_freem(sc->sc_beacon);
		sc->sc_beacon = NULL;
	}
	if (nstate == IEEE80211_S_RUN) {
		bnw_newassoc(ic->ic_bss, 1);
		bnw_ap_on(sc);
	}
	return error;
}

static int
bnw_ap_init(struct ifnet *ifp)
{
	struct bnw_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_apic;

	bnw_ap_stop(ifp, 0);
	if (ic->ic_opmode != IEEE80211_M_HOSTAP)
		return EINVAL;
	if (sc->sc_ic.ic_opmode != IEEE80211_M_STA)
		return EBUSY;		/* bnw0 is the access point */
	IEEE80211_ADDR_COPY(ic->ic_myaddr, CLLADDR(ifp->if_sadl));
	/* no scan of its own */
	ic->ic_des_chan = &ic->ic_channels[MIN(sc->sc_curchan, 11)];
	ifp->if_flags |= IFF_RUNNING;
	ifp->if_flags &= ~IFF_OACTIVE;
	ifp->if_timer = 1;
	return ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
}

static void
bnw_ap_stop(struct ifnet *ifp, int disable)
{
	struct bnw_softc *sc = ifp->if_softc;
	struct bnw_node *bn, *next;

	ieee80211_new_state(&sc->sc_apic, IEEE80211_S_INIT, -1);
	TAILQ_FOREACH_SAFE(bn, &sc->sc_balist, bn_balist, next)
		if (bn->bn_ni.ni_ic == &sc->sc_apic)
			bnw_ba_reset(sc, bn, false);
	ifp->if_flags &= ~(IFF_RUNNING | IFF_OACTIVE);
	ifp->if_timer = 0;
}

static int
bnw_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	struct bnw_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = bnw_ifp2ic(sc, ifp);
	const bool ap = ic == &sc->sc_apic;
	int s, error = 0;

	s = splnet();
	switch (cmd) {
	case SIOCSIFFLAGS:
		if ((error = ifioctl_common(ifp, cmd, data)) != 0)
			break;
		if (ifp->if_flags & IFF_UP) {
			if ((ifp->if_flags & IFF_RUNNING) == 0)
				error = (*ifp->if_init)(ifp);
			else if (!ap)
				bnw_phy_set_opmode(sc->sc_phy,
				    ic->ic_opmode == IEEE80211_M_HOSTAP ||
				    sc->sc_apon,
				    (ifp->if_flags & IFF_PROMISC) != 0 ||
				    ic->ic_opmode == IEEE80211_M_MONITOR, 1);
		} else if (ifp->if_flags & IFF_RUNNING)
			(*ifp->if_stop)(ifp, 1);
		break;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		/* all multicast frames of the BSS are received anyway */
		if ((error = ether_ioctl(ifp, cmd, data)) == ENETRESET)
			error = 0;
		break;
	default:
		error = ieee80211_ioctl(ic, cmd, data);
		break;
	}
	if (error == ENETRESET) {
		if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
		    (IFF_UP | IFF_RUNNING) &&
		    (ap || ic->ic_roaming != IEEE80211_ROAMING_MANUAL))
			error = (*ifp->if_init)(ifp);
		else
			error = 0;
	}
	splx(s);
	return error;
}

static int
bnw_media_change(struct ifnet *ifp)
{
	int error;

	error = ieee80211_media_change(ifp);
	if (error != ENETRESET)
		return error;
	if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) == (IFF_UP | IFF_RUNNING))
		return (*ifp->if_init)(ifp);
	return 0;
}

/* hw.bnw0.ht: takes effect when a station associates */
static int
bnw_sysctl_ht(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	struct ieee80211com *ic;
	int i;
	struct mbuf *m;
	int error, s, val = sc->sc_ht;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val != 0 && val != 1)
		return EINVAL;
	s = splnet();
	sc->sc_ht = val;
	for (i = 0; i < 2; i++) {
		ic = i == 0 ? &sc->sc_ic : &sc->sc_apic;
		if (val) {
			ic->ic_flags |= IEEE80211_F_WME;
			ic->ic_flags_ext |= IEEE80211_FEXT_HT;
		} else {
			ic->ic_flags &= ~IEEE80211_F_WME;
			ic->ic_flags_ext &= ~IEEE80211_FEXT_HT;
		}
	}
	ic = sc->sc_bcnic;
	if (sc->sc_beacon != NULL && ic->ic_state == IEEE80211_S_RUN &&
	    (m = ieee80211_beacon_alloc(ic, ic->ic_bss, &sc->sc_bo)) != NULL) {
		m_freem(sc->sc_beacon);
		sc->sc_beacon = m;
		ic->ic_flags |= IEEE80211_F_TIMUPDATE;
		bnw_beacon_upload(sc);
	}
	splx(s);
	return 0;
}

static int
bnw_sysctl_htmcs(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, val = sc->sc_htmcs;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val < -1 || val >= BNW_NMCS)
		return EINVAL;
	sc->sc_htmcs = val;
	return 0;
}

/*
 * Bring-up aid: hw.bnw0.regval reads or writes the 16-bit word that
 * hw.bnw0.reg names: 0x0nnnn a register of the 802.11 core, 0x1nnnn shared
 * memory (byte offset), 0x2nnnn a scratch register of the microcode.
 */
static int
bnw_sysctl_regval(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	const u_int space = (u_int)sc->sc_regaddr >> 16;
	const uint16_t off = sc->sc_regaddr & 0xfffe;
	int error, s, val = 0;

	if (!sc->sc_running)
		return ENXIO;
	/* other core registers may not exist: bus error */
	if (space == 0 && !(off >= 0x680 && off <= 0x69e) && off != 0x490 &&
	    off != 0x3e0 && off != 0x3fc && off != 0x3fe)
		return EINVAL;
	if (space > 2 ||
	    (space == 1 && off >= 0x2000) || (space == 2 && off >= 0x80))
		return EINVAL;
	s = splnet();
	if (newp != NULL)
		;
	else if (space == 0)
		val = bnw_reg_read2(sc, off);
	else if (space == 1)
		val = bnw_shm_read2(sc, SHM_SHARED, off);
	else
		val = bnw_shm_read2(sc, SHM_SCRATCH, sc->sc_regaddr & 0x7f);
	splx(s);
	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	s = splnet();
	if (space == 0)
		bnw_reg_write2(sc, off, val);
	else if (space == 1)
		bnw_shm_write2(sc, SHM_SHARED, off, val);
	else
		bnw_shm_write2(sc, SHM_SCRATCH, sc->sc_regaddr & 0x7f, val);
	splx(s);
	return 0;
}

static int
bnw_sysctl_txant(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, val = sc->sc_txant;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val < BNW_TXANT_0 || val > BNW_TXANT_CDD)
		return EINVAL;
	sc->sc_txant = val;
	return 0;
}

static int
bnw_sysctl_txpower(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, s, val = sc->sc_txpower;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val != 0 && (val < 8 || val > 20))
		return EINVAL;
	if (!sc->sc_running)
		return ENXIO;
	s = splnet();
	sc->sc_txpower = val;
	bnw_phy_set_txpower(sc->sc_phy, val);
	splx(s);
	return 0;
}

/* Bring-up aid: how often each bit of ifsstat (0x690) is set, of 1000. */
static int
bnw_sysctl_ifsstat(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	u_int bit[16];
	char buf[128];
	uint16_t v;
	size_t n = 0;
	int i, j, s;

	if (!sc->sc_running)
		return ENXIO;
	memset(bit, 0, sizeof(bit));
	for (i = 0; i < 1000; i++) {
		s = splnet();
		v = bnw_reg_read2(sc, 0x690);
		splx(s);
		for (j = 0; j < 16; j++)
			bit[j] += (v >> j) & 1;
		DELAY(20);
	}
	for (j = 0; j < 16; j++)
		n += snprintf(buf + n, sizeof(buf) - n, "%u ", bit[j]);
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

static int
bnw_sysctl_httest(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, val = sc->sc_httest;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val < 0 || val > (BNW_HTTEST_LEGACY | BNW_HTTEST_SWCRYPT))
		return EINVAL;
	sc->sc_httest = val;
	return 0;
}

/* hw.bnw0.ampdurx: 0 declines new Block Ack agreements */
static int
bnw_sysctl_ampdurx(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, val = sc->sc_ic.ic_ba_rxwin != 0;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val != 0 && val != 1)
		return EINVAL;
	sc->sc_ic.ic_ba_rxwin = sc->sc_apic.ic_ba_rxwin =
	    val ? BNW_BA_RXWIN : 0;
	return 0;
}

static int
bnw_sysctl_bastats(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	const struct ieee80211_ba_stats *bs = &sc->sc_ic.ic_ba_stats;
	char buf[256];

	snprintf(buf, sizeof(buf), "agreed %u declined %u inorder %u held %u "
	    "gap %u beyond %u old %u dup %u restart %u bar %u",
	    bs->bs_agreed, bs->bs_declined, bs->bs_inorder, bs->bs_held,
	    bs->bs_gap, bs->bs_beyond, bs->bs_old, bs->bs_dup, bs->bs_restart,
	    bs->bs_bar);
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

/* hw.bnw0.ampdutx: most frames in an A-MPDU we send, 0 = none */
static int
bnw_sysctl_ampdutx(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, val = sc->sc_ampdutx;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val < 0 || val > BNW_BA_TXMAX)
		return EINVAL;
	sc->sc_ampdutx = val;
	return 0;
}

static int
bnw_sysctl_batxstats(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	char buf[320];

	snprintf(buf, sizeof(buf), "asked %u agreed %u refused %u ampdus %u "
	    "frames %u again %u lost %u noba %u supr %u bar %u qdrop %u "
	    "nostat %u", sc->sc_bs.asked, sc->sc_bs.agreed, sc->sc_bs.refused,
	    sc->sc_bs.ampdus, sc->sc_bs.frames, sc->sc_bs.again,
	    sc->sc_bs.lost, sc->sc_bs.noba, sc->sc_bs.supr, sc->sc_bs.bar,
	    sc->sc_bs.qdrop, sc->sc_bs.nostat);
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

/* counters by MCS: "sent/acknowledged at once" and "received" */
static int
bnw_sysctl_htstats(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	char buf[512];
	size_t n = 0;
	int i;

	n = snprintf(buf, sizeof(buf), "tx");
	for (i = 0; i < BNW_NMCS && n < sizeof(buf); i++)
		n += snprintf(buf + n, sizeof(buf) - n, " %u/%u",
		    sc->sc_nmcstx[i], sc->sc_nmcsok[i]);
	if (n < sizeof(buf))
		n += snprintf(buf + n, sizeof(buf) - n, " rx");
	for (i = 0; i <= BNW_NMCS * 2 && n < sizeof(buf); i++)
		n += snprintf(buf + n, sizeof(buf) - n, " %u",
		    sc->sc_nmcsrx[i]);
	if (n < sizeof(buf))
		n += snprintf(buf + n, sizeof(buf) - n, " big %u",
		    sc->sc_namsdu);
	for (i = 0; i < (int)__arraycount(bnw_rxforms) &&
	    n < (int)sizeof(buf); i++)
		n += snprintf(buf + n, sizeof(buf) - n, " %s %u",
		    bnw_rxforms[i], sc->sc_nrxform[i]);
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

/*
 * As a station: data frames received by rate in Mb/s, "all/repeated", and
 * what became of those that went no further.
 */
static int
bnw_sysctl_starx(SYSCTLFN_ARGS)
{
	static const char *const cck[] = { "1", "2", "5.5", "11" };
	static const struct { uint8_t code, mbps; } ofdm[] = {
		{ 0xb, 6 }, { 0xf, 9 }, { 0xa, 12 }, { 0xe, 18 },
		{ 0x9, 24 }, { 0xd, 36 }, { 0x8, 48 }, { 0xc, 54 },
	};
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	const struct ieee80211_stats *st = &sc->sc_ic.ic_stats;
	char buf[512];
	size_t n = 0;
	int i;

	for (i = 0; i < __arraycount(cck) && n < sizeof(buf); i++)
		n += snprintf(buf + n, sizeof(buf) - n, "%s:%u/%u ", cck[i],
		    sc->sc_nstarx[0][i], sc->sc_nstaretry[0][i]);
	for (i = 0; i < __arraycount(ofdm) && n < sizeof(buf); i++)
		n += snprintf(buf + n, sizeof(buf) - n, "%u:%u/%u ",
		    ofdm[i].mbps, sc->sc_nstarx[1][ofdm[i].code],
		    sc->sc_nstaretry[1][ofdm[i].code]);
	if (n < sizeof(buf))
		snprintf(buf + n, sizeof(buf) - n,
		    "dup %u replay %u nokey %u decap %u",
		    st->is_rx_dup, st->is_rx_ccmpreplay, sc->sc_nrxnodec,
		    st->is_rx_decap);
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

/* Stations associated with our access point. */
static int
bnw_sysctl_stations(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int val = sc->sc_ic.ic_sta_assoc + sc->sc_apic.ic_sta_assoc;

	node.sysctl_data = &val;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

/* Used from the next association on. */
static int
bnw_sysctl_starate(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, val = sc->sc_starate;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	/* an access point that insists on 24 is not joined below that */
	if (val != 0 && (val < 11 || val > 54))
		return EINVAL;
	sc->sc_starate = val;
	return 0;
}

/* Used from the next association on, too. */
static int
bnw_sysctl_stacap(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, val = sc->sc_stacap;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	/* the receiver runs at 20 MHz, never let anybody believe more */
	if ((val & ~BNW_STACAP_ALL) != 0 ||
	    (val & (IEEE80211_HTCAP_CHWIDTH40 | IEEE80211_HTCAP_SGI40)) != 0)
		return EINVAL;
	sc->sc_stacap = val;
	return 0;
}

/* How our frames end, BNW_TXSET_*; at once, for comparing. */
static int
bnw_sysctl_txset(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, s, val = sc->sc_txset;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if ((val & ~(BNW_TXSET_TAIL | BNW_TXSET_CCK1)) != 0)
		return EINVAL;
	if (!sc->sc_running)
		return ENXIO;
	s = splnet();
	error = bnw_phy_txset(sc->sc_phy, val);
	if (error == 0)
		sc->sc_txset = val;
	splx(s);
	return error != 0 ? EIO : 0;
}

/* Transmit calibration: 1 = run it now, 0 = take the result out again. */
static int
bnw_sysctl_txcal(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, s, val = sc->sc_txcal;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val != 0 && val != 1)
		return EINVAL;
	if (!sc->sc_running)
		return ENXIO;
	s = splnet();
	error = bnw_phy_txcal(sc->sc_phy, val);
	splx(s);
	if (error != 0)
		return EIO;
	sc->sc_txcal = val;
	return 0;
}

/*
 * Receive gains: 0 as Linux b43, 1 and 2 as brcmsmac, 3 our own; 4 chooses
 * between 0 and 3; 5 as the vendor driver (the default).  Reads as the set in
 * use.
 */
static int
bnw_sysctl_rxgain(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	int error, s, val = sc->sc_rxgain;

	node.sysctl_data = &val;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (val < 0 || val > BNW_RXGAIN_VENDOR)
		return EINVAL;
	if (!sc->sc_running)
		return ENXIO;
	s = splnet();
	sc->sc_rxmanual = val != BNW_RXGAIN_AUTO;
	sc->sc_rxwait = 0;
	sc->sc_rxsum = sc->sc_rxn = sc->sc_rxlook = 0;
	if (!sc->sc_rxmanual)
		val = BNW_RXGAIN_NEAR;
	error = bnw_phy_rxgain(sc->sc_phy, val);
	splx(s);
	if (error != 0)
		return EIO;
	sc->sc_rxgain = val;
	return 0;
}

static int
bnw_sysctl_ucstat(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	char buf[320];
	int s;

	if (!sc->sc_running)
		return ENXIO;
	s = splnet();
	bnw_phy_ucstat(sc->sc_phy, buf, sizeof(buf));
	splx(s);
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

static int
bnw_sysctl_rxgainregs(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	char buf[512];
	int error, s;

	if (!sc->sc_running)
		return ENXIO;
	buf[0] = '\0';
	s = splnet();
	error = bnw_phy_rxshow(sc->sc_phy, buf, sizeof(buf));
	splx(s);
	if (error != 0)
		return EIO;
	node.sysctl_data = buf;
	node.sysctl_size = strlen(buf) + 1;
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

/*
 * Bring-up aid: change single receive gain values, all in hex, as in
 * "283=3640,t0.8=9" (register 0x283; table 0, offset 8).  hw.bnw0.rxgain
 * puts them back.  All are checked before the first is written.
 */
static int
bnw_sysctl_rxset(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bnw_softc *sc = node.sysctl_data;
	char buf[128], *p, *e;
	u_long table, off, val;
	int error, pass, s;

	buf[0] = '\0';
	node.sysctl_data = buf;
	node.sysctl_size = sizeof(buf);
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	if (!sc->sc_running)
		return ENXIO;
	for (pass = 0; pass < 2; pass++) {
		for (p = buf;; p = e + 1) {
			table = 0;
			if (*p == 't') {
				table = strtoul(p + 1, &e, 16) + 1;
				if (*e != '.' || table > 4)
					return EINVAL;
				p = e + 1;
			}
			off = strtoul(p, &e, 16);
			if (e == p || *e != '=')
				return EINVAL;
			p = e + 1;
			val = strtoul(p, &e, 16);
			if (e == p || (*e != ',' && *e != '\0') ||
			    off > 0xffff || val > 0xffff)
				return EINVAL;
			s = splnet();
			sc->sc_rxmanual = true;
			error = bnw_phy_rxset(sc->sc_phy, (int)table - 1, off,
			    val, pass == 0);
			splx(s);
			if (error != 0)
				return pass == 0 ? EINVAL : EIO;
			if (*e == '\0')
				break;
		}
	}
	return 0;
}

static void
bnw_sysctl_attach(struct bnw_softc *sc)
{
	const struct sysctlnode *node;

	sc->sc_txant = BNW_TXANT_BOTH;
	if (sysctl_createv(&sc->sc_sysctllog, 0, NULL, &node, 0,
	    CTLTYPE_NODE, device_xname(sc->sc_dev),
	    SYSCTL_DESCR("BCM43217 wireless"), NULL, 0, NULL, 0,
	    CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "ht", SYSCTL_DESCR("802.11n in access point mode"),
	    bnw_sysctl_ht, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "htmcs", SYSCTL_DESCR("fixed MCS, or -1"),
	    bnw_sysctl_htmcs, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "httest",
	    SYSCTL_DESCR("802.11n tests: 1 = 11g rates, 2 = software AES"),
	    bnw_sysctl_httest, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_STRING, "htstats", SYSCTL_DESCR("802.11n frames by MCS"),
	    bnw_sysctl_htstats, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_STRING, "starx",
	    SYSCTL_DESCR("as a station: received frames by rate"),
	    bnw_sysctl_starx, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "starate",
	    SYSCTL_DESCR("as a station: highest rate in Mb/s, 0 = all"),
	    bnw_sysctl_starate, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
	    CTLFLAG_READWRITE | CTLFLAG_HEX, CTLTYPE_INT, "stacap",
	    SYSCTL_DESCR("as a station: HT capabilities, 0x10000 = 2 streams, "
	    "0x20000 = long preamble"),
	    bnw_sysctl_stacap, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "txset", SYSCTL_DESCR("end of transmitted frames: "
	    "1 = amplifier on longer, 2 = 802.11b from one antenna"),
	    bnw_sysctl_txset, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "rxgain", SYSCTL_DESCR("set of receive gains"),
	    bnw_sysctl_rxgain, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_STRING, "rxgainregs", SYSCTL_DESCR("receive gains in use"),
	    bnw_sysctl_rxgainregs, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_STRING, "ucstat", SYSCTL_DESCR("microcode counters"),
	    bnw_sysctl_ucstat, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_STRING, "rxset", SYSCTL_DESCR("change receive gains"),
	    bnw_sysctl_rxset, 0, (void *)sc, 128, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "ampdurx", SYSCTL_DESCR("accept A-MPDUs"),
	    bnw_sysctl_ampdurx, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "ampdutx",
	    SYSCTL_DESCR("most frames in a sent A-MPDU, 0 = off"),
	    bnw_sysctl_ampdutx, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_STRING, "batxstats", SYSCTL_DESCR("sent A-MPDUs"),
	    bnw_sysctl_batxstats, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "txcal",
	    SYSCTL_DESCR("transmit calibration: 1 = run now, 0 = none"),
	    bnw_sysctl_txcal, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_STRING, "bastats", SYSCTL_DESCR("A-MPDU reordering"),
	    bnw_sysctl_bastats, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_INT, "stations",
	    SYSCTL_DESCR("stations associated with our access point"),
	    bnw_sysctl_stations, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_INT, "rxdbm",
	    SYSCTL_DESCR("signal of the last frame from a station, dBm"),
	    NULL, 0, &sc->sc_rxdbm, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_INT, "rxdbm0", SYSCTL_DESCR("the same, chain 0"),
	    NULL, 0, &sc->sc_rxchain[0], 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_INT, "rxdbm1", SYSCTL_DESCR("the same, chain 1"),
	    NULL, 0, &sc->sc_rxchain[1], 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "txant",
	    SYSCTL_DESCR("data frames from chain: 1 = 0, 2 = 1, 3 = both, "
	    "4 = both with CDD"),
	    bnw_sysctl_txant, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "txpower",
	    SYSCTL_DESCR("transmit power limit in dBm, 0 = regulations"),
	    bnw_sysctl_txpower, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "reg", SYSCTL_DESCR("what regval shows"),
	    NULL, 0, &sc->sc_regaddr, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL,
	    CTLFLAG_READWRITE | CTLFLAG_HEX, CTLTYPE_INT, "regval",
	    SYSCTL_DESCR("register or microcode memory at reg"),
	    bnw_sysctl_regval, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &node, NULL, 0,
	    CTLTYPE_STRING, "ifsstat", SYSCTL_DESCR("medium state samples"),
	    bnw_sysctl_ifsstat, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
}

static void
bnw_ic_attach(struct bnw_softc *sc, struct ieee80211com *ic, struct ifnet *ifp)
{
	const bool ap = ic == &sc->sc_apic;
	int i;

	ic->ic_ifp = ifp;
	ic->ic_phytype = IEEE80211_T_OFDM;
	ic->ic_opmode = ap ? IEEE80211_M_HOSTAP : IEEE80211_M_STA;
	ic->ic_state = IEEE80211_S_INIT;
	ic->ic_caps = IEEE80211_C_HOSTAP | IEEE80211_C_MONITOR |
	    IEEE80211_C_SHPREAMBLE |
	    IEEE80211_C_SHSLOT | IEEE80211_C_WPA | IEEE80211_C_AES_CCM |
	    IEEE80211_C_WME | IEEE80211_C_HT;
	ic->ic_wme.wme_update = bnw_wme_update;
	ic->ic_htcaps = IEEE80211_HTCAP_SMPS_OFF;	/* 20 MHz, long GI */
	sc->sc_stacap = IEEE80211_HTCAP_SMPS_OFF;
	ic->ic_ampdu_params = BNW_AMPDU_PARAMS;
	ic->ic_ba_rxwin = BNW_BA_RXWIN;
	ic->ic_sup_mcs[0] = 0xff;			/* one stream */
	/*
	 * 802.11n, and WMM, which it needs.  hw.bnw0.ht=0 turns both off
	 * for the stations that associate afterwards.
	 */
	ic->ic_flags |= IEEE80211_F_WME;
	ic->ic_flags_ext |= IEEE80211_FEXT_HT;
	ic->ic_sup_rates[IEEE80211_MODE_11B] = ieee80211_std_rateset_11b;
	ic->ic_sup_rates[IEEE80211_MODE_11G] = ieee80211_std_rateset_11g;
	/* the imported 2057 rev 14 channel table ends at channel 11 */
	for (i = 1; i <= 11; i++) {
		ic->ic_channels[i].ic_freq =
		    ieee80211_ieee2mhz(i, IEEE80211_CHAN_2GHZ);
		ic->ic_channels[i].ic_flags = IEEE80211_CHAN_CCK |
		    IEEE80211_CHAN_OFDM | IEEE80211_CHAN_DYN |
		    IEEE80211_CHAN_2GHZ;
	}

	if_initialize(ifp);
	ieee80211_ifattach(ic);
	ifp->if_percpuq = if_percpuq_create(ifp);
	if_register(ifp);
	sc->sc_newstate = ic->ic_newstate;
	ic->ic_newstate = ap ? bnw_ap_newstate : bnw_newstate;
	ic->ic_newassoc = bnw_newassoc;
	ic->ic_node_alloc = bnw_node_alloc;
	ic->ic_crypto.cs_key_alloc = bnw_key_alloc;
	ic->ic_crypto.cs_key_delete = bnw_key_delete;
	ic->ic_crypto.cs_key_set = bnw_key_set;
	ic->ic_updateslot = bnw_updateslot;
	ic->ic_ba_tx_resp = bnw_ba_resp;
	ic->ic_ba_tx_stop = bnw_ba_stop;
	ic->ic_ba_tx_newkey = bnw_ba_newkey;
	sc->sc_set_tim = ic->ic_set_tim;
	ic->ic_set_tim = bnw_set_tim;
	ieee80211_media_init(ic, bnw_media_change, ieee80211_media_status);
}

static void
bnw_net_attach(struct bnw_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ifnet *ifp = &sc->sc_if, *eth;
	char intrbuf[PCI_INTRSTR_LEN];
	pcireg_t cmd, irqmask;
	int error;

	if ((error = bnw_dma_alloc(sc, &sc->sc_rxseg, &sc->sc_rxkva)) != 0 ||
	    (error = bnw_dma_alloc(sc, &sc->sc_txseg, &sc->sc_txkva)) != 0 ||
	    (error = bnw_dma_alloc(sc, &sc->sc_mcseg, &sc->sc_mckva)) != 0) {
		aprint_error_dev(sc->sc_dev, "DMA memory: %d\n", error);
		return;
	}
	cmd = pci_conf_read(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG);
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    (cmd & 0xffff) | PCI_COMMAND_MASTER_ENABLE);

	TAILQ_INIT(&sc->sc_balist);
	callout_init(&sc->sc_scan_ch, 0);
	callout_setfunc(&sc->sc_scan_ch, bnw_next_scan, sc);
	callout_init(&sc->sc_tick_ch, 0);
	callout_setfunc(&sc->sc_tick_ch, bnw_tick, sc);
	sc->sc_sih = softint_establish(SOFTINT_NET, bnw_softintr, sc);
	bnw_reg_write4(sc, D11_IRQ_MASK, 0);
	/*
	 * As Linux bcma_host_pci_irq_ctl(): route the 802.11 core's
	 * interrupt (core index 1) to PCI INTA, and allow INTx.
	 */
	irqmask = pci_conf_read(sc->sc_pc, sc->sc_tag, BNW_PCI_IRQMASK);
	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_IRQMASK,
	    irqmask | (1 << (8 + 1)));
	cmd = pci_conf_read(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG);
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    (cmd & 0xffff) & ~PCI_COMMAND_INTERRUPT_DISABLE);
	aprint_normal_dev(sc->sc_dev, "PCI irqmask 0x%08x -> 0x%08x, "
	    "command 0x%04x\n", irqmask,
	    pci_conf_read(sc->sc_pc, sc->sc_tag, BNW_PCI_IRQMASK),
	    cmd & 0xffff);
	if (sc->sc_intr_ok)
		sc->sc_ih = pci_intr_establish(sc->sc_pc, sc->sc_pih, IPL_NET,
		    bnw_intr, sc);
	if (sc->sc_ih != NULL)
		aprint_normal_dev(sc->sc_dev, "interrupting at %s\n",
		    pci_intr_string(sc->sc_pc, sc->sc_pih, intrbuf,
		    sizeof(intrbuf)));
	else
		aprint_error_dev(sc->sc_dev, "no interrupt, polling\n");
	sc->sc_curchan = 1;
	bnw_phy_run(sc->sc_phy);

	/*
	 * The board's SROM has no address for the wireless interface:
	 * use the Ethernet address, locally administered.
	 */
	if ((eth = ifunit("bcmeth0")) != NULL && eth->if_sadl != NULL) {
		IEEE80211_ADDR_COPY(ic->ic_myaddr, CLLADDR(eth->if_sadl));
		ic->ic_myaddr[0] = (ic->ic_myaddr[0] | 0x02) & ~0x01;
		ic->ic_myaddr[5] ^= 0x10;
	} else {
		static const uint8_t a[] = { 0x02, 0x10, 0x18, 0x43, 0x21, 0x70 };

		IEEE80211_ADDR_COPY(ic->ic_myaddr, a);
	}

	ifp->if_softc = sc;
	ifp->if_init = bnw_init;
	ifp->if_ioctl = bnw_ioctl;
	ifp->if_start = bnw_start;
	ifp->if_watchdog = bnw_watchdog;
	ifp->if_stop = bnw_stop;
	ifp->if_flags = IFF_SIMPLEX | IFF_BROADCAST | IFF_MULTICAST;
	strlcpy(ifp->if_xname, device_xname(sc->sc_dev), IFNAMSIZ);
	IFQ_SET_READY(&ifp->if_snd);

	sc->sc_ht = 1;
	sc->sc_ampdutx = BNW_BA_TXMAX;
	sc->sc_htmcs = -1;
	sc->sc_amrr.amrr_min_success_threshold = 1;
	sc->sc_amrr.amrr_max_success_threshold = 10;
	bnw_ic_attach(sc, ic, ifp);
	sc->sc_bcnic = ic;

	/* the access point of a repeater */
	IEEE80211_ADDR_COPY(sc->sc_apic.ic_myaddr, ic->ic_myaddr);
	ifp = &sc->sc_apif;
	ifp->if_softc = sc;
	ifp->if_init = bnw_ap_init;
	ifp->if_ioctl = bnw_ioctl;
	ifp->if_start = bnw_start;
	ifp->if_watchdog = bnw_watchdog;
	ifp->if_stop = bnw_ap_stop;
	ifp->if_flags = IFF_SIMPLEX | IFF_BROADCAST | IFF_MULTICAST;
	snprintf(ifp->if_xname, IFNAMSIZ, "bnw%d",
	    device_unit(sc->sc_dev) + 1);
	IFQ_SET_READY(&ifp->if_snd);
	bnw_ic_attach(sc, &sc->sc_apic, ifp);
	ieee80211_announce(ic);
	bnw_sysctl_attach(sc);
}

static void
bnw_phy_start(struct bnw_softc *sc)
{
	struct bnw_phy_args a;
	uint8_t *sprom = NULL, *iv = NULL, *bsiv = NULL;
	size_t spromlen = 0, ivlen = 0, bsivlen = 0;
	int error;

	if (bnw_file_load(sc, BNW_FW_SPROM, &sprom, &spromlen) != 0)
		return;
	memset(&a, 0, sizeof(a));
	a.sc = sc;
	a.name = device_xname(sc->sc_dev);
	a.chip_id = sc->sc_chipid & 0xffff;
	a.chip_rev = (sc->sc_chipid >> 16) & 0xf;
	a.chip_pkg = (sc->sc_chipid >> 20) & 0xf;
	a.core_rev = sc->sc_d11rev;
	a.cc_addr = BNW_ADDR_CC;
	a.d11_addr = BNW_ADDR_D11;
	a.d11_wrap = BNW_ADDR_D11_WRAP;
	a.sprom = sprom;
	a.sprom_len = spromlen;
	a.fw_rev = sc->sc_fwrev;
	a.fw_patch = sc->sc_fwpatch;
	sc->sc_phy = bnw_phy_attach(&a);
	firmware_free(sprom, spromlen);
	if (sc->sc_phy == NULL) {
		aprint_error_dev(sc->sc_dev, "PHY attach failed\n");
		return;
	}

	if (bnw_fw_load(sc, BNW_FW_INITVALS, 'i', &iv, &ivlen) != 0)
		return;
	if (bnw_fw_load(sc, BNW_FW_BSINITVALS, 'i', &bsiv, &bsivlen) != 0) {
		firmware_free(iv, ivlen);
		return;
	}
	error = bnw_phy_chip_init(sc->sc_phy, iv, ivlen, bsiv, bsivlen, 1);
	firmware_free(iv, ivlen);
	firmware_free(bsiv, bsivlen);
	if (error != 0) {
		aprint_error_dev(sc->sc_dev, "PHY init failed (%d)\n", error);
		return;
	}
	aprint_normal_dev(sc->sc_dev, "PHY and radio initialized, channel 1; "
	    "macctl 0x%08x\n", bnw_rd4(sc, D11_MACCTL));
	bnw_net_attach(sc);
}

static void
bnw_mountroot(device_t self)
{
	struct bnw_softc *sc = device_private(self);

	if (sc->sc_core_up && bnw_ucode_start(sc) == 0)
		bnw_phy_start(sc);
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
	sc->sc_dmat = pa->pa_dmat;
	sc->sc_intr_ok = pci_intr_map(pa, &sc->sc_pih) == 0;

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
	sc->sc_chipid = chipid;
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

	/*
	 * Bring-up aid: the chip's PCI configuration, ChipCommon and PMU
	 * registers, to compare a cold start (CFE) with a start after the
	 * stock Linux driver has run.
	 */
	{
		int dr, dk;

		for (dr = 0; dr < 0x100; dr += 0x20) {
			aprint_normal_dev(self, "cfg %02x:", dr);
			for (dk = 0; dk < 0x20; dk += 4)
				aprint_normal(" %08x", pci_conf_read(sc->sc_pc,
				    sc->sc_tag, dr + dk));
			aprint_normal("\n");
		}
		/* ChipCommon answers bus errors above 0x3c */
		for (dr = 0; dr < 0x40; dr += 0x20) {
			aprint_normal_dev(self, "cc %03x:", dr);
			for (dk = 0; dk < 0x20; dk += 4)
				aprint_normal(" %08x",
				    bnw_rd4(sc, BNW_CC + dr + dk));
			aprint_normal("\n");
		}
		for (dr = 0x600; dr < 0x620; dr += 0x20) {
			aprint_normal_dev(self, "cc %03x:", dr);
			for (dk = 0; dk < 0x20; dk += 4)
				aprint_normal(" %08x",
				    bnw_rd4(sc, BNW_CC + dr + dk));
			aprint_normal("\n");
		}
		/* indirect: chip control, regulator control, PLL control */
		for (dr = 0x650; dr <= 0x660; dr += 8) {
			aprint_normal_dev(self, "cc ind %03x:", dr);
			/* counts from the PMU capabilities: 2, 2 and 6 */
			for (dk = 0; dk < (dr == 0x660 ? 6 : 2); dk++) {
				bnw_wr4(sc, BNW_CC + dr, dk);
				aprint_normal(" %08x",
				    bnw_rd4(sc, BNW_CC + dr + 4));
			}
			aprint_normal("\n");
		}
	}
	/* as Linux bcma_pmu_init() for PMU revisions above 1 */
	bnw_wr4(sc, BNW_CC + CC_PMUCTL,
	    bnw_rd4(sc, BNW_CC + CC_PMUCTL) | 0x00000200);

	/* window 2 on the 802.11 core's wrapper: always readable */
	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN2,
	    BNW_ADDR_D11_WRAP);
	sc->sc_win2 = BNW_ADDR_D11_WRAP;
	aprint_normal_dev(self, "window 1 0x%08x window 2 0x%08x, wrapper "
	    "reset status 0x%08x\n",
	    pci_conf_read(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN),
	    pci_conf_read(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN2),
	    bnw_rd4(sc, BNW_WIN2 + 0x804));
	/* 802.11 core revision of this chip (from its EROM) */
	sc->sc_d11rev = 30;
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
	if ((iost & 0x00001000) == 0) {
		/*
		 * The 64-bit DMA status bit is tied high in a live core.
		 * Reading the core now would end in a bus error.
		 */
		aprint_error_dev(self, "802.11 core does not answer "
		    "(cold chip), Wi-Fi left off\n");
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

	sc->sc_core_up = true;
	config_mountroot(self, bnw_mountroot);
}
