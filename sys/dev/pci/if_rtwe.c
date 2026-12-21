/*	$NetBSD$	*/
/*	from: NetBSD: if_rtwn.c,v 1.21 2023/08/01 07:04:15 mrg Exp	*/
/*	from: OpenBSD: if_rtwn.c,v 1.5 2015/06/14 08:02:47 stsp Exp	*/
#define	IEEE80211_NO_HT
/*-
 * Copyright (c) 2010 Damien Bergamini <damien.bergamini@free.fr>
 * Copyright (c) 2015 Stefan Sperling <stsp@openbsd.org>
 * Copyright (c) 2016 Nathanial Sloss <nathanialsloss@yahoo.com.au>
 * Copyright (c) 2026 The NetBSD Foundation, Inc.
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/*
 * Driver for the Realtek RTL8192EE (PCIe 802.11n, 2T2R, 2.4 GHz).
 *
 * The 802.11 side, the MAC/BB/RF programming of the RTL8192E and its
 * tables come from rtwn(4) and urtwn(4) and from FreeBSD's rtwn(4).  The
 * PCIe side is new: the 8192EE moves frames through rings of buffer
 * descriptors with host and hardware ring indices (see if_rtwereg.h)
 * instead of the 8192CE's OWN-bit descriptor rings.
 *
 * Station, monitor and hostap mode.  In hostap mode the chip sends the
 * beacon from its beacon queue at every TBTT; net80211 does the rest
 * (association, power-save queues).  Rates are chosen by the driver (no
 * firmware rate adaptation yet), CCMP in hardware for pairwise keys only,
 * no 802.11n.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/sockio.h>
#include <sys/mbuf.h>
#include <sys/kernel.h>
#include <sys/socket.h>
#include <sys/systm.h>
#include <sys/callout.h>
#include <sys/conf.h>
#include <sys/cprng.h>
#include <sys/device.h>
#include <sys/endian.h>
#include <sys/evcnt.h>
#include <sys/sysctl.h>

#include <sys/bus.h>
#include <sys/intr.h>

#include <net/bpf.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <net/if_dl.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>

#include <netinet/in.h>

#include <net80211/ieee80211_var.h>
#include <net80211/ieee80211_radiotap.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcidevs.h>

#include <dev/ic/rtwnreg.h>
#include <dev/ic/rtwn_data.h>
#include <dev/pci/if_rtwereg.h>

/*
 * The firmware: rtl8192eefw.bin from external/realtek/urtwn (Realtek's
 * binary redistribution licence, see Realtek-Firmware-License.txt there),
 * built into the driver unmodified so that no file system is needed.
 */
__asm(
	".section \".rodata\"\n"
	".balign 4\n"
	"rtwe_fw_start:\n"
	".incbin \"../external/realtek/urtwn/dist/rtl8192eefw.bin\"\n"
	"rtwe_fw_end:\n"
	".previous\n");
extern const uint8_t rtwe_fw_start[], rtwe_fw_end[];

#define RTWE_RX_COUNT		32	/* Rx buffers */
#define RTWE_TX_COUNT		16	/* Tx BDs per queue */
#define RTWE_BUFSZ		2048	/* one Rx or Tx buffer */
#define RTWE_TXD_STRIDE		64	/* Tx descriptors, 64 bytes apart */
#define RTWE_RING_ALIGN		256

#define RTWE_QID_MGNT		0
#define RTWE_QID_BE		1
#define RTWE_NTXQ		2

/*
 * All the memory the chip reads or writes is one physically contiguous
 * area, used only through an uncached (KSEG1) mapping: the Lexra D-cache
 * cannot be invalidated safely, so frames are copied in and out of it
 * instead of mapping mbufs.
 *	0	Rx BD ring
 *	1024	per Tx queue: RTWE_TX_COUNT BDs (64 bytes), then as many
 *		Tx descriptors (RTWE_TXD_STRIDE apart)
 *	5120	beacon BD, 5184 its Tx descriptor, 5376 the beacon
 *	8192	Rx buffers, then Tx buffers (RTWE_BUFSZ each)
 */
#define RTWE_TXQ_SIZE		(RTWE_TX_COUNT * (64 + RTWE_TXD_STRIDE))
#define RTWE_TXQ_OFF(q)		(1024 + (q) * RTWE_TXQ_SIZE)
#define RTWE_BCN_BD_OFF		5120
#define RTWE_BCN_TXD_OFF	5184
#define RTWE_BCN_BUF_OFF	5376
#define RTWE_BCN_MAXLEN		(8192 - RTWE_BCN_BUF_OFF)
#define RTWE_RXBUF_OFF(i)	(8192 + (i) * RTWE_BUFSZ)
#define RTWE_TXBUF_OFF(q, i)	RTWE_RXBUF_OFF(RTWE_RX_COUNT + \
				    (q) * RTWE_TX_COUNT + (i))
#define RTWE_DMA_SIZE		RTWE_RXBUF_OFF(RTWE_RX_COUNT + \
				    RTWE_NTXQ * RTWE_TX_COUNT)

#define RTWE_INT_ENABLE		(R92E_IMR_ROK | R92E_IMR_RDU | \
				 R92E_IMR_BEDOK | R92E_IMR_MGNTDOK)
#define RTWE_INTE_ENABLE	R92E_IMRE_RXFOVW

#define RTWE_RIDX_COUNT		28

struct rtwe_rx_radiotap_header {
	struct ieee80211_radiotap_header wr_ihdr;
	uint8_t		wr_flags;
	uint8_t		wr_rate;
	uint16_t	wr_chan_freq;
	uint16_t	wr_chan_flags;
	uint8_t		wr_dbm_antsignal;
} __packed __aligned(8);

#define RTWE_RX_RADIOTAP_PRESENT			\
	(1 << IEEE80211_RADIOTAP_FLAGS |		\
	 1 << IEEE80211_RADIOTAP_RATE |			\
	 1 << IEEE80211_RADIOTAP_CHANNEL |		\
	 1 << IEEE80211_RADIOTAP_DBM_ANTSIGNAL)

struct rtwe_tx_radiotap_header {
	struct ieee80211_radiotap_header wt_ihdr;
	uint8_t		wt_flags;
	uint16_t	wt_chan_freq;
	uint16_t	wt_chan_flags;
} __packed __aligned(8);

#define RTWE_TX_RADIOTAP_PRESENT			\
	(1 << IEEE80211_RADIOTAP_FLAGS |		\
	 1 << IEEE80211_RADIOTAP_CHANNEL)

struct rtwe_rx_ring {
	struct r92e_rx_bd	*bd;
	int			cur;
};

struct rtwe_tx_data {
	struct ieee80211_node	*ni;
	bool			busy;
};

struct rtwe_tx_ring {
	struct r92e_tx_bd	*bd;	/* RTWE_TX_COUNT BDs, then ... */
	uint8_t			*txd;	/* ... the Tx descriptors */
	bus_addr_t		bd_pa;
	bus_addr_t		txd_pa;
	struct rtwe_tx_data	data[RTWE_TX_COUNT];
	int			qid;
	int			cur;	/* next BD to fill (host index) */
	int			next;	/* oldest BD in flight */
	int			queued;
	uint16_t		idxreg;
};

struct rtwe_softc {
	device_t		sc_dev;
	uint32_t		sc_camused;	/* hardware key slots in use */
	struct ethercom		sc_ec;
	struct ieee80211com	sc_ic;
	int			(*sc_newstate)(struct ieee80211com *,
				    enum ieee80211_state, int);

	bus_space_tag_t		sc_st;
	bus_space_handle_t	sc_sh;
	bus_size_t		sc_mapsize;
	bus_dma_tag_t		sc_dmat;
	bus_dma_segment_t	sc_dmaseg;
	bus_addr_t		sc_dmapa;	/* bus address of the area */
	uint8_t			*sc_dmava;	/* uncached mapping */
	pci_chipset_tag_t	sc_pc;
	pcitag_t		sc_tag;
	void			*sc_ih;
	void			*sc_soft_ih;
	void			*sc_init_task;

	struct callout		sc_scan_to;
	struct callout		sc_poll_to;

	struct rtwe_rx_ring	rx_ring;
	struct rtwe_tx_ring	tx_ring[RTWE_NTXQ];
	int			qfullmsk;
	uint32_t		sc_imr;		/* HIMR value while running */
	struct sysctllog	*sc_sysctllog;
	int			sc_dbg_addr;	/* hw.rtweN.addr */
	int			sc_dbg_rfsel;	/* hw.rtweN.rfsel: path << 8 | reg */
	int			sc_diag_left;	/* channels to report */
	u_int			sc_diag_chan;
	struct mbuf		*sc_bcn;	/* the beacon (AP mode) */
	struct ieee80211_beacon_offsets sc_bo;
	int			sc_tx_timer;

	u_int			sc_flags;
#define RTWE_FLAG_FW_LOADED	0x01
#define RTWE_FLAG_ATTACHED	0x02

	int			ntxchains;
	int			nrxchains;
	uint8_t			rom[R92E_EFUSE_MAP_LEN];
	uint8_t			cck_tx_pwr[2][6];
	uint8_t			ht40_tx_pwr[2][5];
	int8_t			ofdm_tx_pwr_diff[2];
	int8_t			bw20_tx_pwr_diff[2];
	uint8_t			crystalcap;
	const struct rtwe_boardcal *sc_boardcal;	/* no efuse calibration */
	uint32_t		rf_chnlbw[2];

	struct evcnt		sc_ev_intr;
	struct evcnt		sc_ev_poll;
	struct evcnt		sc_ev_rx;
	struct evcnt		sc_ev_rxerr;
	struct evcnt		sc_ev_tx;
	struct evcnt		sc_ev_bcn;
	int			sc_rxdump;	/* first frames to dump */

	struct bpf_if		*sc_drvbpf;
	union {
		struct rtwe_rx_radiotap_header th;
		uint8_t pad[64];
	} sc_rxtapu;
#define sc_rxtap	sc_rxtapu.th
	int			sc_rxtap_len;
	union {
		struct rtwe_tx_radiotap_header th;
		uint8_t pad[64];
	} sc_txtapu;
#define sc_txtap	sc_txtapu.th
	int			sc_txtap_len;
};

#define GET_IFP(sc)	(&(sc)->sc_ec.ec_if)
#define IC2IFP(_ic_)	((_ic_)->ic_ifp)

static int	rtwe_match(device_t, cfdata_t, void *);
static void	rtwe_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(rtwe, sizeof(struct rtwe_softc), rtwe_match,
    rtwe_attach, NULL, NULL);

static int	rtwe_init(struct ifnet *);
static void	rtwe_stop(struct ifnet *, int);
static void	rtwe_set_chan(struct rtwe_softc *, struct ieee80211_channel *);
static void	rtwe_softintr(void *);
static int	rtwe_key_alloc(struct ieee80211com *,
		    const struct ieee80211_key *, ieee80211_keyix *,
		    ieee80211_keyix *);
static int	rtwe_key_delete(struct ieee80211com *,
		    const struct ieee80211_key *);
static int	rtwe_key_set(struct ieee80211com *,
		    const struct ieee80211_key *, const uint8_t *);

/* Register access.  The bus keeps every value as it is: see rtlpcie.c. */
static inline uint8_t
rtwe_read_1(struct rtwe_softc *sc, uint16_t addr)
{
	return bus_space_read_1(sc->sc_st, sc->sc_sh, addr);
}

static inline uint16_t
rtwe_read_2(struct rtwe_softc *sc, uint16_t addr)
{
	return bus_space_read_2(sc->sc_st, sc->sc_sh, addr);
}

static inline uint32_t
rtwe_read_4(struct rtwe_softc *sc, uint16_t addr)
{
	return bus_space_read_4(sc->sc_st, sc->sc_sh, addr);
}

static inline void
rtwe_write_1(struct rtwe_softc *sc, uint16_t addr, uint8_t val)
{
	bus_space_write_1(sc->sc_st, sc->sc_sh, addr, val);
}

static inline void
rtwe_write_2(struct rtwe_softc *sc, uint16_t addr, uint16_t val)
{
	bus_space_write_2(sc->sc_st, sc->sc_sh, addr, val);
}

static inline void
rtwe_write_4(struct rtwe_softc *sc, uint16_t addr, uint32_t val)
{
	bus_space_write_4(sc->sc_st, sc->sc_sh, addr, val);
}

#define rtwe_bb_read	rtwe_read_4
#define rtwe_bb_write	rtwe_write_4

static void
rtwe_setbits_1(struct rtwe_softc *sc, uint16_t addr, uint8_t clr,
    uint8_t set)
{
	rtwe_write_1(sc, addr, (rtwe_read_1(sc, addr) & ~clr) | set);
}

static void
rtwe_setbits_4(struct rtwe_softc *sc, uint16_t addr, uint32_t clr,
    uint32_t set)
{
	rtwe_write_4(sc, addr, (rtwe_read_4(sc, addr) & ~clr) | set);
}

static int
rtwe_poll_1(struct rtwe_softc *sc, uint16_t addr, uint8_t mask,
    uint8_t want, int us)
{
	for (; us > 0; us -= 10) {
		if ((rtwe_read_1(sc, addr) & mask) == want)
			return 0;
		DELAY(10);
	}
	return ETIMEDOUT;
}

/*
 * RF registers, through the BB's serial interface (as in FreeBSD's
 * r92e_rf.c).
 */
static void
rtwe_rf_write(struct rtwe_softc *sc, int chain, uint8_t addr, uint32_t val)
{
	rtwe_setbits_4(sc, R92E_FPGA0_POWER_SAVE, 0x20000, 0);
	rtwe_bb_write(sc, R92C_LSSI_PARAM(chain),
	    SM(R88E_LSSI_PARAM_ADDR, addr) | SM(R92C_LSSI_PARAM_DATA, val));
	DELAY(1);
	rtwe_setbits_4(sc, R92E_FPGA0_POWER_SAVE, 0, 0x20000);
}

static uint32_t
rtwe_rf_read(struct rtwe_softc *sc, int chain, uint8_t addr)
{
	uint32_t val;

	val = rtwe_bb_read(sc, R92C_HSSI_PARAM2(chain));
	rtwe_bb_write(sc, R92C_HSSI_PARAM2(chain),
	    RW(val, R92C_HSSI_PARAM2_READ_ADDR, addr) &
	    ~R92C_HSSI_PARAM2_READ_EDGE);
	DELAY(10);
	rtwe_setbits_4(sc, R92C_HSSI_PARAM2(0), R92C_HSSI_PARAM2_READ_EDGE, 0);
	DELAY(100);
	rtwe_setbits_4(sc, R92C_HSSI_PARAM2(0), 0, R92C_HSSI_PARAM2_READ_EDGE);
	DELAY(20);

	if (rtwe_bb_read(sc, R92C_HSSI_PARAM1(chain)) & R92C_HSSI_PARAM1_PI)
		val = rtwe_bb_read(sc, R92C_HSPI_READBACK(chain));
	else
		val = rtwe_bb_read(sc, R92C_LSSI_READBACK(chain));
	return MS(val, R92C_LSSI_READBACK_DATA);
}

/*
 * Efuse.
 */
static uint8_t
rtwe_efuse_read_1(struct rtwe_softc *sc, uint16_t addr)
{
	uint32_t reg;
	int ntries;

	reg = rtwe_read_4(sc, R92C_EFUSE_CTRL);
	reg = RW(reg, R92C_EFUSE_CTRL_ADDR, addr);
	reg &= ~R92C_EFUSE_CTRL_VALID;
	rtwe_write_4(sc, R92C_EFUSE_CTRL, reg);
	for (ntries = 0; ntries < 100; ntries++) {
		reg = rtwe_read_4(sc, R92C_EFUSE_CTRL);
		if (reg & R92C_EFUSE_CTRL_VALID)
			return MS(reg, R92C_EFUSE_CTRL_DATA);
		DELAY(5);
	}
	aprint_error_dev(sc->sc_dev,
	    "could not read efuse byte at address 0x%x\n", addr);
	return 0xff;
}

static void
rtwe_efuse_switch_power(struct rtwe_softc *sc)
{
	uint16_t reg;

	reg = rtwe_read_2(sc, R92C_SYS_ISO_CTRL);
	if (!(reg & R92C_SYS_ISO_CTRL_PWC_EV12V))
		rtwe_write_2(sc, R92C_SYS_ISO_CTRL,
		    reg | R92C_SYS_ISO_CTRL_PWC_EV12V);
	reg = rtwe_read_2(sc, R92C_SYS_FUNC_EN);
	if (!(reg & R92C_SYS_FUNC_EN_ELDR))
		rtwe_write_2(sc, R92C_SYS_FUNC_EN,
		    reg | R92C_SYS_FUNC_EN_ELDR);
	reg = rtwe_read_2(sc, R92C_SYS_CLKR);
	if ((reg & (R92C_SYS_CLKR_LOADER_EN | R92C_SYS_CLKR_ANA8M)) !=
	    (R92C_SYS_CLKR_LOADER_EN | R92C_SYS_CLKR_ANA8M))
		rtwe_write_2(sc, R92C_SYS_CLKR,
		    reg | R92C_SYS_CLKR_LOADER_EN | R92C_SYS_CLKR_ANA8M);
}

/* Read the logical efuse map (same packed format as the RTL8188E). */
static void
rtwe_efuse_read(struct rtwe_softc *sc)
{
	uint8_t *rom = sc->rom;
	uint16_t addr = 0;
	uint8_t off, msk, tmp, reg;
	int i;

	rtwe_efuse_switch_power(sc);
	memset(rom, 0xff, sizeof(sc->rom));
	printf("%s: efuse raw:", device_xname(sc->sc_dev));
	for (i = 0; i < 32; i++)
		printf(" %02x", rtwe_efuse_read_1(sc, i));
	printf("\n");
	while (addr < R92E_EFUSE_MAX_LEN) {
		reg = rtwe_efuse_read_1(sc, addr);
		if (reg == 0xff)
			break;
		addr++;
		if ((reg & 0x1f) == 0x0f) {
			tmp = (reg & 0xe0) >> 5;
			reg = rtwe_efuse_read_1(sc, addr);
			addr++;
			if ((reg & 0x0f) == 0x0f)
				continue;
			off = ((reg & 0xf0) >> 1) | tmp;
		} else
			off = reg >> 4;
		msk = reg & 0xf;
		for (i = 0; i < 4; i++) {
			if (msk & (1 << i))
				continue;
			if (off * 8 + i * 2 + 1 < (int)sizeof(sc->rom)) {
				rom[off * 8 + i * 2 + 0] =
				    rtwe_efuse_read_1(sc, addr);
				rom[off * 8 + i * 2 + 1] =
				    rtwe_efuse_read_1(sc, addr + 1);
			}
			addr += 2;
		}
	}
}

/*
 * Calibration for boards whose efuse holds none: the vendor firmware
 * keeps it in the router's own configuration and hands it to the
 * driver.  Values of the ZTE ZXHN H108N, per channel 1-14.  The diff
 * bytes hold two signed nibbles, path A in the high one.
 */
static const struct rtwe_boardcal {
	uint8_t	cck[2][14];
	uint8_t	ht40[2][14];
	uint8_t	diff_ht20[14];
	uint8_t	diff_ofdm[14];
	uint8_t	xtal;
	uint8_t	tx2path;
	uint8_t	afe_ctrl2;	/* AFE_CTRL2 byte 0, crystal dependent */
} rtwe_h108n_cal = {
	.cck = {
		{ 0x24, 0x24, 0x24, 0x26, 0x26, 0x26, 0x26,
		  0x26, 0x26, 0x26, 0x26, 0x26, 0x26, 0x26 },
		{ 0x25, 0x25, 0x25, 0x25, 0x25, 0x25, 0x25,
		  0x23, 0x23, 0x23, 0x23, 0x23, 0x23, 0x23 },
	},
	.ht40 = {
		{ 0x28, 0x28, 0x28, 0x28, 0x28, 0x28, 0x28,
		  0x28, 0x28, 0x28, 0x28, 0x28, 0x28, 0x28 },
		{ 0x27, 0x27, 0x27, 0x28, 0x28, 0x28, 0x28,
		  0x25, 0x25, 0x25, 0x25, 0x25, 0x25, 0x25 },
	},
	.diff_ht20 = { 0xfe, 0xfe, 0xfe, 0xdf, 0xdf, 0xdf, 0xdf,
		       0xdf, 0xdf, 0xdf, 0xdf, 0xdf, 0xdf, 0xdf },
	.diff_ofdm = { 0x10, 0x10, 0x10, 0xe0, 0xe0, 0xe0, 0xe0,
		       0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0 },
	.xtal = 0x22,
	.tx2path = 1,
	.afe_ctrl2 = 0x05,	/* the board's own value; 0x83 leaves Rx deaf */
};

static int8_t
rtwe_sign4(uint8_t v)
{
	v &= 0xf;
	return (v & 0x8) ? (int8_t)(v | 0xf0) : (int8_t)v;
}

static void
rtwe_read_rom(struct rtwe_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	const uint8_t *rom = sc->rom;
	const uint8_t *p;
	uint32_t rnd;
	int i, j;
	bool blank = true;

	rtwe_efuse_read(sc);
	for (i = 0; i < (int)sizeof(sc->rom); i++)
		if (rom[i] != 0xff) {
			if (blank)
				printf("%s: efuse map from 0x%x:",
				    device_xname(sc->sc_dev), i);
			blank = false;
		}
	if (!blank) {
		for (i = 0; i < (int)sizeof(sc->rom); i++)
			if (rom[i] != 0xff)
				break;
		for (j = i & ~15; j < (i & ~15) + 48 &&
		    j < (int)sizeof(sc->rom); j++)
			printf(" %02x", rom[j]);
		printf("\n");
	}

	for (i = 0; i < 2; i++) {
		p = &rom[R92E_ROM_TXPWR + i * R92E_ROM_TXPWR_LEN];
		for (j = 0; j < 6; j++)
			sc->cck_tx_pwr[i][j] =
			    p[j] == 0xff ? R92E_DEF_TX_PWR : p[j];
		for (j = 0; j < 5; j++)
			sc->ht40_tx_pwr[i][j] =
			    p[6 + j] == 0xff ? R92E_DEF_TX_PWR : p[6 + j];
		if (p[11] == 0xff) {
			sc->ofdm_tx_pwr_diff[i] = 0;
			sc->bw20_tx_pwr_diff[i] = 0;
		} else {
			sc->ofdm_tx_pwr_diff[i] = rtwe_sign4(p[11]);
			sc->bw20_tx_pwr_diff[i] = rtwe_sign4(p[11] >> 4);
		}
	}
	sc->crystalcap = rom[R92E_ROM_XTAL] == 0xff ?
	    R92E_XTAL_DEF : rom[R92E_ROM_XTAL];
	if (rom[R92E_ROM_TXPWR] == 0xff && rom[R92E_ROM_XTAL] == 0xff) {
		/*
		 * No calibration in the efuse: on the RTL8672 boards (ZTE
		 * H108N) it lives in the router's configuration.
		 */
		sc->sc_boardcal = &rtwe_h108n_cal;
		sc->crystalcap = rtwe_h108n_cal.xtal;
		aprint_normal_dev(sc->sc_dev,
		    "no efuse calibration, using the H108N values\n");
	}

	IEEE80211_ADDR_COPY(ic->ic_myaddr, &rom[R92E_ROM_MACADDR]);
	if (ETHER_IS_MULTICAST(ic->ic_myaddr) ||
	    memcmp(ic->ic_myaddr, "\0\0\0\0\0\0", 6) == 0) {
		/* Blank efuse (the calibration lives in the router's
		 * flash): make up a locally administered address. */
		rnd = cprng_strong32();
		ic->ic_myaddr[0] = 0x02;
		ic->ic_myaddr[1] = 0x92;
		ic->ic_myaddr[2] = 0xee;
		ic->ic_myaddr[3] = rnd >> 16;
		ic->ic_myaddr[4] = rnd >> 8;
		ic->ic_myaddr[5] = rnd;
		aprint_normal_dev(sc->sc_dev, "efuse %s, random address\n",
		    blank ? "blank" : "has no address");
	}
	aprint_verbose_dev(sc->sc_dev, "efuse: txpwr cck %d ht40 %d, "
	    "xtal 0x%x, board 0x%02x\n", sc->cck_tx_pwr[0][0],
	    sc->ht40_tx_pwr[0][0], sc->crystalcap, rom[R92E_ROM_RF_BOARD]);
}

/*
 * DMA area and rings.
 */
#define RTWE_PA(sc, off)	((uint32_t)((sc)->sc_dmapa + (off)))
#define RTWE_VA(sc, off)	((void *)((sc)->sc_dmava + (off)))

static int
rtwe_dma_alloc(struct rtwe_softc *sc)
{
	bus_dmamap_t map;
	void *kva;
	int nsegs, q, error;

	CTASSERT(sizeof(struct r92e_tx_bd) == 64);
	CTASSERT(sizeof(struct r92e_tx_desc) <= RTWE_TXD_STRIDE);
	CTASSERT(RTWE_TXQ_OFF(RTWE_NTXQ) <= RTWE_BCN_BD_OFF);

	error = bus_dmamem_alloc(sc->sc_dmat, RTWE_DMA_SIZE, PAGE_SIZE, 0,
	    &sc->sc_dmaseg, 1, &nsegs, BUS_DMA_NOWAIT);
	if (error != 0)
		return error;
	sc->sc_dmapa = sc->sc_dmaseg.ds_addr;

	/*
	 * The pages may still have dirty lines in the D-cache from their
	 * last user; write them back now (a cached mapping and PREWRITE),
	 * so that no late write-back lands on top of what the chip wrote.
	 * From then on the area is used only uncached.
	 */
	error = bus_dmamem_map(sc->sc_dmat, &sc->sc_dmaseg, 1, RTWE_DMA_SIZE,
	    &kva, BUS_DMA_NOWAIT);
	if (error != 0)
		return error;
	error = bus_dmamap_create(sc->sc_dmat, RTWE_DMA_SIZE, 1,
	    RTWE_DMA_SIZE, 0, BUS_DMA_NOWAIT, &map);
	if (error == 0) {
		error = bus_dmamap_load(sc->sc_dmat, map, kva, RTWE_DMA_SIZE,
		    NULL, BUS_DMA_NOWAIT);
		if (error == 0) {
			bus_dmamap_sync(sc->sc_dmat, map, 0, RTWE_DMA_SIZE,
			    BUS_DMASYNC_PREWRITE);
			bus_dmamap_unload(sc->sc_dmat, map);
		}
		bus_dmamap_destroy(sc->sc_dmat, map);
	}
	bus_dmamem_unmap(sc->sc_dmat, kva, RTWE_DMA_SIZE);
	if (error != 0)
		return error;

	error = bus_dmamem_map(sc->sc_dmat, &sc->sc_dmaseg, 1, RTWE_DMA_SIZE,
	    &kva, BUS_DMA_NOWAIT | BUS_DMA_COHERENT);
	if (error != 0)
		return error;
	sc->sc_dmava = kva;
	memset(sc->sc_dmava, 0, RTWE_DMA_SIZE);

	sc->rx_ring.bd = RTWE_VA(sc, 0);
	for (q = 0; q < RTWE_NTXQ; q++) {
		struct rtwe_tx_ring *ring = &sc->tx_ring[q];

		ring->qid = q;
		ring->bd = RTWE_VA(sc, RTWE_TXQ_OFF(q));
		ring->bd_pa = RTWE_PA(sc, RTWE_TXQ_OFF(q));
		ring->txd = (uint8_t *)ring->bd + 64 * RTWE_TX_COUNT;
		ring->txd_pa = ring->bd_pa + 64 * RTWE_TX_COUNT;
	}
	sc->tx_ring[RTWE_QID_MGNT].idxreg = R92E_MGQ_TXBD_IDX;
	sc->tx_ring[RTWE_QID_BE].idxreg = R92E_BEQ_TXBD_IDX;
	return 0;
}

/* Give an Rx buffer back to the chip. */
static void
rtwe_rx_arm(struct rtwe_softc *sc, int idx)
{
	struct r92e_rx_bd *bd = &sc->rx_ring.bd[idx];

	/* Clear the Rx descriptor so a buffer not yet filled shows. */
	memset(RTWE_VA(sc, RTWE_RXBUF_OFF(idx)), 0,
	    sizeof(struct r92c_rx_desc_usb));
	bd->addr = htole32(RTWE_PA(sc, RTWE_RXBUF_OFF(idx)));
	bd->addr_hi = 0;
	bd->rsvd = 0;
	bd->len = htole32(RTWE_BUFSZ & R92E_RXBD_BUFLEN_M);
}

static void
rtwe_reset_tx(struct rtwe_softc *sc, int qid)
{
	struct rtwe_tx_ring *ring = &sc->tx_ring[qid];
	struct rtwe_tx_data *data;
	int i;

	for (i = 0; i < RTWE_TX_COUNT; i++) {
		data = &ring->data[i];
		if (data->ni != NULL) {
			ieee80211_free_node(data->ni);
			data->ni = NULL;
		}
		data->busy = false;
	}
	memset(ring->bd, 0, sizeof(struct r92e_tx_bd) * RTWE_TX_COUNT);
	ring->cur = ring->next = ring->queued = 0;
	sc->qfullmsk &= ~(1 << qid);
}

/*
 * Chip bring-up.
 */
static int
rtwe_power_on(struct rtwe_softc *sc)
{
	rtwe_write_1(sc, R92C_RSV_CTRL, 0);

	if (rtwe_read_4(sc, R92E_SYS_CFG1) & R92E_SYS_CFG1_SPSLDO_SEL) {
		rtwe_write_1(sc, R92E_LDO_SWR_CTRL, 0xc3);
	} else {
		rtwe_setbits_1(sc, 0x16, 0, 0x50);
		rtwe_write_1(sc, R92E_LDO_SWR_CTRL, 0x83);
	}
	/* 40 MHz crystal, AFE parameters. */
	rtwe_setbits_1(sc, R92E_AFE_CTRL2, 0x04, 0);
	rtwe_setbits_4(sc, R92E_AFE_CTRL4, 0x00000380, 0);
	rtwe_setbits_1(sc, R92E_AFE_CTRL2, 0x40, 0);
	rtwe_setbits_4(sc, R92E_AFE_CTRL4, 0x00200000, 0);

	/*
	 * Card disabled -> card emulation -> active (PCIe flow): disable
	 * WL suspend, HW power down and SW LPS, wait for power ready,
	 * release WLON reset, turn the MAC on.
	 */
	rtwe_setbits_1(sc, R92C_APS_FSMCO + 1, 0x18, 0);
	rtwe_setbits_1(sc, R92C_APS_FSMCO + 1, 0x80, 0);
	rtwe_setbits_1(sc, R92C_APS_FSMCO + 1, 0x04, 0);
	rtwe_setbits_1(sc, R92C_APS_FSMCO + 1, 0x18, 0);
	if (rtwe_poll_1(sc, R92C_APS_FSMCO + 2, 0x02, 0x02, 50000) != 0) {
		aprint_error_dev(sc->sc_dev, "no power ready\n");
		return ETIMEDOUT;
	}
	rtwe_setbits_1(sc, R92C_APS_FSMCO + 2, 0, 0x01);
	rtwe_setbits_1(sc, R92C_APS_FSMCO + 1, 0, 0x01);
	if (rtwe_poll_1(sc, R92C_APS_FSMCO + 1, 0x01, 0, 50000) != 0) {
		aprint_error_dev(sc->sc_dev, "MAC does not turn on\n");
		return ETIMEDOUT;
	}

	/* Release MAC IO register reset, enable the MAC blocks. */
	rtwe_write_1(sc, R92C_CR, 0xff);
	DELAY(2000);
	rtwe_write_1(sc, R92C_HWSEQ_CTRL, 0x7f);
	DELAY(2000);
	rtwe_setbits_1(sc, R92C_SYS_CLKR, 0, 0x08);
	rtwe_setbits_1(sc, R92C_GPIO_MUXCFG + 1, 0x10, 0);
	rtwe_write_2(sc, R92C_CR, 0x2ff);

	/*
	 * Tail of the vendor PCIe power-on sequence (register values
	 * only): pad, LNA/PA control and AFE settings.
	 */
	rtwe_setbits_1(sc, 0x04f, 0, 0x01);
	rtwe_setbits_1(sc, 0x067, 0, 0x30);
	rtwe_setbits_1(sc, 0x025, 0x40, 0);
	rtwe_setbits_1(sc, 0x049, 0, 0x02);
	rtwe_setbits_1(sc, 0x063, 0, 0x02);
	rtwe_setbits_1(sc, 0x062, 0x02, 0);
	rtwe_setbits_1(sc, 0x058, 0, 0x01);
	rtwe_setbits_1(sc, 0x05a, 0, 0x02);
	rtwe_write_1(sc, 0x07a, 0x3a);
	return 0;
}

/* Tx packet buffer pages and the LLT (built by the chip). */
static int
rtwe_llt_init(struct rtwe_softc *sc)
{
	const uint8_t bndy = 0xf7;

	rtwe_write_4(sc, R92E_RQPN, 0x80e60808);
	rtwe_write_1(sc, R92C_TRXFF_BNDY, bndy);
	rtwe_write_2(sc, R92C_TRXFF_BNDY + 2, 0x3d00 - 1);
	rtwe_write_1(sc, R92E_DWBCN0_CTRL + 1, bndy);
	rtwe_write_1(sc, R92E_DWBCN1_CTRL + 1, bndy);
	rtwe_write_1(sc, R92E_BCNQ_BDNY, bndy);
	rtwe_write_1(sc, R92E_BCNQ1_BDNY, bndy);
	rtwe_write_1(sc, R92E_MGQ_BDNY, bndy);
	rtwe_write_1(sc, 0x45d, bndy);
	rtwe_write_1(sc, R92C_PBP, 0x31);
	rtwe_write_1(sc, R92C_RX_DRVINFO_SZ, 4);

	rtwe_setbits_1(sc, R92E_AUTO_LLT + 2, 0, 0x01);
	if (rtwe_poll_1(sc, R92E_AUTO_LLT + 2, 0x01, 0, 1000) != 0) {
		aprint_error_dev(sc->sc_dev, "LLT init timeout\n");
		return ETIMEDOUT;
	}
	return 0;
}

static void
rtwe_dma_init(struct rtwe_softc *sc)
{
	const uint32_t mgq = sc->tx_ring[RTWE_QID_MGNT].bd_pa;
	const uint32_t beq = sc->tx_ring[RTWE_QID_BE].bd_pa;
	uint16_t reg;
	int i;

	rtwe_write_4(sc, R92E_HISR, 0xffffffff);
	rtwe_write_4(sc, R92E_HISRE, 0xffffffff);

	reg = rtwe_read_2(sc, R92C_TRXDMA_CTRL);
	rtwe_write_2(sc, R92C_TRXDMA_CTRL, (reg & 0xf) | 0xf5b1);
	rtwe_write_1(sc, R92C_FWHW_TXQ_CTRL + 1, 0x1f);

	/*
	 * Ring addresses.  Only the management and best effort queues are
	 * used; the other queues get the management ring's address so that
	 * no queue points at random memory (they are never kicked).
	 */
	rtwe_write_4(sc, R92E_BCNQ_DESA, RTWE_PA(sc, RTWE_BCN_BD_OFF));
	rtwe_write_4(sc, R92E_MGQ_DESA, mgq);
	rtwe_write_4(sc, R92E_VOQ_DESA, mgq);
	rtwe_write_4(sc, R92E_VIQ_DESA, mgq);
	rtwe_write_4(sc, R92E_BEQ_DESA, beq);
	rtwe_write_4(sc, R92E_BKQ_DESA, mgq);
	rtwe_write_4(sc, R92E_HQ0_DESA, mgq);
	rtwe_write_4(sc, R92E_RX_DESA, RTWE_PA(sc, 0));
	for (i = 0; i < 8; i++)
		rtwe_write_4(sc, R92E_BCNQ_DESA + 4 + i * 8, 0);

	/* Clear the ring indices. */
	rtwe_write_4(sc, R92E_TSFTIMER_HCI, 0x3fffffff);

	rtwe_setbits_1(sc, R92E_PCIE_CTRL + 3, 0, 0xf7);
	rtwe_write_4(sc, R92E_INT_MIG, 0);
	rtwe_write_4(sc, R92C_MCUTST_1, 0);

	for (i = 0; i < 5 + 8; i++) {
		static const uint16_t numreg[] = {
			R92E_MGQ_TXBD_NUM, R92E_VOQ_TXBD_NUM,
			R92E_VIQ_TXBD_NUM, R92E_BEQ_TXBD_NUM,
			R92E_BKQ_TXBD_NUM
		};
		uint16_t r = i < (int)__arraycount(numreg) ? numreg[i] :
		    R92E_HI0Q_TXBD_NUM + (i - __arraycount(numreg)) * 2;
		rtwe_write_2(sc, r, RTWE_TX_COUNT | R92E_TXBD_NUM_SEG4);
	}
	rtwe_write_2(sc, R92E_RX_RXBD_NUM, RTWE_RX_COUNT | R92E_RXBD_NUM_MODE);
	rtwe_write_4(sc, R92E_TSFTIMER_HCI, 0xffffffff);
}

static int
rtwe_fw_reset(struct rtwe_softc *sc)
{
	rtwe_setbits_1(sc, R92C_RSV_CTRL + 1, 0x01, 0);
	DELAY(50);
	rtwe_setbits_1(sc, R92C_SYS_FUNC_EN + 1, 0x04, 0);	/* CPUEN */
	DELAY(50);
	rtwe_setbits_1(sc, R92C_SYS_FUNC_EN + 1, 0, 0x04);
	DELAY(50);
	rtwe_setbits_1(sc, R92C_RSV_CTRL + 1, 0, 0x01);
	DELAY(50);
	return 0;
}

static int
rtwe_load_firmware(struct rtwe_softc *sc)
{
	const uint8_t *fw = rtwe_fw_start;
	size_t len = rtwe_fw_end - rtwe_fw_start;
	uint16_t sig;
	uint32_t reg;
	size_t off, mlen;
	int page, ntries;

	if (len < 64) {
		aprint_error_dev(sc->sc_dev, "no firmware\n");
		return EINVAL;
	}
	sig = le16dec(fw);
	if ((sig >> 4) == 0x92e) {
		aprint_verbose_dev(sc->sc_dev,
		    "firmware %u.%u, %02x-%02x %02x:%02x\n",
		    le16dec(fw + 4), fw[6], fw[8], fw[9], fw[10], fw[11]);
		fw += 32;
		len -= 32;
	} else {
		aprint_error_dev(sc->sc_dev, "firmware signature 0x%04x?\n",
		    sig);
	}

	if (rtwe_read_1(sc, R92C_MCUFWDL) & R92C_MCUFWDL_RAM_DL_SEL) {
		rtwe_write_1(sc, R92C_MCUFWDL, 0);
		rtwe_fw_reset(sc);
	}

	/* Enable download, reset the checksum report. */
	rtwe_setbits_1(sc, R92C_MCUFWDL, 0, R92C_MCUFWDL_EN);
	rtwe_setbits_1(sc, R92C_MCUFWDL + 2, 0x08, 0);
	rtwe_setbits_1(sc, R92C_MCUFWDL, 0, R92C_MCUFWDL_CHKSUM_RPT);
	DELAY(50);

	for (page = 0, off = 0; off < len; page++, off += mlen) {
		size_t i;

		mlen = MIN(len - off, R92E_FW_PAGE_SIZE);
		rtwe_setbits_1(sc, R92C_MCUFWDL + 2, 0x07, page & 0x07);
		for (i = 0; i < mlen; i++)
			rtwe_write_1(sc, R92C_FW_START_ADDR + i, fw[off + i]);
	}

	rtwe_setbits_1(sc, R92C_MCUFWDL, R92C_MCUFWDL_EN, 0);
	rtwe_write_1(sc, R92C_MCUFWDL + 1, 0);

	for (ntries = 0; ntries < 1000; ntries++) {
		if (rtwe_read_4(sc, R92C_MCUFWDL) & R92C_MCUFWDL_CHKSUM_RPT)
			break;
		DELAY(5);
	}
	if (ntries == 1000) {
		aprint_error_dev(sc->sc_dev, "firmware checksum timeout\n");
		return ETIMEDOUT;
	}

	reg = rtwe_read_4(sc, R92C_MCUFWDL);
	reg = (reg & ~R92C_MCUFWDL_WINTINI_RDY) | R92C_MCUFWDL_RDY;
	rtwe_write_4(sc, R92C_MCUFWDL, reg);
	rtwe_fw_reset(sc);
	for (ntries = 0; ntries < 20000; ntries++) {
		if (rtwe_read_4(sc, R92C_MCUFWDL) & R92C_MCUFWDL_WINTINI_RDY)
			break;
		DELAY(10);
	}
	if (ntries == 20000) {
		aprint_error_dev(sc->sc_dev, "firmware not ready "
		    "(MCUFWDL 0x%08x)\n", rtwe_read_4(sc, R92C_MCUFWDL));
		return ETIMEDOUT;
	}
	return 0;
}

static void
rtwe_mac_init(struct rtwe_softc *sc)
{
	size_t i;

	for (i = 0; i < __arraycount(rtl8192eu_mac); i++)
		rtwe_write_1(sc, rtl8192eu_mac[i].reg, rtl8192eu_mac[i].val);
	/*
	 * PCIe (MP) values missing from the USB table: GPIO mux off,
	 * antenna select to WLAN and T/R switch polarity (TRSWP=1).
	 */
	rtwe_write_1(sc, R92C_GPIO_MUXCFG, 0x00);
	rtwe_write_1(sc, 0x064, 0x00);
	rtwe_write_1(sc, 0x065, 0x01);
}

static void
rtwe_bb_init(struct rtwe_softc *sc)
{
	const struct rtwn_bb_prog *prog = &rtl8192eu_bb_prog;
	uint32_t reg;
	uint8_t cap;
	int i;

	rtwe_write_2(sc, R92C_SYS_FUNC_EN,
	    rtwe_read_2(sc, R92C_SYS_FUNC_EN) | 0x2003);
	rtwe_write_1(sc, R92C_RF_CTRL,
	    R92C_RF_CTRL_EN | R92C_RF_CTRL_RSTB | R92C_RF_CTRL_SDMRSTB);
	/* PPLL, PCIEA, DIO_PCIE, BB_GLB_RSTN, BBRSTB */
	rtwe_write_1(sc, R92C_SYS_FUNC_EN, 0xe3);
	rtwe_write_1(sc, R92C_AFE_XTAL_CTRL + 1, 0x80);
	rtwe_setbits_4(sc, 0x4c, 0, 0x00800000);

	for (i = 0; i < prog->count; i++) {
		switch (prog->regs[i]) {
		case 0xfe: DELAY(50000); break;
		case 0xfd: DELAY(5000); break;
		case 0xfc: DELAY(1000); break;
		case 0xfb: DELAY(50); break;
		case 0xfa: DELAY(5); break;
		case 0xf9: DELAY(1); break;
		}
		rtwe_bb_write(sc, prog->regs[i], prog->vals[i]);
		DELAY(1);
	}
	for (i = 0; i < prog->agccount; i++) {
		rtwe_bb_write(sc, R92C_OFDM0_AGCRSSITABLE, prog->agcvals[i]);
		DELAY(1);
	}
	/* Initial gain toggle, with the 8192E's own 0xc50 layout. */
	reg = rtwe_bb_read(sc, R92C_OFDM0_AGCCORE1(0));
	rtwe_bb_write(sc, R92C_OFDM0_AGCCORE1(0), (reg & ~0x7f) | 0x22);
	DELAY(1);
	rtwe_bb_write(sc, R92C_OFDM0_AGCCORE1(0), (reg & ~0x7f) | 0x20);
	DELAY(1);

	/*
	 * Crystal capacitance, one step at a time from the current value
	 * (as the vendor driver does).
	 */
	cap = sc->crystalcap & 0x3f;
	for (;;) {
		uint32_t cur;

		reg = rtwe_read_4(sc, R92C_AFE_CTRL3);
		cur = (reg >> 12) & 0x3f;
		if (cur < cap)
			cur++;
		else if (cur > cap)
			cur--;
		reg = (reg & ~0x00fff000) | ((cur | cur << 6) << 12);
		rtwe_write_4(sc, R92C_AFE_CTRL3, reg);
		if (cur == cap)
			break;
	}
}

static void
rtwe_rf_init(struct rtwe_softc *sc)
{
	const struct rtwn_rf_prog *prog = rtl8192eu_rf_prog;
	uint32_t reg, mask, saved;
	int i, j, idx;

	for (i = 0; i < sc->nrxchains; i++) {
		idx = i / 2;
		mask = 0xffffU << ((i % 2) * 16);
		saved = rtwe_bb_read(sc, R92C_FPGA0_RFIFACESW(idx)) & mask;

		rtwe_setbits_4(sc, R92C_FPGA0_RFIFACEOE(i), 0, 0x100000);
		DELAY(50);
		rtwe_setbits_4(sc, R92C_FPGA0_RFIFACEOE(i), 0, 0x10);
		DELAY(50);
		rtwe_setbits_4(sc, R92C_HSSI_PARAM2(i),
		    R92C_HSSI_PARAM2_ADDR_LENGTH, 0);
		DELAY(50);
		rtwe_setbits_4(sc, R92C_HSSI_PARAM2(i),
		    R92C_HSSI_PARAM2_DATA_LENGTH, 0);
		DELAY(50);

		for (j = 0; j < prog[i].count; j++) {
			if (prog[i].regs[j] >= 0xf9 &&
			    prog[i].regs[j] <= 0xfe) {
				DELAY(50000);
				continue;
			}
			rtwe_rf_write(sc, i, prog[i].regs[j], prog[i].vals[j]);
			DELAY(5);
		}

		reg = rtwe_bb_read(sc, R92C_FPGA0_RFIFACESW(idx)) & ~mask;
		rtwe_bb_write(sc, R92C_FPGA0_RFIFACESW(idx), reg | saved);
	}

	/* 20 MHz, as the vendor initialisation leaves it. */
	for (i = 0; i < sc->nrxchains; i++) {
		/* Each path keeps its own upper bits. */
		reg = rtwe_rf_read(sc, i, R92C_RF_CHNLBW);
		reg = (reg & 0xfffff3ff) | 0x0c00;
		rtwe_rf_write(sc, i, R92C_RF_CHNLBW, reg);
		sc->rf_chnlbw[i] = reg;
	}

	/* CCK and OFDM blocks on. */
	rtwe_setbits_4(sc, R92C_FPGA0_RFMOD, 0, R92C_RFMOD_CCK_EN);
	rtwe_setbits_4(sc, R92C_FPGA0_RFMOD, 0, R92C_RFMOD_OFDM_EN);

	/* Rx sensitivity. */
	rtwe_rf_write(sc, 0, 0xb1, 0x54418);
}

static void
rtwe_hw_config(struct rtwe_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	int i;

	rtwe_write_4(sc, R92C_RRSR, 0x00000fff);
	rtwe_write_1(sc, R92C_SLOT, 0x09);
	rtwe_write_2(sc, R92C_FWHW_TXQ_CTRL, 0x1f80);
	rtwe_write_2(sc, R92C_RL, 0x0707);
	rtwe_write_4(sc, R92C_DARFRC + 0, 0x01000000);
	rtwe_write_4(sc, R92C_DARFRC + 4, 0x07060504);
	rtwe_write_4(sc, R92C_RARFRC + 0, 0x01000000);
	rtwe_write_4(sc, R92C_RARFRC + 4, 0x07060504);
	rtwe_write_1(sc, R92E_ATIMWND, 0x02);
	rtwe_write_1(sc, R92C_BCN_MAX_ERR, 0xff);
	rtwe_write_1(sc, R92C_BCN_CTRL, 0x1d | R92C_BCN_CTRL_DIS_TSF_UDT0);
	rtwe_write_1(sc, R92E_BCN_CTRL_1, 0);
	rtwe_write_1(sc, R92C_TBTT_PROHIBIT + 1, 0xff);
	rtwe_write_1(sc, R92C_PIFS, 0);
	rtwe_write_1(sc, R92C_AGGR_BREAK_TIME, 0x16);
	rtwe_write_1(sc, R92C_ACKTO, 0x40);
	rtwe_write_2(sc, R92C_SPEC_SIFS, 0x100a);
	rtwe_write_2(sc, R92C_MAC_SPEC_SIFS, 0x100a);
	rtwe_write_2(sc, R92C_SIFS_CCK, 0x100a);
	rtwe_write_2(sc, R92C_SIFS_OFDM, 0x100a);
	rtwe_write_1(sc, 0x4c7, 0x80);
	rtwe_write_1(sc, R92E_RX_PKT_LIMIT, 0x20);
	rtwe_write_4(sc, R92C_MAR + 0, 0xffffffff);
	rtwe_write_4(sc, R92C_MAR + 4, 0xffffffff);

	/* EDCA defaults. */
	rtwe_write_4(sc, R92C_EDCA_BE_PARAM, 0x005ea42b);
	rtwe_write_4(sc, R92C_EDCA_BK_PARAM, 0x0000a44f);
	rtwe_write_4(sc, R92C_EDCA_VI_PARAM, 0x005e4322);
	rtwe_write_4(sc, R92C_EDCA_VO_PARAM, 0x002f3222);

	/* Invalidate the key table. */
	rtwe_write_4(sc, R92C_CAMCMD, R92C_CAMCMD_POLLING | R92C_CAMCMD_CLR);
	sc->sc_camused = 0;

	for (i = 0; i < IEEE80211_ADDR_LEN; i++)
		rtwe_write_1(sc, R92C_MACID + i, ic->ic_myaddr[i]);
}

static void
rtwe_rxfilter_init(struct rtwe_softc *sc)
{
	rtwe_write_4(sc, R92C_RCR,
	    R92C_RCR_APM | R92C_RCR_AM | R92C_RCR_AB |
	    R92C_RCR_APP_ICV | R92C_RCR_AMF | R92C_RCR_HTC_LOC_CTRL |
	    R92C_RCR_APP_MIC | R92C_RCR_APP_PHYSTS);
	rtwe_write_2(sc, R92C_RXFLTMAP0, 0xffff);	/* all management */
	rtwe_write_2(sc, R92C_RXFLTMAP1, 0x0000);	/* no control */
	rtwe_write_2(sc, R92C_RXFLTMAP2, 0xffff);	/* all data */
}

static void
rtwe_lc_calib(struct rtwe_softc *sc)
{
	uint32_t rf_ac[2];
	uint8_t txmode;
	int i;

	txmode = rtwe_read_1(sc, R92C_OFDM1_LSTF + 3);
	if ((txmode & 0x70) != 0) {
		rtwe_write_1(sc, R92C_OFDM1_LSTF + 3, txmode & ~0x70);
		for (i = 0; i < sc->nrxchains; i++) {
			rf_ac[i] = rtwe_rf_read(sc, i, R92C_RF_AC);
			rtwe_rf_write(sc, i, R92C_RF_AC,
			    RW(rf_ac[i], R92C_RF_AC_MODE,
			    R92C_RF_AC_MODE_STANDBY));
		}
	} else
		rtwe_write_1(sc, R92C_TXPAUSE, 0xff);

	rtwe_rf_write(sc, 0, R92C_RF_CHNLBW,
	    rtwe_rf_read(sc, 0, R92C_RF_CHNLBW) | R92C_RF_CHNLBW_LCSTART);
	DELAY(100000);

	if ((txmode & 0x70) != 0) {
		rtwe_write_1(sc, R92C_OFDM1_LSTF + 3, txmode);
		for (i = 0; i < sc->nrxchains; i++)
			rtwe_rf_write(sc, i, R92C_RF_AC, rf_ac[i]);
	} else
		rtwe_write_1(sc, R92C_TXPAUSE, 0x00);
}

/*
 * Channels and Tx power (after FreeBSD's r92e_chan.c).
 */
static void
rtwe_write_txpower(struct rtwe_softc *sc, int chain,
    const uint8_t power[RTWE_RIDX_COUNT])
{
	uint32_t reg;

	if (chain == 0) {
		reg = rtwe_bb_read(sc, R92C_TXAGC_A_CCK1_MCS32);
		reg = RW(reg, R92C_TXAGC_A_CCK1, power[0]);
		rtwe_bb_write(sc, R92C_TXAGC_A_CCK1_MCS32, reg);
		reg = rtwe_bb_read(sc, R92C_TXAGC_B_CCK11_A_CCK2_11);
		reg = RW(reg, R92C_TXAGC_A_CCK2, power[1]);
		reg = RW(reg, R92C_TXAGC_A_CCK55, power[2]);
		reg = RW(reg, R92C_TXAGC_A_CCK11, power[3]);
		rtwe_bb_write(sc, R92C_TXAGC_B_CCK11_A_CCK2_11, reg);
	} else {
		reg = rtwe_bb_read(sc, R92C_TXAGC_B_CCK1_55_MCS32);
		reg = RW(reg, R92C_TXAGC_B_CCK1, power[0]);
		reg = RW(reg, R92C_TXAGC_B_CCK2, power[1]);
		reg = RW(reg, R92C_TXAGC_B_CCK55, power[2]);
		rtwe_bb_write(sc, R92C_TXAGC_B_CCK1_55_MCS32, reg);
		reg = rtwe_bb_read(sc, R92C_TXAGC_B_CCK11_A_CCK2_11);
		reg = RW(reg, R92C_TXAGC_B_CCK11, power[3]);
		rtwe_bb_write(sc, R92C_TXAGC_B_CCK11_A_CCK2_11, reg);
	}
	rtwe_bb_write(sc, R92C_TXAGC_RATE18_06(chain),
	    SM(R92C_TXAGC_RATE06, power[4]) | SM(R92C_TXAGC_RATE09, power[5]) |
	    SM(R92C_TXAGC_RATE12, power[6]) | SM(R92C_TXAGC_RATE18, power[7]));
	rtwe_bb_write(sc, R92C_TXAGC_RATE54_24(chain),
	    SM(R92C_TXAGC_RATE24, power[8]) | SM(R92C_TXAGC_RATE36, power[9]) |
	    SM(R92C_TXAGC_RATE48, power[10]) |
	    SM(R92C_TXAGC_RATE54, power[11]));
	rtwe_bb_write(sc, R92C_TXAGC_MCS03_MCS00(chain),
	    SM(R92C_TXAGC_MCS00, power[12]) | SM(R92C_TXAGC_MCS01, power[13]) |
	    SM(R92C_TXAGC_MCS02, power[14]) | SM(R92C_TXAGC_MCS03, power[15]));
	rtwe_bb_write(sc, R92C_TXAGC_MCS07_MCS04(chain),
	    SM(R92C_TXAGC_MCS04, power[16]) | SM(R92C_TXAGC_MCS05, power[17]) |
	    SM(R92C_TXAGC_MCS06, power[18]) | SM(R92C_TXAGC_MCS07, power[19]));
	rtwe_bb_write(sc, R92C_TXAGC_MCS11_MCS08(chain),
	    SM(R92C_TXAGC_MCS08, power[20]) | SM(R92C_TXAGC_MCS09, power[21]) |
	    SM(R92C_TXAGC_MCS10, power[22]) | SM(R92C_TXAGC_MCS11, power[23]));
	rtwe_bb_write(sc, R92C_TXAGC_MCS15_MCS12(chain),
	    SM(R92C_TXAGC_MCS12, power[24]) | SM(R92C_TXAGC_MCS13, power[25]) |
	    SM(R92C_TXAGC_MCS14, power[26]) | SM(R92C_TXAGC_MCS15, power[27]));
}

static int
rtwe_cal_nibble(uint8_t v, int chain)
{
	return rtwe_sign4(chain == 0 ? v >> 4 : v);
}

static void
rtwe_set_txpower(struct rtwe_softc *sc, u_int chan)
{
	uint8_t power[RTWE_RIDX_COUNT];
	int chain, group, ridx, pwr;

	if (chan <= 2)		group = 0;
	else if (chan <= 5)	group = 1;
	else if (chan <= 8)	group = 2;
	else if (chan <= 11)	group = 3;
	else			group = 4;

	for (chain = 0; chain < sc->ntxchains; chain++) {
		const struct rtwe_boardcal *bc = sc->sc_boardcal;
		int cck, ht40, dofdm, dht20;

		if (bc != NULL && chan >= 1 && chan <= 14) {
			cck = bc->cck[chain][chan - 1];
			ht40 = bc->ht40[chain][chan - 1];
			dofdm = rtwe_cal_nibble(bc->diff_ofdm[chan - 1], chain);
			dht20 = rtwe_cal_nibble(bc->diff_ht20[chan - 1], chain);
		} else {
			cck = sc->cck_tx_pwr[chain][group];
			ht40 = sc->ht40_tx_pwr[chain][group];
			dofdm = sc->ofdm_tx_pwr_diff[chain];
			dht20 = sc->bw20_tx_pwr_diff[chain];
		}
		for (ridx = 0; ridx < 4; ridx++)
			power[ridx] = cck;
		for (ridx = 4; ridx < RTWE_RIDX_COUNT; ridx++) {
			pwr = ht40 + (ridx < 12 ? dofdm : dht20);
			power[ridx] = MAX(0, MIN(pwr, R92C_MAX_TX_PWR));
		}
		for (ridx = 0; ridx < 4; ridx++)
			power[ridx] = MIN(power[ridx], R92C_MAX_TX_PWR);
		rtwe_write_txpower(sc, chain, power);
	}
}

/*
 * Bring-up diagnostics (first device tests): receive counters of the
 * PHY per scanned channel and the state of the radio after init.
 */
static uint32_t
rtwe_rxerr(struct rtwe_softc *sc, int type)
{
	rtwe_write_4(sc, R92C_RXERR_RPT, (uint32_t)type << 28);
	return rtwe_read_4(sc, R92C_RXERR_RPT) & 0xfffff;
}

static void
rtwe_rxerr_reset(struct rtwe_softc *sc)
{
	int t;

	for (t = 0; t < 8; t++)
		rtwe_write_4(sc, R92C_RXERR_RPT, ((uint32_t)t << 28) | 0x08000000);
}

static void
rtwe_diag_chan(struct rtwe_softc *sc)
{
	if (sc->sc_diag_left <= 0 || sc->sc_diag_chan == 0)
		return;
	sc->sc_diag_left--;
	printf("%s: ch %u ppdu ofdm %u cck %u, ok ofdm %u cck %u, "
	    "fa ofdm %u cck %u, rxbd hw %u\n", device_xname(sc->sc_dev),
	    sc->sc_diag_chan, rtwe_rxerr(sc, 0), rtwe_rxerr(sc, 4),
	    rtwe_rxerr(sc, 2), rtwe_rxerr(sc, 6), rtwe_rxerr(sc, 1),
	    rtwe_rxerr(sc, 5),
	    (rtwe_read_4(sc, R92E_RXQ_RXBD_IDX) >> 16) & 0x7ff);
}

static void
rtwe_diag_dump(struct rtwe_softc *sc)
{
	static const uint16_t regs[] = {
		0x000, 0x004, 0x010, 0x040, 0x044, 0x048, 0x04c, 0x060,
		0x064, 0x068, 0x0f0, 0x100, 0x608, 0x800, 0x804, 0x820,
		0x824, 0x828, 0x82c, 0x860, 0x864, 0x870, 0x874, 0x88c,
		0x8b0, 0xa00, 0xc04, 0xc50, 0xc58, 0xd04, 0xe70, 0xee8,
	};
	size_t i;
	int c;

	printf("%s: regs", device_xname(sc->sc_dev));
	for (i = 0; i < __arraycount(regs); i++)
		printf("%s%03x=%08x", i % 4 ? " " : "\n  ", regs[i],
		    rtwe_read_4(sc, regs[i]));
	printf("\n");
	for (c = 0; c < sc->nrxchains; c++)
		printf("%s: rf%c 00=%05x 18=%05x 56=%05x 65=%05x b1=%05x\n",
		    device_xname(sc->sc_dev), 'a' + c,
		    rtwe_rf_read(sc, c, 0x00), rtwe_rf_read(sc, c, 0x18),
		    rtwe_rf_read(sc, c, 0x56), rtwe_rf_read(sc, c, 0x65),
		    rtwe_rf_read(sc, c, 0xb1));
	printf("%s: efuse b8:", device_xname(sc->sc_dev));
	for (i = 0xb8; i < 0xd8; i++)
		printf(" %02x", sc->rom[i]);
	printf("\n");
}

/* Full register dump for comparison with the vendor driver ("ifconfig rtwe0 debug"). */
static void
rtwe_diag_full(struct rtwe_softc *sc)
{
	u_int r;
	int c;

	for (r = 0; r < 0xf00; r += 4) {
		if (r % 32 == 0)
			printf("\nrtwe %03x:", r);
		printf(" %08x", rtwe_read_4(sc, r));
	}
	for (c = 0; c < sc->nrxchains; c++)
		for (r = 0; r < 0x100; r++) {
			if (r % 8 == 0)
				printf("\nrtwe rf%c %02x:", 'a' + c, r);
			printf(" %05x", rtwe_rf_read(sc, c, r));
		}
	printf("\n");
}

static void
rtwe_set_chan(struct rtwe_softc *sc, struct ieee80211_channel *c)
{
	struct ieee80211com *ic = &sc->sc_ic;
	u_int chan;
	int i;

	chan = ieee80211_chan2ieee(ic, c);
	if (chan == 0 || chan == IEEE80211_CHAN_ANY)
		return;
	rtwe_diag_chan(sc);

	for (i = 0; i < sc->nrxchains; i++)
		rtwe_rf_write(sc, i, R92C_RF_CHNLBW,
		    RW(sc->rf_chnlbw[i], R92C_RF_CHNLBW_CHNL, chan));

	/* 20 MHz. */
	rtwe_write_2(sc, R92E_WMAC_TRXPTCL_CTL,
	    rtwe_read_2(sc, R92E_WMAC_TRXPTCL_CTL) & ~0x180);
	rtwe_write_1(sc, R92E_DATA_SC, 0);
	rtwe_setbits_4(sc, R92C_FPGA0_RFMOD, R92C_RFMOD_40MHZ, 0);
	rtwe_setbits_4(sc, R92C_FPGA1_RFMOD, R92C_RFMOD_40MHZ, 0);
	rtwe_setbits_4(sc, R92E_OFDM0_TXPSEUDONOISEWGT, 0xc0000000, 0);

	rtwe_set_txpower(sc, chan);
	if (sc->sc_diag_left > 0) {
		rtwe_rxerr_reset(sc);
		sc->sc_diag_chan = chan;
	}
}

/*
 * 802.11 state machine and media.
 */
static int
rtwe_get_nettype(struct rtwe_softc *sc)
{
	switch (sc->sc_ic.ic_opmode) {
	case IEEE80211_M_STA:
		return R92C_CR_NETTYPE_INFRA;
	case IEEE80211_M_HOSTAP:
		return R92C_CR_NETTYPE_AP;
	case IEEE80211_M_IBSS:
		return R92C_CR_NETTYPE_ADHOC;
	default:
		return R92C_CR_NETTYPE_NOLINK;
	}
}

static void
rtwe_set_nettype(struct rtwe_softc *sc, int type)
{
	uint32_t reg;

	reg = rtwe_read_4(sc, R92C_CR);
	rtwe_write_4(sc, R92C_CR, RW(reg, R92C_CR_NETTYPE, type));
}

static void
rtwe_tsf_sync_enable(struct rtwe_softc *sc)
{
	struct ieee80211_node *ni = sc->sc_ic.ic_bss;
	uint64_t tsf;

	rtwe_setbits_1(sc, R92C_BCN_CTRL, R92C_BCN_CTRL_DIS_TSF_UDT0, 0);
	rtwe_setbits_1(sc, R92C_BCN_CTRL, R92C_BCN_CTRL_EN_BCN, 0);
	tsf = le64toh(ni->ni_tstamp.tsf);
	if (ni->ni_intval != 0)
		tsf -= tsf % (ni->ni_intval * IEEE80211_DUR_TU);
	tsf -= IEEE80211_DUR_TU;
	rtwe_write_4(sc, R92C_TSFTR + 0, (uint32_t)tsf);
	rtwe_write_4(sc, R92C_TSFTR + 4, (uint32_t)(tsf >> 32));
	rtwe_setbits_1(sc, R92C_BCN_CTRL, 0, R92C_BCN_CTRL_EN_BCN);
}

static void
rtwe_next_scan(void *arg)
{
	struct rtwe_softc *sc = arg;
	struct ieee80211com *ic = &sc->sc_ic;
	int s;

	s = splnet();
	if (ic->ic_state == IEEE80211_S_SCAN)
		ieee80211_next_scan(ic);
	splx(s);
}

/*
 * Beacons (AP mode).  The beacon sits in the beacon queue's single BD,
 * marked with the OWN bit; the chip fetches it before every TBTT and
 * raises BCNDMAINT0 first, when the TIM is brought up to date.
 */
static void
rtwe_bcn_load(struct rtwe_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct r92e_tx_desc *txd = RTWE_VA(sc, RTWE_BCN_TXD_OFF);
	struct r92e_tx_bd *bd = RTWE_VA(sc, RTWE_BCN_BD_OFF);
	struct mbuf *m = sc->sc_bcn;
	int len;

	if (m == NULL)
		return;
	(void)ieee80211_beacon_update(ic, ic->ic_bss, &sc->sc_bo, m, 0);
	len = m->m_pkthdr.len;
	if (len > RTWE_BCN_MAXLEN)
		return;
	m_copydata(m, 0, len, RTWE_VA(sc, RTWE_BCN_BUF_OFF));

	memset(txd, 0, sizeof(*txd));
	txd->txdw0 = htole32(SM(R92E_TXDW0_PKTLEN, len) |
	    SM(R92E_TXDW0_OFFSET, sizeof(*txd)) |
	    R92E_TXDW0_FSG | R92E_TXDW0_LSG | R92E_TXDW0_BMCAST);
	txd->txdw1 = htole32(SM(R92E_TXDW1_MACID, 0) |
	    SM(R92E_TXDW1_QSEL, R92E_TXDW1_QSEL_BEACON) |
	    SM(R92E_TXDW1_RATEID, R92E_TXDW1_RATEID_BCN));
	txd->txdw3 = htole32(R92E_TXDW3_USERATE | R92E_TXDW3_DISDATAFB);
	txd->txdw4 = htole32(SM(R92E_TXDW4_DATARATE, 0));	/* 1 Mb/s */
	txd->txdw7 = htole32(SM(R92E_TXDW7_BUFSIZE, len));
	txd->txdw8 = htole32(R92E_TXDW8_HWSEQ_EN);

	memset(bd, 0, sizeof(*bd));
	bd->seg[1].len = htole32(len);
	bd->seg[1].addr = htole32(RTWE_PA(sc, RTWE_BCN_BUF_OFF));
	bd->seg[0].addr = htole32(RTWE_PA(sc, RTWE_BCN_TXD_OFF));
	/* Length and OWN last: the chip may look at the BD any time. */
	bd->seg[0].len = htole32(sizeof(*txd) |
	    (howmany(len + sizeof(*txd), 2 * R92E_TXBD_PAGE) <<
	    R92E_TXBD_PSB_S) | R92E_TXBD_OWN);
}

static void
rtwe_bcn_start(struct rtwe_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_node *ni = ic->ic_bss;

	if (sc->sc_bcn != NULL)
		m_freem(sc->sc_bcn);
	sc->sc_bcn = ieee80211_beacon_alloc(ic, ni, &sc->sc_bo);
	if (sc->sc_bcn == NULL) {
		aprint_error_dev(sc->sc_dev, "could not allocate beacon\n");
		return;
	}

	/* Beacon timing. */
	rtwe_write_1(sc, R92C_BCN_CTRL, rtwe_read_1(sc, R92C_BCN_CTRL) &
	    ~R92C_BCN_CTRL_EN_BCN);
	rtwe_write_2(sc, R92E_ATIMWND, 2);
	rtwe_write_2(sc, R92C_BCN_INTERVAL, ni->ni_intval);
	rtwe_write_2(sc, R92C_BCNTCFG, 0x000f);
	rtwe_write_1(sc, R92C_DRVERLYINT, R92C_DRVERLYINT_INIT_TIME);
	rtwe_write_1(sc, R92C_BCNDMATIM, R92C_BCNDMATIM_INIT_TIME);
	rtwe_write_1(sc, R92C_RXTSF_OFFSET_CCK, 0x18);
	rtwe_write_1(sc, R92C_RXTSF_OFFSET_OFDM, 0x18);
	rtwe_write_1(sc, 0x606, 0x30);

	/* Let the beacon queue run (vendor "resume Tx beacon"). */
	rtwe_setbits_1(sc, R92C_FWHW_TXQ_CTRL + 2, 0, 0x40);
	rtwe_write_1(sc, R92C_TBTT_PROHIBIT + 1, 0xff);
	rtwe_setbits_1(sc, R92C_TBTT_PROHIBIT + 2, 0, 0x01);

	/* TSF from zero. */
	rtwe_setbits_4(sc, R92C_TCR, 0x01, 0);
	rtwe_setbits_4(sc, R92C_TCR, 0, 0x01);

	rtwe_bcn_load(sc);
	rtwe_setbits_1(sc, R92C_BCN_CTRL, R92C_BCN_CTRL_DIS_TSF_UDT0,
	    R92C_BCN_CTRL_EN_MBSSID | R92C_BCN_CTRL_EN_BCN);

	sc->sc_imr |= R92E_IMR_BCNDMAINT0 | R92E_IMR_BCNDOK0;
	rtwe_write_4(sc, R92E_HIMR, sc->sc_imr);
}

static void
rtwe_bcn_stop(struct rtwe_softc *sc)
{
	struct r92e_tx_bd *bd = RTWE_VA(sc, RTWE_BCN_BD_OFF);

	sc->sc_imr &= ~(R92E_IMR_BCNDMAINT0 | R92E_IMR_BCNDOK0);
	rtwe_write_4(sc, R92E_HIMR, sc->sc_imr);
	rtwe_setbits_1(sc, R92C_BCN_CTRL, R92C_BCN_CTRL_EN_BCN, 0);
	rtwe_setbits_1(sc, R92C_FWHW_TXQ_CTRL + 2, 0x40, 0);
	rtwe_write_1(sc, R92C_TBTT_PROHIBIT + 1, 0x64);
	rtwe_setbits_1(sc, R92C_TBTT_PROHIBIT + 2, 0x01, 0);
	bd->seg[0].len = 0;
	if (sc->sc_bcn != NULL) {
		m_freem(sc->sc_bcn);
		sc->sc_bcn = NULL;
	}
}

static int
rtwe_newstate(struct ieee80211com *ic, enum ieee80211_state nstate, int arg)
{
	struct rtwe_softc *sc = IC2IFP(ic)->if_softc;
	struct ieee80211_node *ni;
	enum ieee80211_state ostate = ic->ic_state;
	int s;

	s = splnet();
	callout_stop(&sc->sc_scan_to);

	if (ostate == IEEE80211_S_RUN && nstate != IEEE80211_S_RUN) {
		rtwe_bcn_stop(sc);
		rtwe_write_2(sc, R92C_RXFLTMAP1, 0);
		rtwe_set_nettype(sc, R92C_CR_NETTYPE_NOLINK);
		rtwe_write_2(sc, R92C_RXFLTMAP2, 0);
		rtwe_write_1(sc, R92C_DUAL_TSF_RST, 0x03);
		rtwe_setbits_1(sc, R92C_BCN_CTRL, 0,
		    R92C_BCN_CTRL_DIS_TSF_UDT0);
	}
	if (ostate == IEEE80211_S_SCAN && nstate != IEEE80211_S_SCAN)
		rtwe_write_1(sc, R92C_TXPAUSE, 0);

	switch (nstate) {
	case IEEE80211_S_INIT:
		break;

	case IEEE80211_S_SCAN:
		if (ostate != IEEE80211_S_SCAN) {
			/* Any BSSID, no data frames. */
			rtwe_setbits_4(sc, R92C_RCR,
			    R92C_RCR_CBSSID_DATA | R92C_RCR_CBSSID_BCN, 0);
			rtwe_write_2(sc, R92C_RXFLTMAP2, 0);
			rtwe_setbits_1(sc, R92C_BCN_CTRL, 0,
			    R92C_BCN_CTRL_DIS_TSF_UDT0);
		}
		rtwe_set_chan(sc, ic->ic_curchan);
		callout_schedule(&sc->sc_scan_to, mstohz(200));
		break;

	case IEEE80211_S_AUTH:
		rtwe_set_nettype(sc, R92C_CR_NETTYPE_NOLINK);
		rtwe_setbits_4(sc, R92C_RCR,
		    R92C_RCR_CBSSID_DATA | R92C_RCR_CBSSID_BCN, 0);
		rtwe_set_chan(sc, ic->ic_curchan);
		break;

	case IEEE80211_S_ASSOC:
		break;

	case IEEE80211_S_RUN:
		ni = ic->ic_bss;
		rtwe_set_chan(sc, ic->ic_curchan);
		if (ic->ic_opmode == IEEE80211_M_MONITOR) {
			rtwe_set_nettype(sc, R92C_CR_NETTYPE_NOLINK);
			rtwe_write_2(sc, R92C_RXFLTMAP2, 0xffff);
			rtwe_setbits_4(sc, R92C_RCR,
			    R92C_RCR_CBSSID_DATA | R92C_RCR_CBSSID_BCN,
			    R92C_RCR_ADF | R92C_RCR_AMF);
			break;
		}
		rtwe_set_nettype(sc, rtwe_get_nettype(sc));
		rtwe_write_4(sc, R92C_BSSID + 0, LE_READ_4(&ni->ni_bssid[0]));
		rtwe_write_4(sc, R92C_BSSID + 4, LE_READ_2(&ni->ni_bssid[4]));
		rtwe_write_1(sc, R92C_INIRTS_RATE_SEL,
		    ic->ic_curmode == IEEE80211_MODE_11B ? 0 : 3);
		rtwe_write_2(sc, R92C_RXFLTMAP2, 0xffff);
		rtwe_write_1(sc, R92C_TXPAUSE, 0);
		rtwe_write_2(sc, R92C_BCN_INTERVAL, ni->ni_intval);
		if (ic->ic_opmode == IEEE80211_M_STA) {
			rtwe_setbits_4(sc, R92C_RCR, 0,
			    R92C_RCR_CBSSID_DATA | R92C_RCR_CBSSID_BCN);
			rtwe_tsf_sync_enable(sc);
		}
		if (ic->ic_opmode == IEEE80211_M_HOSTAP) {
			/* Frames from any BSSID; PS-Poll too. */
			rtwe_setbits_4(sc, R92C_RCR,
			    R92C_RCR_CBSSID_DATA | R92C_RCR_CBSSID_BCN, 0);
			rtwe_write_2(sc, R92C_RXFLTMAP1, 0x0400);
		}
		splx(s);
		/* net80211 must be in RUN to build the beacon. */
		{
			int error = sc->sc_newstate(ic, nstate, arg);

			if (error == 0 && ic->ic_opmode == IEEE80211_M_HOSTAP) {
				s = splnet();
				rtwe_bcn_start(sc);
				splx(s);
			}
			return error;
		}
	}

	splx(s);
	return sc->sc_newstate(ic, nstate, arg);
}

static int
rtwe_media_change(struct ifnet *ifp)
{
	int error;

	error = ieee80211_media_change(ifp);
	if (error != ENETRESET)
		return error;
	if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
	    (IFF_UP | IFF_RUNNING)) {
		rtwe_stop(ifp, 0);
		error = rtwe_init(ifp);
	}
	return error;
}

/*
 * Hardware CCMP.  Pairwise keys go into CAM slots 4..31, matched by the
 * station's address on Tx (receiver) and Rx (transmitter); the MAC
 * encrypts and appends the MIC, net80211 still builds the CCMP header.
 * Group keys stay in software (return 0 here and net80211 falls back),
 * so the default-key machinery of the CAM is not used.
 */
#define	RTWE_CAM_FIRST	4
#define	RTWE_CAM_COUNT	32
#define	RTWE_SECCFG_TXENC	0x04
#define	RTWE_SECCFG_RXDEC	0x08

static void
rtwe_cam_write(struct rtwe_softc *sc, int slot, int word, uint32_t val)
{
	int i;

	rtwe_write_4(sc, R92C_CAMWRITE, val);
	rtwe_write_4(sc, R92C_CAMCMD, R92C_CAMCMD_POLLING |
	    R92C_CAMCMD_WRITE | SM(R92C_CAMCMD_ADDR, slot * 8 + word));
	for (i = 0; i < 100; i++) {
		if ((rtwe_read_4(sc, R92C_CAMCMD) & R92C_CAMCMD_POLLING) == 0)
			return;
		DELAY(1);
	}
	aprint_error_dev(sc->sc_dev, "CAM write timeout\n");
}

static int
rtwe_key_alloc(struct ieee80211com *ic, const struct ieee80211_key *k,
    ieee80211_keyix *keyix, ieee80211_keyix *rxkeyix)
{
	struct rtwe_softc *sc = ic->ic_ifp->if_softc;
	int i;

	if (&ic->ic_nw_keys[0] <= k &&
	    k < &ic->ic_nw_keys[IEEE80211_WEP_NKID]) {
		if ((k->wk_flags & IEEE80211_KEY_SWCRYPT) == 0)
			return 0;	/* group key: software */
		*keyix = *rxkeyix = k - ic->ic_nw_keys;
		return 1;
	}
	if (k->wk_flags & IEEE80211_KEY_SWCRYPT) {
		*keyix = 0;
		*rxkeyix = IEEE80211_KEYIX_NONE;
		return 1;
	}
	for (i = RTWE_CAM_FIRST; i < RTWE_CAM_COUNT; i++)
		if ((sc->sc_camused & (1U << i)) == 0) {
			sc->sc_camused |= 1U << i;
			*keyix = *rxkeyix = i;
			return 1;
		}
	return 0;			/* CAM full: software */
}

static int
rtwe_key_delete(struct ieee80211com *ic, const struct ieee80211_key *k)
{
	struct rtwe_softc *sc = ic->ic_ifp->if_softc;
	int slot = k->wk_keyix;

	if ((k->wk_flags & IEEE80211_KEY_SWCRYPT) ||
	    slot < RTWE_CAM_FIRST || slot >= RTWE_CAM_COUNT)
		return 1;
	rtwe_cam_write(sc, slot, 0, 0);		/* clears the valid bit */
	sc->sc_camused &= ~(1U << slot);
	return 1;
}

static int
rtwe_key_set(struct ieee80211com *ic, const struct ieee80211_key *k,
    const uint8_t *mac)
{
	struct rtwe_softc *sc = ic->ic_ifp->if_softc;
	int slot = k->wk_keyix, i;

	if ((k->wk_flags & IEEE80211_KEY_SWCRYPT) ||
	    slot < RTWE_CAM_FIRST || slot >= RTWE_CAM_COUNT)
		return 1;
	if (k->wk_cipher->ic_cipher != IEEE80211_CIPHER_AES_CCM)
		return 0;
	/* Key first, valid bit last. */
	rtwe_cam_write(sc, slot, 0, 0);
	for (i = 0; i < 4; i++)
		rtwe_cam_write(sc, slot, 2 + i, le32dec(&k->wk_key[4 * i]));
	rtwe_cam_write(sc, slot, 1,
	    mac[2] | mac[3] << 8 | mac[4] << 16 | (uint32_t)mac[5] << 24);
	rtwe_cam_write(sc, slot, 0,
	    SM(R92C_CAM_ALGO, R92C_CAM_ALGO_AES) | R92C_CAM_VALID |
	    (uint32_t)(mac[0] | mac[1] << 8) << R92C_CAM_MACLO_S);
	rtwe_write_1(sc, R92C_SECCFG, RTWE_SECCFG_TXENC | RTWE_SECCFG_RXDEC);
	return 1;
}

static void
rtwe_newassoc(struct ieee80211_node *ni, int isnew)
{
	/* Highest rate; the MAC falls back by itself on retries. */
	ni->ni_txrate = ni->ni_rates.rs_nrates > 0 ?
	    ni->ni_rates.rs_nrates - 1 : 0;
}

static int
rtwe_reset(struct ifnet *ifp)
{
	struct rtwe_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;

	if (ic->ic_opmode != IEEE80211_M_MONITOR)
		return ENETRESET;
	rtwe_set_chan(sc, ic->ic_curchan);
	return 0;
}

/*
 * Receive.
 */
static int8_t
rtwe_get_rssi(struct rtwe_softc *sc, int rate, const void *physt)
{
	static const int8_t cckoff[] = { 16, -12, -26, -46 };
	const struct r92c_rx_phystat *phy;
	const struct r92c_rx_cck *cck;
	uint8_t rpt;
	int8_t rssi;

	if (rate <= 3) {
		cck = physt;
		rpt = (cck->agc_rpt >> 6) & 0x3;
		rssi = cck->agc_rpt & 0x3e;
		rssi = cckoff[rpt] - rssi;
	} else {
		phy = physt;
		rssi = ((le32toh(phy->phydw1) >> 1) & 0x7f) - 110;
	}
	return rssi;
}

static void
rtwe_rx_frame(struct rtwe_softc *sc, int idx)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ifnet *ifp = IC2IFP(ic);
	const uint8_t *buf = RTWE_VA(sc, RTWE_RXBUF_OFF(idx));
	const struct r92c_rx_desc_usb *stat;
	struct ieee80211_frame *wh;
	struct ieee80211_node *ni;
	struct mbuf *m;
	uint32_t rxdw0, rxdw2, rxdw3;
	int pktlen, infosz, shift, hdrlen, rate, s;
	int8_t rssi = 0;

	stat = (const struct r92c_rx_desc_usb *)buf;
	rxdw0 = le32toh(stat->rxdw0);
	rxdw2 = le32toh(stat->rxdw2);
	rxdw3 = le32toh(stat->rxdw3);

	pktlen = MS(rxdw0, R92C_RXDW0_PKTLEN);
	infosz = MS(rxdw0, R92C_RXDW0_INFOSZ) * 8;
	shift = MS(rxdw0, R92C_RXDW0_SHIFT);
	hdrlen = sizeof(*stat) + infosz + shift;
	rate = MS(rxdw3, R92C_RXDW3_RATE);

	if (sc->sc_rxdump > 0) {
		const uint8_t *p = buf;
		int i;

		sc->sc_rxdump--;
		printf("%s: rx[%d] len %d info %d shift %d rate %d:",
		    device_xname(sc->sc_dev), idx, pktlen, infosz, shift,
		    rate);
		for (i = 0; i < 48; i++)
			printf("%s%02x", (i % 4) ? "" : " ", p[i]);
		printf("\n");
	}

	if (rxdw2 & R92E_RXDW2_RPT_C2H)
		return;		/* firmware report, not a frame */
	if (__predict_false(rxdw0 & (R92C_RXDW0_CRCERR | R92C_RXDW0_ICVERR)) ||
	    __predict_false(pktlen < (int)sizeof(struct ieee80211_frame_ack)) ||
	    __predict_false(hdrlen + pktlen > RTWE_BUFSZ)) {
		sc->sc_ev_rxerr.ev_count++;
		if_statinc(ifp, if_ierrors);
		return;
	}

	if (infosz >= (int)sizeof(struct r92c_rx_phystat) &&
	    (rxdw0 & R92C_RXDW0_PHYST))
		rssi = rtwe_get_rssi(sc, rate,
		    buf + sizeof(*stat));

	/* Copy the frame out of the uncached buffer. */
	MGETHDR(m, M_DONTWAIT, MT_DATA);
	if (m != NULL && pktlen > MHLEN) {
		MCLGET(m, M_DONTWAIT);
		if ((m->m_flags & M_EXT) == 0) {
			m_freem(m);
			m = NULL;
		}
	}
	if (m == NULL) {
		ic->ic_stats.is_rx_nobuf++;
		if_statinc(ifp, if_ierrors);
		return;
	}
	memcpy(mtod(m, void *), buf + hdrlen, pktlen);
	m->m_pkthdr.len = m->m_len = pktlen;
	m_set_rcvif(m, ifp);
	sc->sc_ev_rx.ev_count++;
	wh = mtod(m, struct ieee80211_frame *);

	s = splnet();
	if (__predict_false(sc->sc_drvbpf != NULL)) {
		struct rtwe_rx_radiotap_header *tap = &sc->sc_rxtap;
		static const uint8_t rates[] = {
			2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108
		};

		tap->wr_flags = 0;
		tap->wr_rate = rate < 12 ? rates[rate] : 0x80 | (rate - 12);
		tap->wr_dbm_antsignal = rssi;
		tap->wr_chan_freq = htole16(ic->ic_curchan->ic_freq);
		tap->wr_chan_flags = htole16(ic->ic_curchan->ic_flags);
		bpf_mtap2(sc->sc_drvbpf, tap, sc->sc_rxtap_len, m, BPF_D_IN);
	}
	ni = ieee80211_find_rxnode(ic, (struct ieee80211_frame_min *)wh);
	ieee80211_input(ic, m, ni, rssi, 0);
	ieee80211_free_node(ni);
	splx(s);
}

static void
rtwe_rx_intr(struct rtwe_softc *sc)
{
	struct rtwe_rx_ring *ring = &sc->rx_ring;
	uint32_t reg, bdlen, rxdw0;
	int hw, avail, n;

	reg = rtwe_read_4(sc, R92E_RXQ_RXBD_IDX);
	hw = (reg & R92E_RXBD_IDX_HW_M) >> R92E_RXBD_IDX_HW_S;
	avail = (hw - ring->cur + RTWE_RX_COUNT) % RTWE_RX_COUNT;

	for (n = 0; n < RTWE_RX_COUNT; n++) {
		bdlen = le32toh(ring->bd[ring->cur].len);
		rxdw0 = le32toh(((struct r92c_rx_desc_usb *)
		    RTWE_VA(sc, RTWE_RXBUF_OFF(ring->cur)))->rxdw0);
		/*
		 * Filled if the chip updated the BD, or if the ring index
		 * says so and the buffer has a frame length.
		 */
		if ((bdlen & R92E_RXBD_DONE) == 0 &&
		    (n >= avail || MS(rxdw0, R92C_RXDW0_PKTLEN) == 0))
			break;
		rtwe_rx_frame(sc, ring->cur);
		rtwe_rx_arm(sc, ring->cur);
		ring->cur = (ring->cur + 1) % RTWE_RX_COUNT;
	}
	if (n > 0)
		rtwe_write_2(sc, R92E_RXQ_RXBD_IDX, ring->cur);
}

/*
 * Transmit.
 */
static uint8_t
rtwe_rate2ridx(uint8_t rate)
{
	static const uint8_t rates[] = {
		2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108
	};
	int i;

	for (i = 0; i < (int)__arraycount(rates); i++)
		if (rates[i] == (rate & IEEE80211_RATE_VAL))
			return i;
	return 0;
}

static int
rtwe_tx(struct rtwe_softc *sc, struct mbuf *m, struct ieee80211_node *ni)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_frame *wh;
	struct ieee80211_key *k = NULL;
	struct rtwe_tx_ring *ring;
	struct rtwe_tx_data *data;
	struct r92e_tx_desc *txd;
	struct r92e_tx_bd *bd;
	uint8_t type, ridx, qsel;
	uint16_t seq;
	int qid, idx, len;

	wh = mtod(m, struct ieee80211_frame *);
	type = wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK;

	if (wh->i_fc[1] & IEEE80211_FC1_WEP) {
		k = ieee80211_crypto_encap(ic, ni, m);
		if (k == NULL) {
			m_freem(m);
			return ENOBUFS;
		}
		wh = mtod(m, struct ieee80211_frame *);
	}

	if (type == IEEE80211_FC0_TYPE_DATA &&
	    !IEEE80211_IS_MULTICAST(wh->i_addr1)) {
		qid = RTWE_QID_BE;
		qsel = R92E_TXDW1_QSEL_BE;
		if (ic->ic_fixed_rate != IEEE80211_FIXED_RATE_NONE)
			ridx = rtwe_rate2ridx(ic->ic_sup_rates[ic->ic_curmode].
			    rs_rates[ic->ic_fixed_rate]);
		else
			ridx = rtwe_rate2ridx(
			    ni->ni_rates.rs_rates[ni->ni_txrate]);
	} else {
		/* Management and group frames: 1 Mb/s. */
		qid = RTWE_QID_MGNT;
		qsel = R92E_TXDW1_QSEL_MGNT;
		ridx = 0;
	}

	ring = &sc->tx_ring[qid];
	if (ring->queued >= RTWE_TX_COUNT - 1) {
		m_freem(m);
		return ENOBUFS;
	}
	idx = ring->cur;
	data = &ring->data[idx];

	len = m->m_pkthdr.len;
	if (len > RTWE_BUFSZ) {
		m_freem(m);
		return EFBIG;
	}
	/* Copy the frame into the uncached Tx buffer. */
	m_copydata(m, 0, len, RTWE_VA(sc, RTWE_TXBUF_OFF(qid, idx)));
	wh = RTWE_VA(sc, RTWE_TXBUF_OFF(qid, idx));

	if (__predict_false(sc->sc_drvbpf != NULL)) {
		struct rtwe_tx_radiotap_header *tap = &sc->sc_txtap;

		tap->wt_flags = 0;
		tap->wt_chan_freq = htole16(ic->ic_curchan->ic_freq);
		tap->wt_chan_flags = htole16(ic->ic_curchan->ic_flags);
		bpf_mtap2(sc->sc_drvbpf, tap, sc->sc_txtap_len, m, BPF_D_OUT);
	}
	m_freem(m);

	/* Tx descriptor. */
	txd = (struct r92e_tx_desc *)(ring->txd + idx * RTWE_TXD_STRIDE);
	memset(txd, 0, sizeof(*txd));
	txd->txdw0 = htole32(SM(R92E_TXDW0_PKTLEN, len) |
	    SM(R92E_TXDW0_OFFSET, sizeof(*txd)) |
	    R92E_TXDW0_FSG | R92E_TXDW0_LSG |
	    (IEEE80211_IS_MULTICAST(wh->i_addr1) ? R92E_TXDW0_BMCAST : 0));
	txd->txdw1 = htole32(SM(R92E_TXDW1_MACID, 0) |
	    SM(R92E_TXDW1_QSEL, qsel) |
	    (k != NULL && (k->wk_flags & IEEE80211_KEY_SWCRYPT) == 0 &&
	     k->wk_cipher->ic_cipher == IEEE80211_CIPHER_AES_CCM ?
	     SM(R92E_TXDW1_CIPHER, R92E_TXDW1_CIPHER_AES) : 0));
	/*
	 * Unicast data starts at the chosen rate and the MAC steps down
	 * through the DARFRC table on retries (down to 1 Mb/s).  Without
	 * that, every retry goes out at the same rate and a marginal
	 * link loses frames.  Management and group frames stay fixed.
	 */
	txd->txdw3 = htole32(R92E_TXDW3_USERATE |
	    (qid == RTWE_QID_BE ? 0 : R92E_TXDW3_DISDATAFB));
	txd->txdw4 = htole32(SM(R92E_TXDW4_DATARATE, ridx) |
	    SM(R92E_TXDW4_DRATEFB, 0x1f) | SM(R92E_TXDW4_RTSRATEFB, 0xf));
	txd->txdw7 = htole32(SM(R92E_TXDW7_BUFSIZE, len));
	seq = LE_READ_2(&wh->i_seq[0]) >> IEEE80211_SEQ_SEQ_SHIFT;
	txd->txdw9 = htole32(SM(R92E_TXDW9_SEQ, seq));

	/* Buffer descriptor: segment 0 the Tx descriptor, 1 the frame. */
	bd = &ring->bd[idx];
	memset(bd, 0, sizeof(*bd));
	bd->seg[0].len = htole32(sizeof(*txd) |
	    (howmany(len + sizeof(*txd), 2 * R92E_TXBD_PAGE) <<
	    R92E_TXBD_PSB_S));
	bd->seg[0].addr = htole32(ring->txd_pa + idx * RTWE_TXD_STRIDE);
	bd->seg[1].len = htole32(len);
	bd->seg[1].addr = htole32(RTWE_PA(sc, RTWE_TXBUF_OFF(qid, idx)));

	data->busy = true;
	data->ni = ni;
	ring->cur = (idx + 1) % RTWE_TX_COUNT;
	ring->queued++;
	if (ring->queued >= RTWE_TX_COUNT - 1)
		sc->qfullmsk |= 1 << qid;

	/* Kick: the new host index. */
	rtwe_write_2(sc, ring->idxreg, ring->cur);
	sc->sc_ev_tx.ev_count++;
	return 0;
}

static void
rtwe_tx_done(struct rtwe_softc *sc, int qid)
{
	struct ifnet *ifp = GET_IFP(sc);
	struct rtwe_tx_ring *ring = &sc->tx_ring[qid];
	struct rtwe_tx_data *data;
	int hw;

	hw = (rtwe_read_4(sc, ring->idxreg) >> R92E_TXBD_IDX_HW_S) &
	    R92E_TXBD_IDX_HOST_M;
	if (hw >= RTWE_TX_COUNT)
		return;
	while (ring->queued > 0 && ring->next != hw) {
		data = &ring->data[ring->next];
		data->busy = false;
		if (data->ni != NULL)
			ieee80211_free_node(data->ni);
		data->ni = NULL;
		if_statinc(ifp, if_opackets);
		ring->next = (ring->next + 1) % RTWE_TX_COUNT;
		ring->queued--;
	}
	if (ring->queued == 0)
		sc->sc_tx_timer = 0;
	if (ring->queued < RTWE_TX_COUNT - 1)
		sc->qfullmsk &= ~(1 << qid);
}

static void
rtwe_start(struct ifnet *ifp)
{
	struct rtwe_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ether_header *eh;
	struct ieee80211_node *ni;
	struct mbuf *m;

	if ((ifp->if_flags & (IFF_RUNNING | IFF_OACTIVE)) != IFF_RUNNING)
		return;

	for (;;) {
		if (sc->qfullmsk != 0) {
			ifp->if_flags |= IFF_OACTIVE;
			break;
		}
		IF_DEQUEUE(&ic->ic_mgtq, m);
		if (m != NULL) {
			ni = M_GETCTX(m, struct ieee80211_node *);
			M_CLEARCTX(m);
			goto sendit;
		}
		if (ic->ic_state != IEEE80211_S_RUN)
			break;

		IFQ_DEQUEUE(&ifp->if_snd, m);
		if (m == NULL)
			break;
		if (m->m_len < (int)sizeof(*eh) &&
		    (m = m_pullup(m, sizeof(*eh))) == NULL) {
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
		bpf_mtap(ifp, m, BPF_D_OUT);
		if ((m = ieee80211_encap(ic, m, ni)) == NULL) {
			ieee80211_free_node(ni);
			if_statinc(ifp, if_oerrors);
			continue;
		}
sendit:
		bpf_mtap3(ic->ic_rawbpf, m, BPF_D_OUT);
		if (rtwe_tx(sc, m, ni) != 0) {
			if (ni != NULL)
				ieee80211_free_node(ni);
			if_statinc(ifp, if_oerrors);
			continue;
		}
		sc->sc_tx_timer = 5;
		ifp->if_timer = 1;
	}
}

static void
rtwe_watchdog(struct ifnet *ifp)
{
	struct rtwe_softc *sc = ifp->if_softc;
	int s;

	ifp->if_timer = 0;
	if (sc->sc_tx_timer > 0) {
		s = splnet();
		rtwe_tx_done(sc, RTWE_QID_MGNT);
		rtwe_tx_done(sc, RTWE_QID_BE);
		splx(s);
		if (sc->sc_tx_timer > 0 && --sc->sc_tx_timer == 0) {
			aprint_error_dev(sc->sc_dev, "device timeout "
			    "(MGQ idx 0x%08x BEQ idx 0x%08x)\n",
			    rtwe_read_4(sc, R92E_MGQ_TXBD_IDX),
			    rtwe_read_4(sc, R92E_BEQ_TXBD_IDX));
			softint_schedule(sc->sc_init_task);
			if_statinc(ifp, if_oerrors);
			return;
		}
		ifp->if_timer = 1;
	}
	ieee80211_watchdog(&sc->sc_ic);
}

static int
rtwe_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	struct rtwe_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	int s, error = 0;

	s = splnet();
	switch (cmd) {
	case SIOCSIFFLAGS:
		if ((error = ifioctl_common(ifp, cmd, data)) != 0)
			break;
		switch (ifp->if_flags & (IFF_UP | IFF_RUNNING)) {
		case IFF_UP:
			error = rtwe_init(ifp);
			if (error != 0)
				ifp->if_flags &= ~IFF_UP;
			break;
		case IFF_RUNNING:
			rtwe_stop(ifp, 1);
			break;
		default:
			break;
		}
		break;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		if ((error = ether_ioctl(ifp, cmd, data)) == ENETRESET)
			error = 0;	/* all multicast is accepted */
		break;
	case SIOCS80211CHANNEL:
		error = ieee80211_ioctl(ic, cmd, data);
		if (error == ENETRESET &&
		    ic->ic_opmode == IEEE80211_M_MONITOR) {
			if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
			    (IFF_UP | IFF_RUNNING))
				rtwe_set_chan(sc, ic->ic_curchan);
			error = 0;
		}
		break;
	default:
		error = ieee80211_ioctl(ic, cmd, data);
		break;
	}
	if (error == ENETRESET) {
		error = 0;
		if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
		    (IFF_UP | IFF_RUNNING)) {
			rtwe_stop(ifp, 0);
			error = rtwe_init(ifp);
		}
	}
	splx(s);
	return error;
}

/*
 * Interrupts.  The hardware handler masks the chip and defers the work.
 * A slow poll looks at the status too, in case the interrupt line is not
 * the one the stock kernel's tables suggest (vmstat -e shows which).
 */
static int
rtwe_intr(void *arg)
{
	struct rtwe_softc *sc = arg;

	if (!ISSET(sc->sc_flags, RTWE_FLAG_FW_LOADED))
		return 0;
	if ((rtwe_read_4(sc, R92E_HISR) & sc->sc_imr) == 0 &&
	    (rtwe_read_4(sc, R92E_HISRE) & RTWE_INTE_ENABLE) == 0)
		return 0;
	rtwe_write_4(sc, R92E_HIMR, 0);
	rtwe_write_4(sc, R92E_HIMRE, 0);
	sc->sc_ev_intr.ev_count++;
	softint_schedule(sc->sc_soft_ih);
	return 1;
}

static void
rtwe_poll(void *arg)
{
	struct rtwe_softc *sc = arg;
	struct ifnet *ifp = GET_IFP(sc);

	if ((ifp->if_flags & IFF_RUNNING) == 0)
		return;
	if ((rtwe_read_4(sc, R92E_HISR) & sc->sc_imr) != 0) {
		sc->sc_ev_poll.ev_count++;
		softint_schedule(sc->sc_soft_ih);
	}
	callout_schedule(&sc->sc_poll_to, mstohz(100));
}

static void
rtwe_softintr(void *arg)
{
	struct rtwe_softc *sc = arg;
	struct ifnet *ifp = GET_IFP(sc);
	uint32_t status, statuse;
	int s;

	if (!ISSET(sc->sc_flags, RTWE_FLAG_FW_LOADED))
		return;

	s = splnet();
	status = rtwe_read_4(sc, R92E_HISR);
	statuse = rtwe_read_4(sc, R92E_HISRE);
	rtwe_write_4(sc, R92E_HISR, status);
	rtwe_write_4(sc, R92E_HISRE, statuse);

	if ((status & (R92E_IMR_ROK | R92E_IMR_RDU)) ||
	    (statuse & R92E_IMRE_RXFOVW))
		rtwe_rx_intr(sc);
	if (status & R92E_IMR_MGNTDOK)
		rtwe_tx_done(sc, RTWE_QID_MGNT);
	if (status & R92E_IMR_BEDOK)
		rtwe_tx_done(sc, RTWE_QID_BE);
	if (status & R92E_IMR_BCNDOK0)
		sc->sc_ev_bcn.ev_count++;
	if ((status & R92E_IMR_BCNDMAINT0) && sc->sc_bcn != NULL)
		rtwe_bcn_load(sc);
	if (sc->qfullmsk == 0 && (ifp->if_flags & IFF_RUNNING)) {
		ifp->if_flags &= ~IFF_OACTIVE;
		rtwe_start(ifp);
	}

	if (ifp->if_flags & IFF_RUNNING) {
		rtwe_write_4(sc, R92E_HIMR, sc->sc_imr);
		rtwe_write_4(sc, R92E_HIMRE, RTWE_INTE_ENABLE);
	}
	splx(s);
}

/*
 * Bring-up and shutdown.
 */
static void
rtwe_busmaster(struct rtwe_softc *sc, bool on)
{
	pcireg_t reg;

	reg = pci_conf_read(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG);
	if (on)
		reg |= PCI_COMMAND_MASTER_ENABLE;
	else
		reg &= ~PCI_COMMAND_MASTER_ENABLE;
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG, reg);
}

/*
 * IQ calibration of both paths (Tx and Rx), as the 8192E vendor and
 * Linux drivers run it at init: the chip measures its own IQ imbalance
 * with test tones in loopback; the results go into the OFDM
 * imbalance registers.
 */
struct rtwe_iqk_res {
	uint16_t	tx_x, tx_y, rx_x, rx_y;
	bool		tx_ok, rx_ok;
};

static const uint16_t rtwe_iqk_adda[] = {
	0x85c, 0xe6c, 0xe70, 0xe74, 0xe78, 0xe7c, 0xe80, 0xe84,
	0xe88, 0xe8c, 0xed0, 0xed4, 0xed8, 0xedc, 0xee0, 0xeec
};
static const uint16_t rtwe_iqk_bb[] = {
	0xc04, 0xc08, 0x874, 0xb68, 0xb6c, 0x870, 0x860, 0x864, 0x800
};

#define RTWE_IQK_FIELD(v)	(((v) >> 16) & 0x3ff)

static void
rtwe_iqk_shot(struct rtwe_softc *sc, uint32_t trigger)
{
	rtwe_bb_write(sc, 0xe48, trigger);
	rtwe_bb_write(sc, 0xe48, 0xf8000000);
	DELAY(10000);
}

static void
rtwe_iqk_tones(struct rtwe_softc *sc, int p, bool rxtone, uint32_t pi_tx,
    uint32_t pi_rx)
{
	/* The tone of the path under test is 0x18..., the others 0x38... */
	rtwe_bb_write(sc, 0xe30, (p == 0 && !rxtone) ? 0x18008c1c : 0x38008c1c);
	rtwe_bb_write(sc, 0xe34, (p == 0 && rxtone) ? 0x18008c1c : 0x38008c1c);
	rtwe_bb_write(sc, 0xe50, (p == 1 && !rxtone) ? 0x18008c1c : 0x38008c1c);
	rtwe_bb_write(sc, 0xe54, (p == 1 && rxtone) ? 0x18008c1c : 0x38008c1c);
	rtwe_bb_write(sc, p == 0 ? 0xe38 : 0xe58, pi_tx);
	rtwe_bb_write(sc, p == 0 ? 0xe3c : 0xe5c, pi_rx);
}

static void
rtwe_iqk_rxmode(struct rtwe_softc *sc, int p, uint32_t g2)
{
	rtwe_bb_write(sc, 0xe28, 0);
	rtwe_rf_write(sc, p, 0xef, 0x800a0);
	rtwe_rf_write(sc, p, 0x30, 0x30000);
	rtwe_rf_write(sc, p, 0x31, 0x0000f);
	rtwe_rf_write(sc, p, 0x32, g2);
	rtwe_rf_write(sc, p, 0xdf, 0x980);	/* PA/PAD by 0x56 */
	rtwe_rf_write(sc, p, 0x56, 0x51000);
	rtwe_bb_write(sc, 0xe28, 0x80800000);
}

static bool
rtwe_iqk_tx(struct rtwe_softc *sc, int p, struct rtwe_iqk_res *r)
{
	uint32_t eac, before, after;

	rtwe_bb_write(sc, 0xe28, 0);
	rtwe_rf_write(sc, p, 0xdf, 0x180);
	rtwe_bb_write(sc, 0xe28, 0x80800000);
	rtwe_iqk_tones(sc, p, false, p == 0 ? 0x82140303 : 0x821403e2,
	    0x68160000);
	rtwe_bb_write(sc, 0xe4c, 0x00462911);
	rtwe_iqk_shot(sc, p == 0 ? 0xf9000000 : 0xfa000000);

	eac = rtwe_bb_read(sc, 0xeac);
	before = rtwe_bb_read(sc, p == 0 ? 0xe94 : 0xeb4);
	after = rtwe_bb_read(sc, p == 0 ? 0xe9c : 0xebc);
	if ((eac & (p == 0 ? (1U << 28) : (1U << 31))) != 0 ||
	    RTWE_IQK_FIELD(before) == 0x142 || RTWE_IQK_FIELD(after) == 0x42)
		return false;
	r->tx_x = RTWE_IQK_FIELD(before);
	r->tx_y = RTWE_IQK_FIELD(after);
	return true;
}

static bool
rtwe_iqk_rx(struct rtwe_softc *sc, int p, struct rtwe_iqk_res *r)
{
	uint32_t eac, before, after;

	/* Tx IQK in the Rx mode table, to get the Tx IMR setting. */
	rtwe_iqk_rxmode(sc, p, 0xf117b);
	rtwe_bb_write(sc, 0xe40, 0x01007c00);
	rtwe_bb_write(sc, 0xe44, 0x01004800);
	rtwe_iqk_tones(sc, p, false, 0x82160c1f, 0x68160c1f);
	rtwe_bb_write(sc, 0xe4c, 0x0046a911);
	rtwe_iqk_shot(sc, 0xfa000000);

	eac = rtwe_bb_read(sc, 0xeac);
	before = rtwe_bb_read(sc, p == 0 ? 0xe94 : 0xeb4);
	after = rtwe_bb_read(sc, p == 0 ? 0xe9c : 0xebc);
	if ((eac & (p == 0 ? (1U << 28) : (1U << 31))) != 0 ||
	    RTWE_IQK_FIELD(before) == 0x142 || RTWE_IQK_FIELD(after) == 0x42) {
		rtwe_bb_write(sc, 0xe28, 0);
		rtwe_rf_write(sc, p, 0xdf, 0x180);
		return false;
	}
	rtwe_bb_write(sc, 0xe40, 0x80007c00 | (before & 0x3ff0000) |
	    RTWE_IQK_FIELD(after));

	/* Rx IQK. */
	rtwe_iqk_rxmode(sc, p, 0xf7ffa);
	rtwe_bb_write(sc, 0xe44, 0x01004800);
	rtwe_iqk_tones(sc, p, true, 0x82160c1f, 0x28160c1f);
	rtwe_bb_write(sc, 0xe4c, 0x0046a891);
	rtwe_iqk_shot(sc, 0xfa000000);

	eac = rtwe_bb_read(sc, 0xeac);
	before = rtwe_bb_read(sc, p == 0 ? 0xea4 : 0xec4);
	after = rtwe_bb_read(sc, p == 0 ? 0xeac : 0xecc);
	rtwe_bb_write(sc, 0xe28, 0);
	rtwe_rf_write(sc, p, 0xdf, 0x180);
	if ((eac & (p == 0 ? (1U << 27) : (1U << 30))) != 0 ||
	    RTWE_IQK_FIELD(before) == 0x132 || RTWE_IQK_FIELD(after) == 0x36)
		return false;
	r->rx_x = RTWE_IQK_FIELD(before);
	r->rx_y = RTWE_IQK_FIELD(after);
	return true;
}

static int32_t
rtwe_sign10(uint32_t v)
{
	return (v & 0x200) ? (int32_t)(v | 0xfffffc00) : (int32_t)v;
}

/* Apply one path's result to the OFDM IQ imbalance registers. */
static void
rtwe_iqk_fill(struct rtwe_softc *sc, int p, const struct rtwe_iqk_res *r)
{
	const uint32_t txreg = p == 0 ? 0xc80 : 0xc88;
	const uint32_t afe = p == 0 ? 0xc94 : 0xc9c;
	const uint32_t rxreg = p == 0 ? 0xc14 : 0xc1c;
	uint32_t old, reg;
	int32_t x, y, a, c;

	if (!r->tx_ok)
		return;
	old = (rtwe_bb_read(sc, txreg) >> 22) & 0x3ff;
	x = rtwe_sign10(r->tx_x);
	y = rtwe_sign10(r->tx_y);
	a = (x * (int32_t)old) >> 8;
	c = (y * (int32_t)old) >> 8;

	reg = rtwe_bb_read(sc, txreg);
	reg = (reg & ~0x003f03ff) | (a & 0x3ff) | ((c & 0x3f) << 16);
	rtwe_bb_write(sc, txreg, reg);
	reg = rtwe_bb_read(sc, afe);
	reg = (reg & ~0xf0000000) | ((uint32_t)((c & 0x3c0) >> 6) << 28);
	rtwe_bb_write(sc, afe, reg);
	reg = rtwe_bb_read(sc, 0xc4c);
	reg &= ~(p == 0 ? 0xa0000000 : 0x0a000000);
	if (((x * (int32_t)old) >> 7) & 1)
		reg |= p == 0 ? 0x80000000 : 0x08000000;
	if (((y * (int32_t)old) >> 7) & 1)
		reg |= p == 0 ? 0x20000000 : 0x02000000;
	rtwe_bb_write(sc, 0xc4c, reg);

	if (!r->rx_ok)
		return;
	reg = rtwe_bb_read(sc, rxreg);
	reg = (reg & ~0xffff) | (r->rx_x & 0x3ff) |
	    ((uint32_t)(r->rx_y & 0x3f) << 10);
	rtwe_bb_write(sc, rxreg, reg);
	if (p == 0) {
		reg = rtwe_bb_read(sc, 0xca0);
		reg = (reg & ~0xf0000000) |
		    ((uint32_t)((r->rx_y >> 6) & 0xf) << 28);
		rtwe_bb_write(sc, 0xca0, reg);
	}
}

static void
rtwe_iqk(struct rtwe_softc *sc)
{
	struct rtwe_iqk_res res[2];
	uint32_t adda[__arraycount(rtwe_iqk_adda)];
	uint32_t bb[__arraycount(rtwe_iqk_bb)];
	uint32_t mac040;
	uint32_t rf00[2];
	uint8_t mac522, mac550, mac551, c50, c58;
	size_t i;
	int p, t;

	memset(res, 0, sizeof(res));
	for (p = 0; p < 2; p++)
		rf00[p] = rtwe_rf_read(sc, p, 0x00);
	for (i = 0; i < __arraycount(rtwe_iqk_adda); i++)
		adda[i] = rtwe_bb_read(sc, rtwe_iqk_adda[i]);
	for (i = 0; i < __arraycount(rtwe_iqk_bb); i++)
		bb[i] = rtwe_bb_read(sc, rtwe_iqk_bb[i]);
	mac522 = rtwe_read_1(sc, 0x522);
	mac550 = rtwe_read_1(sc, 0x550);
	mac551 = rtwe_read_1(sc, 0x551);
	mac040 = rtwe_read_4(sc, 0x040);
	c50 = rtwe_read_1(sc, 0xc50);
	c58 = rtwe_read_1(sc, 0xc58);

	for (p = 0; p < 2; p++) {
		if (p == 1) {
			/* Path A to standby. */
			rtwe_bb_write(sc, 0xe28, 0);
			rtwe_rf_write(sc, 0, 0x00, 0x10000);
			rtwe_bb_write(sc, 0xe28, 0x80800000);
		}
		for (i = 0; i < __arraycount(rtwe_iqk_adda); i++)
			rtwe_bb_write(sc, rtwe_iqk_adda[i], 0x0fc01616);
		if (p == 0) {
			rtwe_setbits_4(sc, 0x800, 0x01000000, 0);
			rtwe_bb_write(sc, 0xc04, 0x03a05600);
			rtwe_bb_write(sc, 0xc08, 0x000800e4);
			rtwe_bb_write(sc, 0x874, 0x22208200);
			rtwe_setbits_4(sc, 0x870, 0, 0x04000400);
			rtwe_setbits_4(sc, 0x860, 0, 0x00000400);
			rtwe_setbits_4(sc, 0x864, 0, 0x00000400);
			rtwe_write_1(sc, 0x522, 0xff);
		}
		rtwe_bb_write(sc, 0xe28, 0x80800000);
		rtwe_bb_write(sc, 0xe40, 0x01007c00);
		rtwe_bb_write(sc, 0xe44, 0x01004800);

		for (t = 0; t < 2 && !res[p].tx_ok; t++)
			res[p].tx_ok = rtwe_iqk_tx(sc, p, &res[p]);
		for (t = 0; t < 2 && !res[p].rx_ok; t++)
			res[p].rx_ok = rtwe_iqk_rx(sc, p, &res[p]);
	}
	rtwe_bb_write(sc, 0xe28, 0);

	/* Restore. */
	for (i = 0; i < __arraycount(rtwe_iqk_adda); i++)
		rtwe_bb_write(sc, rtwe_iqk_adda[i], adda[i]);
	rtwe_write_1(sc, 0x522, mac522);
	rtwe_write_1(sc, 0x550, mac550);
	rtwe_write_1(sc, 0x551, mac551);
	rtwe_write_4(sc, 0x040, mac040);
	for (i = 0; i < __arraycount(rtwe_iqk_bb); i++)
		rtwe_bb_write(sc, rtwe_iqk_bb[i], bb[i]);
	rtwe_write_1(sc, 0xc50, 0x50);
	rtwe_write_1(sc, 0xc50, c50);
	rtwe_write_1(sc, 0xc58, 0x50);
	rtwe_write_1(sc, 0xc58, c58);
	rtwe_bb_write(sc, 0xe30, 0x01008c00);
	rtwe_bb_write(sc, 0xe34, 0x01008c00);
	/* Path A was put in standby for path B's run: back to Rx. */
	for (p = 0; p < 2; p++)
		rtwe_rf_write(sc, p, 0x00, rf00[p]);

	for (p = 0; p < 2; p++)
		rtwe_iqk_fill(sc, p, &res[p]);
	if ((sc->sc_ec.ec_if.if_flags & IFF_DEBUG) == 0 && res[0].tx_ok &&
	    res[0].rx_ok && res[1].tx_ok && res[1].rx_ok)
		return;
	printf("%s: iqk A tx %s %03x/%03x rx %s %03x/%03x, "
	    "B tx %s %03x/%03x rx %s %03x/%03x\n", device_xname(sc->sc_dev),
	    res[0].tx_ok ? "ok" : "FAIL", res[0].tx_x, res[0].tx_y,
	    res[0].rx_ok ? "ok" : "FAIL", res[0].rx_x, res[0].rx_y,
	    res[1].tx_ok ? "ok" : "FAIL", res[1].tx_x, res[1].tx_y,
	    res[1].rx_ok ? "ok" : "FAIL", res[1].rx_x, res[1].rx_y);
}

/*
 * Two-path transmission (boards with tx2path set in their calibration):
 * vendor register values, the first part before the calibrations, the
 * second at the very end of the initialisation.
 */
static void
rtwe_tx2path_bb(struct rtwe_softc *sc)
{
	rtwe_bb_write(sc, 0x90c, 0x83321333);
	rtwe_bb_write(sc, 0x80c, rtwe_bb_read(sc, 0x80c) & 0x7fffffff);
	rtwe_setbits_1(sc, 0x6d8, 0, 0x3f);
	rtwe_write_1(sc, 0xa07, 0xc1);
	rtwe_setbits_1(sc, 0xa11, 0x20, 0);
	rtwe_bb_write(sc, 0xc8c, 0xa0240000);
	rtwe_setbits_1(sc, 0x800, 0x02, 0);
	rtwe_setbits_4(sc, 0x90c, 0x40000000, 0);	/* no beamforming */
}

static void
rtwe_tx2path_rf(struct rtwe_softc *sc)
{
	int c;

	for (c = 0; c < 2; c++)
		rtwe_rf_write(sc, c, 0xef,
		    rtwe_rf_read(sc, c, 0xef) | 0x80000);
	for (c = 0; c < 2; c++) {
		rtwe_rf_write(sc, c, 0x30, 0x18000);
		rtwe_rf_write(sc, c, 0x31, 0x0000f);
		rtwe_rf_write(sc, c, 0x32, 0x77fc2);
	}
	for (c = 0; c < 2; c++)
		rtwe_rf_write(sc, c, 0xef,
		    rtwe_rf_read(sc, c, 0xef) & ~0x80000);
	rtwe_write_1(sc, 0xa2f, 0x10);
}

static int
rtwe_init(struct ifnet *ifp)
{
	struct rtwe_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	int i, error;

	rtwe_stop(ifp, 0);

	IEEE80211_ADDR_COPY(ic->ic_myaddr, CLLADDR(ifp->if_sadl));

	if ((error = rtwe_power_on(sc)) != 0)
		goto fail;
	/* Reset the PCIe DMA engine (ring indices, state). */
	rtwe_setbits_1(sc, R92C_SYS_FUNC_EN + 1, 0x01, 0);
	rtwe_setbits_1(sc, R92C_SYS_FUNC_EN + 1, 0, 0x01);
	rtwe_write_1(sc, R92C_CR, 0xff);
	if ((error = rtwe_llt_init(sc)) != 0)
		goto fail;

	/* Rings: every BD of the Rx ring holds an empty buffer. */
	for (i = 0; i < RTWE_RX_COUNT; i++)
		rtwe_rx_arm(sc, i);
	sc->rx_ring.cur = 0;
	rtwe_reset_tx(sc, RTWE_QID_MGNT);
	rtwe_reset_tx(sc, RTWE_QID_BE);
	rtwe_dma_init(sc);

	/* Interrupts off for now. */
	rtwe_write_4(sc, R92E_HIMR, 0);
	rtwe_write_4(sc, R92E_HIMRE, 0);

	/* The rings are valid: the chip may master the bus from now on. */
	rtwe_busmaster(sc, true);

	rtwe_write_4(sc, R92C_TCR, 0x00008200);	/* CFEND form, bit 15 */
	rtwe_rxfilter_init(sc);

	rtwe_write_1(sc, 0x577, 0x03);
	rtwe_write_1(sc, R92E_AFE_CTRL4, 0x2a);
	rtwe_write_1(sc, R92E_AFE_CTRL4 + 1, 0x00);
	/*
	 * AFE clock setting: 0x83 is the reference design's 40 MHz value;
	 * boards with their own calibration carry their own (the H108N
	 * receives nothing with 0x83).  The RF tables and the LC
	 * calibration that follow must come after this write.
	 */
	rtwe_write_1(sc, R92E_AFE_CTRL2, sc->sc_boardcal != NULL ?
	    sc->sc_boardcal->afe_ctrl2 : 0x83);
	rtwe_write_2(sc, R92E_PCIE_CTRL, 0x8000);

	/*
	 * Vendor order: MAC table, BB/AGC tables and crystal, RF tables,
	 * and only then the firmware.
	 */
	rtwe_mac_init(sc);
	rtwe_rxfilter_init(sc);		/* the MAC table touched RCR */
	rtwe_bb_init(sc);
	rtwe_rf_init(sc);

	/* Bring-up test: "ifconfig rtwe0 link0" runs without the firmware. */
	if (ifp->if_flags & IFF_LINK0) {
		aprint_normal_dev(sc->sc_dev, "link0: firmware not loaded\n");
	} else {
		error = rtwe_load_firmware(sc);
		if (error != 0)
			goto fail;
	}
	SET(sc->sc_flags, RTWE_FLAG_FW_LOADED);
	DELAY(2000);
	rtwe_hw_config(sc);
	rtwe_set_nettype(sc, rtwe_get_nettype(sc));

	/* Fix for an LDPC Rx hang (vendor setting). */
	rtwe_write_1(sc, R92E_SYS_SWR_CTRL2, 0x75);
	rtwe_setbits_4(sc, R92E_SYS_SWR_CTRL1, 0x000ff000, 0x7e << 12);
	rtwe_write_1(sc, R92E_NAV_UPPER, (30000 + 127) / 128);
	rtwe_write_4(sc, 0x4fc, 0);

	if (sc->sc_boardcal != NULL && sc->sc_boardcal->tx2path)
		rtwe_tx2path_bb(sc);
	/* "ifconfig rtwe0 link1" skips the IQ calibration (bring-up test). */
	if ((ifp->if_flags & IFF_LINK1) == 0)
		rtwe_iqk(sc);
	rtwe_lc_calib(sc);
	sc->sc_diag_chan = 0;
	/* Bring-up diagnostics only with "ifconfig rtwe0 debug". */
	sc->sc_diag_left = (ifp->if_flags & IFF_DEBUG) ? 28 : 0;
	rtwe_set_chan(sc, ic->ic_curchan);
	if (sc->sc_boardcal != NULL && sc->sc_boardcal->tx2path)
		rtwe_tx2path_rf(sc);
	if (ifp->if_flags & IFF_DEBUG) {
		rtwe_diag_dump(sc);
		rtwe_diag_full(sc);
	}

	/* Let Tx through, clear and enable interrupts. */
	rtwe_write_1(sc, R92C_TXPAUSE, 0);
	rtwe_setbits_1(sc, R92E_RXDMA_CONTROL, 0x04, 0);	/* Rx unpause */
	rtwe_write_1(sc, R92E_PCIE_CTRL + 1, 0);		/* DMA go */
	rtwe_write_4(sc, R92E_HISR, 0xffffffff);
	rtwe_write_4(sc, R92E_HISRE, 0xffffffff);
	sc->sc_imr = RTWE_INT_ENABLE;
	rtwe_write_4(sc, R92E_HIMR, sc->sc_imr);
	rtwe_write_4(sc, R92E_HIMRE, RTWE_INTE_ENABLE);

	sc->sc_rxdump = (ifp->if_flags & IFF_DEBUG) ? 4 : 0;
	ifp->if_flags &= ~IFF_OACTIVE;
	ifp->if_flags |= IFF_RUNNING;
	callout_schedule(&sc->sc_poll_to, mstohz(100));

	if (ic->ic_opmode == IEEE80211_M_MONITOR)
		ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
	else
		ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
	return 0;

fail:
	aprint_error_dev(sc->sc_dev, "init failed (%d)\n", error);
	rtwe_stop(ifp, 1);
	return error;
}

static void
rtwe_init_task(void *arg)
{
	struct rtwe_softc *sc = arg;
	struct ifnet *ifp = GET_IFP(sc);
	int s;

	s = splnet();
	rtwe_stop(ifp, 0);
	if ((ifp->if_flags & IFF_UP) != 0)
		rtwe_init(ifp);
	splx(s);
}

static void
rtwe_stop(struct ifnet *ifp, int disable)
{
	struct rtwe_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	int s, ntries;

	sc->sc_tx_timer = 0;
	ifp->if_timer = 0;
	ifp->if_flags &= ~(IFF_RUNNING | IFF_OACTIVE);
	callout_stop(&sc->sc_scan_to);
	callout_stop(&sc->sc_poll_to);

	s = splnet();
	ieee80211_new_state(ic, IEEE80211_S_INIT, -1);

	rtwe_write_4(sc, R92E_HIMR, 0);
	rtwe_write_4(sc, R92E_HIMRE, 0);

	/* Stop Tx, then all DMA, before the chip loses its rings. */
	rtwe_write_1(sc, R92C_TXPAUSE, 0xff);
	for (ntries = 0; ntries < 100; ntries++) {
		if (rtwe_read_4(sc, 0x5f8 /* SCH_TXCMD */) == 0)
			break;
		DELAY(10);
	}
	rtwe_write_1(sc, R92E_PCIE_CTRL + 1, 0xff);	/* DMA stop */
	rtwe_setbits_1(sc, R92E_RXDMA_CONTROL, 0, 0x04);	/* Rx pause */
	DELAY(100);
	rtwe_write_1(sc, R92C_CR, 0);
	rtwe_busmaster(sc, false);

	if (ISSET(sc->sc_flags, RTWE_FLAG_FW_LOADED)) {
		rtwe_write_1(sc, R92C_MCUFWDL, 0);
		rtwe_fw_reset(sc);
		CLR(sc->sc_flags, RTWE_FLAG_FW_LOADED);
	}
	rtwe_write_1(sc, R92C_RF_CTRL, 0);

	rtwe_reset_tx(sc, RTWE_QID_MGNT);
	rtwe_reset_tx(sc, RTWE_QID_BE);
	splx(s);
}

/*
 * Autoconfiguration.
 */
static int
rtwe_match(device_t parent, cfdata_t match, void *aux)
{
	struct pci_attach_args *pa = aux;

	return PCI_VENDOR(pa->pa_id) == PCI_VENDOR_REALTEK &&
	    PCI_PRODUCT(pa->pa_id) == PCI_PRODUCT_REALTEK_RTL8192EE;
}

/*
 * Register access for bring-up through sysctl, so that register sets
 * can be written from a shell script while the interface is up:
 *	sysctl -w hw.rtwe0.addr=0x800 hw.rtwe0.val=0x83040000
 *	sysctl -w hw.rtwe0.rfsel=0x11a hw.rtwe0.rfval=0x48000   (path B, 0x1a)
 * Reading .val or .rfval reads the selected register.
 */
static int
rtwe_sysctl_val(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct rtwe_softc *sc = node.sysctl_data;
	int v, error;

	if (!ISSET(sc->sc_flags, RTWE_FLAG_FW_LOADED))
		return ENXIO;
	if (sc->sc_dbg_addr < 0 || sc->sc_dbg_addr > 0xffc ||
	    (sc->sc_dbg_addr & 3) != 0)
		return EINVAL;
	v = (int)rtwe_read_4(sc, sc->sc_dbg_addr);
	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error != 0 || newp == NULL)
		return error;
	rtwe_write_4(sc, sc->sc_dbg_addr, (uint32_t)v);
	return 0;
}

static int
rtwe_sysctl_rfval(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct rtwe_softc *sc = node.sysctl_data;
	int v, error, path, reg;

	if (!ISSET(sc->sc_flags, RTWE_FLAG_FW_LOADED))
		return ENXIO;
	path = (sc->sc_dbg_rfsel >> 8) & 0xff;
	reg = sc->sc_dbg_rfsel & 0xff;
	if (path >= sc->nrxchains)
		return EINVAL;
	v = (int)rtwe_rf_read(sc, path, reg);
	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error != 0 || newp == NULL)
		return error;
	rtwe_rf_write(sc, path, reg, (uint32_t)v & 0xfffff);
	return 0;
}

static void
rtwe_sysctl_attach(struct rtwe_softc *sc)
{
	const struct sysctlnode *rnode;

	if (sysctl_createv(&sc->sc_sysctllog, 0, NULL, &rnode, 0,
	    CTLTYPE_NODE, device_xname(sc->sc_dev),
	    SYSCTL_DESCR("rtwe register access"), NULL, 0, NULL, 0,
	    CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(&sc->sc_sysctllog, 0, &rnode, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "addr", SYSCTL_DESCR("register address"), NULL, 0,
	    &sc->sc_dbg_addr, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &rnode, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "val", SYSCTL_DESCR("register value"),
	    rtwe_sysctl_val, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &rnode, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "rfsel", SYSCTL_DESCR("RF path << 8 | register"),
	    NULL, 0, &sc->sc_dbg_rfsel, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &rnode, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "rfval", SYSCTL_DESCR("RF register value"),
	    rtwe_sysctl_rfval, 0, (void *)sc, 0, CTL_CREATE, CTL_EOL);
}

static void
rtwe_attach(device_t parent, device_t self, void *aux)
{
	struct rtwe_softc *sc = device_private(self);
	struct pci_attach_args *pa = aux;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ifnet *ifp = GET_IFP(sc);
	pci_intr_handle_t ih;
	pcireg_t memtype;
	const char *intrstr;
	char intrbuf[PCI_INTRSTR_LEN];
	uint32_t v4;
	uint16_t v2;
	uint8_t v1;
	int i, error;

	sc->sc_dev = self;
	sc->sc_dmat = pa->pa_dmat;
	sc->sc_pc = pa->pa_pc;
	sc->sc_tag = pa->pa_tag;

	pci_aprint_devinfo(pa, NULL);

	callout_init(&sc->sc_scan_to, 0);
	callout_setfunc(&sc->sc_scan_to, rtwe_next_scan, sc);
	callout_init(&sc->sc_poll_to, 0);
	callout_setfunc(&sc->sc_poll_to, rtwe_poll, sc);
	sc->sc_soft_ih = softint_establish(SOFTINT_NET, rtwe_softintr, sc);
	sc->sc_init_task = softint_establish(SOFTINT_NET, rtwe_init_task, sc);

	/* The memory BAR is the third one (64 bits). */
	memtype = pci_mapreg_type(pa->pa_pc, pa->pa_tag, PCI_BAR(2));
	error = pci_mapreg_map(pa, PCI_BAR(2), memtype, 0, &sc->sc_st,
	    &sc->sc_sh, NULL, &sc->sc_mapsize);
	if (error != 0) {
		aprint_error_dev(self, "can't map memory space\n");
		return;
	}

	/*
	 * Sanity check of the register window: the same register read
	 * 32, 16 and 8 bits wide must agree (little-endian layout).
	 */
	v4 = rtwe_read_4(sc, R92C_SYS_CFG);
	v2 = rtwe_read_2(sc, R92C_SYS_CFG + 2);
	v1 = rtwe_read_1(sc, R92C_SYS_CFG + 3);
	aprint_normal_dev(self, "SYS_CFG 0x%08x (0x%04x, 0x%02x)%s\n",
	    v4, v2, v1, (v4 >> 16 == v2 && v4 >> 24 == v1) ? "" :
	    " -- byte lanes disagree!");
	if (v4 == 0 || v4 == 0xffffffff) {
		/*
		 * The chip does not answer.  Do not go on: every
		 * read-modify-write would clear its power and PCIe enables
		 * and take the link down.
		 */
		aprint_error_dev(self, "chip registers unreadable\n");
		return;
	}

	/* Disable ASPM. */
	{
		int off;

		if (pci_get_capability(sc->sc_pc, sc->sc_tag,
		    PCI_CAP_PCIEXPRESS, &off, NULL)) {
			pcireg_t lcsr = pci_conf_read(sc->sc_pc, sc->sc_tag,
			    off + PCIE_LCSR);
			lcsr &= ~(PCIE_LCSR_ASPM_L0S | PCIE_LCSR_ASPM_L1);
			pci_conf_write(sc->sc_pc, sc->sc_tag, off + PCIE_LCSR,
			    lcsr);
		}
	}

	if (pci_intr_map(pa, &ih) != 0) {
		aprint_error_dev(self, "can't map interrupt\n");
		return;
	}
	intrstr = pci_intr_string(sc->sc_pc, ih, intrbuf, sizeof(intrbuf));
	sc->sc_ih = pci_intr_establish(sc->sc_pc, ih, IPL_NET, rtwe_intr, sc);
	if (sc->sc_ih == NULL) {
		aprint_error_dev(self, "can't establish interrupt at %s\n",
		    intrstr);
		return;
	}
	aprint_normal_dev(self, "interrupting at %s\n", intrstr);

	error = rtwe_dma_alloc(sc);
	if (error != 0) {
		aprint_error_dev(self, "can't allocate DMA rings (%d)\n",
		    error);
		return;
	}

	sc->ntxchains = 2;
	sc->nrxchains = 2;
	rtwe_read_rom(sc);

	aprint_normal_dev(self, "RTL8192EE %dT%dR, address %s, "
	    "firmware %zu bytes\n", sc->ntxchains, sc->nrxchains,
	    ether_sprintf(ic->ic_myaddr), (size_t)(rtwe_fw_end - rtwe_fw_start));

	ic->ic_ifp = ifp;
	ic->ic_phytype = IEEE80211_T_OFDM;
	ic->ic_opmode = IEEE80211_M_STA;
	ic->ic_state = IEEE80211_S_INIT;
	ic->ic_caps =
	    IEEE80211_C_MONITOR |
	    IEEE80211_C_HOSTAP |
	    IEEE80211_C_SHPREAMBLE |
	    IEEE80211_C_SHSLOT |
	    IEEE80211_C_WPA |
	    IEEE80211_C_AES_CCM;	/* pairwise CCMP keys in the CAM */

	ic->ic_sup_rates[IEEE80211_MODE_11B] = ieee80211_std_rateset_11b;
	ic->ic_sup_rates[IEEE80211_MODE_11G] = ieee80211_std_rateset_11g;
	for (i = 1; i <= 14; i++) {
		ic->ic_channels[i].ic_freq =
		    ieee80211_ieee2mhz(i, IEEE80211_CHAN_2GHZ);
		ic->ic_channels[i].ic_flags =
		    IEEE80211_CHAN_CCK | IEEE80211_CHAN_OFDM |
		    IEEE80211_CHAN_DYN | IEEE80211_CHAN_2GHZ;
	}

	ifp->if_softc = sc;
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_init = rtwe_init;
	ifp->if_ioctl = rtwe_ioctl;
	ifp->if_start = rtwe_start;
	ifp->if_watchdog = rtwe_watchdog;
	IFQ_SET_READY(&ifp->if_snd);
	memcpy(ifp->if_xname, device_xname(self), IFNAMSIZ);

	if_initialize(ifp);
	ieee80211_ifattach(ic);
	ifp->if_percpuq = if_percpuq_create(ifp);
	if_register(ifp);

	ic->ic_newassoc = rtwe_newassoc;
	ic->ic_crypto.cs_key_alloc = rtwe_key_alloc;
	ic->ic_crypto.cs_key_delete = rtwe_key_delete;
	ic->ic_crypto.cs_key_set = rtwe_key_set;
	ic->ic_reset = rtwe_reset;
	sc->sc_newstate = ic->ic_newstate;
	ic->ic_newstate = rtwe_newstate;
	ieee80211_media_init(ic, rtwe_media_change, ieee80211_media_status);

	bpf_attach2(ifp, DLT_IEEE802_11_RADIO,
	    sizeof(struct ieee80211_frame) + IEEE80211_RADIOTAP_HDRLEN,
	    &sc->sc_drvbpf);
	sc->sc_rxtap_len = sizeof(sc->sc_rxtapu);
	sc->sc_rxtap.wr_ihdr.it_len = htole16(sc->sc_rxtap_len);
	sc->sc_rxtap.wr_ihdr.it_present = htole32(RTWE_RX_RADIOTAP_PRESENT);
	sc->sc_txtap_len = sizeof(sc->sc_txtapu);
	sc->sc_txtap.wt_ihdr.it_len = htole16(sc->sc_txtap_len);
	sc->sc_txtap.wt_ihdr.it_present = htole32(RTWE_TX_RADIOTAP_PRESENT);

	evcnt_attach_dynamic(&sc->sc_ev_intr, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "intr");
	evcnt_attach_dynamic(&sc->sc_ev_poll, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "poll");
	evcnt_attach_dynamic(&sc->sc_ev_rx, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "rx");
	evcnt_attach_dynamic(&sc->sc_ev_rxerr, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "rx errors");
	evcnt_attach_dynamic(&sc->sc_ev_bcn, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "beacons");
	evcnt_attach_dynamic(&sc->sc_ev_tx, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "tx");

	ieee80211_announce(ic);
	rtwe_sysctl_attach(sc);
	SET(sc->sc_flags, RTWE_FLAG_ATTACHED);
}
