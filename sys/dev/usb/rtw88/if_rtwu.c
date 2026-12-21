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
 * Some functions below are ports of the Linux rtw88 driver's main.c,
 * usb.c, tx.c and rx.c (Copyright(c) 2018-2019 Realtek Corporation,
 * dual-licensed GPL-2.0 OR BSD-3-Clause); they are marked "from <file>".
 */

/*
 * rtwu(4): Realtek RTL8822BU USB 802.11ac adapters (TP-Link Archer T3U
 * Plus and friends), driven through the chip code of Linux rtw88
 * (dev/usb/rtw88: power sequences, efuse, firmware download, MAC/BB/RF
 * tables, channel switching, H2C commands, security CAM).
 *
 * This file is the NetBSD side: USB transport (vendor request 0x05
 * register access, bulk pipes), the bits of rtw88's main.c/usb.c/tx.c/
 * rx.c that the chip code needs, and an old-net80211 interface modelled
 * on rtwe(4) and urtwn(4).
 *
 * Station and hostap mode, 802.11a/b/g, 20 MHz, no 802.11n/ac.  Rates
 * of unicast data are chosen by the firmware (RA, H2C RA_INFO per
 * associated station); management and group frames go out at the
 * lowest rate.  CCMP pairwise keys in hardware unless hw.rtwuN.hwcrypt
 * is 0 (software AES takes all of this CPU at ~6 Mbit/s; hardware: ~14);
 * group keys always in software.
 * In hostap mode the beacon lives in the chip's reserved page and is
 * sent by the MAC at every TBTT; it is reloaded when the TIM changes.
 *
 * All chip I/O sleeps (USB control requests), so it is done only from
 * thread context: attach, if_init/if_stop (ioctl) and the USB task,
 * which runs net80211 state changes, firmware C2H reports, key updates
 * and the 2 s watchdog (rtw88's dynamic mechanisms: DIG, RA, power
 * tracking).  The Rx and Tx completion callbacks never touch registers.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/sockio.h>
#include <sys/mbuf.h>
#include <sys/kernel.h>
#include <sys/kmem.h>
#include <sys/socket.h>
#include <sys/systm.h>
#include <sys/callout.h>
#include <sys/conf.h>
#include <sys/cprng.h>
#include <sys/device.h>
#include <sys/endian.h>
#include <sys/evcnt.h>
#include <sys/sysctl.h>
#include <sys/mutex.h>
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

#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include <dev/usb/usbdi_util.h>

/* rtw88 last: it defines Linux-style macros (min, max, BIT, ...). */
#include <dev/usb/rtw88/main.h>
#include <dev/usb/rtw88/reg.h>
#include <dev/usb/rtw88/mac.h>
#include <dev/usb/rtw88/fw.h>
#include <dev/usb/rtw88/phy.h>
#include <dev/usb/rtw88/efuse.h>
#include <dev/usb/rtw88/sec.h>
#include <dev/usb/rtw88/coex.h>
#include <dev/usb/rtw88/tx.h>
#include <dev/usb/rtw88/rx.h>
#include <dev/usb/rtw88/debug.h>

/* rtw8822b.c, rtw8822b_fw.c */
extern const struct rtw_chip_info rtw8822b_hw_spec;
extern const uint8_t rtw8822b_fw[];
extern const size_t rtw8822b_fw_size;

/* from usb.h */
#define RTW_USB_CMD_READ	0xc0
#define RTW_USB_CMD_WRITE	0x40
#define RTW_USB_CMD_REQ		0x05
#define RTW_USB_EP_MAX		4
#define TX_DESC_QSEL_MAX	20

#define REG_BCN_INTERVAL	0x0554	/* REG_MBSSID_BCN_SPACE */

#define RTWU_RX_COUNT		4	/* Rx transfers in flight */
#define RTWU_RXBUFSZ		16384	/* one Rx transfer (aggregate) */
#define RTWU_TX_COUNT		6	/* Tx transfers per bulk-out pipe */
#define RTWU_TXDESC_SZ		48
#define RTWU_TXBUFSZ		(RTWU_TXDESC_SZ + 2400)
#define RTWU_SYNCBUFSZ		(RTWU_TXDESC_SZ + 0x1000 + 64)
#define RTWU_BCN_MAXLEN		1024
#define RTWU_C2H_COUNT		8
#define RTWU_C2H_MAXLEN		128
#define RTWU_CMD_COUNT		32
#define RTWU_REG_TIMEOUT	500	/* ms, one register access */
#define RTWU_BULK_TIMEOUT	2000	/* ms, synchronous bulk out */
#define RTWU_TX_TIMEOUT		5000
#define RTWU_IOERR_MAX		8	/* consecutive errors: chip is gone */
#define RTWU_RXERR_MAX		32	/* consecutive Rx transfer errors */
#define RTWU_RXSTALL_WD		3	/* watchdogs (2 s) without Rx: reinit */

/* from main.c */
#define RA_MASK_CCK_RATES	0x0000f
#define RA_MASK_OFDM_RATES	0x00ff0
#define RA_MASK_CCK_IN_BG	0x00005

struct rtwu_rx_radiotap_header {
	struct ieee80211_radiotap_header wr_ihdr;
	uint8_t		wr_flags;
	uint8_t		wr_rate;
	uint16_t	wr_chan_freq;
	uint16_t	wr_chan_flags;
	uint8_t		wr_dbm_antsignal;
} __packed __aligned(8);

#define RTWU_RX_RADIOTAP_PRESENT			\
	(1 << IEEE80211_RADIOTAP_FLAGS |		\
	 1 << IEEE80211_RADIOTAP_RATE |			\
	 1 << IEEE80211_RADIOTAP_CHANNEL |		\
	 1 << IEEE80211_RADIOTAP_DBM_ANTSIGNAL)

struct rtwu_tx_radiotap_header {
	struct ieee80211_radiotap_header wt_ihdr;
	uint8_t		wt_flags;
	uint16_t	wt_chan_freq;
	uint16_t	wt_chan_flags;
} __packed __aligned(8);

#define RTWU_TX_RADIOTAP_PRESENT			\
	(1 << IEEE80211_RADIOTAP_FLAGS |		\
	 1 << IEEE80211_RADIOTAP_CHANNEL)

/*
 * A net80211 node with the rtw88 station (struct ieee80211_sta followed
 * by its struct rtw_sta_info in drv_priv, as mac80211 lays it out).
 */
struct rtwu_lsta {
	struct ieee80211_sta	sta;
	struct rtw_sta_info	si;
};
__CTASSERT(offsetof(struct rtwu_lsta, si) ==
    offsetof(struct ieee80211_sta, drv_priv));

struct rtwu_node {
	struct ieee80211_node	rn_ni;		/* must be first */
	bool			rn_registered;	/* has a firmware MAC id */
	bool			rn_zombie;	/* freed by net80211, pending */
	TAILQ_ENTRY(rtwu_node)	rn_zlink;
	struct rtwu_lsta	rn_l;
};

struct rtwu_lvif {
	struct ieee80211_vif	vif;
	struct rtw_vif		rv;
};
__CTASSERT(offsetof(struct rtwu_lvif, rv) ==
    offsetof(struct ieee80211_vif, drv_priv));

struct rtwu_softc;

struct rtwu_rx_data {
	struct rtwu_softc	*sc;
	struct usbd_xfer	*xfer;
	uint8_t			*buf;
};

struct rtwu_tx_data {
	struct rtwu_softc	*sc;
	struct usbd_xfer	*xfer;
	uint8_t			*buf;
	int			ep;
	struct ieee80211_node	*ni;
	TAILQ_ENTRY(rtwu_tx_data) next;
};

enum rtwu_cmd_type {
	RTWU_CMD_NEWSTATE,
	RTWU_CMD_STA_ADD,
	RTWU_CMD_KEY_SET,
	RTWU_CMD_KEY_DEL,
	RTWU_CMD_BCN_UPDATE,
};

struct rtwu_cmd {
	enum rtwu_cmd_type	type;
	int			state;
	int			arg;
	struct ieee80211_node	*ni;		/* referenced */
	int			slot;
	uint8_t			mac[ETH_ALEN];
	uint8_t			key[16];
};

struct rtwu_c2h {
	unsigned int		len;
	uint8_t			buf[RTWU_C2H_MAXLEN] __aligned(4);
};

struct rtwu_softc {
	device_t		sc_dev;
	struct usbd_device	*sc_udev;
	struct usbd_interface	*sc_iface;
	struct ethercom		sc_ec;
	struct ieee80211com	sc_ic;
	int			(*sc_newstate)(struct ieee80211com *,
				    enum ieee80211_state, int);
	struct ieee80211_node	*(*sc_node_alloc)(struct ieee80211_node_table *);
	void			(*sc_node_free)(struct ieee80211_node *);
	void			(*sc_set_tim)(struct ieee80211_node *, int);

	/* rtw88 */
	struct rtw_dev		*sc_rtwdev;
	size_t			sc_rtwdev_size;
	struct ieee80211_hw	sc_hw;
	struct rtwu_lvif	sc_lvif;
	struct firmware		sc_fw;
	struct rtwu_node	*sc_sta[RTW_MAX_MAC_ID_NUM];
	struct ieee80211_key_conf sc_keyconf[RTW_MAX_SEC_CAM_NUM];
	uint32_t		sc_camused;
	const struct rtw_tx_pkt_info *sc_rsvd_pkt;	/* beacon download */

	/* USB */
	uint8_t			sc_ep_in;
	uint8_t			sc_ep_out[RTW_USB_EP_MAX];
	int			sc_nout;
	int			sc_qsel_to_ep[TX_DESC_QSEL_MAX];
	struct usbd_pipe	*sc_rx_pipe;
	struct usbd_pipe	*sc_tx_pipe[RTW_USB_EP_MAX];
	struct rtwu_rx_data	sc_rx_data[RTWU_RX_COUNT];
	struct rtwu_tx_data	sc_tx_data[RTW_USB_EP_MAX][RTWU_TX_COUNT];
	TAILQ_HEAD(, rtwu_tx_data) sc_tx_free[RTW_USB_EP_MAX];
	int			sc_tx_inuse;
	kmutex_t		sc_tx_mtx;
	struct usbd_xfer	*sc_sync_xfer[RTW_USB_EP_MAX];
	uint8_t			*sc_sync_buf[RTW_USB_EP_MAX];
	kmutex_t		sc_sync_mtx;
	int			sc_ioerr;		/* consecutive */
	int			sc_rxerr;		/* consecutive */
	volatile u_int		sc_rxdone;		/* Rx transfers completed */
	u_int			sc_rxseen;		/* sc_rxdone at the last watchdog */
	int			sc_rxidle;		/* watchdogs without one */
	volatile bool		sc_dead;		/* chip stopped answering */
	volatile bool		sc_dying;		/* detaching */

	/* deferred work */
	struct usb_task		sc_task;
	struct usb_task		sc_reset_task;	/* Rx stall: init again */
	kmutex_t		sc_cmd_mtx;
	kmutex_t		sc_media_mtx;	/* adaptive: media changes reinit the chip */
	struct rtwu_cmd		sc_cmd[RTWU_CMD_COUNT];
	int			sc_cmd_cur, sc_cmd_next, sc_cmd_queued;
	struct rtwu_c2h		sc_c2h[RTWU_C2H_COUNT];
	int			sc_c2h_cur, sc_c2h_next, sc_c2h_queued;
	TAILQ_HEAD(, rtwu_node)	sc_zombies;
	u_int			sc_pending;
#define RTWU_PEND_WATCHDOG	0x01
	struct callout		sc_scan_to;
	struct callout		sc_wd_to;

	/* hostap beacon */
	struct mbuf		*sc_bcn;
	struct ieee80211_beacon_offsets sc_bo;
	uint8_t			*sc_bcnbuf;

	u_int			sc_flags;
#define RTWU_FLAG_ATTACHED	0x01
#define RTWU_FLAG_POWERED	0x02	/* rtw_power_on() done */
#define RTWU_FLAG_RUNNING	0x04	/* if_init done, task may work */
	int			sc_tx_timer;
	int			sc_debug;	/* hw.rtwuN.debug */
	int			sc_hwcrypt;	/* hw.rtwuN.hwcrypt */
	struct sysctllog	*sc_sysctllog;

	struct evcnt		sc_ev_rx;
	struct evcnt		sc_ev_rxerr;
	struct evcnt		sc_ev_rxstall;
	struct evcnt		sc_ev_tx;
	struct evcnt		sc_ev_c2h;
	struct evcnt		sc_ev_bcn;

	struct bpf_if		*sc_drvbpf;
	union {
		struct rtwu_rx_radiotap_header th;
		uint8_t pad[64];
	} sc_rxtapu;
#define sc_rxtap	sc_rxtapu.th
	int			sc_rxtap_len;
	union {
		struct rtwu_tx_radiotap_header th;
		uint8_t pad[64];
	} sc_txtapu;
#define sc_txtap	sc_txtapu.th
	int			sc_txtap_len;
};

#define GET_IFP(sc)	(&(sc)->sc_ec.ec_if)

#define RTWU_DEBUG(sc)	((sc)->sc_debug || \
			 (GET_IFP(sc)->if_flags & IFF_DEBUG))
#define DPRINTF(sc, ...)						\
do {									\
	if (RTWU_DEBUG(sc))						\
		device_printf((sc)->sc_dev, __VA_ARGS__);		\
} while (0)

static inline struct rtwu_softc *
rtwu_sc(struct rtw_dev *rtwdev)
{
	return *(struct rtwu_softc **)(void *)rtwdev->priv;
}

static const struct rtw_vif_port rtwu_vif_port0 = {	/* from mac80211.c */
	.mac_addr	= {.addr = 0x0610},
	.bssid		= {.addr = 0x0618},
	.net_type	= {.addr = 0x0100, .mask = 0x30000},
	.aid		= {.addr = 0x06a8, .mask = 0x7ff},
	.bcn_ctrl	= {.addr = 0x0550, .mask = 0xff},
};

/* USB IDs from Linux rtw8822bu.c */
static const struct {
	uint16_t	vendor, product;
} rtwu_devs[] = {
	{ 0x0bda, 0xb812 }, { 0x0bda, 0xb82c }, { 0x0bda, 0x2102 },
	{ 0x7392, 0xb822 }, { 0x7392, 0xc822 }, { 0x7392, 0xd822 },
	{ 0x7392, 0xe822 }, { 0x7392, 0xf822 }, { 0x0bda, 0xb81a },
	{ 0x0b05, 0x1841 }, { 0x0b05, 0x184c }, { 0x0b05, 0x19aa },
	{ 0x0b05, 0x1870 }, { 0x0b05, 0x1874 }, { 0x2001, 0x331e },
	{ 0x2001, 0x331c }, { 0x2001, 0x331f }, { 0x13b1, 0x0043 },
	{ 0x13b1, 0x0045 }, { 0x2357, 0x012d }, { 0x2357, 0x0138 },
	{ 0x2357, 0x0115 }, { 0x2357, 0x012e }, { 0x2357, 0x0116 },
	{ 0x2357, 0x0117 }, { 0x0846, 0x9055 }, { 0x0e66, 0x0025 },
	{ 0x04ca, 0x8602 }, { 0x20f4, 0x808a }, { 0x20f4, 0x805a },
	{ 0x056e, 0x4011 }, { 0x2c4e, 0x0107 }, { 0x2c4e, 0x010a },
	{ 0x2001, 0x3322 }, { 0x0411, 0x03d1 }, { 0x0411, 0x03d0 },
};

/*
 * Initial hw.rtwuN.debug of new devices.  Set to 1 (in the kernel image
 * or from ddb) to see every attach step.
 */
int rtwu_debug_default = 0;

static int	rtwu_match(device_t, cfdata_t, void *);
static void	rtwu_attach(device_t, device_t, void *);
static int	rtwu_detach(device_t, int);
static int	rtwu_activate(device_t, enum devact);

CFATTACH_DECL_NEW(rtwu, sizeof(struct rtwu_softc), rtwu_match,
    rtwu_attach, rtwu_detach, rtwu_activate);

static int	rtwu_init(struct ifnet *);
static void	rtwu_stop(struct ifnet *, int);
static void	rtwu_rx_stall_check(struct rtwu_softc *);
static void	rtwu_reset_task(void *);
static void	rtwu_start(struct ifnet *);
static void	rtwu_task(void *);
static void	rtwu_add_task(struct rtwu_softc *);
static void	rtwu_rxeof(struct usbd_xfer *, void *, usbd_status);
static void	rtwu_txeof(struct usbd_xfer *, void *, usbd_status);
static void	rtwu_sta_deregister(struct rtwu_softc *, struct rtwu_node *,
		    bool);

/*
 * Register access (from usb.c).  Values travel little-endian; a chip
 * that stops answering is marked dead after a few consecutive errors so
 * that the thousands of accesses of an init do not each wait for a
 * timeout.
 */
static void
rtwu_io_error(struct rtwu_softc *sc, const char *what, u32 addr,
    usbd_status err)
{
	if (sc->sc_dead)
		return;
	if (sc->sc_ioerr < 4)
		device_printf(sc->sc_dev, "%s 0x%04x failed: %s\n", what,
		    addr, usbd_errstr(err));
	if (++sc->sc_ioerr >= RTWU_IOERR_MAX) {
		sc->sc_dead = true;
		device_printf(sc->sc_dev,
		    "device not responding, giving up register access\n");
	}
}

static void
rtwu_reg_sec(struct rtwu_softc *sc, u32 addr, uint8_t *data)
{
	usb_device_request_t req;

	/*
	 * 8822B: after an access to the always-on sections
	 * (0x00-0xff, 0x1000-0x10ff), write one byte to 0x4e0.
	 */
	if (!(addr <= 0xff || (addr >= 0x1000 && addr <= 0x10ff)))
		return;
	req.bmRequestType = RTW_USB_CMD_WRITE;
	req.bRequest = RTW_USB_CMD_REQ;
	USETW(req.wValue, 0x4e0);
	USETW(req.wIndex, 0);
	USETW(req.wLength, 1);
	(void)usbd_do_request_flags(sc->sc_udev, &req, data, 0, NULL,
	    RTWU_REG_TIMEOUT);
}

static u32
rtwu_read(struct rtw_dev *rtwdev, u32 addr, u16 len)
{
	struct rtwu_softc *sc = rtwu_sc(rtwdev);
	usb_device_request_t req;
	uint8_t buf[4] = { 0, 0, 0, 0 };
	usbd_status err;

	if (sc->sc_dead || sc->sc_dying)
		return 0xffffffff;
	req.bmRequestType = RTW_USB_CMD_READ;
	req.bRequest = RTW_USB_CMD_REQ;
	USETW(req.wValue, addr);
	USETW(req.wIndex, 0);
	USETW(req.wLength, len);
	err = usbd_do_request_flags(sc->sc_udev, &req, buf, 0, NULL,
	    RTWU_REG_TIMEOUT);
	if (err != USBD_NORMAL_COMPLETION) {
		rtwu_io_error(sc, "read", addr, err);
		return 0xffffffff;
	}
	sc->sc_ioerr = 0;
	rtwu_reg_sec(sc, addr, buf);
	return le32dec(buf);
}

static void
rtwu_write(struct rtw_dev *rtwdev, u32 addr, u32 val, u16 len)
{
	struct rtwu_softc *sc = rtwu_sc(rtwdev);
	usb_device_request_t req;
	uint8_t buf[4];
	usbd_status err;

	if (sc->sc_dead || sc->sc_dying)
		return;
	le32enc(buf, val);
	req.bmRequestType = RTW_USB_CMD_WRITE;
	req.bRequest = RTW_USB_CMD_REQ;
	USETW(req.wValue, addr);
	USETW(req.wIndex, 0);
	USETW(req.wLength, len);
	err = usbd_do_request_flags(sc->sc_udev, &req, buf, 0, NULL,
	    RTWU_REG_TIMEOUT);
	if (err != USBD_NORMAL_COMPLETION) {
		rtwu_io_error(sc, "write", addr, err);
		return;
	}
	sc->sc_ioerr = 0;
	rtwu_reg_sec(sc, addr, buf);
}

static u8
rtwu_read8(struct rtw_dev *rtwdev, u32 addr)
{
	return (u8)rtwu_read(rtwdev, addr, 1);
}

static u16
rtwu_read16(struct rtw_dev *rtwdev, u32 addr)
{
	return (u16)rtwu_read(rtwdev, addr, 2);
}

static u32
rtwu_read32(struct rtw_dev *rtwdev, u32 addr)
{
	return rtwu_read(rtwdev, addr, 4);
}

static void
rtwu_write8(struct rtw_dev *rtwdev, u32 addr, u8 val)
{
	rtwu_write(rtwdev, addr, val, 1);
}

static void
rtwu_write16(struct rtw_dev *rtwdev, u32 addr, u16 val)
{
	rtwu_write(rtwdev, addr, val, 2);
}

static void
rtwu_write32(struct rtw_dev *rtwdev, u32 addr, u32 val)
{
	rtwu_write(rtwdev, addr, val, 4);
}

/*
 * Tx descriptor (from tx.c rtw_tx_fill_tx_desc).  desc points at
 * RTWU_TXDESC_SZ zeroed bytes in front of the frame.
 */
static void
rtwu_fill_tx_desc(struct rtw_dev *rtwdev, const struct rtw_tx_pkt_info *pi,
    uint8_t *desc)
{
	struct rtw_tx_desc *tx_desc = (struct rtw_tx_desc *)desc;
	bool more_data = pi->qsel == TX_DESC_QSEL_HIGH;

	tx_desc->w0 = le32_encode_bits(pi->tx_pkt_size, RTW_TX_DESC_W0_TXPKTSIZE) |
	    le32_encode_bits(pi->offset, RTW_TX_DESC_W0_OFFSET) |
	    le32_encode_bits(pi->bmc, RTW_TX_DESC_W0_BMC) |
	    le32_encode_bits(pi->ls, RTW_TX_DESC_W0_LS) |
	    le32_encode_bits(pi->dis_qselseq, RTW_TX_DESC_W0_DISQSELSEQ);
	tx_desc->w1 = le32_encode_bits(pi->mac_id, RTW_TX_DESC_W1_MACID) |
	    le32_encode_bits(pi->qsel, RTW_TX_DESC_W1_QSEL) |
	    le32_encode_bits(pi->rate_id, RTW_TX_DESC_W1_RATE_ID) |
	    le32_encode_bits(pi->sec_type, RTW_TX_DESC_W1_SEC_TYPE) |
	    le32_encode_bits(pi->pkt_offset, RTW_TX_DESC_W1_PKT_OFFSET) |
	    le32_encode_bits(more_data, RTW_TX_DESC_W1_MORE_DATA);
	tx_desc->w2 = le32_encode_bits(pi->ampdu_en, RTW_TX_DESC_W2_AGG_EN) |
	    le32_encode_bits(pi->report, RTW_TX_DESC_W2_SPE_RPT) |
	    le32_encode_bits(pi->ampdu_density, RTW_TX_DESC_W2_AMPDU_DEN) |
	    le32_encode_bits(pi->bt_null, RTW_TX_DESC_W2_BT_NULL);
	tx_desc->w3 = le32_encode_bits(pi->hw_ssn_sel, RTW_TX_DESC_W3_HW_SSN_SEL) |
	    le32_encode_bits(pi->use_rate, RTW_TX_DESC_W3_USE_RATE) |
	    le32_encode_bits(pi->dis_rate_fallback, RTW_TX_DESC_W3_DISDATAFB) |
	    le32_encode_bits(pi->rts, RTW_TX_DESC_W3_USE_RTS) |
	    le32_encode_bits(pi->nav_use_hdr, RTW_TX_DESC_W3_NAVUSEHDR) |
	    le32_encode_bits(pi->ampdu_factor, RTW_TX_DESC_W3_MAX_AGG_NUM);
	tx_desc->w4 = le32_encode_bits(pi->rate, RTW_TX_DESC_W4_DATARATE);
	if (rtwdev->chip->old_datarate_fb_limit)
		tx_desc->w4 |= le32_encode_bits(0x1f,
		    RTW_TX_DESC_W4_DATARATE_FB_LIMIT);
	tx_desc->w5 = le32_encode_bits(pi->short_gi, RTW_TX_DESC_W5_DATA_SHORT) |
	    le32_encode_bits(pi->bw, RTW_TX_DESC_W5_DATA_BW) |
	    le32_encode_bits(pi->ldpc, RTW_TX_DESC_W5_DATA_LDPC) |
	    le32_encode_bits(pi->stbc, RTW_TX_DESC_W5_DATA_STBC);
	tx_desc->w6 = le32_encode_bits(pi->sn, RTW_TX_DESC_W6_SW_DEFINE);
	tx_desc->w8 = le32_encode_bits(pi->en_hwseq, RTW_TX_DESC_W8_EN_HWSEQ);
	tx_desc->w9 = le32_encode_bits(pi->seq, RTW_TX_DESC_W9_SW_SEQ);
	if (pi->rts) {
		tx_desc->w4 |= le32_encode_bits(DESC_RATE24M,
		    RTW_TX_DESC_W4_RTSRATE);
		tx_desc->w5 |= le32_encode_bits(1,
		    RTW_TX_DESC_W5_DATA_RTS_SHORT);
	}
	if (pi->tim_offset)
		tx_desc->w9 |= le32_encode_bits(1, RTW_TX_DESC_W9_TIM_EN) |
		    le32_encode_bits(pi->tim_offset, RTW_TX_DESC_W9_TIM_OFFSET);

	rtw_tx_fill_txdesc_checksum(rtwdev, __UNCONST(pi), desc);
}

/*
 * Synchronous bulk-out of one descriptor + payload (rsvd page, H2C
 * packet), from usb.c rtw_usb_write_data.  Thread context only.
 */
static int
rtwu_write_data(struct rtw_dev *rtwdev, const struct rtw_tx_pkt_info *pi,
    const u8 *buf)
{
	struct rtwu_softc *sc = rtwu_sc(rtwdev);
	struct usbd_xfer *xfer;
	uint8_t *p;
	usbd_status err;
	u32 size = pi->tx_pkt_size;
	int ep, ret = 0;

	if (sc->sc_dead || sc->sc_dying)
		return -EIO;
	if (pi->qsel >= TX_DESC_QSEL_MAX ||
	    (ep = sc->sc_qsel_to_ep[pi->qsel]) < 0 ||
	    (xfer = sc->sc_sync_xfer[ep]) == NULL)
		return -EINVAL;
	if (size + RTWU_TXDESC_SZ > RTWU_SYNCBUFSZ)
		return -E2BIG;

	mutex_enter(&sc->sc_sync_mtx);
	p = sc->sc_sync_buf[ep];
	memset(p, 0, RTWU_TXDESC_SZ);
	memcpy(p + RTWU_TXDESC_SZ, buf, size);
	rtwu_fill_tx_desc(rtwdev, pi, p);
	usbd_setup_xfer(xfer, sc, p, RTWU_TXDESC_SZ + size,
	    USBD_FORCE_SHORT_XFER, RTWU_BULK_TIMEOUT, NULL);
	err = usbd_sync_transfer(xfer);
	mutex_exit(&sc->sc_sync_mtx);
	if (err != USBD_NORMAL_COMPLETION) {
		rtwu_io_error(sc, "bulk out ep", sc->sc_ep_out[ep], err);
		ret = -EIO;
	}
	return ret;
}

static int
rtwu_write_data_rsvd_page(struct rtw_dev *rtwdev, u8 *buf, u32 size)
{
	struct rtwu_softc *sc = rtwu_sc(rtwdev);
	struct rtw_tx_pkt_info pi;

	/* A beacon brings its own descriptor fields (rtwu_bcn_load). */
	if (sc->sc_rsvd_pkt != NULL) {
		pi = *sc->sc_rsvd_pkt;
	} else {
		memset(&pi, 0, sizeof(pi));
		pi.qsel = TX_DESC_QSEL_BEACON;
		pi.offset = rtwdev->chip->tx_pkt_desc_sz;
		pi.ls = true;
	}
	pi.tx_pkt_size = size;
	return rtwu_write_data(rtwdev, &pi, buf);
}

static int
rtwu_write_data_h2c(struct rtw_dev *rtwdev, u8 *buf, u32 size)
{
	struct rtw_tx_pkt_info pi;

	memset(&pi, 0, sizeof(pi));
	pi.tx_pkt_size = size;
	pi.qsel = TX_DESC_QSEL_H2C;
	return rtwu_write_data(rtwdev, &pi, buf);
}

static int
rtwu_hci_setup(struct rtw_dev *rtwdev)
{
	return 0;	/* nothing to do; called more than once */
}

static int
rtwu_hci_start(struct rtw_dev *rtwdev)
{
	return 0;	/* Rx transfers are started by rtwu_init */
}

static void
rtwu_hci_stop(struct rtw_dev *rtwdev)
{
}

static void
rtwu_hci_ps(struct rtw_dev *rtwdev, bool enter)
{
}

/* from usb.c rtw_usb_init_burst_pkt_len */
static void
rtwu_interface_cfg(struct rtw_dev *rtwdev)
{
	struct rtwu_softc *sc = rtwu_sc(rtwdev);
	u8 rxdma, burst_size;

	rxdma = BIT_DMA_BURST_CNT | BIT_DMA_MODE;
	if (sc->sc_udev->ud_speed >= USB_SPEED_SUPER)
		burst_size = BIT_DMA_BURST_SIZE_1024;
	else if (sc->sc_udev->ud_speed == USB_SPEED_HIGH)
		burst_size = BIT_DMA_BURST_SIZE_512;
	else
		burst_size = BIT_DMA_BURST_SIZE_64;
	u8p_replace_bits(&rxdma, burst_size, BIT_DMA_BURST_SIZE);
	rtw_write8(rtwdev, REG_RXDMA_MODE, rxdma);
	rtw_write16_set(rtwdev, REG_TXDMA_OFFSET_CHK, BIT_DROP_DATA_EN);
}

/* from usb.c rtw_usb_dynamic_rx_agg_v1 */
static void
rtwu_dynamic_rx_agg(struct rtw_dev *rtwdev, bool enable)
{
	u8 size, timeout;
	u16 val16;

	rtw_write8_set(rtwdev, REG_TXDMA_PQ_MAP, BIT_RXDMA_AGG_EN);
	rtw_write8_clr(rtwdev, REG_RXDMA_AGG_PG_TH + 3, BIT(7));
	if (enable) {
		size = 0x5;		/* 5 KB: well below RTWU_RXBUFSZ */
		timeout = 0x20;
	} else {
		size = 0x0;
		timeout = 0x1;
	}
	val16 = u16_encode_bits(size, BIT_RXDMA_AGG_PG_TH) |
	    u16_encode_bits(timeout, BIT_DMA_AGG_TO_V1);
	rtw_write16(rtwdev, REG_RXDMA_AGG_PG_TH, val16);
}

static const struct rtw_hci_ops rtwu_hci_ops = {
	.setup = rtwu_hci_setup,
	.start = rtwu_hci_start,
	.stop = rtwu_hci_stop,
	.deep_ps = rtwu_hci_ps,
	.link_ps = rtwu_hci_ps,
	.interface_cfg = rtwu_interface_cfg,
	.dynamic_rx_agg = rtwu_dynamic_rx_agg,
	.write_data_rsvd_page = rtwu_write_data_rsvd_page,
	.write_data_h2c = rtwu_write_data_h2c,
	.read8 = rtwu_read8,
	.read16 = rtwu_read16,
	.read32 = rtwu_read32,
	.write8 = rtwu_write8,
	.write16 = rtwu_write16,
	.write32 = rtwu_write32,
};

/* from usb.c rtw_usb_phy_cfg */
#define USB_REG_PAGE	0xf4
#define USB_PHY_PAGE0	0x9b
#define USB_PHY_PAGE1	0xbb

static void
rtwu_usb_phy_write(struct rtw_dev *rtwdev, u8 addr, u16 data, bool usb3)
{
	if (usb3) {
		rtw_write8(rtwdev, REG_USB3_PHY_DAT_L, data & 0xff);
		rtw_write8(rtwdev, REG_USB3_PHY_DAT_H, data >> 8);
		rtw_write8(rtwdev, REG_USB3_PHY_ADR,
		    addr | BIT_USB3_PHY_ADR_WR);
	} else {
		rtw_write8(rtwdev, REG_USB2_PHY_DAT, data);
		rtw_write8(rtwdev, REG_USB2_PHY_ADR, addr);
		rtw_write8(rtwdev, REG_USB2_PHY_CMD, BIT_USB2_PHY_CMD_TRG);
	}
}

static void
rtwu_usb_phy_cfg(struct rtw_dev *rtwdev, bool usb3)
{
	const struct rtw_intf_phy_para *para = NULL;
	u16 offset;

	if (!rtwdev->chip->intf_table)
		return;
	para = usb3 ? rtwdev->chip->intf_table->usb3_para :
	    rtwdev->chip->intf_table->usb2_para;
	if (!para)
		return;
	for (; para->offset != 0xffff; para++) {
		if (!(para->cut_mask & BIT(rtwdev->hal.cut_version)))
			continue;
		offset = para->offset;
		if (para->ip_sel == RTW_IP_SEL_MAC) {
			rtw_write8(rtwdev, offset, para->value);
		} else {
			if (!usb3)
				rtwu_usb_phy_write(rtwdev, USB_REG_PAGE,
				    offset > 0x100 ? USB_PHY_PAGE1 :
				    USB_PHY_PAGE0, false);
			offset &= 0xff;
			rtwu_usb_phy_write(rtwdev, offset, para->value, usb3);
		}
	}
}

/*
 * rtw88 core functions the chip code calls (from main.c).
 */
int
rtw_power_on(struct rtw_dev *rtwdev)
{
	struct rtwu_softc *sc = rtwu_sc(rtwdev);
	const struct rtw_chip_info *chip = rtwdev->chip;
	int ret;

	ret = rtw_hci_setup(rtwdev);
	if (ret)
		goto err;
	ret = rtw_mac_power_on(rtwdev);
	DPRINTF(sc, "init: mac power on: %d\n", ret);
	if (ret)
		goto err;
	ret = rtw_download_firmware(rtwdev, &rtwdev->fw);
	DPRINTF(sc, "init: firmware download: %d\n", ret);
	if (ret)
		goto err_off;
	ret = rtw_mac_init(rtwdev);
	DPRINTF(sc, "init: mac init: %d\n", ret);
	if (ret)
		goto err_off;
	chip->ops->phy_set_param(rtwdev);
	DPRINTF(sc, "init: phy tables loaded%s\n",
	    sc->sc_dead ? " (device dead)" : "");
	if (sc->sc_dead) {
		ret = -EIO;
		goto err_off;
	}
	ret = rtw_mac_postinit(rtwdev);
	if (ret)
		goto err_off;
	ret = rtw_hci_start(rtwdev);
	if (ret)
		goto err_off;
	rtw_fw_send_general_info(rtwdev);
	rtw_fw_send_phydm_info(rtwdev);
	rtw_coex_power_on_setting(rtwdev);
	rtw_coex_init_hw_config(rtwdev, !rtwdev->efuse.btcoex);
	DPRINTF(sc, "init: coex configured (wifi only %d)\n",
	    !rtwdev->efuse.btcoex);
	return sc->sc_dead ? -EIO : 0;

err_off:
	rtw_mac_power_off(rtwdev);
err:
	return ret;
}

void
rtw_power_off(struct rtw_dev *rtwdev)
{
	rtw_hci_stop(rtwdev);
	rtw_coex_power_off_setting(rtwdev);
	rtw_mac_power_off(rtwdev);
}

void
rtw_fw_recovery(struct rtw_dev *rtwdev)
{
	/* PCIe only (rtw_fw_c2h_cmd_isr); the watchdog restarts us */
	device_printf(rtwdev->dev, "firmware asked for recovery\n");
}

void
rtw_vif_port_config(struct rtw_dev *rtwdev, struct rtw_vif *rtwvif,
    u32 config)	/* from main.c */
{
	u32 addr, mask;
	int i;

	if (config & PORT_SET_MAC_ADDR) {
		addr = rtwvif->conf->mac_addr.addr;
		for (i = 0; i < ETH_ALEN; i++)
			rtw_write8(rtwdev, addr + i, rtwvif->mac_addr[i]);
	}
	if (config & PORT_SET_BSSID) {
		addr = rtwvif->conf->bssid.addr;
		for (i = 0; i < ETH_ALEN; i++)
			rtw_write8(rtwdev, addr + i, rtwvif->bssid[i]);
	}
	if (config & PORT_SET_NET_TYPE) {
		addr = rtwvif->conf->net_type.addr;
		mask = rtwvif->conf->net_type.mask;
		rtw_write32_mask(rtwdev, addr, mask, rtwvif->net_type);
	}
	if (config & PORT_SET_AID) {
		addr = rtwvif->conf->aid.addr;
		mask = rtwvif->conf->aid.mask;
		rtw_write32_mask(rtwdev, addr, mask, rtwvif->aid);
	}
	if (config & PORT_SET_BCN_CTRL) {
		addr = rtwvif->conf->bcn_ctrl.addr;
		mask = rtwvif->conf->bcn_ctrl.mask;
		rtw_write8_mask(rtwdev, addr, mask, rtwvif->bcn_ctrl);
	}
}

static void
rtwu_update_fw_info(struct rtw_dev *rtwdev)	/* from main.c */
{
	struct rtw_fw_state *fw = &rtwdev->fw;
	const struct rtw_fw_hdr *fw_hdr =
	    (const struct rtw_fw_hdr *)fw->firmware->data;
	u32 feature;

	fw->h2c_version = le16_to_cpu(fw_hdr->h2c_fmt_ver);
	fw->version = le16_to_cpu(fw_hdr->version);
	fw->sub_version = fw_hdr->subversion;
	fw->sub_index = fw_hdr->subindex;
	feature = le32_to_cpu(fw_hdr->feature);
	fw->feature = feature & FW_FEATURE_SIG ? feature : 0;
}

static int
rtwu_chip_parameter_setup(struct rtw_dev *rtwdev)	/* from main.c */
{
	const struct rtw_chip_info *chip = rtwdev->chip;
	struct rtw_hal *hal = &rtwdev->hal;
	struct rtw_efuse *efuse = &rtwdev->efuse;

	rtwdev->hci.rpwm_addr = 0xfe58;
	rtwdev->hci.cpwm_addr = 0xfe57;

	hal->chip_version = rtw_read32(rtwdev, REG_SYS_CFG1);
	if (hal->chip_version == 0xffffffff)
		return -EIO;
	hal->cut_version = BIT_GET_CHIP_VER(hal->chip_version);
	hal->mp_chip = (hal->chip_version & BIT_RTL_ID) ? 0 : 1;
	if (hal->chip_version & BIT_RF_TYPE_ID) {
		hal->rf_type = RF_2T2R;
		hal->rf_path_num = 2;
		hal->antenna_tx = BB_PATH_AB;
		hal->antenna_rx = BB_PATH_AB;
	} else {
		hal->rf_type = RF_1T1R;
		hal->rf_path_num = 1;
		hal->antenna_tx = BB_PATH_A;
		hal->antenna_rx = BB_PATH_A;
	}
	hal->rf_phy_num = chip->fix_rf_phy_num ? chip->fix_rf_phy_num :
	    hal->rf_path_num;

	efuse->physical_size = chip->phy_efuse_size;
	efuse->logical_size = chip->log_efuse_size;
	efuse->protect_size = chip->ptct_efuse_size;

	rtwdev->hal.rcr |= BIT_VHT_DACK;
	hal->bfee_sts_cap = 3;
	return 0;
}

static u8
rtwu_hw_bw_cap_to_bitmap(u8 bw_cap)	/* from main.c */
{
	u8 bw = 0;

	switch (bw_cap) {
	case EFUSE_HW_CAP_IGNORE:
	case EFUSE_HW_CAP_SUPP_BW80:
		bw |= BIT(RTW_CHANNEL_WIDTH_80);
		/* FALLTHROUGH */
	case EFUSE_HW_CAP_SUPP_BW40:
		bw |= BIT(RTW_CHANNEL_WIDTH_40);
		/* FALLTHROUGH */
	default:
		bw |= BIT(RTW_CHANNEL_WIDTH_20);
		break;
	}
	return bw;
}

static int
rtwu_dump_hw_feature(struct rtw_dev *rtwdev)	/* from main.c */
{
	struct rtw_efuse *efuse = &rtwdev->efuse;
	struct rtw_hal *hal = &rtwdev->hal;
	u32 hw_feature32[(HW_FEATURE_LEN + 3) / 4];	/* aligned */
	u8 *hw_feature = (u8 *)hw_feature32;
	u8 id;
	int i;

	if (!rtwdev->chip->hw_feature_report)
		return 0;
	id = rtw_read8(rtwdev, REG_C2HEVT);
	if (id != C2H_HW_FEATURE_REPORT) {
		rtw_err(rtwdev, "failed to read hw feature report (0x%02x)\n",
		    id);
		return -EBUSY;
	}
	for (i = 0; i < HW_FEATURE_LEN; i++)
		hw_feature[i] = rtw_read8(rtwdev, REG_C2HEVT + 2 + i);
	rtw_write8(rtwdev, REG_C2HEVT, 0);

	efuse->hw_cap.bw =
	    rtwu_hw_bw_cap_to_bitmap(GET_EFUSE_HW_CAP_BW(hw_feature));
	efuse->hw_cap.hci = GET_EFUSE_HW_CAP_HCI(hw_feature);
	efuse->hw_cap.nss = GET_EFUSE_HW_CAP_NSS(hw_feature);
	efuse->hw_cap.ptcl = GET_EFUSE_HW_CAP_PTCL(hw_feature);
	efuse->hw_cap.ant_num = GET_EFUSE_HW_CAP_ANT_NUM(hw_feature);

	/* rtw_hw_config_rf_ant_num */
	if (efuse->hw_cap.ant_num == 1 && hal->rf_path_num > 1) {
		hal->rf_type = RF_1T1R;
		hal->rf_path_num = 1;
		if (!rtwdev->chip->fix_rf_phy_num)
			hal->rf_phy_num = 1;
		hal->antenna_tx = BB_PATH_A;
		hal->antenna_rx = BB_PATH_A;
	}
	if (efuse->hw_cap.nss == EFUSE_HW_CAP_IGNORE ||
	    efuse->hw_cap.nss > hal->rf_path_num)
		efuse->hw_cap.nss = hal->rf_path_num;
	return 0;
}

static int
rtwu_chip_efuse_info_setup(struct rtw_dev *rtwdev)	/* from main.c */
{
	struct rtwu_softc *sc = rtwu_sc(rtwdev);
	struct rtw_efuse *efuse = &rtwdev->efuse;
	int ret;

	ret = rtw_hci_setup(rtwdev);
	if (ret)
		return ret;
	ret = rtw_mac_power_on(rtwdev);
	DPRINTF(sc, "attach: mac power on: %d\n", ret);
	if (ret)
		return ret;
	rtw_write8(rtwdev, REG_C2HEVT, C2H_HW_FEATURE_DUMP);
	ret = rtw_download_firmware(rtwdev, &rtwdev->fw);
	DPRINTF(sc, "attach: firmware download: %d\n", ret);
	if (ret)
		goto out;
	ret = rtw_parse_efuse_map(rtwdev);
	DPRINTF(sc, "attach: efuse: %d\n", ret);
	if (ret)
		goto out;
	ret = rtwu_dump_hw_feature(rtwdev);
	if (ret)
		goto out;
	ret = rtw_check_supported_rfe(rtwdev);
	if (ret)
		goto out;

	if (efuse->crystal_cap == 0xff)
		efuse->crystal_cap = 0;
	if (efuse->pa_type_2g == 0xff)
		efuse->pa_type_2g = 0;
	if (efuse->pa_type_5g == 0xff)
		efuse->pa_type_5g = 0;
	if (efuse->lna_type_2g == 0xff)
		efuse->lna_type_2g = 0;
	if (efuse->lna_type_5g == 0xff)
		efuse->lna_type_5g = 0;
	if (efuse->channel_plan == 0xff)
		efuse->channel_plan = 0x7f;
	if (efuse->rf_board_option == 0xff)
		efuse->rf_board_option = 0;
	if (efuse->bt_setting & BIT(0))
		efuse->share_ant = true;
	if (efuse->regd == 0xff)
		efuse->regd = 0;
	if (efuse->tx_bb_swing_setting_2g == 0xff)
		efuse->tx_bb_swing_setting_2g = 0;
	if (efuse->tx_bb_swing_setting_5g == 0xff)
		efuse->tx_bb_swing_setting_5g = 0;

	efuse->btcoex = (efuse->rf_board_option & 0xe0) == 0x20;
	efuse->ext_pa_2g = efuse->pa_type_2g & BIT(4) ? 1 : 0;
	efuse->ext_lna_2g = efuse->lna_type_2g & BIT(3) ? 1 : 0;
	efuse->ext_pa_5g = efuse->pa_type_5g & BIT(0) ? 1 : 0;
	efuse->ext_lna_5g = efuse->lna_type_5g & BIT(3) ? 1 : 0;

	if (!is_valid_ether_addr(efuse->addr)) {
		cprng_fast(efuse->addr, ETH_ALEN);
		efuse->addr[0] &= ~0x01;	/* unicast */
		efuse->addr[0] |= 0x02;		/* locally administered */
		device_printf(sc->sc_dev,
		    "no valid MAC address in efuse, using a random one\n");
	}
out:
	rtw_hci_stop(rtwdev);
	rtw_mac_power_off(rtwdev);
	if (ret == 0 && sc->sc_dead)
		ret = -EIO;
	return ret;
}

static int
rtwu_chip_board_info_setup(struct rtw_dev *rtwdev)	/* from main.c */
{
	struct rtw_hal *hal = &rtwdev->hal;
	const struct rtw_rfe_def *rfe_def = rtw_get_rfe_def(rtwdev);

	if (!rfe_def)
		return -ENODEV;
	rtw_phy_setup_phy_cond(rtwdev, hal->pkg_type);
	rtw_phy_init_tx_power(rtwdev);
	rtw_load_table(rtwdev, rfe_def->phy_pg_tbl);
	rtw_load_table(rtwdev, rfe_def->txpwr_lmt_tbl);
	rtw_phy_tx_power_by_rate_config(hal);
	rtw_phy_tx_power_limit_config(hal);
	return 0;
}

/* RA (from main.c rtw_update_sta_info, legacy rates only) */
static u8
rtwu_get_rate_id(u8 wireless_set)
{
	switch (wireless_set) {
	case WIRELESS_CCK:
		return RTW_RATEID_B_20M;
	case WIRELESS_OFDM:
		return RTW_RATEID_G;
	default:
		return RTW_RATEID_BG;
	}
}

static u64
rtwu_rate_mask_rssi(struct rtw_sta_info *si, u8 wireless_set)
{
	static const u64 masks[] = {
		0xffffffffffffffffULL, 0xfffffffffffffff0ULL,
		0xffffffffffffefe0ULL, 0xffffffffffffcfc0ULL,
		0xffffffffffff8f80ULL, 0xffffffffffff0f00ULL,
	};

	if (wireless_set == WIRELESS_CCK)
		return masks[0];
	return masks[MIN(si->rssi_level, __arraycount(masks) - 1)];
}

static u64
rtwu_rate_mask_recover(u64 ra_mask, u64 ra_mask_bak)
{
	if ((ra_mask & ~(RA_MASK_CCK_RATES | RA_MASK_OFDM_RATES)) == 0)
		ra_mask |= (ra_mask_bak &
		    ~(RA_MASK_CCK_RATES | RA_MASK_OFDM_RATES));
	if (ra_mask == 0)
		ra_mask |= (ra_mask_bak &
		    (RA_MASK_CCK_RATES | RA_MASK_OFDM_RATES));
	return ra_mask;
}

/* net80211 rate (500 kb/s) -> RA mask bit (DESC_RATE1M.. DESC_RATE54M) */
static int
rtwu_rate2desc(uint8_t rate)
{
	static const uint8_t rates[] = {
		2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108
	};
	int i;

	for (i = 0; i < (int)__arraycount(rates); i++)
		if (rates[i] == (rate & IEEE80211_RATE_VAL))
			return i;
	return -1;
}

void
rtw_update_sta_info(struct rtw_dev *rtwdev, struct rtw_sta_info *si,
    bool reset_ra_mask)
{
	struct rtwu_node *rn = container_of(si, struct rtwu_node, rn_l.si);
	struct ieee80211_node *ni = &rn->rn_ni;
	struct rtw_dm_info *dm_info = &rtwdev->dm_info;
	struct rtw_hal *hal = &rtwdev->hal;
	u64 ra_mask = 0, ra_mask_bak;
	u8 wireless_set;
	int i, d;

	for (i = 0; i < ni->ni_rates.rs_nrates; i++)
		if ((d = rtwu_rate2desc(ni->ni_rates.rs_rates[i])) >= 0)
			ra_mask |= BIT_ULL(d);

	ra_mask_bak = ra_mask;
	if (hal->current_band_type == RTW_BAND_5G) {
		ra_mask &= RA_MASK_OFDM_RATES;
		if (ra_mask == 0)
			ra_mask = RA_MASK_OFDM_RATES;
		ra_mask_bak = ra_mask;
		wireless_set = WIRELESS_OFDM;
		dm_info->rrsr_val_init = RRSR_INIT_5G;
	} else {
		if ((ra_mask & RA_MASK_OFDM_RATES) == 0) {
			if (ra_mask == 0)
				ra_mask = RA_MASK_CCK_RATES;
			ra_mask_bak = ra_mask;
			wireless_set = WIRELESS_CCK;
		} else {
			ra_mask &= RA_MASK_OFDM_RATES | RA_MASK_CCK_IN_BG;
			wireless_set = WIRELESS_CCK | WIRELESS_OFDM;
		}
		dm_info->rrsr_val_init = RRSR_INIT_2G;
	}

	ra_mask &= rtwu_rate_mask_rssi(si, wireless_set);
	ra_mask = rtwu_rate_mask_recover(ra_mask, ra_mask_bak);

	si->bw_mode = RTW_CHANNEL_WIDTH_20;
	si->stbc_en = 0;
	si->ldpc_en = 0;
	si->sgi_enable = false;
	si->vht_enable = false;
	si->ra_mask = ra_mask;
	si->rate_id = rtwu_get_rate_id(wireless_set);

	rtw_fw_send_ra_info(rtwdev, si, reset_ra_mask);
}

/*
 * Station / interface iteration for the chip code.  Only the USB task
 * (and if_init/if_stop with rtwdev->mutex held) look at sc_sta[]; nodes
 * in it are never freed under its feet (see rtwu_node_free).
 */
void
ieee80211_iterate_stations_atomic(struct ieee80211_hw *hw,
    void (*iterator)(void *, struct ieee80211_sta *), void *data)
{
	struct rtwu_softc *sc = hw->priv;
	int i, s;

	s = splnet();
	for (i = 0; i < RTW_MAX_MAC_ID_NUM; i++)
		if (sc->sc_sta[i] != NULL)
			iterator(data, &sc->sc_sta[i]->rn_l.sta);
	splx(s);
}

void
ieee80211_iterate_active_interfaces_atomic(struct ieee80211_hw *hw,
    u32 iter_flags,
    void (*iterator)(void *, u8 *, struct ieee80211_vif *), void *data)
{
	struct rtwu_softc *sc = hw->priv;

	if (sc->sc_flags & RTWU_FLAG_RUNNING)
		iterator(data, sc->sc_lvif.vif.addr, &sc->sc_lvif.vif);
}

/*
 * Channel (from main.c rtw_update_channel / rtw_set_channel, 20 MHz).
 */
static void
rtwu_set_chan(struct rtwu_softc *sc, struct ieee80211_channel *c)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtw_hal *hal = &rtwdev->hal;
	u_int chan;
	u8 band;

	chan = ieee80211_chan2ieee(ic, c);
	if (chan == 0 || chan == IEEE80211_CHAN_ANY || chan > 177)
		return;
	band = chan > 14 ? RTW_BAND_5G : RTW_BAND_2G;

	hal->cch_by_bw[RTW_CHANNEL_WIDTH_20] = chan;
	hal->current_primary_channel_index = RTW_SC_DONT_CARE;
	hal->current_band_width = RTW_CHANNEL_WIDTH_20;
	hal->primary_channel = chan;
	hal->current_channel = chan;
	hal->current_band_type = band;
	if (chan <= 14)
		hal->sar_band = RTW_SAR_BAND_0;
	else if (chan <= 64)
		hal->sar_band = RTW_SAR_BAND_1;
	else if (chan <= 144)
		hal->sar_band = RTW_SAR_BAND_3;
	else
		hal->sar_band = RTW_SAR_BAND_4;

	rtwdev->chip->ops->set_channel(rtwdev, chan, RTW_CHANNEL_WIDTH_20,
	    hal->current_primary_channel_index);
	rtw_phy_set_tx_power_level(rtwdev, chan);
	if (!test_bit(RTW_FLAG_SCANNING, rtwdev->flags))
		rtwdev->need_rfk = true;
}

static void
rtwu_prepare_tx(struct rtwu_softc *sc)	/* rtw_chip_prepare_tx */
{
	struct rtw_dev *rtwdev = sc->sc_rtwdev;

	if (rtwdev->need_rfk) {
		rtwdev->need_rfk = false;
		rtwdev->chip->ops->phy_calibration(rtwdev);
		DPRINTF(sc, "RF calibration on channel %u\n",
		    rtwdev->hal.current_channel);
	}
}

static void
rtwu_set_rcr(struct rtwu_softc *sc, u32 clr, u32 set)
{
	struct rtw_dev *rtwdev = sc->sc_rtwdev;

	rtwdev->hal.rcr = (rtwdev->hal.rcr & ~clr) | set;
	rtw_write32(rtwdev, REG_RCR, rtwdev->hal.rcr);
}

/*
 * Firmware station entries.  Task (or init/stop) context, rtwdev->mutex
 * held.
 */
static int
rtwu_sta_register(struct rtwu_softc *sc, struct rtwu_node *rn)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct ieee80211_node *ni = &rn->rn_ni;
	struct rtw_sta_info *si = &rn->rn_l.si;
	int s;
	u8 mac_id;

	if (rn->rn_registered) {
		rtw_update_sta_info(rtwdev, si, true);
		return 0;
	}
	if (ic->ic_opmode == IEEE80211_M_STA) {
		mac_id = sc->sc_lvif.rv.mac_id;
	} else {
		mac_id = rtw_acquire_macid(rtwdev);
		if (mac_id >= RTW_MAX_MAC_ID_NUM)
			return ENOSPC;
	}
	memset(&rn->rn_l, 0, sizeof(rn->rn_l));
	IEEE80211_ADDR_COPY(rn->rn_l.sta.addr, ni->ni_macaddr);
	rn->rn_l.sta.aid = IEEE80211_AID(ni->ni_associd);
	si->rtwdev = rtwdev;
	si->sta = &rn->rn_l.sta;
	si->vif = &sc->sc_lvif.vif;
	si->mac_id = mac_id;
	si->init_ra_lv = 1;
	ewma_rssi_init(&si->avg_rssi);

	rtw_update_sta_info(rtwdev, si, true);
	rtw_fw_media_status_report(rtwdev, mac_id, true);
	rtwdev->sta_cnt++;
	rtwdev->beacon_loss = false;

	s = splnet();
	sc->sc_sta[mac_id] = rn;
	rn->rn_registered = true;
	splx(s);
	DPRINTF(sc, "station %s has MAC id %u, rate id %u, RA mask 0x%llx\n",
	    ether_sprintf(ni->ni_macaddr), mac_id, si->rate_id,
	    (unsigned long long)si->ra_mask);
	return 0;
}

static void
rtwu_sta_deregister(struct rtwu_softc *sc, struct rtwu_node *rn,
    bool fw_exist)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	u8 mac_id = rn->rn_l.si.mac_id;
	int s;

	if (!rn->rn_registered)
		return;
	s = splnet();
	if (mac_id < RTW_MAX_MAC_ID_NUM && sc->sc_sta[mac_id] == rn)
		sc->sc_sta[mac_id] = NULL;
	rn->rn_registered = false;
	splx(s);
	if (ic->ic_opmode != IEEE80211_M_STA)
		rtw_release_macid(rtwdev, mac_id);
	if (fw_exist)
		rtw_fw_media_status_report(rtwdev, mac_id, false);
	if (rtwdev->sta_cnt > 0)
		rtwdev->sta_cnt--;
}

static void
rtwu_sta_deregister_all(struct rtwu_softc *sc, bool fw_exist)
{
	int i;

	for (i = 0; i < RTW_MAX_MAC_ID_NUM; i++)
		if (sc->sc_sta[i] != NULL)
			rtwu_sta_deregister(sc, sc->sc_sta[i], fw_exist);
}

/* Nodes net80211 freed while they had a firmware entry. */
static void
rtwu_free_zombies(struct rtwu_softc *sc, bool fw_exist)
{
	struct rtwu_node *rn;
	int s;

	for (;;) {
		s = splnet();
		mutex_spin_enter(&sc->sc_cmd_mtx);
		rn = TAILQ_FIRST(&sc->sc_zombies);
		if (rn != NULL)
			TAILQ_REMOVE(&sc->sc_zombies, rn, rn_zlink);
		mutex_spin_exit(&sc->sc_cmd_mtx);
		if (rn == NULL) {
			splx(s);
			break;
		}
		splx(s);
		rtwu_sta_deregister(sc, rn, fw_exist);
		s = splnet();
		(*sc->sc_node_free)(&rn->rn_ni);
		splx(s);
	}
}

static struct ieee80211_node *
rtwu_node_alloc(struct ieee80211_node_table *nt)
{
	struct rtwu_node *rn;

	/* node_free in net80211 frees it with free(9) */
	rn = malloc(sizeof(*rn), M_DEVBUF, M_NOWAIT | M_ZERO);
	return rn != NULL ? &rn->rn_ni : NULL;
}

static void
rtwu_node_free(struct ieee80211_node *ni)
{
	struct ieee80211com *ic = ni->ni_ic;
	struct rtwu_softc *sc = ic->ic_ifp->if_softc;
	struct rtwu_node *rn = (struct rtwu_node *)ni;

	if (rn->rn_registered && !rn->rn_zombie) {
		/* The task drops the firmware entry, then frees it. */
		rn->rn_zombie = true;
		mutex_spin_enter(&sc->sc_cmd_mtx);
		TAILQ_INSERT_TAIL(&sc->sc_zombies, rn, rn_zlink);
		mutex_spin_exit(&sc->sc_cmd_mtx);
		rtwu_add_task(sc);
		return;
	}
	(*sc->sc_node_free)(ni);
}

/*
 * Deferred work queue.
 */
static void
rtwu_add_task(struct rtwu_softc *sc)
{
	if (!sc->sc_dying)
		usb_add_task(sc->sc_udev, &sc->sc_task, USB_TASKQ_DRIVER);
}

static void
rtwu_cmd_put(struct rtwu_softc *sc, const struct rtwu_cmd *cmd)
{
	bool ok = false;

	mutex_spin_enter(&sc->sc_cmd_mtx);
	if (sc->sc_cmd_queued < RTWU_CMD_COUNT) {
		sc->sc_cmd[sc->sc_cmd_cur] = *cmd;
		sc->sc_cmd_cur = (sc->sc_cmd_cur + 1) % RTWU_CMD_COUNT;
		sc->sc_cmd_queued++;
		ok = true;
	}
	mutex_spin_exit(&sc->sc_cmd_mtx);
	if (!ok) {
		device_printf(sc->sc_dev, "command queue overflow\n");
		if (cmd->ni != NULL)
			ieee80211_free_node(cmd->ni);
		return;
	}
	rtwu_add_task(sc);
}

static bool
rtwu_cmd_get(struct rtwu_softc *sc, struct rtwu_cmd *cmd)
{
	bool ok = false;

	mutex_spin_enter(&sc->sc_cmd_mtx);
	if (sc->sc_cmd_queued > 0) {
		*cmd = sc->sc_cmd[sc->sc_cmd_next];
		sc->sc_cmd_next = (sc->sc_cmd_next + 1) % RTWU_CMD_COUNT;
		sc->sc_cmd_queued--;
		ok = true;
	}
	mutex_spin_exit(&sc->sc_cmd_mtx);
	return ok;
}

/* Drop queued commands (stop); net80211 state changes still happen. */
static void
rtwu_cmd_flush(struct rtwu_softc *sc)
{
	struct rtwu_cmd cmd;

	while (rtwu_cmd_get(sc, &cmd))
		if (cmd.ni != NULL)
			ieee80211_free_node(cmd.ni);
}

/*
 * Beacon (hostap).  The frame goes into the reserved page at
 * fifo.rsvd_drv_addr with its own Tx descriptor; the MAC sends it at
 * every TBTT and updates the DTIM count in the TIM (TIM_EN).
 */
static int
rtwu_bcn_load(struct rtwu_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtw_tx_pkt_info pi;
	struct mbuf *m = sc->sc_bcn;
	int len, s, ret;

	if (m == NULL || sc->sc_bcnbuf == NULL)
		return -ENOENT;
	s = splnet();
	(void)ieee80211_beacon_update(ic, ic->ic_bss, &sc->sc_bo, m, 0);
	len = m->m_pkthdr.len;
	if (len <= RTWU_BCN_MAXLEN)
		m_copydata(m, 0, len, sc->sc_bcnbuf);
	splx(s);
	if (len > RTWU_BCN_MAXLEN)
		return -E2BIG;

	memset(&pi, 0, sizeof(pi));
	pi.qsel = TX_DESC_QSEL_BEACON;
	pi.mac_id = sc->sc_lvif.rv.mac_id;
	if (rtwdev->hal.current_band_type == RTW_BAND_2G) {
		pi.rate_id = RTW_RATEID_B_20M;
		pi.rate = DESC_RATE1M;
	} else {
		pi.rate_id = RTW_RATEID_G;
		pi.rate = DESC_RATE6M;
	}
	pi.use_rate = true;
	pi.dis_rate_fallback = true;
	pi.bmc = true;
	pi.offset = rtwdev->chip->tx_pkt_desc_sz;
	pi.ls = true;
	pi.dis_qselseq = true;
	pi.en_hwseq = true;
	if (sc->sc_bo.bo_tim != NULL) {
		int off = sc->sc_bo.bo_tim - mtod(m, uint8_t *) -
		    (int)sizeof(struct ieee80211_frame);

		if (off > 0 && off < 128)
			pi.tim_offset = off;
	}

	sc->sc_rsvd_pkt = &pi;
	ret = rtw_fw_write_data_rsvd_page(rtwdev, rtwdev->fifo.rsvd_drv_addr,
	    sc->sc_bcnbuf, len);
	sc->sc_rsvd_pkt = NULL;
	sc->sc_ev_bcn.ev_count++;
	return ret;
}

static void
rtwu_set_tim(struct ieee80211_node *ni, int set)
{
	struct ieee80211com *ic = ni->ni_ic;
	struct rtwu_softc *sc = ic->ic_ifp->if_softc;
	struct rtwu_cmd cmd;

	(*sc->sc_set_tim)(ni, set);
	if (ic->ic_opmode == IEEE80211_M_HOSTAP && sc->sc_bcn != NULL &&
	    (ic->ic_flags & IEEE80211_F_TIMUPDATE)) {
		memset(&cmd, 0, sizeof(cmd));
		cmd.type = RTWU_CMD_BCN_UPDATE;
		rtwu_cmd_put(sc, &cmd);
	}
}

static void
rtwu_bcn_start(struct rtwu_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtw_vif *rv = &sc->sc_lvif.rv;
	struct ieee80211_node *ni = ic->ic_bss;
	struct mbuf *m;
	int s, ret;

	s = splnet();
	if (sc->sc_bcn != NULL)
		m_freem(sc->sc_bcn);
	sc->sc_bcn = m = ieee80211_beacon_alloc(ic, ni, &sc->sc_bo);
	splx(s);
	if (m == NULL) {
		device_printf(sc->sc_dev, "could not allocate beacon\n");
		return;
	}

	/* mac80211.c start_ap, bss_info_changed */
	rtw_write32_set(rtwdev, REG_TCR, BIT_TCR_UPDATE_HGQMD);
	rtw_write16(rtwdev, REG_ATIMWND, ATIMWND_AP);
	rtw_write16(rtwdev, REG_BCN_INTERVAL, ni->ni_intval ? ni->ni_intval :
	    100);
	/* rtw_set_dtim_period */
	rtw_write32_set(rtwdev, REG_TCR, BIT_TCR_UPDATE_TIMIE);
	rtw_write8(rtwdev, REG_DTIM_COUNTER_ROOT,
	    ic->ic_dtim_period ? ic->ic_dtim_period - 1 : 0);
	rtwdev->ap_active = true;

	ret = rtwu_bcn_load(sc);
	DPRINTF(sc, "beacon: %d bytes, load %d\n", m->m_pkthdr.len, ret);
	rv->bcn_ctrl = BIT_EN_BCN_FUNCTION | BIT_DIS_TSF_UDT;
	rtw_vif_port_config(rtwdev, rv, PORT_SET_BCN_CTRL);
	rtw_write32_set(rtwdev, REG_FWHW_TXQ_CTRL, BIT_EN_BCNQ_DL);
}

static void
rtwu_bcn_stop(struct rtwu_softc *sc)
{
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	int s;

	rtw_write32_clr(rtwdev, REG_FWHW_TXQ_CTRL, BIT_EN_BCNQ_DL);
	rtw_write32_clr(rtwdev, REG_TCR, BIT_TCR_UPDATE_HGQMD);
	rtw_write16(rtwdev, REG_ATIMWND, ATIMWND_DEFAULT);
	rtwdev->ap_active = false;
	s = splnet();
	if (sc->sc_bcn != NULL) {
		m_freem(sc->sc_bcn);
		sc->sc_bcn = NULL;
	}
	splx(s);
}

/*
 * 802.11 state machine.  net80211 calls rtwu_newstate in any context;
 * the chip work and the net80211 transition run in the task.
 */
static int
rtwu_newstate(struct ieee80211com *ic, enum ieee80211_state nstate, int arg)
{
	struct rtwu_softc *sc = ic->ic_ifp->if_softc;
	struct rtwu_cmd cmd;

	callout_stop(&sc->sc_scan_to);
	memset(&cmd, 0, sizeof(cmd));
	cmd.type = RTWU_CMD_NEWSTATE;
	cmd.state = nstate;
	cmd.arg = arg;
	rtwu_cmd_put(sc, &cmd);
	return 0;
}

static void
rtwu_next_scan(void *arg)
{
	struct rtwu_softc *sc = arg;
	struct ieee80211com *ic = &sc->sc_ic;
	int s;

	if (sc->sc_dying)
		return;
	s = splnet();
	if (ic->ic_state == IEEE80211_S_SCAN)
		ieee80211_next_scan(ic);
	splx(s);
}

static void
rtwu_leave_run(struct rtwu_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtw_vif *rv = &sc->sc_lvif.rv;

	if (ic->ic_opmode == IEEE80211_M_HOSTAP)
		rtwu_bcn_stop(sc);
	rtwu_sta_deregister_all(sc, true);
	rv->net_type = RTW_NET_NO_LINK;
	rv->aid = 0;
	rv->bcn_ctrl = BIT_EN_BCN_FUNCTION;
	rtw_vif_port_config(rtwdev, rv,
	    PORT_SET_NET_TYPE | PORT_SET_AID | PORT_SET_BCN_CTRL);
}

static void
rtwu_newstate_task(struct rtwu_softc *sc, enum ieee80211_state nstate,
    int arg)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtw_vif *rv = &sc->sc_lvif.rv;
	enum ieee80211_state ostate = ic->ic_state;
	struct ieee80211_node *ni;
	int s, error;

	DPRINTF(sc, "%s -> %s\n", ieee80211_state_name[ostate],
	    ieee80211_state_name[nstate]);

	mutex_lock(&rtwdev->mutex);
	if (ostate == IEEE80211_S_RUN && nstate != IEEE80211_S_RUN)
		rtwu_leave_run(sc);
	if (ostate == IEEE80211_S_SCAN && nstate != IEEE80211_S_SCAN) {
		clear_bit(RTW_FLAG_SCANNING, rtwdev->flags);
		clear_bit(RTW_FLAG_DIG_DISABLE, rtwdev->flags);
		rtw_phy_dig_reset(rtwdev);
		rtwu_set_rcr(sc, 0, BIT_CBSSID_BCN);
	}

	switch (nstate) {
	case IEEE80211_S_INIT:
		break;
	case IEEE80211_S_SCAN:
		if (ostate != IEEE80211_S_SCAN) {
			set_bit(RTW_FLAG_DIG_DISABLE, rtwdev->flags);
			set_bit(RTW_FLAG_SCANNING, rtwdev->flags);
			rtw_phy_dig_set_max_coverage(rtwdev);
			/* beacons and probe responses from any BSS */
			rtwu_set_rcr(sc, BIT_CBSSID_BCN | BIT_CBSSID_DATA, 0);
		}
		rtwu_set_chan(sc, ic->ic_curchan);
		break;
	case IEEE80211_S_AUTH:
		rtwu_set_chan(sc, ic->ic_curchan);
		IEEE80211_ADDR_COPY(rv->bssid, ic->ic_bss->ni_bssid);
		rtw_vif_port_config(rtwdev, rv, PORT_SET_BSSID);
		rtwu_prepare_tx(sc);
		break;
	case IEEE80211_S_ASSOC:
		break;
	case IEEE80211_S_RUN:
		rtwu_set_chan(sc, ic->ic_curchan);
		rtwu_prepare_tx(sc);
		break;
	}
	mutex_unlock(&rtwdev->mutex);

	s = splnet();
	error = (*sc->sc_newstate)(ic, nstate, arg);
	splx(s);
	if (error != 0 || nstate != IEEE80211_S_RUN)
		goto out;

	/* After net80211: the BSS node and the beacon are complete. */
	mutex_lock(&rtwdev->mutex);
	ni = ic->ic_bss;
	if (ic->ic_opmode == IEEE80211_M_STA) {
		IEEE80211_ADDR_COPY(rv->bssid, ni->ni_bssid);
		rv->net_type = RTW_NET_MGD_LINKED;
		rv->aid = IEEE80211_AID(ni->ni_associd);
		rtw_vif_port_config(rtwdev, rv,
		    PORT_SET_BSSID | PORT_SET_NET_TYPE | PORT_SET_AID);
		rtwu_set_rcr(sc, 0, BIT_CBSSID_BCN);
		(void)rtwu_sta_register(sc, (struct rtwu_node *)ni);
	} else if (ic->ic_opmode == IEEE80211_M_HOSTAP) {
		IEEE80211_ADDR_COPY(rv->bssid, ic->ic_myaddr);
		rv->net_type = RTW_NET_AP_MODE;
		rtw_vif_port_config(rtwdev, rv,
		    PORT_SET_BSSID | PORT_SET_NET_TYPE);
		/* PS-Poll */
		rtw_write16(rtwdev, REG_RXFLTMAP1,
		    rtwdev->hal.rxfltmap1 | BIT(10));
		rtwu_bcn_start(sc);
	}
	mutex_unlock(&rtwdev->mutex);
out:
	if (nstate == IEEE80211_S_SCAN && ic->ic_state == IEEE80211_S_SCAN)
		callout_schedule(&sc->sc_scan_to, mstohz(200));
}

static void
rtwu_newassoc(struct ieee80211_node *ni, int isnew)
{
	struct ieee80211com *ic = ni->ni_ic;
	struct rtwu_softc *sc = ic->ic_ifp->if_softc;
	struct rtwu_cmd cmd;

	if (ic->ic_opmode != IEEE80211_M_HOSTAP)
		return;		/* station mode: registered on RUN */
	memset(&cmd, 0, sizeof(cmd));
	cmd.type = RTWU_CMD_STA_ADD;
	cmd.ni = ieee80211_ref_node(ni);
	rtwu_cmd_put(sc, &cmd);
}

/*
 * Hardware CCMP for pairwise keys (CAM slots 4..31; 0..3 are the
 * default-key slots of the group keys, which stay in software).
 */
#define RTWU_CAM_FIRST	RTW_SEC_DEFAULT_KEY_NUM

static int
rtwu_key_alloc(struct ieee80211com *ic, const struct ieee80211_key *k,
    ieee80211_keyix *keyix, ieee80211_keyix *rxkeyix)
{
	struct rtwu_softc *sc = ic->ic_ifp->if_softc;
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
	if (!sc->sc_hwcrypt)
		return 0;		/* software */
	for (i = RTWU_CAM_FIRST; i < RTW_MAX_SEC_CAM_NUM; i++)
		if ((sc->sc_camused & (1U << i)) == 0) {
			sc->sc_camused |= 1U << i;
			*keyix = *rxkeyix = i;
			return 1;
		}
	return 0;			/* CAM full: software */
}

static int
rtwu_key_delete(struct ieee80211com *ic, const struct ieee80211_key *k)
{
	struct rtwu_softc *sc = ic->ic_ifp->if_softc;
	struct rtwu_cmd cmd;
	int slot = k->wk_keyix;

	if ((k->wk_flags & IEEE80211_KEY_SWCRYPT) ||
	    slot < RTWU_CAM_FIRST || slot >= RTW_MAX_SEC_CAM_NUM)
		return 1;
	sc->sc_camused &= ~(1U << slot);
	memset(&cmd, 0, sizeof(cmd));
	cmd.type = RTWU_CMD_KEY_DEL;
	cmd.slot = slot;
	rtwu_cmd_put(sc, &cmd);
	return 1;
}

static int
rtwu_key_set(struct ieee80211com *ic, const struct ieee80211_key *k,
    const uint8_t *mac)
{
	struct rtwu_softc *sc = ic->ic_ifp->if_softc;
	struct rtwu_cmd cmd;
	int slot = k->wk_keyix;

	if ((k->wk_flags & IEEE80211_KEY_SWCRYPT) ||
	    slot < RTWU_CAM_FIRST || slot >= RTW_MAX_SEC_CAM_NUM)
		return 1;
	if (k->wk_cipher->ic_cipher != IEEE80211_CIPHER_AES_CCM ||
	    k->wk_keylen != 16)
		return 0;
	memset(&cmd, 0, sizeof(cmd));
	cmd.type = RTWU_CMD_KEY_SET;
	cmd.slot = slot;
	IEEE80211_ADDR_COPY(cmd.mac, mac);
	memcpy(cmd.key, k->wk_key, 16);
	rtwu_cmd_put(sc, &cmd);
	return 1;
}

static void
rtwu_key_task(struct rtwu_softc *sc, const struct rtwu_cmd *cmd)
{
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct ieee80211_key_conf *kc = &sc->sc_keyconf[cmd->slot];
	struct ieee80211_sta tsta;

	mutex_lock(&rtwdev->mutex);
	if (cmd->type == RTWU_CMD_KEY_SET) {
		memset(kc, 0, sizeof(*kc));
		kc->keyidx = 0;
		kc->flags = IEEE80211_KEY_FLAG_PAIRWISE;
		kc->keylen = 16;
		memcpy(kc->key, cmd->key, 16);
		memset(&tsta, 0, sizeof(tsta));
		IEEE80211_ADDR_COPY(tsta.addr, cmd->mac);
		rtw_sec_write_cam(rtwdev, &rtwdev->sec, &tsta, kc,
		    RTW_CAM_AES, cmd->slot);
		DPRINTF(sc, "CCMP key for %s in CAM slot %d\n",
		    ether_sprintf(cmd->mac), cmd->slot);
	} else {
		rtw_sec_clear_cam(rtwdev, &rtwdev->sec, cmd->slot);
	}
	mutex_unlock(&rtwdev->mutex);
}

/*
 * Watchdog (from main.c rtw_watch_dog_work).
 */
static void
rtwu_watchdog_to(void *arg)
{
	struct rtwu_softc *sc = arg;

	if (sc->sc_dying || !(sc->sc_flags & RTWU_FLAG_RUNNING))
		return;
	mutex_spin_enter(&sc->sc_cmd_mtx);
	sc->sc_pending |= RTWU_PEND_WATCHDOG;
	mutex_spin_exit(&sc->sc_cmd_mtx);
	rtwu_add_task(sc);
	callout_schedule(&sc->sc_wd_to, mstohz(2000));
}

static void
rtwu_watchdog_task(struct rtwu_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtw_traffic_stats *stats = &rtwdev->stats;
	u32 tx_mbps, rx_mbps;

	mutex_lock(&rtwdev->mutex);
	if (!test_bit(RTW_FLAG_RUNNING, rtwdev->flags))
		goto out;
	if (stats->tx_cnt > 100 || stats->rx_cnt > 100)
		set_bit(RTW_FLAG_BUSY_TRAFFIC, rtwdev->flags);
	else
		clear_bit(RTW_FLAG_BUSY_TRAFFIC, rtwdev->flags);
	tx_mbps = stats->tx_unicast >> RTW_TP_SHIFT;
	rx_mbps = stats->rx_unicast >> RTW_TP_SHIFT;
	ewma_tp_add(&stats->tx_ewma_tp, tx_mbps);
	ewma_tp_add(&stats->rx_ewma_tp, rx_mbps);
	stats->tx_throughput = ewma_tp_read(&stats->tx_ewma_tp);
	stats->rx_throughput = ewma_tp_read(&stats->rx_ewma_tp);
	stats->tx_unicast = 0;
	stats->rx_unicast = 0;
	stats->tx_cnt = 0;
	stats->rx_cnt = 0;

	if (test_bit(RTW_FLAG_SCANNING, rtwdev->flags) ||
	    ic->ic_state != IEEE80211_S_RUN)
		goto out;
	rtw_phy_dynamic_mechanism(rtwdev);
	rtw_hci_dynamic_rx_agg(rtwdev, tx_mbps >= 1 || rx_mbps >= 1);
	rtwdev->watch_dog_cnt++;
out:
	mutex_unlock(&rtwdev->mutex);
	rtwu_rx_stall_check(sc);
}

/*
 * Under heavy download the chip can stop handing Rx transfers back for
 * good (not even beacons arrive; no USB error either).  Taking the
 * interface down and up cures it, so do the same here: when a running
 * interface completed no Rx transfer in RTWU_RXSTALL_WD watchdog periods
 * (2 s each), initialise the chip again.  wpa_supplicant or hostapd
 * then associate again as after a link loss.
 */
static void
rtwu_rx_stall_check(struct rtwu_softc *sc)
{
	u_int done = sc->sc_rxdone;

	if (done != sc->sc_rxseen || sc->sc_dead ||
	    !(sc->sc_flags & RTWU_FLAG_RUNNING)) {
		sc->sc_rxseen = done;
		sc->sc_rxidle = 0;
		return;
	}
	if (++sc->sc_rxidle < RTWU_RXSTALL_WD)
		return;
	sc->sc_rxidle = 0;
	sc->sc_ev_rxstall.ev_count++;
	device_printf(sc->sc_dev, "Rx stalled, reinitialising\n");
	/* not from here: rtwu_stop waits for sc_task, which runs this */
	if (!sc->sc_dying)
		usb_add_task(sc->sc_udev, &sc->sc_reset_task, USB_TASKQ_DRIVER);
}

static void
rtwu_reset_task(void *arg)
{
	struct rtwu_softc *sc = arg;
	struct ifnet *ifp = GET_IFP(sc);

	if (sc->sc_dying)
		return;
	IFNET_LOCK(ifp);
	if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) == (IFF_UP | IFF_RUNNING))
		(void)rtwu_init(ifp);
	IFNET_UNLOCK(ifp);
}

static void
rtwu_task(void *arg)
{
	struct rtwu_softc *sc = arg;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtwu_cmd cmd;
	struct sk_buff skb;
	struct rtwu_c2h *c2h;
	u_int pending;
	int s;

	while (rtwu_cmd_get(sc, &cmd)) {
		bool running = (sc->sc_flags & RTWU_FLAG_RUNNING) &&
		    !sc->sc_dead;

		switch (cmd.type) {
		case RTWU_CMD_NEWSTATE:
			if (running) {
				rtwu_newstate_task(sc, cmd.state, cmd.arg);
			} else {
				s = splnet();
				(void)(*sc->sc_newstate)(&sc->sc_ic,
				    cmd.state, cmd.arg);
				splx(s);
			}
			break;
		case RTWU_CMD_STA_ADD:
			if (running && sc->sc_ic.ic_state == IEEE80211_S_RUN &&
			    !((struct rtwu_node *)cmd.ni)->rn_zombie) {
				mutex_lock(&rtwdev->mutex);
				(void)rtwu_sta_register(sc,
				    (struct rtwu_node *)cmd.ni);
				mutex_unlock(&rtwdev->mutex);
			}
			break;
		case RTWU_CMD_KEY_SET:
		case RTWU_CMD_KEY_DEL:
			if (running)
				rtwu_key_task(sc, &cmd);
			break;
		case RTWU_CMD_BCN_UPDATE:
			if (running && sc->sc_bcn != NULL) {
				mutex_lock(&rtwdev->mutex);
				(void)rtwu_bcn_load(sc);
				mutex_unlock(&rtwdev->mutex);
			}
			break;
		}
		if (cmd.ni != NULL) {
			s = splnet();
			ieee80211_free_node(cmd.ni);
			splx(s);
		}
	}

	/* Firmware reports; rtw_fw_c2h_cmd_handle takes the mutex. */
	for (;;) {
		mutex_spin_enter(&sc->sc_cmd_mtx);
		if (sc->sc_c2h_queued == 0) {
			mutex_spin_exit(&sc->sc_cmd_mtx);
			break;
		}
		c2h = &sc->sc_c2h[sc->sc_c2h_next];
		mutex_spin_exit(&sc->sc_cmd_mtx);

		if ((sc->sc_flags & RTWU_FLAG_RUNNING) && c2h->len >= 2) {
			memset(&skb, 0, sizeof(skb));
			skb.data = c2h->buf;
			skb.len = c2h->len;
			*(u32 *)(void *)skb.cb = 0;	/* pkt_offset */
			rtw_fw_c2h_cmd_handle(rtwdev, &skb);
		}

		mutex_spin_enter(&sc->sc_cmd_mtx);
		sc->sc_c2h_next = (sc->sc_c2h_next + 1) % RTWU_C2H_COUNT;
		sc->sc_c2h_queued--;
		mutex_spin_exit(&sc->sc_cmd_mtx);
	}

	if (!TAILQ_EMPTY(&sc->sc_zombies)) {
		mutex_lock(&rtwdev->mutex);
		rtwu_free_zombies(sc, (sc->sc_flags & RTWU_FLAG_RUNNING) &&
		    !sc->sc_dead);
		mutex_unlock(&rtwdev->mutex);
	}

	mutex_spin_enter(&sc->sc_cmd_mtx);
	pending = sc->sc_pending;
	sc->sc_pending = 0;
	mutex_spin_exit(&sc->sc_cmd_mtx);
	if ((pending & RTWU_PEND_WATCHDOG) &&
	    (sc->sc_flags & RTWU_FLAG_RUNNING) && !sc->sc_dead)
		rtwu_watchdog_task(sc);
}

/*
 * Receive (from usb.c rtw_usb_rx_handler, rx.c rtw_rx_query_rx_desc).
 * USB softint context: no register access here.
 */
static void
rtwu_rx_c2h(struct rtwu_softc *sc, const uint8_t *p, unsigned int len)
{
	struct rtwu_c2h *c2h;
	bool ok = false;

	if (len > RTWU_C2H_MAXLEN)
		len = RTWU_C2H_MAXLEN;
	mutex_spin_enter(&sc->sc_cmd_mtx);
	if (sc->sc_c2h_queued < RTWU_C2H_COUNT) {
		c2h = &sc->sc_c2h[sc->sc_c2h_cur];
		memcpy(c2h->buf, p, len);
		c2h->len = len;
		sc->sc_c2h_cur = (sc->sc_c2h_cur + 1) % RTWU_C2H_COUNT;
		sc->sc_c2h_queued++;
		ok = true;
	}
	mutex_spin_exit(&sc->sc_cmd_mtx);
	sc->sc_ev_c2h.ev_count++;
	if (ok)
		rtwu_add_task(sc);
}

static void
rtwu_rx_frame(struct rtwu_softc *sc, const uint8_t *frame, int len,
    struct rtw_rx_pkt_stat *ps)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ifnet *ifp = GET_IFP(sc);
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct ieee80211_frame *wh;
	struct ieee80211_node *ni;
	struct rtwu_node *rn;
	struct mbuf *m;
	int s;

	if (len < (int)sizeof(struct ieee80211_frame_ack) || len > MCLBYTES) {
		sc->sc_ev_rxerr.ev_count++;
		if_statinc(ifp, if_ierrors);
		return;
	}
	MGETHDR(m, M_DONTWAIT, MT_DATA);
	if (m != NULL && len > (int)MHLEN) {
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
	memcpy(mtod(m, void *), frame, len);
	m->m_pkthdr.len = m->m_len = len;
	m_set_rcvif(m, ifp);
	wh = mtod(m, struct ieee80211_frame *);
	sc->sc_ev_rx.ev_count++;

	if ((wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK) ==
	    IEEE80211_FC0_TYPE_DATA &&
	    !IEEE80211_IS_MULTICAST(wh->i_addr1)) {
		rtwdev->stats.rx_cnt++;
		rtwdev->stats.rx_unicast += len;
	}

	s = splnet();
	if (__predict_false(sc->sc_drvbpf != NULL)) {
		struct rtwu_rx_radiotap_header *tap = &sc->sc_rxtap;
		static const uint8_t rates[] = {
			2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108
		};

		tap->wr_flags = 0;
		tap->wr_rate = ps->rate < 12 ? rates[ps->rate] :
		    0x80 | (ps->rate - 12);
		tap->wr_dbm_antsignal = (int8_t)ps->signal_power;
		tap->wr_chan_freq = htole16(ic->ic_curchan->ic_freq);
		tap->wr_chan_flags = htole16(ic->ic_curchan->ic_flags);
		bpf_mtap2(sc->sc_drvbpf, tap, sc->sc_rxtap_len, m, BPF_D_IN);
	}
	ni = ieee80211_find_rxnode(ic, (struct ieee80211_frame_min *)wh);
	rn = (struct rtwu_node *)ni;
	if (ps->phy_status && rn->rn_registered)
		ewma_rssi_add(&rn->rn_l.si.avg_rssi, ps->rssi);
	ieee80211_input(ic, m, ni, ps->rssi, 0);
	ieee80211_free_node(ni);
	splx(s);
}

static void
rtwu_rx_parse(struct rtwu_softc *sc, uint8_t *buf, int buflen)
{
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	const u32 desc_sz = rtwdev->chip->rx_pkt_desc_sz;
	struct rtw_rx_pkt_stat ps;
	u32 physt[PHY_STATUS_SIZE * 8 / 4];
	uint8_t *p = buf, *end = buf + buflen;
	u32 w0, w2, w3, pkt_offset, total;

	while (p + desc_sz <= end) {
		w0 = le32dec(p);
		w2 = le32dec(p + 8);
		w3 = le32dec(p + 12);

		memset(&ps, 0, sizeof(ps));
		ps.pkt_len = u32_get_bits(w0, RTW_RX_DESC_W0_PKT_LEN);
		ps.crc_err = u32_get_bits(w0, RTW_RX_DESC_W0_CRC32);
		ps.icv_err = u32_get_bits(w0, RTW_RX_DESC_W0_ICV_ERR);
		ps.drv_info_sz = u32_get_bits(w0, RTW_RX_DESC_W0_DRV_INFO_SIZE);
		ps.shift = u32_get_bits(w0, RTW_RX_DESC_W0_SHIFT);
		ps.phy_status = u32_get_bits(w0, RTW_RX_DESC_W0_PHYST);
		ps.is_c2h = u32_get_bits(w2, RTW_RX_DESC_W2_C2H);
		ps.rate = u32_get_bits(w3, RTW_RX_DESC_W3_RX_RATE);

		if (ps.drv_info_sz > PHY_STATUS_SIZE ||
		    ps.pkt_len == 0 || ps.pkt_len > RTWU_RXBUFSZ)
			break;		/* garbage: drop the rest */
		ps.drv_info_sz *= 8;
		pkt_offset = desc_sz + ps.drv_info_sz + ps.shift;
		total = pkt_offset + ps.pkt_len;
		if (p + total > end)
			break;

		if (ps.is_c2h) {
			rtwu_rx_c2h(sc, p + pkt_offset, ps.pkt_len);
		} else if (ps.crc_err || ps.icv_err ||
		    ps.rate >= DESC_RATE_MAX ||
		    ps.pkt_len <= IEEE80211_CRC_LEN) {
			sc->sc_ev_rxerr.ev_count++;
		} else {
			if (ps.phy_status && ps.drv_info_sz != 0) {
				/* aligned copy: the chip code reads words */
				memcpy(physt, p + desc_sz + ps.shift,
				    sizeof(physt));
				rtwdev->chip->ops->query_phy_status(rtwdev,
				    (u8 *)physt, &ps);
			} else {
				ps.phy_status = false;
			}
			/* the frame ends with the FCS (BIT_APP_FCS) */
			rtwu_rx_frame(sc, p + pkt_offset,
			    ps.pkt_len - IEEE80211_CRC_LEN, &ps);
		}
		p += roundup(total, 8);
	}
}

static void
rtwu_rx_start(struct rtwu_softc *sc, struct rtwu_rx_data *data)
{
	usbd_status err;

	usbd_setup_xfer(data->xfer, data, data->buf, RTWU_RXBUFSZ,
	    USBD_SHORT_XFER_OK, USBD_NO_TIMEOUT, rtwu_rxeof);
	err = usbd_transfer(data->xfer);
	if (err != USBD_IN_PROGRESS && err != USBD_NORMAL_COMPLETION)
		DPRINTF(sc, "could not start Rx transfer: %s\n",
		    usbd_errstr(err));
}

static void
rtwu_rxeof(struct usbd_xfer *xfer, void *priv, usbd_status status)
{
	struct rtwu_rx_data *data = priv;
	struct rtwu_softc *sc = data->sc;
	uint32_t len;

	if (__predict_false(status != USBD_NORMAL_COMPLETION)) {
		if (status == USBD_NOT_STARTED || status == USBD_CANCELLED)
			return;
		if (status == USBD_STALLED)
			usbd_clear_endpoint_stall_async(sc->sc_rx_pipe);
		/* a vanished device fails at once: do not spin */
		if (++sc->sc_rxerr >= RTWU_RXERR_MAX) {
			if (sc->sc_rxerr == RTWU_RXERR_MAX)
				device_printf(sc->sc_dev, "Rx stopped after "
				    "%d errors (%s)\n", RTWU_RXERR_MAX,
				    usbd_errstr(status));
			return;
		}
		goto resubmit;
	}
	sc->sc_rxerr = 0;
	sc->sc_rxdone++;
	usbd_get_xfer_status(xfer, NULL, NULL, &len, NULL);
	if (len >= 24 && (sc->sc_flags & RTWU_FLAG_RUNNING))
		rtwu_rx_parse(sc, data->buf, len);
resubmit:
	if ((sc->sc_flags & RTWU_FLAG_RUNNING) && !sc->sc_dying)
		rtwu_rx_start(sc, data);
}

/*
 * Transmit.
 */
static struct rtwu_tx_data *
rtwu_get_tx_data(struct rtwu_softc *sc, int ep)
{
	struct rtwu_tx_data *data;

	mutex_enter(&sc->sc_tx_mtx);
	data = TAILQ_FIRST(&sc->sc_tx_free[ep]);
	if (data != NULL) {
		TAILQ_REMOVE(&sc->sc_tx_free[ep], data, next);
		sc->sc_tx_inuse++;
	}
	mutex_exit(&sc->sc_tx_mtx);
	return data;
}

static void
rtwu_put_tx_data(struct rtwu_softc *sc, struct rtwu_tx_data *data)
{
	mutex_enter(&sc->sc_tx_mtx);
	TAILQ_INSERT_TAIL(&sc->sc_tx_free[data->ep], data, next);
	sc->sc_tx_inuse--;
	mutex_exit(&sc->sc_tx_mtx);
}

static bool
rtwu_tx_avail(struct rtwu_softc *sc)
{
	int ep_mg = sc->sc_qsel_to_ep[TX_DESC_QSEL_MGMT];
	int ep_be = sc->sc_qsel_to_ep[TX_DESC_QSEL_TID0];
	bool ok;

	mutex_enter(&sc->sc_tx_mtx);
	ok = !TAILQ_EMPTY(&sc->sc_tx_free[ep_mg]) &&
	    !TAILQ_EMPTY(&sc->sc_tx_free[ep_be]);
	mutex_exit(&sc->sc_tx_mtx);
	return ok;
}

static void
rtwu_txeof(struct usbd_xfer *xfer, void *priv, usbd_status status)
{
	struct rtwu_tx_data *data = priv;
	struct rtwu_softc *sc = data->sc;
	struct ifnet *ifp = GET_IFP(sc);
	int s;

	s = splnet();
	if (data->ni != NULL) {
		ieee80211_free_node(data->ni);
		data->ni = NULL;
	}
	rtwu_put_tx_data(sc, data);
	if (status != USBD_NORMAL_COMPLETION) {
		if (status == USBD_NOT_STARTED || status == USBD_CANCELLED) {
			splx(s);
			return;
		}
		if (status == USBD_STALLED)
			usbd_clear_endpoint_stall_async(sc->sc_tx_pipe[data->ep]);
		if_statinc(ifp, if_oerrors);
	} else {
		if_statinc(ifp, if_opackets);
	}
	if (sc->sc_tx_inuse == 0)
		sc->sc_tx_timer = 0;
	ifp->if_flags &= ~IFF_OACTIVE;
	rtwu_start(ifp);
	splx(s);
}

static int
rtwu_tx(struct rtwu_softc *sc, struct mbuf *m, struct ieee80211_node *ni)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtwu_node *rn = (struct rtwu_node *)ni;
	struct ieee80211_frame *wh;
	struct ieee80211_key *k = NULL;
	struct rtw_tx_pkt_info pi;
	struct rtwu_tx_data *data;
	uint8_t type;
	int len, ep;
	bool bmc;

	if (ni == NULL) {
		m_freem(m);
		return EINVAL;
	}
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
	bmc = IEEE80211_IS_MULTICAST(wh->i_addr1);

	memset(&pi, 0, sizeof(pi));
	pi.mac_id = sc->sc_lvif.rv.mac_id;
	if (type == IEEE80211_FC0_TYPE_DATA)
		pi.qsel = TX_DESC_QSEL_TID0;
	else
		pi.qsel = TX_DESC_QSEL_MGMT;
	if (type == IEEE80211_FC0_TYPE_DATA && !bmc && rn->rn_registered &&
	    ic->ic_fixed_rate == IEEE80211_FIXED_RATE_NONE) {
		/* the firmware's rate adaptation picks the rate */
		pi.mac_id = rn->rn_l.si.mac_id;
		pi.rate_id = rn->rn_l.si.rate_id;
	} else {
		int d = -1;

		if (type == IEEE80211_FC0_TYPE_DATA && !bmc &&
		    ic->ic_fixed_rate != IEEE80211_FIXED_RATE_NONE)
			d = rtwu_rate2desc(ic->ic_sup_rates[ic->ic_curmode].
			    rs_rates[ic->ic_fixed_rate]);
		if (rtwdev->hal.current_band_type == RTW_BAND_2G) {
			pi.rate_id = RTW_RATEID_B_20M;
			pi.rate = d >= 0 ? d : DESC_RATE1M;
		} else {
			pi.rate_id = RTW_RATEID_G;
			pi.rate = d >= DESC_RATE6M ? d : DESC_RATE6M;
		}
		if (d >= DESC_RATE6M)
			pi.rate_id = rtwdev->hal.current_band_type ==
			    RTW_BAND_2G ? RTW_RATEID_BG : RTW_RATEID_G;
		pi.use_rate = true;
		pi.dis_rate_fallback = true;
		if (!bmc && type == IEEE80211_FC0_TYPE_DATA &&
		    rn->rn_registered)
			pi.mac_id = rn->rn_l.si.mac_id;
	}
	if (k != NULL && (k->wk_flags & IEEE80211_KEY_SWCRYPT) == 0 &&
	    k->wk_cipher->ic_cipher == IEEE80211_CIPHER_AES_CCM)
		pi.sec_type = 0x03;
	pi.bmc = bmc;
	pi.seq = le16dec(wh->i_seq) >> IEEE80211_SEQ_SEQ_SHIFT;
	pi.offset = RTWU_TXDESC_SZ;
	pi.ls = true;

	len = m->m_pkthdr.len;
	if (len + RTWU_TXDESC_SZ > RTWU_TXBUFSZ) {
		m_freem(m);
		return EFBIG;
	}
	pi.tx_pkt_size = len;

	ep = sc->sc_qsel_to_ep[pi.qsel];
	data = rtwu_get_tx_data(sc, ep);
	if (data == NULL) {
		m_freem(m);
		return ENOBUFS;
	}
	memset(data->buf, 0, RTWU_TXDESC_SZ);
	m_copydata(m, 0, len, data->buf + RTWU_TXDESC_SZ);
	rtwu_fill_tx_desc(rtwdev, &pi, data->buf);

	if (__predict_false(sc->sc_drvbpf != NULL)) {
		struct rtwu_tx_radiotap_header *tap = &sc->sc_txtap;

		tap->wt_flags = 0;
		tap->wt_chan_freq = htole16(ic->ic_curchan->ic_freq);
		tap->wt_chan_flags = htole16(ic->ic_curchan->ic_flags);
		bpf_mtap2(sc->sc_drvbpf, tap, sc->sc_txtap_len, m, BPF_D_OUT);
	}
	if (type == IEEE80211_FC0_TYPE_DATA && !bmc) {
		rtwdev->stats.tx_cnt++;
		rtwdev->stats.tx_unicast += len;
	}
	m_freem(m);

	data->ni = ni;
	usbd_setup_xfer(data->xfer, data, data->buf, RTWU_TXDESC_SZ + len,
	    USBD_FORCE_SHORT_XFER, RTWU_TX_TIMEOUT, rtwu_txeof);
	if (usbd_transfer(data->xfer) != USBD_IN_PROGRESS) {
		data->ni = NULL;
		rtwu_put_tx_data(sc, data);
		return EIO;
	}
	sc->sc_ev_tx.ev_count++;
	return 0;
}

static void
rtwu_start(struct ifnet *ifp)
{
	struct rtwu_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ether_header *eh;
	struct ieee80211_node *ni;
	struct mbuf *m;

	if ((ifp->if_flags & (IFF_RUNNING | IFF_OACTIVE)) != IFF_RUNNING ||
	    sc->sc_dead)
		return;

	for (;;) {
		if (!rtwu_tx_avail(sc)) {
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
		if (rtwu_tx(sc, m, ni) != 0) {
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
rtwu_watchdog(struct ifnet *ifp)
{
	struct rtwu_softc *sc = ifp->if_softc;

	ifp->if_timer = 0;
	if (sc->sc_tx_timer > 0) {
		if (--sc->sc_tx_timer == 0) {
			device_printf(sc->sc_dev, "device timeout\n");
			if_statinc(ifp, if_oerrors);
			return;
		}
		ifp->if_timer = 1;
	}
	ieee80211_watchdog(&sc->sc_ic);
}

/*
 * Pipes and transfers.
 */
static int
rtwu_dma_mapping_to_ep(enum rtw_dma_mapping m)	/* from usb.c */
{
	switch (m) {
	case RTW_DMA_MAPPING_HIGH:
		return 0;
	case RTW_DMA_MAPPING_NORMAL:
		return 1;
	case RTW_DMA_MAPPING_LOW:
		return 2;
	case RTW_DMA_MAPPING_EXTRA:
		return 3;
	default:
		return -1;
	}
}

static int
rtwu_parse_endpoints(struct rtwu_softc *sc)	/* from usb.c rtw_usb_parse */
{
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	const struct rtw_rqpn *rqpn;
	usb_interface_descriptor_t *id;
	usb_endpoint_descriptor_t *ed;
	int i, q;

	id = usbd_get_interface_descriptor(sc->sc_iface);
	if (id == NULL)
		return EIO;
	for (i = 0; i < id->bNumEndpoints; i++) {
		ed = usbd_interface2endpoint_descriptor(sc->sc_iface, i);
		if (ed == NULL || UE_GET_XFERTYPE(ed->bmAttributes) != UE_BULK)
			continue;
		if (UE_GET_DIR(ed->bEndpointAddress) == UE_DIR_IN) {
			if (sc->sc_ep_in == 0)
				sc->sc_ep_in = ed->bEndpointAddress;
		} else if (sc->sc_nout < RTW_USB_EP_MAX) {
			sc->sc_ep_out[sc->sc_nout++] = ed->bEndpointAddress;
		}
	}
	if (sc->sc_ep_in == 0 || sc->sc_nout < 1) {
		aprint_error_dev(sc->sc_dev, "missing bulk endpoints "
		    "(in 0x%02x, %d out)\n", sc->sc_ep_in, sc->sc_nout);
		return EIO;
	}
	rtwdev->hci.bulkout_num = sc->sc_nout;
	rqpn = &rtwdev->chip->rqpn_table[sc->sc_nout];

	for (q = 0; q < TX_DESC_QSEL_MAX; q++)
		sc->sc_qsel_to_ep[q] = -1;
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID0] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_be);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID1] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_bk);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID2] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_bk);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID3] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_be);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID4] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_vi);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID5] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_vi);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID6] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_vo);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_TID7] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_vo);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_BEACON] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_hi);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_HIGH] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_hi);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_MGMT] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_mg);
	sc->sc_qsel_to_ep[TX_DESC_QSEL_H2C] =
	    rtwu_dma_mapping_to_ep(rqpn->dma_map_hi);
	for (q = 0; q < TX_DESC_QSEL_MAX; q++)
		if (sc->sc_qsel_to_ep[q] >= sc->sc_nout)
			sc->sc_qsel_to_ep[q] = -1;
	if (sc->sc_qsel_to_ep[TX_DESC_QSEL_TID0] < 0 ||
	    sc->sc_qsel_to_ep[TX_DESC_QSEL_MGMT] < 0 ||
	    sc->sc_qsel_to_ep[TX_DESC_QSEL_H2C] < 0 ||
	    sc->sc_qsel_to_ep[TX_DESC_QSEL_BEACON] < 0) {
		aprint_error_dev(sc->sc_dev, "bad queue to endpoint map\n");
		return EIO;
	}
	return 0;
}

static void
rtwu_close_pipes(struct rtwu_softc *sc)
{
	int i, j;

	if (sc->sc_rx_pipe != NULL)
		usbd_abort_pipe(sc->sc_rx_pipe);
	for (i = 0; i < RTW_USB_EP_MAX; i++)
		if (sc->sc_tx_pipe[i] != NULL)
			usbd_abort_pipe(sc->sc_tx_pipe[i]);

	for (i = 0; i < RTWU_RX_COUNT; i++)
		if (sc->sc_rx_data[i].xfer != NULL) {
			usbd_destroy_xfer(sc->sc_rx_data[i].xfer);
			sc->sc_rx_data[i].xfer = NULL;
		}
	for (i = 0; i < RTW_USB_EP_MAX; i++) {
		for (j = 0; j < RTWU_TX_COUNT; j++)
			if (sc->sc_tx_data[i][j].xfer != NULL) {
				usbd_destroy_xfer(sc->sc_tx_data[i][j].xfer);
				sc->sc_tx_data[i][j].xfer = NULL;
			}
		if (sc->sc_sync_xfer[i] != NULL) {
			usbd_destroy_xfer(sc->sc_sync_xfer[i]);
			sc->sc_sync_xfer[i] = NULL;
		}
		TAILQ_INIT(&sc->sc_tx_free[i]);
	}
	if (sc->sc_rx_pipe != NULL) {
		usbd_close_pipe(sc->sc_rx_pipe);
		sc->sc_rx_pipe = NULL;
	}
	for (i = 0; i < RTW_USB_EP_MAX; i++)
		if (sc->sc_tx_pipe[i] != NULL) {
			usbd_close_pipe(sc->sc_tx_pipe[i]);
			sc->sc_tx_pipe[i] = NULL;
		}
}

static int
rtwu_open_pipes(struct rtwu_softc *sc)
{
	bool need_tx[RTW_USB_EP_MAX], need_sync[RTW_USB_EP_MAX];
	struct rtwu_tx_data *data;
	int i, j, error;

	for (i = 0; i < RTW_USB_EP_MAX; i++) {
		need_tx[i] = need_sync[i] = false;
		TAILQ_INIT(&sc->sc_tx_free[i]);
	}
	need_tx[sc->sc_qsel_to_ep[TX_DESC_QSEL_TID0]] = true;
	need_tx[sc->sc_qsel_to_ep[TX_DESC_QSEL_MGMT]] = true;
	need_sync[sc->sc_qsel_to_ep[TX_DESC_QSEL_H2C]] = true;
	need_sync[sc->sc_qsel_to_ep[TX_DESC_QSEL_BEACON]] = true;

	error = usbd_open_pipe(sc->sc_iface, sc->sc_ep_in, USBD_EXCLUSIVE_USE,
	    &sc->sc_rx_pipe);
	if (error != 0)
		goto fail;
	for (i = 0; i < RTWU_RX_COUNT; i++) {
		sc->sc_rx_data[i].sc = sc;
		error = usbd_create_xfer(sc->sc_rx_pipe, RTWU_RXBUFSZ,
		    0, 0, &sc->sc_rx_data[i].xfer);
		if (error != 0)
			goto fail;
		sc->sc_rx_data[i].buf = usbd_get_buffer(sc->sc_rx_data[i].xfer);
	}
	for (i = 0; i < sc->sc_nout; i++) {
		if (!need_tx[i] && !need_sync[i])
			continue;
		error = usbd_open_pipe(sc->sc_iface, sc->sc_ep_out[i],
		    USBD_EXCLUSIVE_USE, &sc->sc_tx_pipe[i]);
		if (error != 0)
			goto fail;
		for (j = 0; need_tx[i] && j < RTWU_TX_COUNT; j++) {
			data = &sc->sc_tx_data[i][j];
			data->sc = sc;
			data->ep = i;
			error = usbd_create_xfer(sc->sc_tx_pipe[i],
			    RTWU_TXBUFSZ, USBD_FORCE_SHORT_XFER, 0,
			    &data->xfer);
			if (error != 0)
				goto fail;
			data->buf = usbd_get_buffer(data->xfer);
			TAILQ_INSERT_TAIL(&sc->sc_tx_free[i], data, next);
		}
		if (need_sync[i]) {
			error = usbd_create_xfer(sc->sc_tx_pipe[i],
			    RTWU_SYNCBUFSZ, USBD_FORCE_SHORT_XFER, 0,
			    &sc->sc_sync_xfer[i]);
			if (error != 0)
				goto fail;
			sc->sc_sync_buf[i] = usbd_get_buffer(sc->sc_sync_xfer[i]);
		}
	}
	return 0;
fail:
	aprint_error_dev(sc->sc_dev, "could not open pipes (%d)\n", error);
	rtwu_close_pipes(sc);
	return EIO;
}

/*
 * Interface up / down.
 */
static int
rtwu_init(struct ifnet *ifp)
{
	struct rtwu_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	struct rtw_vif *rv = &sc->sc_lvif.rv;
	int i, ret;

	if (sc->sc_dying || !(sc->sc_flags & RTWU_FLAG_ATTACHED))
		return ENXIO;
	rtwu_stop(ifp, 0);

	/* a dead chip gets another chance at every ifconfig up */
	sc->sc_dead = false;
	sc->sc_ioerr = 0;
	sc->sc_rxerr = 0;

	IEEE80211_ADDR_COPY(ic->ic_myaddr, CLLADDR(ifp->if_sadl));

	mutex_lock(&rtwdev->mutex);
	ret = rtw_power_on(rtwdev);
	if (ret) {
		mutex_unlock(&rtwdev->mutex);
		device_printf(sc->sc_dev, "power on failed (%d)\n", ret);
		goto fail;
	}
	sc->sc_flags |= RTWU_FLAG_POWERED;

	/* rtw_core_start */
	rtw_sec_enable_sec_engine(rtwdev);
	rtwdev->lps_conf.deep_mode = LPS_DEEP_MODE_NONE;
	rtw_write32(rtwdev, REG_RCR, rtwdev->hal.rcr);
	set_bit(RTW_FLAG_RUNNING, rtwdev->flags);

	/* rtw_ops_add_interface: port 0 */
	memset(rv, 0, sizeof(*rv));
	INIT_LIST_HEAD(&rv->rsvd_page_list);
	rv->mac_id = rtw_acquire_macid(rtwdev);
	rv->port = 0;
	set_bit(0, rtwdev->hw_port);
	rv->conf = &rtwu_vif_port0;
	IEEE80211_ADDR_COPY(rv->mac_addr, ic->ic_myaddr);
	IEEE80211_ADDR_COPY(sc->sc_lvif.vif.addr, ic->ic_myaddr);
	switch (ic->ic_opmode) {
	case IEEE80211_M_HOSTAP:
		sc->sc_lvif.vif.type = NL80211_IFTYPE_AP;
		rv->net_type = RTW_NET_AP_MODE;
		rv->bcn_ctrl = BIT_EN_BCN_FUNCTION | BIT_DIS_TSF_UDT;
		break;
	default:
		sc->sc_lvif.vif.type = NL80211_IFTYPE_STATION;
		rv->net_type = RTW_NET_NO_LINK;
		rv->bcn_ctrl = BIT_EN_BCN_FUNCTION;
		break;
	}
	rtw_vif_port_config(rtwdev, rv,
	    PORT_SET_MAC_ADDR | PORT_SET_NET_TYPE | PORT_SET_BCN_CTRL);
	for (i = 0; i < IEEE80211_NUM_ACS; i++)
		rv->tx_params[i].aifs = 2;

	rtwu_set_chan(sc, ic->ic_curchan);
	mutex_unlock(&rtwdev->mutex);

	if (sc->sc_dead) {
		ret = EIO;
		goto fail;
	}

	sc->sc_flags |= RTWU_FLAG_RUNNING;
	for (i = 0; i < RTWU_RX_COUNT; i++)
		rtwu_rx_start(sc, &sc->sc_rx_data[i]);
	ifp->if_flags &= ~IFF_OACTIVE;
	ifp->if_flags |= IFF_RUNNING;
	callout_schedule(&sc->sc_wd_to, mstohz(2000));
	DPRINTF(sc, "init: running, channel %u\n",
	    rtwdev->hal.current_channel);

	if (ic->ic_opmode == IEEE80211_M_MONITOR)
		ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
	else
		ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
	return 0;

fail:
	rtwu_stop(ifp, 1);
	return ret < 0 ? -ret : (ret ? ret : EIO);
}

static void
rtwu_stop(struct ifnet *ifp, int disable)
{
	struct rtwu_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	int i, s;

	if (!(sc->sc_flags & RTWU_FLAG_ATTACHED))
		return;
	sc->sc_tx_timer = 0;
	ifp->if_timer = 0;
	ifp->if_flags &= ~(IFF_RUNNING | IFF_OACTIVE);
	sc->sc_flags &= ~RTWU_FLAG_RUNNING;
	callout_stop(&sc->sc_scan_to);
	callout_stop(&sc->sc_wd_to);

	/* net80211 to INIT now, without the chip */
	s = splnet();
	rtwu_cmd_flush(sc);
	(void)(*sc->sc_newstate)(ic, IEEE80211_S_INIT, -1);
	splx(s);

	usb_rem_task_wait(sc->sc_udev, &sc->sc_task, USB_TASKQ_DRIVER, NULL);

	/* Cancel transfers; their callbacks see !RUNNING. */
	if (sc->sc_rx_pipe != NULL)
		usbd_abort_pipe(sc->sc_rx_pipe);
	for (i = 0; i < RTW_USB_EP_MAX; i++)
		if (sc->sc_tx_pipe[i] != NULL)
			usbd_abort_pipe(sc->sc_tx_pipe[i]);

	mutex_lock(&rtwdev->mutex);
	rtwu_sta_deregister_all(sc, false);
	rtwu_free_zombies(sc, false);
	s = splnet();
	if (sc->sc_bcn != NULL) {
		m_freem(sc->sc_bcn);
		sc->sc_bcn = NULL;
	}
	splx(s);
	if (sc->sc_flags & RTWU_FLAG_POWERED) {
		clear_bit(RTW_FLAG_RUNNING, rtwdev->flags);
		clear_bit(RTW_FLAG_FW_RUNNING, rtwdev->flags);
		clear_bit(RTW_FLAG_SCANNING, rtwdev->flags);
		bitmap_zero(rtwdev->mac_id_map, RTW_MAX_MAC_ID_NUM);
		bitmap_zero(rtwdev->hw_port, RTW_PORT_NUM);
		rtwdev->ap_active = false;
		rtwdev->sta_cnt = 0;
		if (!sc->sc_dead && !sc->sc_dying)
			rtw_power_off(rtwdev);
		sc->sc_flags &= ~RTWU_FLAG_POWERED;
	}
	mutex_unlock(&rtwdev->mutex);
}

static int
rtwu_media_change(struct ifnet *ifp)
{
	int error;

	error = ieee80211_media_change(ifp);
	if (error != ENETRESET)
		return error;
	if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
	    (IFF_UP | IFF_RUNNING))
		error = rtwu_init(ifp);
	else
		error = 0;
	return error;
}

static int
rtwu_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	struct rtwu_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	int s, error = 0;

	if (sc->sc_dying)
		return EIO;
	s = splnet();
	switch (cmd) {
	case SIOCSIFFLAGS:
		if ((error = ifioctl_common(ifp, cmd, data)) != 0)
			break;
		switch (ifp->if_flags & (IFF_UP | IFF_RUNNING)) {
		case IFF_UP:
			error = rtwu_init(ifp);
			if (error != 0)
				ifp->if_flags &= ~IFF_UP;
			break;
		case IFF_RUNNING:
			rtwu_stop(ifp, 1);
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
	default:
		error = ieee80211_ioctl(ic, cmd, data);
		break;
	}
	if (error == ENETRESET) {
		error = 0;
		if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
		    (IFF_UP | IFF_RUNNING))
			error = rtwu_init(ifp);
	}
	splx(s);
	return error;
}

static int
rtwu_reset(struct ifnet *ifp)
{
	return ENETRESET;
}

/*
 * Autoconfiguration.
 */
static int
rtwu_match(device_t parent, cfdata_t match, void *aux)
{
	struct usb_attach_arg *uaa = aux;
	size_t i;

	for (i = 0; i < __arraycount(rtwu_devs); i++)
		if (uaa->uaa_vendor == rtwu_devs[i].vendor &&
		    uaa->uaa_product == rtwu_devs[i].product)
			return UMATCH_VENDOR_PRODUCT;
	return UMATCH_NONE;
}

static int
rtwu_sysctl_dbgmask(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	int v = (int)rtw_debug_mask, error;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	rtw_debug_mask = (unsigned int)v;
	return 0;
}

static void
rtwu_sysctl_attach(struct rtwu_softc *sc)
{
	const struct sysctlnode *rnode;

	if (sysctl_createv(&sc->sc_sysctllog, 0, NULL, &rnode, 0,
	    CTLTYPE_NODE, device_xname(sc->sc_dev),
	    SYSCTL_DESCR("rtwu controls"), NULL, 0, NULL, 0,
	    CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(&sc->sc_sysctllog, 0, &rnode, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "debug", SYSCTL_DESCR("print init steps and states"),
	    NULL, 0, &sc->sc_debug, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &rnode, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "hwcrypt",
	    SYSCTL_DESCR("CCMP pairwise keys in hardware (new keys)"),
	    NULL, 0, &sc->sc_hwcrypt, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(&sc->sc_sysctllog, 0, &rnode, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_INT, "rtw_debug_mask",
	    SYSCTL_DESCR("rtw88 debug mask (RTW_DBG_*, all rtwu devices)"),
	    rtwu_sysctl_dbgmask, 0, NULL, 0, CTL_CREATE, CTL_EOL);
}

static void
rtwu_add_channels(struct ieee80211com *ic, bool band5)
{
	/* 5 GHz: UNII-1, UNII-2 (DFS), UNII-2e (DFS), UNII-3 */
	static const uint8_t chan5[] = {
		36, 40, 44, 48, 52, 56, 60, 64,
		100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140,
		149, 153, 157, 161, 165,
	};
	size_t i;
	u_int c;

	for (c = 1; c <= 13; c++) {
		ic->ic_channels[c].ic_freq =
		    ieee80211_ieee2mhz(c, IEEE80211_CHAN_2GHZ);
		ic->ic_channels[c].ic_flags =
		    IEEE80211_CHAN_CCK | IEEE80211_CHAN_OFDM |
		    IEEE80211_CHAN_DYN | IEEE80211_CHAN_2GHZ;
	}
	if (!band5)
		return;
	for (i = 0; i < __arraycount(chan5); i++) {
		c = chan5[i];
		ic->ic_channels[c].ic_freq =
		    ieee80211_ieee2mhz(c, IEEE80211_CHAN_5GHZ);
		ic->ic_channels[c].ic_flags = IEEE80211_CHAN_A;
		if ((c >= 52 && c <= 64) || (c >= 100 && c <= 140))
			ic->ic_channels[c].ic_flags |= IEEE80211_CHAN_PASSIVE;
	}
}

static void
rtwu_attach(device_t parent, device_t self, void *aux)
{
	struct rtwu_softc *sc = device_private(self);
	struct usb_attach_arg *uaa = aux;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ifnet *ifp = GET_IFP(sc);
	struct rtw_dev *rtwdev;
	struct rtw_fw_state *fw;
	char *devinfop;
	usbd_status uerr;
	int i, ret;

	sc->sc_dev = self;
	sc->sc_udev = uaa->uaa_device;
	sc->sc_debug = rtwu_debug_default;
	sc->sc_hwcrypt = 1;

	aprint_naive("\n");
	aprint_normal("\n");
	devinfop = usbd_devinfo_alloc(sc->sc_udev, 0);
	aprint_normal_dev(self, "%s\n", devinfop);
	usbd_devinfo_free(devinfop);

	mutex_init(&sc->sc_tx_mtx, MUTEX_DEFAULT, IPL_NONE);
	mutex_init(&sc->sc_sync_mtx, MUTEX_DEFAULT, IPL_NONE);
	mutex_init(&sc->sc_cmd_mtx, MUTEX_DEFAULT, IPL_NET);
	TAILQ_INIT(&sc->sc_zombies);
	for (i = 0; i < RTW_USB_EP_MAX; i++)
		TAILQ_INIT(&sc->sc_tx_free[i]);
	usb_init_task(&sc->sc_task, rtwu_task, sc, 0);
	usb_init_task(&sc->sc_reset_task, rtwu_reset_task, sc, 0);
	callout_init(&sc->sc_scan_to, 0);
	callout_setfunc(&sc->sc_scan_to, rtwu_next_scan, sc);
	callout_init(&sc->sc_wd_to, 0);
	callout_setfunc(&sc->sc_wd_to, rtwu_watchdog_to, sc);

	uerr = usbd_set_config_no(sc->sc_udev, 1, 0);
	if (uerr != 0) {
		aprint_error_dev(self, "failed to set configuration: %s\n",
		    usbd_errstr(uerr));
		goto fail;
	}
	uerr = usbd_device2interface_handle(sc->sc_udev, 0, &sc->sc_iface);
	if (uerr != 0) {
		aprint_error_dev(self, "could not get interface handle\n");
		goto fail;
	}

	/* rtw_dev with our softc pointer in priv[] (the "hci data") */
	sc->sc_rtwdev_size = sizeof(struct rtw_dev) + sizeof(void *);
	sc->sc_rtwdev = rtwdev = kmem_zalloc(sc->sc_rtwdev_size, KM_SLEEP);
	*(struct rtwu_softc **)(void *)rtwdev->priv = sc;
	sc->sc_hw.priv = sc;
	sc->sc_hw.queues = IEEE80211_NUM_ACS;
	rtwdev->hw = &sc->sc_hw;
	rtwdev->dev = self;
	rtwdev->chip = &rtw8822b_hw_spec;
	rtwdev->hci.ops = &rtwu_hci_ops;
	rtwdev->hci.type = RTW_HCI_TYPE_USB;

	/* rtw_core_init */
	INIT_LIST_HEAD(&rtwdev->rsvd_page_list);
	INIT_LIST_HEAD(&rtwdev->txqs);
	rtw_mutex_init(&rtwdev->mutex);
	rtw_mutex_init(&rtwdev->hal.tx_power_mutex);
	init_completion(&rtwdev->lps_leave_check);
	init_completion(&rtwdev->fw_scan_density);
	rtwdev->sec.total_cam_num = 32;
	rtwdev->hal.current_channel = 1;
	rtwdev->dm_info.fix_rate = U8_MAX;
	ewma_tp_init(&rtwdev->stats.tx_ewma_tp);
	ewma_tp_init(&rtwdev->stats.rx_ewma_tp);
	for (i = 0; i < RTW_EVM_NUM; i++)
		ewma_evm_init(&rtwdev->dm_info.ewma_evm[i]);
	for (i = 0; i < RTW_SNR_NUM; i++)
		ewma_snr_init(&rtwdev->dm_info.ewma_snr[i]);
	rtwdev->hal.rcr = BIT_APP_FCS | BIT_APP_MIC | BIT_APP_ICV |
	    BIT_PKTCTL_DLEN | BIT_HTC_LOC_CTRL | BIT_APP_PHYSTS |
	    BIT_AB | BIT_AM | BIT_APM;
	rtwdev->regd.regulatory = &rtw_netbsd_regd_etsi;
	rtwdev->regd.state = RTW_REGD_STATE_PROGRAMMED;

	/* built-in firmware */
	fw = &rtwdev->fw;
	sc->sc_fw.data = rtw8822b_fw;
	sc->sc_fw.size = rtw8822b_fw_size;
	fw->firmware = &sc->sc_fw;
	fw->rtwdev = rtwdev;
	fw->type = RTW_NORMAL_FW;
	if (rtw8822b_fw_size < FW_HDR_SIZE) {
		aprint_error_dev(self, "firmware image too small\n");
		goto fail;
	}
	rtwu_update_fw_info(rtwdev);

	if (rtwu_parse_endpoints(sc) != 0 || rtwu_open_pipes(sc) != 0)
		goto fail;

	mutex_lock(&rtwdev->mutex);
	ret = rtwu_chip_parameter_setup(rtwdev);
	DPRINTF(sc, "attach: chip parameters: %d\n", ret);
	if (ret == 0)
		ret = rtwu_chip_efuse_info_setup(rtwdev);
	if (ret == 0)
		ret = rtwu_chip_board_info_setup(rtwdev);
	if (ret == 0) {
		rtwu_usb_phy_cfg(rtwdev, false);
		rtwu_usb_phy_cfg(rtwdev, true);
	}
	mutex_unlock(&rtwdev->mutex);
	if (ret != 0 || sc->sc_dead) {
		aprint_error_dev(self, "chip setup failed (%d%s)\n", ret,
		    sc->sc_dead ? ", device not responding" : "");
		goto fail;
	}

	IEEE80211_ADDR_COPY(ic->ic_myaddr, rtwdev->efuse.addr);
	aprint_normal_dev(self, "RTL8822B cut %c, %s, rfe %u, address %s, "
	    "firmware %u.%u.%u (H2C %u), %d/%d bulk out/in, %s\n",
	    'A' + rtwdev->hal.cut_version,
	    rtwdev->hal.rf_type == RF_2T2R ? "2T2R" : "1T1R",
	    rtwdev->efuse.rfe_option, ether_sprintf(ic->ic_myaddr),
	    rtwdev->fw.version, rtwdev->fw.sub_version, rtwdev->fw.sub_index,
	    rtwdev->fw.h2c_version, sc->sc_nout, 1,
	    sc->sc_udev->ud_speed == USB_SPEED_HIGH ? "USB 2.0 high speed" :
	    "not high speed");

	sc->sc_bcnbuf = kmem_alloc(RTWU_BCN_MAXLEN, KM_SLEEP);

	ic->ic_ifp = ifp;
	ic->ic_phytype = IEEE80211_T_OFDM;
	ic->ic_opmode = IEEE80211_M_STA;
	ic->ic_state = IEEE80211_S_INIT;
	ic->ic_caps =
	    IEEE80211_C_HOSTAP |
	    IEEE80211_C_SHPREAMBLE |
	    IEEE80211_C_SHSLOT |
	    IEEE80211_C_WPA |
	    IEEE80211_C_AES_CCM;	/* pairwise keys in the CAM, optional */
	ic->ic_sup_rates[IEEE80211_MODE_11B] = ieee80211_std_rateset_11b;
	ic->ic_sup_rates[IEEE80211_MODE_11G] = ieee80211_std_rateset_11g;
	if (rtwdev->chip->band & RTW_BAND_5G)
		ic->ic_sup_rates[IEEE80211_MODE_11A] =
		    ieee80211_std_rateset_11a;
	rtwu_add_channels(ic, (rtwdev->chip->band & RTW_BAND_5G) != 0);

	ifp->if_softc = sc;
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_init = rtwu_init;
	ifp->if_ioctl = rtwu_ioctl;
	ifp->if_start = rtwu_start;
	ifp->if_watchdog = rtwu_watchdog;
	IFQ_SET_READY(&ifp->if_snd);
	memcpy(ifp->if_xname, device_xname(self), IFNAMSIZ);

	if_initialize(ifp);
	ieee80211_ifattach(ic);
	ifp->if_percpuq = if_percpuq_create(ifp);
	if_register(ifp);

	ic->ic_newassoc = rtwu_newassoc;
	ic->ic_reset = rtwu_reset;
	ic->ic_crypto.cs_key_alloc = rtwu_key_alloc;
	ic->ic_crypto.cs_key_delete = rtwu_key_delete;
	ic->ic_crypto.cs_key_set = rtwu_key_set;
	sc->sc_newstate = ic->ic_newstate;
	ic->ic_newstate = rtwu_newstate;
	/* before ieee80211_media_init: it allocates ic_bss */
	sc->sc_node_alloc = ic->ic_node_alloc;
	ic->ic_node_alloc = rtwu_node_alloc;
	sc->sc_node_free = ic->ic_node_free;
	ic->ic_node_free = rtwu_node_free;
	sc->sc_set_tim = ic->ic_set_tim;
	ic->ic_set_tim = rtwu_set_tim;
	/*
	 * The default ifmedia lock is a spin mutex held across
	 * rtwu_media_change, which sleeps on USB I/O: use an adaptive one.
	 */
	mutex_init(&sc->sc_media_mtx, MUTEX_DEFAULT, IPL_NONE);
	ieee80211_media_init_with_lock(ic, rtwu_media_change,
	    ieee80211_media_status, &sc->sc_media_mtx);

	bpf_attach2(ifp, DLT_IEEE802_11_RADIO,
	    sizeof(struct ieee80211_frame) + IEEE80211_RADIOTAP_HDRLEN,
	    &sc->sc_drvbpf);
	sc->sc_rxtap_len = sizeof(sc->sc_rxtapu);
	sc->sc_rxtap.wr_ihdr.it_len = htole16(sc->sc_rxtap_len);
	sc->sc_rxtap.wr_ihdr.it_present = htole32(RTWU_RX_RADIOTAP_PRESENT);
	sc->sc_txtap_len = sizeof(sc->sc_txtapu);
	sc->sc_txtap.wt_ihdr.it_len = htole16(sc->sc_txtap_len);
	sc->sc_txtap.wt_ihdr.it_present = htole32(RTWU_TX_RADIOTAP_PRESENT);

	evcnt_attach_dynamic(&sc->sc_ev_rx, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "rx");
	evcnt_attach_dynamic(&sc->sc_ev_rxerr, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "rx errors");
	evcnt_attach_dynamic(&sc->sc_ev_rxstall, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "rx stall resets");
	evcnt_attach_dynamic(&sc->sc_ev_tx, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "tx");
	evcnt_attach_dynamic(&sc->sc_ev_c2h, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "firmware reports");
	evcnt_attach_dynamic(&sc->sc_ev_bcn, EVCNT_TYPE_MISC, NULL,
	    device_xname(self), "beacon loads");

	ieee80211_announce(ic);
	rtwu_sysctl_attach(sc);
	usbd_add_drv_event(USB_EVENT_DRIVER_ATTACH, sc->sc_udev, sc->sc_dev);
	if (!pmf_device_register(self, NULL, NULL))
		aprint_error_dev(self, "couldn't establish power handler\n");
	sc->sc_flags |= RTWU_FLAG_ATTACHED;
	return;

fail:
	aprint_error_dev(self, "attach failed, device left unused\n");
	sc->sc_dying = true;
	rtwu_close_pipes(sc);
}

static int
rtwu_detach(device_t self, int flags)
{
	struct rtwu_softc *sc = device_private(self);
	struct ifnet *ifp = GET_IFP(sc);
	struct rtw_dev *rtwdev = sc->sc_rtwdev;
	int s;

	pmf_device_deregister(self);
	callout_halt(&sc->sc_scan_to, NULL);
	callout_halt(&sc->sc_wd_to, NULL);

	if (sc->sc_flags & RTWU_FLAG_ATTACHED) {
		s = splnet();
		rtwu_stop(ifp, 1);
		splx(s);
		sc->sc_dying = true;
		usb_rem_task_wait(sc->sc_udev, &sc->sc_reset_task,
		    USB_TASKQ_DRIVER, NULL);
		usb_rem_task_wait(sc->sc_udev, &sc->sc_task, USB_TASKQ_DRIVER,
		    NULL);
		if (sc->sc_sysctllog != NULL)
			sysctl_teardown(&sc->sc_sysctllog);
		evcnt_detach(&sc->sc_ev_rx);
		evcnt_detach(&sc->sc_ev_rxerr);
		evcnt_detach(&sc->sc_ev_rxstall);
		evcnt_detach(&sc->sc_ev_tx);
		evcnt_detach(&sc->sc_ev_c2h);
		evcnt_detach(&sc->sc_ev_bcn);
		bpf_detach(ifp);
		ieee80211_ifdetach(&sc->sc_ic);
		if_detach(ifp);
		mutex_destroy(&sc->sc_media_mtx);
		usbd_add_drv_event(USB_EVENT_DRIVER_DETACH, sc->sc_udev,
		    sc->sc_dev);
	}
	sc->sc_dying = true;
	usb_rem_task_wait(sc->sc_udev, &sc->sc_task, USB_TASKQ_DRIVER, NULL);
	rtwu_close_pipes(sc);

	if (sc->sc_bcnbuf != NULL)
		kmem_free(sc->sc_bcnbuf, RTWU_BCN_MAXLEN);
	if (rtwdev != NULL) {
		destroy_completion(&rtwdev->lps_leave_check);
		destroy_completion(&rtwdev->fw_scan_density);
		rtw_mutex_destroy(&rtwdev->hal.tx_power_mutex);
		rtw_mutex_destroy(&rtwdev->mutex);
		kmem_free(rtwdev, sc->sc_rtwdev_size);
		sc->sc_rtwdev = NULL;
	}
	callout_destroy(&sc->sc_scan_to);
	callout_destroy(&sc->sc_wd_to);
	mutex_destroy(&sc->sc_cmd_mtx);
	mutex_destroy(&sc->sc_sync_mtx);
	mutex_destroy(&sc->sc_tx_mtx);
	return 0;
}

static int
rtwu_activate(device_t self, enum devact act)
{
	struct rtwu_softc *sc = device_private(self);

	switch (act) {
	case DVACT_DEACTIVATE:
		sc->sc_dying = true;
		if (sc->sc_flags & RTWU_FLAG_ATTACHED)
			if_deactivate(GET_IFP(sc));
		return 0;
	default:
		return EOPNOTSUPP;
	}
}
