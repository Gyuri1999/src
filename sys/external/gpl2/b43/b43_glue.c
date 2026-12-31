/*	$NetBSD$	*/

/*
 * bnw(4): glue between the NetBSD driver and the imported Linux b43 PHY
 * code.  The MAC helper functions, the PMU PLL code and the SPROM parser
 * are cut unchanged from Linux (dist/gen-*.c, GPL-2.0); the rest of this
 * file follows b43's main.c.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#define	BNW_DEBUG

#include "b43_compat.h"
#include "b43.h"
#include "main.h"
#include "phy_n.h"
#include "tables_nphy.h"
#include "bnw_phy.h"

#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wmissing-prototypes"
#pragma GCC diagnostic ignored "-Wpointer-arith"
#pragma GCC diagnostic ignored "-Wcast-qual"

int	bnw_nphy_txcal(struct b43_wldev *, bool);	/* b43_phy_n.c */
int	bnw_nphy_rxgain(struct b43_wldev *, int);
int	bnw_nphy_txset(struct b43_wldev *, int);
int	bnw_nphy_rxset(struct b43_wldev *, int, u16, u16, bool);
int	bnw_nphy_rxshow(struct b43_wldev *, char *, size_t);

struct bnw_phy {
	struct b43_wldev	wldev;
	struct b43_wl		wl;
	struct b43_bus_dev	busdev;
	struct bcma_bus		bus;
	struct ieee80211_hw	hw;
	struct ieee80211_channel chans[14];
	const char		*name;
	void			*sc;
	uint8_t			macaddr[6];
};

#define	b43_phy_name(dev, type)	((type) == B43_PHYTYPE_N ? "N" : "?")

/* ---- Linux helpers ---- */

bool
b43_compat_warn_on(bool cond, const char *file, int line)
{
	if (cond)
		printf("bnw: warning at %s:%d\n", file, line);
	return cond;
}

/* set once the interface runs: channel changes come from callouts */
static bool bnw_compat_nosleep;

void
b43_compat_msleep(unsigned int ms)
{
	if (cold || ms < 2 || bnw_compat_nosleep)
		DELAY(ms * 1000);
	else
		kpause("bnwphy", false, mstohz(ms) + 1, NULL);
}

void
b43_compat_queue_work(struct work_struct *work)
{
	/* TX power adjustment is not scheduled yet */
}

unsigned long
int_sqrt(unsigned long x)
{
	unsigned long b, m, y = 0;

	if (x <= 1)
		return x;
	m = 1UL << ((sizeof(x) * 8 - 2) & ~1UL);
	while (m > x)
		m >>= 2;
	while (m != 0) {
		b = y + m;
		y >>= 1;
		if (x >= b) {
			x -= b;
			y += m;
		}
		m >>= 2;
	}
	return y;
}

enum nl80211_channel_type
cfg80211_get_chandef_type(const struct cfg80211_chan_def *chandef)
{
	switch (chandef->width) {
	case NL80211_CHAN_WIDTH_20_NOHT:
		return NL80211_CHAN_NO_HT;
	case NL80211_CHAN_WIDTH_20:
		return NL80211_CHAN_HT20;
	case NL80211_CHAN_WIDTH_40:
		if (chandef->center_freq1 > chandef->chan->center_freq)
			return NL80211_CHAN_HT40PLUS;
		return NL80211_CHAN_HT40MINUS;
	}
	return NL80211_CHAN_NO_HT;
}

static void
b43_vprint(struct b43_wl *wl, const char *level, const char *fmt, va_list ap)
{
	struct bnw_phy *bp = wl->bnw;

	printf("%s: %s", bp->name, level);
	vprintf(fmt, ap);
}

void
b43info(struct b43_wl *wl, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	b43_vprint(wl, "", fmt, ap);
	va_end(ap);
}

void
b43err(struct b43_wl *wl, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	b43_vprint(wl, "error: ", fmt, ap);
	va_end(ap);
}

void
b43warn(struct b43_wl *wl, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	b43_vprint(wl, "warning: ", fmt, ap);
	va_end(ap);
}

void
b43dbg(struct b43_wl *wl, const char *fmt, ...)
{
#ifdef BNW_DEBUG
	va_list ap;

	va_start(ap, fmt);
	b43_vprint(wl, "debug: ", fmt, ap);
	va_end(ap);
#endif
}

/* ---- register access ---- */

u16
b43_read16(struct b43_wldev *dev, u16 offset)
{
	return bnw_reg_read2(dev->wl->bnw_sc, offset);
}

void
b43_write16(struct b43_wldev *dev, u16 offset, u16 value)
{
	bnw_reg_write2(dev->wl->bnw_sc, offset, value);
}

u32
b43_read32(struct b43_wldev *dev, u16 offset)
{
	return bnw_reg_read4(dev->wl->bnw_sc, offset);
}

void
b43_write32(struct b43_wldev *dev, u16 offset, u32 value)
{
	bnw_reg_write4(dev->wl->bnw_sc, offset, value);
}

u32
bcma_read32(struct bcma_device *core, u16 offset)
{
	return bnw_bp_read4(core->bus->bnw_sc, core->addr + offset);
}

void
bcma_write32(struct bcma_device *core, u16 offset, u32 value)
{
	bnw_bp_write4(core->bus->bnw_sc, core->addr + offset, value);
}

u32
bcma_aread32(struct bcma_device *core, u16 offset)
{
	return bnw_bp_read4(core->bus->bnw_sc, core->wrap + offset);
}

void
bcma_awrite32(struct bcma_device *core, u16 offset, u32 value)
{
	bnw_bp_write4(core->bus->bnw_sc, core->wrap + offset, value);
}

u32
bcma_chipco_gpio_control(struct bcma_drv_cc *cc, u32 mask, u32 value)
{
	bcma_cc_maskset32(cc, BCMA_CC_GPIOCTL, ~mask, value);
	return bcma_cc_read32(cc, BCMA_CC_GPIOCTL);
}

/* ---- code cut from Linux ---- */

#include "dist/gen-main_subset.c"
#include "dist/gen-bcma_pmu.c"
#include "dist/gen-bcma_sprom.c"

/* ---- radios this build does not carry (2055, 2056) ---- */

void
b2055_upload_inittab(struct b43_wldev *dev, bool ghz5, bool ignore_uploadflag)
{
}

void
b2056_upload_inittabs(struct b43_wldev *dev, bool ghz5,
    bool ignore_uploadflag)
{
}

void
b2056_upload_syn_pll_cp2(struct b43_wldev *dev, bool ghz5)
{
}

const struct b43_nphy_channeltab_entry_rev2 *
b43_nphy_get_chantabent_rev2(struct b43_wldev *dev, u8 channel)
{
	return NULL;
}

const struct b43_nphy_channeltab_entry_rev3 *
b43_nphy_get_chantabent_rev3(struct b43_wldev *dev, u16 freq)
{
	return NULL;
}

/* ---- interface to if_bnw.c ---- */

struct bnw_phy *
bnw_phy_attach(const struct bnw_phy_args *a)
{
	struct bnw_phy *bp;
	struct b43_wldev *dev;
	u16 *sprom;
	size_t i, words;
	int err;

	if (a->sprom == NULL || a->sprom_len < SSB_SPROMSIZE_WORDS_R4 * 2)
		return NULL;

	bp = kzalloc(sizeof(*bp), GFP_KERNEL);
	bp->name = a->name;
	bp->sc = a->sc;

	bp->bus.bnw_sc = a->sc;
	bp->bus.hosttype = BCMA_HOSTTYPE_PCI;
	bp->bus.chipinfo.id = a->chip_id;
	bp->bus.chipinfo.rev = a->chip_rev;
	bp->bus.chipinfo.pkg = a->chip_pkg;
	bp->bus.cc_core.bus = &bp->bus;
	bp->bus.cc_core.addr = a->cc_addr;
	bp->bus.d11_core.bus = &bp->bus;
	bp->bus.d11_core.addr = a->d11_addr;
	bp->bus.d11_core.wrap = a->d11_wrap;
	bp->bus.drv_cc.core = &bp->bus.cc_core;
	bp->bus.drv_cc.pmu.core = &bp->bus.cc_core;
	bp->bus.drv_cc.pmu.rev = bcma_read32(&bp->bus.cc_core,
	    BCMA_CC_PMU_CAP) & BCMA_CC_PMU_CAP_REVISION;

	/* SPROM: big-endian words in the file */
	words = a->sprom_len / 2;
	sprom = kmalloc_array(words, sizeof(*sprom), GFP_KERNEL);
	for (i = 0; i < words; i++)
		sprom[i] = be16dec(a->sprom + i * 2);
	/* as bcma_sprom_valid(): the revision is in the last word */
	bp->bus.sprom.revision = sprom[SSB_SPROMSIZE_WORDS_R4 - 1] &
	    SSB_SPROM_REVISION_REV;
	bcma_sprom_extract_r8(&bp->bus, sprom);
	kfree(sprom);
	memcpy(bp->macaddr, bp->bus.sprom.il0mac, 6);

	bp->busdev.bus_type = B43_BUS_BCMA;
	bp->busdev.bdev = &bp->bus.d11_core;
	bp->busdev.board_vendor = 0x14e4;
	bp->busdev.board_type = bp->bus.sprom.board_type;
	bp->busdev.board_rev = bp->bus.sprom.board_rev;
	bp->busdev.chip_id = a->chip_id;
	bp->busdev.chip_rev = a->chip_rev;
	bp->busdev.chip_pkg = a->chip_pkg;
	bp->busdev.bus_sprom = &bp->bus.sprom;
	bp->busdev.core_id = 0x812;
	bp->busdev.core_rev = a->core_rev;

	for (i = 0; i < 14; i++) {
		bp->chans[i].band = NL80211_BAND_2GHZ;
		bp->chans[i].hw_value = i + 1;
		bp->chans[i].center_freq = (i == 13) ? 2484 : 2412 + 5 * i;
		bp->chans[i].max_power = 20;
	}
	bp->hw.conf.chandef.chan = &bp->chans[0];
	bp->hw.conf.chandef.width = NL80211_CHAN_WIDTH_20_NOHT;
	bp->hw.conf.chandef.center_freq1 = bp->chans[0].center_freq;
	bp->hw.conf.power_level = 20;
	bp->hw.priv = &bp->wl;

	bp->wl.bnw = bp;
	bp->wl.bnw_sc = a->sc;
	bp->wl.hw = &bp->hw;
	bp->wl.current_dev = &bp->wldev;
	bp->wl.radio_enabled = true;

	dev = &bp->wldev;
	dev->dev = &bp->busdev;
	dev->wl = &bp->wl;
	dev->fw.rev = a->fw_rev;
	dev->fw.patch = a->fw_patch;
	dev->mac_suspended = 1;

	printf("%s: SROM rev %u, board type 0x%04x rev 0x%04x, "
	    "boardflags 0x%04x%04x, address %02x:%02x:%02x:%02x:%02x:%02x\n",
	    bp->name,
	    bp->bus.sprom.revision, bp->busdev.board_type,
	    bp->busdev.board_rev, bp->bus.sprom.boardflags_hi,
	    bp->bus.sprom.boardflags_lo, bp->macaddr[0], bp->macaddr[1],
	    bp->macaddr[2], bp->macaddr[3], bp->macaddr[4], bp->macaddr[5]);

	if (b43_phy_versioning(dev) != 0)
		goto fail;
	dev->phy.gmode = true;
	dev->phy.supports_2ghz = true;
	err = b43_phy_allocate(dev);
	if (err != 0) {
		printf("%s: PHY allocate failed (%d)\n", bp->name, err);
		goto fail;
	}
	return bp;
fail:
	kfree(bp);
	return NULL;
}

void
bnw_phy_get_macaddr(struct bnw_phy *bp, uint8_t *mac)
{
	memcpy(mac, bp->macaddr, 6);
}

static int
bnw_phy_initvals(struct b43_wldev *dev, const void *fw, size_t len)
{
	const struct b43_fw_header *hdr = fw;
	const size_t hdr_len = sizeof(*hdr);

	if (fw == NULL || len < hdr_len || hdr->type != B43_FW_TYPE_IV)
		return -EINVAL;
	return b43_write_initvals(dev,
	    (const struct b43_iv *)((const u8 *)fw + hdr_len),
	    be32_to_cpu(hdr->size), len - hdr_len);
}

/*
 * The part of b43_wireless_core_init()/b43_chip_init() that follows the
 * microcode upload: GPIO, initial values, PHY and radio init, channel.
 */
/*
 * The parts of Linux b43_chip_init() and b43_wireless_core_init() that
 * only set registers and shared memory: the microcode reads these when
 * the MAC is enabled.
 */
static void
bnw_mac_setup(struct b43_wldev *dev)
{
	static const uint8_t ofdm[] = { 0xb, 0xf, 0xa, 0xe, 0x9, 0xd, 0x8, 0xc };
	static const uint8_t cck[] = { 0xa, 0x4, 0x7, 0xe };
	static const uint8_t self[6] = { 0x02, 0x10, 0x18, 0x43, 0x21, 0x70 };
	struct b43_phy *phy = &dev->phy;
	uint32_t cap;
	uint16_t off;
	int i;

	b43_write32(dev, 0x0100, 0x01000000);
	b43_maskset32(dev, B43_MMIO_MACCTL, ~B43_MACCTL_INFRA, 0);
	b43_maskset32(dev, B43_MMIO_MACCTL, ~0, B43_MACCTL_INFRA);
	b43_write32(dev, 0x0188, 0x80000000);
	b43_write32(dev, 0x018C, 0x02000000);
	b43_write32(dev, B43_MMIO_GEN_IRQ_REASON, 0x00004000);
	b43_write32(dev, B43_MMIO_DMA0_IRQ_MASK, 0x0001FC00);
	b43_write32(dev, B43_MMIO_DMA1_IRQ_MASK, 0x0000DC00);
	b43_write32(dev, B43_MMIO_DMA2_IRQ_MASK, 0x0000DC00);
	b43_write32(dev, B43_MMIO_DMA3_IRQ_MASK, 0x0001DC00);
	b43_write32(dev, B43_MMIO_DMA4_IRQ_MASK, 0x0000DC00);
	b43_write32(dev, B43_MMIO_DMA5_IRQ_MASK, 0x0000DC00);

	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_WLCOREREV,
	    dev->dev->core_rev);
	b43_hf_write(dev, b43_hf_read(dev) & ~B43_HF_SKCFPUP);
	cap = b43_read32(dev, B43_MMIO_MAC_HW_CAP);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_MACHW_L, cap & 0xffff);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_MACHW_H, cap >> 16);
	b43_shm_write16(dev, B43_SHM_SCRATCH, B43_SHM_SC_SRLIMIT, 7);
	b43_shm_write16(dev, B43_SHM_SCRATCH, B43_SHM_SC_LRLIMIT, 4);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_SFFBLIM, 3);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_LFFBLIM, 2);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_PRMAXTIME, 1);
	/* b43_rate_memory_init() */
	for (i = 0; i < 8; i++) {
		off = 0x480 + ofdm[i] * 2;
		b43_shm_write16(dev, B43_SHM_SHARED, off + 0x20,
		    b43_shm_read16(dev, B43_SHM_SHARED, off));
	}
	for (i = 0; i < 4; i++) {
		off = 0x4c0 + cck[i] * 2;
		b43_shm_write16(dev, B43_SHM_SHARED, off + 0x20,
		    b43_shm_read16(dev, B43_SHM_SHARED, off));
	}
	/*
	 * b43_update_basic_rates(): the rate a frame is answered at (ACK,
	 * CTS).  The basic map entry of each rate points to the direct map
	 * entry of its response rate; without it the microcode sends no
	 * usable ACK.  CCK rates answer at their own rate, OFDM rates at
	 * the mandatory rate below them (6, 12, 24 Mb/s).  The real maps
	 * are at 0x1c0 (OFDM direct), 0x1e0, 0x200 (CCK direct), 0x220.
	 */
	for (i = 0; i < 8; i++)
		b43_shm_write16(dev, B43_SHM_SHARED, 0x1e0 + ofdm[i] * 2,
		    b43_shm_read16(dev, B43_SHM_SHARED,
		    0x1c0 + ofdm[MIN(i & ~1, 4)] * 2));
	for (i = 0; i < 4; i++)
		b43_shm_write16(dev, B43_SHM_SHARED, 0x220 + cck[i] * 2,
		    b43_shm_read16(dev, B43_SHM_SHARED, 0x200 + cck[i] * 2));
	/* b43_set_phytxctl_defaults(): CCK, antenna auto, full power */
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_BEACPHYCTL, 0xfcc0);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_ACKCTSPHYCTL, 0xfcc0);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_PRPHYCTL, 0xfcc0);
	b43_shm_write16(dev, B43_SHM_SCRATCH, B43_SHM_SC_MINCONT, 0xf);
	b43_shm_write16(dev, B43_SHM_SCRATCH, B43_SHM_SC_MAXCONT, 0x3ff);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_PHYTYPE, phy->type);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_PHYVER, phy->rev);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_SPUWKUP, 500);
	/*
	 * b43_security_init(): number of transmitter address slots, and
	 * every key slot set to "no encryption" with a zero address.
	 */
	b43_write16(dev, B43_MMIO_RCMTA_COUNT, B43_NR_PAIRWISE_KEYS);
	off = b43_shm_read16(dev, B43_SHM_SHARED, B43_SHM_SH_KTP) * 2;
	for (i = 0; i < B43_NR_GROUP_KEYS + B43_NR_PAIRWISE_KEYS; i++) {
		int j;

		b43_shm_write16(dev, B43_SHM_SHARED,
		    B43_SHM_SH_KEYIDXBLOCK + i * 2, i << 4);
		for (j = 0; j < B43_SEC_KEYSIZE; j += 2)
			b43_shm_write16(dev, B43_SHM_SHARED,
			    off + i * B43_SEC_KEYSIZE + j, 0);
		if (i >= B43_NR_GROUP_KEYS) {
			j = i - B43_NR_GROUP_KEYS;
			b43_shm_write32(dev, B43_SHM_RCMTA, j * 2, 0);
			b43_shm_write16(dev, B43_SHM_RCMTA, j * 2 + 1, 0);
		}
	}
	/* a locally administered address until the driver has its own */
	b43_write16(dev, B43_MMIO_MACFILTER_CONTROL, B43_MACFILTER_SELF | 0x20);
	for (i = 0; i < 6; i += 2)
		b43_write16(dev, B43_MMIO_MACFILTER_DATA,
		    self[i] | self[i + 1] << 8);
}

int
bnw_phy_chip_init(struct bnw_phy *bp, const void *iv, size_t ivlen,
    const void *bsiv, size_t bsivlen, int chan)
{
	struct b43_wldev *dev = &bp->wldev;
	struct b43_phy *phy = &dev->phy;
	int err;

	if (chan < 1 || chan > 14)
		return -EINVAL;
	bp->hw.conf.chandef.chan = &bp->chans[chan - 1];
	bp->hw.conf.chandef.center_freq1 = bp->chans[chan - 1].center_freq;

	phy->hardware_power_control = false;
	phy->next_txpwr_check_time = jiffies;
	atomic_set(&phy->txerr_cnt, B43_PHY_TX_BADNESS_LIMIT);
	phy->do_full_init = true;
	phy->chandef = NULL;
	dev->mac_suspended = 1;
	if (phy->ops->prepare_structs)
		phy->ops->prepare_structs(dev);
	if (phy->ops->prepare_hardware) {
		err = phy->ops->prepare_hardware(dev);
		if (err)
			return err;
	}

	err = b43_gpio_init(dev);
	if (err)
		return err;
	err = bnw_phy_initvals(dev, iv, ivlen);
	if (err) {
		b43err(dev->wl, "initial values: %d\n", err);
		return err;
	}
	err = bnw_phy_initvals(dev, bsiv, bsivlen);
	if (err) {
		b43err(dev->wl, "band initial values: %d\n", err);
		return err;
	}

	phy->ops->switch_analog(dev, 1);
	err = b43_phy_init(dev);
	if (err)
		return err;
	if (phy->ops->interf_mitigation)
		phy->ops->interf_mitigation(dev, B43_INTERFMODE_NONE);
	if (phy->ops->set_rx_antenna)
		phy->ops->set_rx_antenna(dev, B43_ANTENNA_DEFAULT);
	bnw_mac_setup(dev);

	b43_mac_phy_clock_set(dev, true);
	b43_write16(dev, B43_MMIO_POWERUP_DELAY, 0xE74);
	b43_set_status(dev, B43_STAT_INITIALIZED);
	/* as b43_op_config(): limits of the regulations and of each rate */
	b43_phy_txpower_check(dev, B43_TXPWR_IGNORE_TIME |
	    B43_TXPWR_IGNORE_TSSI);
	return 0;
}

/* Transmit calibration on the channel in use, or back to none. */
int
bnw_phy_txcal(struct bnw_phy *bp, bool on)
{
	struct b43_wldev *dev = &bp->wldev;
	int err;

	b43_mac_suspend(dev);
	err = bnw_nphy_txcal(dev, on);
	b43_mac_enable(dev);
	return err;
}

/* Receive gains: choose a set, change one value, show all. */
int
bnw_phy_rxgain(struct bnw_phy *bp, int mode)
{
	struct b43_wldev *dev = &bp->wldev;
	int err;

	b43_mac_suspend(dev);
	err = bnw_nphy_rxgain(dev, mode);
	b43_mac_enable(dev);
	return err;
}

/* How our frames end, BNW_TXSET_*. */
int
bnw_phy_txset(struct bnw_phy *bp, int set)
{
	struct b43_wldev *dev = &bp->wldev;
	int err;

	b43_mac_suspend(dev);
	err = bnw_nphy_txset(dev, set);
	b43_mac_enable(dev);
	return err;
}

int
bnw_phy_rxset(struct bnw_phy *bp, int table, u_int off, u_int val, bool check)
{
	struct b43_wldev *dev = &bp->wldev;
	int err;

	if (off > 0xffff || val > 0xffff)
		return -EINVAL;
	if (check)
		return bnw_nphy_rxset(dev, table, off, val, true);
	b43_mac_suspend(dev);
	err = bnw_nphy_rxset(dev, table, off, val, false);
	b43_mac_enable(dev);
	return err;
}

int
bnw_phy_rxshow(struct bnw_phy *bp, char *buf, size_t len)
{
	struct b43_wldev *dev = &bp->wldev;
	int err;

	b43_mac_suspend(dev);
	err = bnw_nphy_rxshow(dev, buf, len);
	b43_mac_enable(dev);
	return err;
}

/* Upper limit for the transmit power in dBm; 0: only the regulations'. */
void
bnw_phy_set_txpower(struct bnw_phy *bp, int dbm)
{
	struct b43_wldev *dev = &bp->wldev;

	dev->phy.desired_txpower = dbm;
	b43_phy_txpower_check(dev, B43_TXPWR_IGNORE_TIME |
	    B43_TXPWR_IGNORE_TSSI);
}

int
bnw_phy_set_channel(struct bnw_phy *bp, int chan)
{
	struct b43_wldev *dev = &bp->wldev;
	int err;

	if (chan < 1 || chan > 14)
		return -EINVAL;
	bp->hw.conf.chandef.chan = &bp->chans[chan - 1];
	bp->hw.conf.chandef.center_freq1 = bp->chans[chan - 1].center_freq;
	b43_mac_suspend(dev);
	err = b43_switch_channel(dev, chan);
	b43_mac_enable(dev);
	if (err == 0)
		b43_phy_txpower_check(dev, B43_TXPWR_IGNORE_TIME |
		    B43_TXPWR_IGNORE_TSSI);
	return err;
}

/*
 * Receive test without DMA: let the MAC run on a channel for a while and
 * return the microcode's statistics block (64 words at SHM 0x1c0, as
 * brcmsmac's M_UCODE_MACSTAT), which counts frame starts and CRC errors.
 */
int
bnw_phy_rxtest(struct bnw_phy *bp, int chan, unsigned int ms, uint16_t *stat)
{
	struct b43_wldev *dev = &bp->wldev;
	uint16_t before[64];
	uint32_t irq;
	int err, i;

	if (chan < 1 || chan > 14)
		return -EINVAL;
	bp->hw.conf.chandef.chan = &bp->chans[chan - 1];
	bp->hw.conf.chandef.center_freq1 = bp->chans[chan - 1].center_freq;
	err = b43_switch_channel(dev, chan);
	if (err)
		return err;
	/*
	 * brcmsmac: M_UCODE_MACSTAT is at 0xe0 and M_UCODE_DBGST at 0x40 in
	 * the shared memory; psmdebug (the microcode program counter) is the
	 * register 0x154, phydebug 0x158 and psm_brc 0x490.
	 */
	for (i = 0; i < 64; i++)
		before[i] = b43_shm_read16(dev, B43_SHM_SHARED, 0xe0 + i * 2);
	printf("%s: rxtest ch %d before: dbgst %u irq 0x%08x psmdebug 0x%08x "
	    "tsf 0x%08x\n", bp->name, chan,
	    b43_shm_read16(dev, B43_SHM_SHARED, 0x40),
	    b43_read32(dev, B43_MMIO_GEN_IRQ_REASON), b43_read32(dev, 0x154),
	    b43_read32(dev, B43_MMIO_REV3PLUS_TSF_LOW));
	b43_write32(dev, B43_MMIO_GEN_IRQ_REASON,
	    b43_read32(dev, B43_MMIO_GEN_IRQ_REASON));
	/*
	 * Not B43_MACCTL_KEEP_BADPLCP: on this core bit 21 is brcmsmac's
	 * MCTL_PHYLOCK, and the microcode waits for it to clear before each
	 * of its PHY register accesses (the loop at 0xce in ucode30_mimo).
	 */
	b43_maskset32(dev, B43_MMIO_MACCTL, ~B43_MACCTL_KEEP_BADPLCP,
	    B43_MACCTL_PROMISC | B43_MACCTL_KEEP_BAD | B43_MACCTL_BEACPROMISC);
	b43_mac_enable(dev);
	b43_compat_msleep(20);
	printf("%s: rxtest enabled: macctl 0x%08x dbgst %u irq 0x%08x "
	    "psm_brc 0x%04x phydebug 0x%08x psmdebug", bp->name,
	    b43_read32(dev, B43_MMIO_MACCTL),
	    b43_shm_read16(dev, B43_SHM_SHARED, 0x40),
	    b43_read32(dev, B43_MMIO_GEN_IRQ_REASON), b43_read16(dev, 0x490),
	    b43_read32(dev, 0x158));
	for (i = 0; i < 8; i++)
		printf(" %04x", b43_read32(dev, 0x154) & 0xffff);
	printf("\n");
	b43_compat_msleep(ms);
	irq = b43_read32(dev, B43_MMIO_GEN_IRQ_REASON);
	b43_mac_suspend(dev);
	printf("%s: rxtest after: dbgst %u irq 0x%08x -> 0x%08x psmdebug 0x%08x "
	    "tsf 0x%08x\n", bp->name,
	    b43_shm_read16(dev, B43_SHM_SHARED, 0x40), irq,
	    b43_read32(dev, B43_MMIO_GEN_IRQ_REASON), b43_read32(dev, 0x154),
	    b43_read32(dev, B43_MMIO_REV3PLUS_TSF_LOW));
	for (i = 0; i < 64; i++)
		stat[i] = b43_shm_read16(dev, B43_SHM_SHARED, 0xe0 + i * 2) -
		    before[i];
	return 0;
}

/* Receive on a channel: beacons and data of all networks, good FCS only. */
int
bnw_phy_rx_start(struct bnw_phy *bp, int chan)
{
	struct b43_wldev *dev = &bp->wldev;
	int err;

	if (chan < 1 || chan > 14)
		return -EINVAL;
	bp->hw.conf.chandef.chan = &bp->chans[chan - 1];
	bp->hw.conf.chandef.center_freq1 = bp->chans[chan - 1].center_freq;
	err = b43_switch_channel(dev, chan);
	if (err)
		return err;
	b43_write32(dev, B43_MMIO_GEN_IRQ_REASON,
	    b43_read32(dev, B43_MMIO_GEN_IRQ_REASON));
	b43_maskset32(dev, B43_MMIO_MACCTL,
	    ~(B43_MACCTL_KEEP_BADPLCP | B43_MACCTL_KEEP_BAD),
	    B43_MACCTL_PROMISC | B43_MACCTL_BEACPROMISC);
	b43_mac_enable(dev);
	return 0;
}

void
bnw_phy_rx_stop(struct bnw_phy *bp)
{
	b43_mac_suspend(&bp->wldev);
}

/*
 * Run time interface for the network driver.  After bnw_phy_run() the
 * PHY code no longer sleeps, because net80211 changes channels from
 * callouts and software interrupts.
 */
void
bnw_phy_run(struct bnw_phy *bp)
{
	bnw_compat_nosleep = true;
}

void
bnw_phy_mac_enable(struct bnw_phy *bp)
{
	b43_mac_enable(&bp->wldev);
}

void
bnw_phy_mac_suspend(struct bnw_phy *bp)
{
	b43_mac_suspend(&bp->wldev);
}

static void
bnw_macfilter(struct b43_wldev *dev, uint16_t which, const uint8_t *a)
{
	int i;

	b43_write16(dev, B43_MMIO_MACFILTER_CONTROL, which | 0x20);
	for (i = 0; i < 6; i += 2)
		b43_write16(dev, B43_MMIO_MACFILTER_DATA, a[i] | a[i + 1] << 8);
}

/* As Linux b43_write_mac_bssid_templates(). */
void
bnw_phy_set_addrs(struct bnw_phy *bp, const uint8_t *mac,
    const uint8_t *bssid)
{
	struct b43_wldev *dev = &bp->wldev;
	uint8_t both[12];
	uint32_t v;
	int i;

	bnw_macfilter(dev, B43_MACFILTER_SELF, mac);
	bnw_macfilter(dev, B43_MACFILTER_BSSID, bssid);
	memcpy(both, mac, 6);
	memcpy(both + 6, bssid, 6);
	for (i = 0; i < 12; i += 4) {
		v = both[i] | both[i + 1] << 8 | both[i + 2] << 16 |
		    (uint32_t)both[i + 3] << 24;
		if (b43_read32(dev, B43_MMIO_MACCTL) & B43_MACCTL_BE)
			v = bswap32(v);
		b43_write32(dev, B43_MMIO_RAM_CONTROL, 0x20 + i);
		b43_write32(dev, B43_MMIO_RAM_DATA, v);
	}
}

/* As Linux b43_adjust_opmode(); bit 21 is the PHY lock here, keep it 0. */
void
bnw_phy_set_opmode(struct bnw_phy *bp, int ap, int promisc, int allbeacons)
{
	struct b43_wldev *dev = &bp->wldev;
	uint32_t ctl;

	ctl = b43_read32(dev, B43_MMIO_MACCTL);
	ctl &= ~(B43_MACCTL_AP | B43_MACCTL_KEEP_CTL | B43_MACCTL_KEEP_BADPLCP |
	    B43_MACCTL_KEEP_BAD | B43_MACCTL_PROMISC | B43_MACCTL_BEACPROMISC);
	ctl |= B43_MACCTL_INFRA;
	/*
	 * net80211 tracks power save itself; tell the microcode not to
	 * queue power-management events (MCTL_DISCARD_PMQ).  When that
	 * queue fills up it stops answering with ACK and CTS.
	 */
	ctl |= 0x40000000;
	/* an access point needs the PS-Poll control frames */
	if (ap)
		ctl |= B43_MACCTL_AP | B43_MACCTL_KEEP_CTL;
	if (promisc)
		ctl |= B43_MACCTL_PROMISC;
	if (allbeacons)
		ctl |= B43_MACCTL_BEACPROMISC;
	b43_write32(dev, B43_MMIO_MACCTL, ctl);
	/* b43_set_pretbtt(): 250 us for a G/N PHY unless ad-hoc */
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_PRETBTT, 250);
	b43_write16(dev, B43_MMIO_TSF_CFP_PRETBTT, 250);
}

/*
 * Access point beacons, as Linux b43_write_beacon_template() and
 * handle_irq_beacon(): the microcode sends the beacon from one of two
 * templates; a new one goes to the template it is not using.
 */
static bool bnw_beacon_virgin = true;

static void
bnw_ram_write(struct b43_wldev *dev, uint16_t off, uint32_t v)
{
	if (b43_read32(dev, B43_MMIO_MACCTL) & B43_MACCTL_BE)
		v = bswap32(v);
	b43_write32(dev, B43_MMIO_RAM_CONTROL, off);
	b43_write32(dev, B43_MMIO_RAM_DATA, v);
}

static void
bnw_beacon_template(struct b43_wldev *dev, const uint8_t *d, size_t len,
    uint16_t ram, uint16_t shmlen)
{
	uint32_t plen, v;
	uint16_t ctl, timpos = len + 6, dtim = 0;
	size_t i;

	/* PLCP header for 1 Mb/s: rate code, service, length in us */
	plen = (len + 4) * 8;
	bnw_ram_write(dev, ram, 0x0a | 0x04 << 8 | plen << 16);
	bnw_ram_write(dev, ram + 4, (uint32_t)d[0] << 16 | (uint32_t)d[1] << 24);
	for (i = 2; i < len; i += 4) {
		v = d[i];
		if (i + 1 < len)
			v |= d[i + 1] << 8;
		if (i + 2 < len)
			v |= d[i + 2] << 16;
		if (i + 3 < len)
			v |= (uint32_t)d[i + 3] << 24;
		bnw_ram_write(dev, ram + 8 + i - 2, v);
	}
	b43_shm_write16(dev, B43_SHM_SHARED, shmlen, len + 6);

	ctl = b43_shm_read16(dev, B43_SHM_SHARED, B43_SHM_SH_BEACPHYCTL);
	ctl &= ~(0x0010 | 0x03c0 | 0x0003);	/* long preamble, CCK */
	ctl |= 0x00c0;				/* antenna 0/1 auto */
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_BEACPHYCTL, ctl);

	/* the TIM element, after the 24 byte header and 12 fixed bytes */
	for (i = 36; i + 2 <= len; i += d[i + 1] + 2) {
		if (d[i] == 5 && d[i + 1] >= 4 && i + 2 + d[i + 1] <= len) {
			timpos = 6 + i;
			dtim = d[i + 3];
			break;
		}
	}
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_TIMBPOS, timpos);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_DTIMPER, dtim);
}

/* 0, or EBUSY when both templates are still waiting to be sent */
int
bnw_phy_beacon_set(struct bnw_phy *bp, const uint8_t *d, size_t len)
{
	struct b43_wldev *dev = &bp->wldev;
	uint32_t cmd;

	if (len < 36 || len > 0x200 - 6)
		return EINVAL;
	cmd = b43_read32(dev, B43_MMIO_MACCMD);
	if ((cmd & B43_MACCMD_BEACON0_VALID) &&
	    (cmd & B43_MACCMD_BEACON1_VALID))
		return EBUSY;
	if (bnw_beacon_virgin) {
		bnw_beacon_virgin = false;
		bnw_beacon_template(dev, d, len, B43_SHM_SH_BT_BASE1,
		    B43_SHM_SH_BTL1);
		cmd &= ~B43_MACCMD_BEACON0_VALID;
	}
	if (!(cmd & B43_MACCMD_BEACON0_VALID)) {
		bnw_beacon_template(dev, d, len, B43_SHM_SH_BT_BASE0,
		    B43_SHM_SH_BTL0);
		cmd = B43_MACCMD_BEACON0_VALID;
	} else {
		bnw_beacon_template(dev, d, len, B43_SHM_SH_BT_BASE1,
		    B43_SHM_SH_BTL1);
		cmd = B43_MACCMD_BEACON1_VALID;
	}
	b43_write32(dev, B43_MMIO_MACCMD,
	    b43_read32(dev, B43_MMIO_MACCMD) | cmd);
	return 0;
}

/* Counters of the microcode, 16 bits each: what the receiver makes of the air. */
void
bnw_phy_ucstat(struct bnw_phy *bp, char *buf, size_t len)
{
	static const struct {
		uint8_t		i;
		const char	*n;
	} c[] = {
		{ 23, "glitch" }, { 24, "strt" }, { 22, "badplcp" },
		{ 21, "badfcs" }, { 20, "invhdr" }, { 18, "long" },
		{ 19, "short" }, { 25, "data-me" }, { 26, "mgmt-me" },
		{ 28, "rts-me" }, { 30, "ack-me" }, { 31, "data-other" },
		{ 45, "ovfl" }, { 0, "tx" }, { 2, "txcts" }, { 3, "txack" },
		{ 42, "rsptmout" }, { 15, "phyerr" },
	};
	struct b43_wldev *dev = &bp->wldev;
	size_t n = 0;
	unsigned int i;

	buf[0] = '\0';
	for (i = 0; i < ARRAY_SIZE(c) && n < len; i++)
		n += snprintf(buf + n, len - n, "%s%s %u", i ? " " : "",
		    c[i].n, b43_shm_read16(dev, B43_SHM_SHARED,
		    0xe0 + c[i].i * 2));
}

/* Diagnostics: microcode statistics and the response rate maps. */
void
bnw_phy_debug(struct bnw_phy *bp, const char *name)
{
	struct b43_wldev *dev = &bp->wldev;
	uint16_t st[46];
	int i;

	for (i = 0; i < 46; i++)
		st[i] = b43_shm_read16(dev, B43_SHM_SHARED, 0xe0 + i * 2);
	printf("%s: ucode tx all %u ack %u bcn %u phyerr %u; rx strt %u "
	    "badfcs %u badplcp %u data-me %u mgmt-me %u ack-me %u "
	    "rts-me %u data-other %u rsptmout %u cts %u rxovfl %u ktp %04x\n", name,
	    st[0], st[3], st[5], st[15], st[24], st[21], st[22], st[25],
	    st[26], st[30], st[28], st[31], st[42], st[2], st[45],
	    b43_shm_read16(dev, B43_SHM_SHARED, B43_SHM_SH_KTP));
	{
		int n3 = 0, n0 = 0, any = 0;
		uint32_t v = 0;

		/* how often is "beacon pending" (psm_brc bit 3) set? */
		for (i = 0; i < 400; i++) {
			v = b43_read16(dev, 0x490);
			if (v & 0x0008)
				n3++;
			if (v & 0x0007)
				n0++;
			any |= v;
			DELAY(50);
		}
		printf("%s: psm_brc bit3 %d/400 bits0-2 %d/400 or %04x last "
		    "%04x maccmd %08x pmq %08x\n", name, n3, n0, any, v,
		    b43_read32(dev, B43_MMIO_MACCMD),
		    b43_read32(dev, B43_MMIO_PS_STATUS));
	}
	printf("%s: maps ofdm6 dir %04x bas %04x cck1 dir %04x bas %04x "
	    "ackctl %04x ifs %04x macctl %08x\n", name,
	    b43_shm_read16(dev, B43_SHM_SHARED, 0x1c0 + 0xb * 2),
	    b43_shm_read16(dev, B43_SHM_SHARED, 0x1e0 + 0xb * 2),
	    b43_shm_read16(dev, B43_SHM_SHARED, 0x200 + 0xa * 2),
	    b43_shm_read16(dev, B43_SHM_SHARED, 0x220 + 0xa * 2),
	    b43_shm_read16(dev, B43_SHM_SHARED, B43_SHM_SH_ACKCTSPHYCTL),
	    b43_read16(dev, B43_MMIO_IFSSLOT),
	    b43_read32(dev, B43_MMIO_MACCTL));
}

/* As Linux handle_irq_pmq(): empty the power-management queue. */
void
bnw_phy_pmq_drain(struct bnw_phy *bp)
{
	struct b43_wldev *dev = &bp->wldev;
	int i;

	for (i = 0; i < 128; i++)
		if ((b43_read32(dev, B43_MMIO_PS_STATUS) & 0x00000008) == 0)
			break;
	b43_write16(dev, B43_MMIO_PS_STATUS, 0x0002);
}

/*
 * As Linux do_key_write(), for microcode with the new key index API
 * (revision 351 and later): slots 0-3 are the default (group) keys, slots
 * 4.. are pairwise keys matched by the transmitter address in RCMTA.
 * algo: 0 none, 3 AES-CCM.  key is 16 bytes or NULL, mac 6 bytes or NULL.
 */
void
bnw_phy_key_write(struct bnw_phy *bp, int index, int algo, const uint8_t *key,
    const uint8_t *mac)
{
	struct b43_wldev *dev = &bp->wldev;
	uint16_t ktp;
	int i;

	if (index < 0 || index >= B43_NR_GROUP_KEYS + B43_NR_PAIRWISE_KEYS)
		return;
	if (index >= B43_NR_GROUP_KEYS) {
		i = index - B43_NR_GROUP_KEYS;
		b43_shm_write32(dev, B43_SHM_RCMTA, i * 2, 0);
		b43_shm_write16(dev, B43_SHM_RCMTA, i * 2 + 1, 0);
	}
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_KEYIDXBLOCK +
	    index * 2, (index << 4) | algo);
	ktp = b43_shm_read16(dev, B43_SHM_SHARED, B43_SHM_SH_KTP) * 2;
	for (i = 0; i < B43_SEC_KEYSIZE; i += 2)
		b43_shm_write16(dev, B43_SHM_SHARED,
		    ktp + index * B43_SEC_KEYSIZE + i,
		    key != NULL ? key[i] | key[i + 1] << 8 : 0);
	if (index >= B43_NR_GROUP_KEYS && mac != NULL) {
		i = index - B43_NR_GROUP_KEYS;
		b43_shm_write32(dev, B43_SHM_RCMTA, i * 2, mac[0] |
		    mac[1] << 8 | mac[2] << 16 | (uint32_t)mac[3] << 24);
		b43_shm_write16(dev, B43_SHM_RCMTA, i * 2 + 1,
		    mac[4] | mac[5] << 8);
	}
}

/*
 * As Linux dma_tx_fragment(): the cookie of the last frame posted to the
 * broadcast/multicast FIFO, which the microcode sends after a DTIM beacon.
 */
void
bnw_phy_mcast_cookie(struct bnw_phy *bp, uint16_t cookie)
{
	b43_shm_write16(&bp->wldev, B43_SHM_SHARED, B43_SHM_SH_MCASTCOOKIE,
	    cookie);
}

/* As Linux b43_set_slot_time(): 9 us (short) or 20 us */
void
bnw_phy_set_slot(struct bnw_phy *bp, int shslot)
{
	b43_write16(&bp->wldev, B43_MMIO_IFSSLOT, 510 + (shslot ? 9 : 20));
}

/*
 * As Linux b43_set_beacon_int(); interval in TU.  half: half an interval
 * later than the clock says.  The access point of the repeater has the clock
 * of the network it is in, on the same channel: without this its beacons
 * are due at the very moment of the beacons of that network.
 *
 * That clock can stand anywhere.  Linux writes a small constant as the time
 * of the first beacon; seen from a clock in the upper half of its 32 bits
 * that may be in the future, up to 35 minutes away.  So: the next but one
 * after now.  Returns the clock.
 */
uint32_t
bnw_phy_beacon_interval(struct bnw_phy *bp, int intval, int half)
{
	struct b43_wldev *dev = &bp->wldev;
	const uint32_t us = (uint32_t)intval << 10;
	uint64_t tsf;
	uint32_t lo, hi;

	do {
		hi = b43_read32(dev, B43_MMIO_REV3PLUS_TSF_HIGH);
		lo = b43_read32(dev, B43_MMIO_REV3PLUS_TSF_LOW);
	} while (hi != b43_read32(dev, B43_MMIO_REV3PLUS_TSF_HIGH));
	tsf = (uint64_t)hi << 32 | lo;
	tsf += 2 * us - tsf % us + (half ? us / 2 : 0);

	b43_maskset32(dev, B43_MMIO_MACCTL, ~0, B43_MACCTL_TBTTHOLD);
	(void)b43_read32(dev, B43_MMIO_MACCTL);
	b43_write32(dev, B43_MMIO_TSF_CFP_REP, intval << 16);
	b43_write32(dev, B43_MMIO_TSF_CFP_START, (uint32_t)tsf);
	b43_maskset32(dev, B43_MMIO_MACCTL, ~B43_MACCTL_TBTTHOLD, 0);
	(void)b43_read32(dev, B43_MMIO_MACCTL);
	return lo;
}
