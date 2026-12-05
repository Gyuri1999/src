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

void
b43_compat_msleep(unsigned int ms)
{
	if (cold || ms < 2)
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

	b43_mac_phy_clock_set(dev, true);
	b43_write16(dev, B43_MMIO_POWERUP_DELAY, 0xE74);
	b43_set_status(dev, B43_STAT_INITIALIZED);
	return 0;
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
	int err, i;

	if (chan < 1 || chan > 14)
		return -EINVAL;
	bp->hw.conf.chandef.chan = &bp->chans[chan - 1];
	bp->hw.conf.chandef.center_freq1 = bp->chans[chan - 1].center_freq;
	err = b43_switch_channel(dev, chan);
	if (err)
		return err;
	for (i = 0; i < 64; i++)
		b43_shm_write16(dev, B43_SHM_SHARED, 0x1c0 + i * 2, 0);
	b43_maskset32(dev, B43_MMIO_MACCTL, ~0, B43_MACCTL_PROMISC |
	    B43_MACCTL_KEEP_BAD | B43_MACCTL_KEEP_BADPLCP |
	    B43_MACCTL_BEACPROMISC);
	b43_mac_enable(dev);
	b43_compat_msleep(ms);
	b43_mac_suspend(dev);
	for (i = 0; i < 64; i++)
		stat[i] = b43_shm_read16(dev, B43_SHM_SHARED, 0x1c0 + i * 2);
	return 0;
}
