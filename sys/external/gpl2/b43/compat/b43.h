/*	$NetBSD$	*/

/*
 * Stand-in for the Linux b43.h: the register definitions come unchanged
 * from Linux (dist/gen-b43_defs.h); the structures hold only what the
 * imported PHY code and the bnw(4) glue use.
 */

#ifndef B43_H_
#define B43_H_

#include "b43_compat.h"
#include <linux/nl80211.h>

#define	CONFIG_B43_BCMA		1
#define	CONFIG_B43_PHY_N	1
#define	B43_DEBUG		0

#include "bcma_regs.h"
#include "ssb_regs.h"
#include "gen-ssb_sprom.h"

/* ---- bcma stand-ins ---- */
struct bcma_bus;
struct bcma_device {
	struct bcma_bus *bus;
	u32 addr;		/* backplane address of the core */
	u32 wrap;		/* backplane address of its wrapper */
};
struct bcma_chipcommon_pmu {
	struct bcma_device *core;
	u8 rev;
};
struct bcma_drv_cc {
	struct bcma_device *core;
	struct bcma_chipcommon_pmu pmu;
};
struct bcma_chipinfo {
	u16 id;
	u8 rev;
	u8 pkg;
};
enum bcma_hosttype {
	BCMA_HOSTTYPE_PCI,
	BCMA_HOSTTYPE_SDIO,
	BCMA_HOSTTYPE_SOC,
};
struct bcma_bus {
	void *bnw;		/* struct bnw_phy */
	void *bnw_sc;		/* struct bnw_softc */
	enum bcma_hosttype hosttype;
	struct bcma_chipinfo chipinfo;
	struct bcma_drv_cc drv_cc;
	struct bcma_device cc_core;
	struct bcma_device d11_core;
	struct ssb_sprom sprom;
};

u32	bcma_read32(struct bcma_device *, u16);
void	bcma_write32(struct bcma_device *, u16, u32);
u32	bcma_aread32(struct bcma_device *, u16);
void	bcma_awrite32(struct bcma_device *, u16, u32);

#include "gen-bcma_defs.h"

u32	bcma_chipco_pll_read(struct bcma_drv_cc *, u32);
void	bcma_chipco_pll_write(struct bcma_drv_cc *, u32, u32);
void	bcma_chipco_pll_maskset(struct bcma_drv_cc *, u32, u32, u32);
void	bcma_pmu_spuravoid_pllupdate(struct bcma_drv_cc *, int);
u32	bcma_chipco_gpio_control(struct bcma_drv_cc *, u32, u32);
#define	bcma_err(bus, ...)	printf("bnw: " __VA_ARGS__)
#define	bcma_warn(bus, ...)	printf("bnw: " __VA_ARGS__)
#define	bcma_debug(bus, ...)	do { } while (0)

/* ---- b43 bus.h ---- */
enum b43_bus_type {
	B43_BUS_BCMA,
};

struct b43_bus_dev {
	enum b43_bus_type bus_type;
	struct bcma_device *bdev;
	bool flush_writes;

	u16 board_vendor;
	u16 board_type;
	u16 board_rev;

	u16 chip_id;
	u8 chip_rev;
	u8 chip_pkg;

	struct ssb_sprom *bus_sprom;

	u16 core_id;
	u8 core_rev;
};

#define	b43_bus_host_is_pcmcia(d)	false
#define	b43_bus_host_is_pci(d)		true
#define	b43_bus_host_is_sdio(d)		false

struct b43_wldev;
struct b43_wl;
struct work_struct {
	int dummy;
};
struct mutex {
	int dummy;
};
#define	mutex_lock(m)		do { } while (0)
#define	mutex_unlock(m)		do { } while (0)
#define	ieee80211_queue_work(hw, w)	b43_compat_queue_work(w)
void	b43_compat_queue_work(struct work_struct *);

#include "phy_common.h"
#include "gen-b43_defs.h"

enum {
	B43_STAT_UNINIT = 0,
	B43_STAT_INITIALIZED = 1,
	B43_STAT_STARTED = 2,
};
#define	b43_status(wldev)		((wldev)->__init_status)
#define	b43_set_status(wldev, stat)	((wldev)->__init_status = (stat))

struct b43_firmware {
	u16 rev;
	u16 patch;
};

struct b43_wldev {
	struct b43_bus_dev *dev;
	struct b43_wl *wl;
	int __init_status;
	struct b43_phy phy;
	int mac_suspended;
	struct b43_firmware fw;
};

struct b43_wl {
	struct b43_wldev *current_dev;
	struct ieee80211_hw *hw;
	void *bnw;		/* struct bnw_phy */
	void *bnw_sc;		/* struct bnw_softc */
	bool radio_enabled;
	bool operating;
	int if_type;
	struct mutex mutex;
	struct work_struct txpower_adjust_work;
};

static inline int
b43_is_mode(struct b43_wl *wl, int type)
{
	return (wl->operating && wl->if_type == type);
}

static inline enum nl80211_band
b43_current_band(struct b43_wl *wl)
{
	return wl->hw->conf.chandef.chan->band;
}

u16	b43_read16(struct b43_wldev *, u16);
void	b43_write16(struct b43_wldev *, u16, u16);
u32	b43_read32(struct b43_wldev *, u16);
void	b43_write32(struct b43_wldev *, u16, u32);

#define	b43_write16f(dev, off, v)	b43_write16(dev, off, v)

static inline void
b43_maskset16(struct b43_wldev *dev, u16 offset, u16 mask, u16 set)
{
	b43_write16(dev, offset, (b43_read16(dev, offset) & mask) | set);
}

static inline void
b43_maskset32(struct b43_wldev *dev, u16 offset, u32 mask, u32 set)
{
	b43_write32(dev, offset, (b43_read32(dev, offset) & mask) | set);
}

__printf(2, 3) void b43info(struct b43_wl *, const char *, ...);
__printf(2, 3) void b43err(struct b43_wl *, const char *, ...);
__printf(2, 3) void b43warn(struct b43_wl *, const char *, ...);
__printf(2, 3) void b43dbg(struct b43_wl *, const char *, ...);

#define	b43_debug(dev, feature)		false
#define	b43_print_fw_helptext(wl, e)	do { } while (0)

static inline bool __b43_warn_on_dummy(bool x) { return x; }
#define	B43_WARN_ON(x)	__b43_warn_on_dummy(unlikely(!!(x)))

#define	INT_TO_Q52(i)	((i) << 2)
#define	Q52_TO_INT(q52)	((q52) >> 2)
#define	Q52_FMT		"%u.%u"
#define	Q52_ARG(q52)	Q52_TO_INT(q52), ((((q52) & 0x3) * 100) / 4)

#endif /* B43_H_ */
