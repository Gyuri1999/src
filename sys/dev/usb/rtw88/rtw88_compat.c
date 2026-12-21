// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/*	$NetBSD$	*/

/*
 * NetBSD support code for the chip-level rtw88 files.
 *
 * Provides the module parameters and the few small helpers the kept
 * files call that live in Linux files which are not ported (main.c,
 * regd.c, sar.c, ps.c, tx.c), plus cfg80211_calculate_bitrate().
 * rtw_regd_get(), rtw_regd_has_alt(), rtw_query_sar() and
 * rtw_desc_to_bitrate() are copied from Linux rtw88
 * (Copyright(c) 2018-2021 Realtek Corporation).
 */

#include "main.h"
#include "fw.h"
#include "ps.h"
#include "tx.h"
#include "regd.h"
#include "sar.h"
#include "debug.h"

/* Linux module parameters (main.c) */
unsigned int rtw_debug_mask;
bool rtw_bf_support = false;	/* 32 MB router: no beamforming */
bool rtw_disable_lps_deep_mode = true;
bool rtw_edcca_enabled = true;

/* regd.c */
u8 rtw_regd_get(struct rtw_dev *rtwdev)
{
	struct rtw_hal *hal = &rtwdev->hal;
	u8 band = hal->current_band_type;

	return band == RTW_BAND_2G ?
	       rtwdev->regd.regulatory->txpwr_regd_2g :
	       rtwdev->regd.regulatory->txpwr_regd_5g;
}

struct rtw_regd_alternative_t {
	bool set;
	u8 alt;
};

#define DECL_REGD_ALT(_regd, _regd_alt) \
	[(_regd)] = {.set = true, .alt = (_regd_alt)}

static const struct rtw_regd_alternative_t
rtw_regd_alt[RTW_REGD_MAX] = {
	DECL_REGD_ALT(RTW_REGD_IC, RTW_REGD_FCC),
	DECL_REGD_ALT(RTW_REGD_KCC, RTW_REGD_ETSI),
	DECL_REGD_ALT(RTW_REGD_ACMA, RTW_REGD_ETSI),
	DECL_REGD_ALT(RTW_REGD_CHILE, RTW_REGD_FCC),
	DECL_REGD_ALT(RTW_REGD_UKRAINE, RTW_REGD_ETSI),
	DECL_REGD_ALT(RTW_REGD_MEXICO, RTW_REGD_FCC),
	DECL_REGD_ALT(RTW_REGD_CN, RTW_REGD_ETSI),
	DECL_REGD_ALT(RTW_REGD_QATAR, RTW_REGD_ETSI),
	DECL_REGD_ALT(RTW_REGD_UK, RTW_REGD_ETSI),
};

bool rtw_regd_has_alt(u8 regd, u8 *regd_alt)
{
	if (!rtw_regd_alt[regd].set)
		return false;

	*regd_alt = rtw_regd_alt[regd].alt;
	return true;
}

/*
 * Ready-made regulatory entries for rtwdev->regd.regulatory (the glue
 * must set it before the first rtw_phy_set_tx_power_level()).
 */
const struct rtw_regulatory rtw_netbsd_regd_ww = {
	.alpha2 = {'0', '0'},
	.txpwr_regd_2g = RTW_REGD_WW,
	.txpwr_regd_5g = RTW_REGD_WW,
};
const struct rtw_regulatory rtw_netbsd_regd_etsi = {
	.alpha2 = {'E', 'U'},
	.txpwr_regd_2g = RTW_REGD_ETSI,
	.txpwr_regd_5g = RTW_REGD_ETSI,
};

/* sar.c */
s8 rtw_query_sar(struct rtw_dev *rtwdev, const struct rtw_sar_arg *arg)
{
	const struct rtw_hal *hal = &rtwdev->hal;
	const struct rtw_sar *sar = &hal->sar;

	switch (sar->src) {
	default:
		rtw_warn(rtwdev, "unknown SAR source: %d\n", sar->src);
		fallthrough;
	case RTW_SAR_SOURCE_NONE:
		return (s8)rtwdev->chip->max_power_index;
	case RTW_SAR_SOURCE_COMMON:
		return sar->cfg[arg->path][arg->rs].common[arg->sar_band];
	}
}

/* main.c: legacy rates in 100 kbit/s, indexed by DESC_RATE1M..54M */
static const u16 rtw_legacy_bitrate[] = {
	10, 20, 55, 110, 60, 90, 120, 180, 240, 360, 480, 540,
};

u16 rtw_desc_to_bitrate(u8 desc_rate)
{
	if (WARN(desc_rate >= ARRAY_SIZE(rtw_legacy_bitrate),
		 "invalid desc rate\n"))
		return 0;

	return rtw_legacy_bitrate[desc_rate];
}

/*
 * ps.c: NetBSD does not use firmware leisure power save (LPS), so there
 * is never anything to leave.
 */
void rtw_leave_lps(struct rtw_dev *rtwdev)
{
}

enum rtw_lps_deep_mode rtw_get_lps_deep_mode(struct rtw_dev *rtwdev)
{
	return LPS_DEEP_MODE_NONE;
}

/*
 * tx.c: TX status reports (C2H CCX) are never requested by the NetBSD
 * glue (pkt_info->report stays false), so just ignore them.
 */
void rtw_tx_report_handle(struct rtw_dev *rtwdev, struct sk_buff *skb, int src)
{
}

/*
 * Simplified cfg80211_calculate_bitrate() for HT/VHT up to 80 MHz,
 * result in 100 kbit/s (only used for RA report statistics).
 */
u32 cfg80211_calculate_bitrate(struct rate_info *rate)
{
	/* 20 MHz, long GI, 1 SS, MCS0..9, in 100 kbit/s * 10 */
	static const u32 base[10] = {
		650, 1300, 1950, 2600, 3900, 5200, 5850, 6500, 7800, 8667,
	};
	u32 mcs, nss, br;

	if (!(rate->flags & (RATE_INFO_FLAGS_MCS | RATE_INFO_FLAGS_VHT_MCS)))
		return rate->legacy;

	if (rate->flags & RATE_INFO_FLAGS_MCS) {
		/* HT MCS index encodes the stream count */
		mcs = rate->mcs % 8;
		nss = rate->mcs / 8 + 1;
	} else {
		mcs = MIN(rate->mcs, 9);
		nss = MAX(rate->nss, 1);
	}

	br = base[mcs] * nss;
	switch (rate->bw) {
	case RATE_INFO_BW_40:
		br = br * 27 / 13;	/* 108 vs 52 data subcarriers */
		break;
	case RATE_INFO_BW_80:
		br = br * 117 / 26;	/* 234 vs 52 data subcarriers */
		break;
	default:
		break;
	}
	if (rate->flags & RATE_INFO_FLAGS_SHORT_GI)
		br = br * 10 / 9;

	return (br + 5) / 10;
}
