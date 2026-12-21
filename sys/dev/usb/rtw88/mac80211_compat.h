/*	$NetBSD$	*/

/*
 * Tiny stand-in for <net/mac80211.h> / <net/cfg80211.h> containing only
 * the types, fields and constants the kept rtw88 chip-level code touches.
 *
 * The struct names are the Linux ones so the upstream sources compile
 * unmodified.  None of them collides with a NetBSD net80211 struct
 * definition (struct ieee80211_channel is only ever used as an
 * incomplete pointer type here), so the glue may include both this and
 * <net80211/ieee80211_var.h>, preferably in that order.
 */

#ifndef _RTW88_MAC80211_COMPAT_H_
#define _RTW88_MAC80211_COMPAT_H_

#define IEEE80211_NUM_ACS	4
#define IEEE80211_NUM_TIDS	16
#define IEEE80211_MAX_SSID_LEN	32
#define IEEE80211_MAX_DATA_LEN	2304
#define IEEE80211_HT_MPDU_DENSITY_NONE	0
#define IEEE80211_HT_MPDU_DENSITY_0_25	1
#define IEEE80211_HT_MPDU_DENSITY_0_5	2
#define IEEE80211_HT_MPDU_DENSITY_1	3
#define IEEE80211_HT_MPDU_DENSITY_2	4
#define IEEE80211_HT_MPDU_DENSITY_4	5
#define IEEE80211_HT_MPDU_DENSITY_8	6
#define IEEE80211_HT_MPDU_DENSITY_16	7

enum ieee80211_ac_numbers {
	IEEE80211_AC_VO		= 0,
	IEEE80211_AC_VI		= 1,
	IEEE80211_AC_BE		= 2,
	IEEE80211_AC_BK		= 3,
};

enum nl80211_band {
	NL80211_BAND_2GHZ,
	NL80211_BAND_5GHZ,
	NL80211_BAND_60GHZ,
	NL80211_BAND_6GHZ,
	NL80211_BAND_S1GHZ,
	NL80211_BAND_LC,
	NUM_NL80211_BANDS,
};

enum nl80211_dfs_regions {
	NL80211_DFS_UNSET	= 0,
	NL80211_DFS_FCC		= 1,
	NL80211_DFS_ETSI	= 2,
	NL80211_DFS_JP		= 3,
};

enum nl80211_chan_width {
	NL80211_CHAN_WIDTH_20_NOHT,
	NL80211_CHAN_WIDTH_20,
	NL80211_CHAN_WIDTH_40,
	NL80211_CHAN_WIDTH_80,
	NL80211_CHAN_WIDTH_80P80,
	NL80211_CHAN_WIDTH_160,
	NL80211_CHAN_WIDTH_5,
	NL80211_CHAN_WIDTH_10,
};

/* embedded by value in struct rtw_vif */
struct ieee80211_tx_queue_params {
	u16	txop;
	u16	cw_min;
	u16	cw_max;
	u8	aifs;
	bool	acm;
	bool	uapsd;
};

/* embedded by value in struct rtw_ra_report */
enum rate_info_flags {
	RATE_INFO_FLAGS_MCS		= BIT(0),
	RATE_INFO_FLAGS_VHT_MCS		= BIT(1),
	RATE_INFO_FLAGS_SHORT_GI	= BIT(2),
};

enum rate_info_bw {
	RATE_INFO_BW_20 = 0,
	RATE_INFO_BW_5,
	RATE_INFO_BW_10,
	RATE_INFO_BW_40,
	RATE_INFO_BW_80,
	RATE_INFO_BW_160,
};

struct rate_info {
	u16	flags;
	u16	legacy;		/* units of 100 kbit/s */
	u8	mcs;
	u8	nss;
	u8	bw;
};

/* bit rate in 100 kbit/s units; implemented in rtw88_compat.c */
u32 cfg80211_calculate_bitrate(struct rate_info *rate);

/* embedded by value in struct rtw_pno_request */
struct cfg80211_sched_scan_plan {
	u32	interval;
	u32	iterations;
};

/*
 * Security key as seen by sec.c (rtw_sec_write_cam): the glue fills one
 * of these from its net80211 key before calling rtw_sec_write_cam().
 */
#define IEEE80211_KEY_FLAG_PAIRWISE	BIT(3)
struct ieee80211_key_conf {
	u32	cipher;
	u8	icv_len;
	u8	iv_len;
	u8	hw_key_idx;
	s8	keyidx;
	u16	flags;
	u8	keylen;
	u8	key[32];
};

/*
 * Station: sec.c needs ->addr, the RA/RSSI code needs ->drv_priv which
 * holds the struct rtw_sta_info.  The glue allocates
 * sizeof(struct ieee80211_sta) + sizeof(struct rtw_sta_info).
 */
struct ieee80211_sta {
	u8	addr[ETH_ALEN];
	u16	aid;
	u8	drv_priv[] __aligned(8);
};

/* 802.11 MAC header (same layout as NetBSD's struct ieee80211_frame) */
struct ieee80211_hdr {
	__le16	frame_control;
	__le16	duration_id;
	u8	addr1[ETH_ALEN];
	u8	addr2[ETH_ALEN];
	u8	addr3[ETH_ALEN];
	__le16	seq_ctrl;
} __packed;

#define IEEE80211_FCTL_FTYPE	0x000c
#define IEEE80211_FCTL_STYPE	0x00f0
#define IEEE80211_FCTL_TODS	0x0100
#define IEEE80211_FCTL_FROMDS	0x0200
#define IEEE80211_FTYPE_MGMT	0x0000
#define IEEE80211_FTYPE_CTL	0x0004
#define IEEE80211_FTYPE_DATA	0x0008

static inline bool
ieee80211_has_tods(__le16 fc)
{
	return (fc & cpu_to_le16(IEEE80211_FCTL_TODS)) != 0;
}

static inline bool
ieee80211_has_fromds(__le16 fc)
{
	return (fc & cpu_to_le16(IEEE80211_FCTL_FROMDS)) != 0;
}

static inline bool
ieee80211_is_ctl(__le16 fc)
{
	return (fc & cpu_to_le16(IEEE80211_FCTL_FTYPE)) ==
	    cpu_to_le16(IEEE80211_FTYPE_CTL);
}

/* the BSS fields of a vif the kept code reads */
struct ieee80211_bss_conf {
	u8	bssid[ETH_ALEN];
	u16	aid;
	u16	beacon_int;
	u8	dtim_period;
	s32	cqm_rssi_thold;
	u32	cqm_rssi_hyst;
	struct {
		u8	membership[8];
		u8	position[16];
	} mu_group;		/* bf.c rtw_bf_set_gid_table() */
};

enum nl80211_iftype {
	NL80211_IFTYPE_UNSPECIFIED,
	NL80211_IFTYPE_ADHOC,
	NL80211_IFTYPE_STATION,
	NL80211_IFTYPE_AP,
	NL80211_IFTYPE_AP_VLAN,
	NL80211_IFTYPE_WDS,
	NL80211_IFTYPE_MONITOR,
	NL80211_IFTYPE_MESH_POINT,
};

/* Interface: rtw_vif lives in ->drv_priv (see rtwvif_to_vif()). */
struct ieee80211_vif {
	enum nl80211_iftype type;
	u8	addr[ETH_ALEN];
	struct ieee80211_bss_conf bss_conf;
	u8	drv_priv[] __aligned(8);
};

/* only needed for rtwtxq_to_txq() in main.h */
struct ieee80211_txq {
	struct ieee80211_vif *vif;
	struct ieee80211_sta *sta;
	u8	tid;
	u8	drv_priv[] __aligned(8);
};

/* struct ieee80211_hw: hci.h uses hw->queues in rtw_hci_flush_all_queues */
struct ieee80211_hw {
	void	*priv;
	u16	queues;
};

/*
 * Interface / station iteration (util.h rtw_iterate_*_atomic, util.c
 * rtw_iterate_vifs/stas).  IMPLEMENTED BY THE NETBSD GLUE: call
 * iterator(data, vif->addr, vif) for each active vif / iterator(data, sta)
 * for each associated station.  Must not sleep.
 */
#define IEEE80211_IFACE_ITER_NORMAL	0
void ieee80211_iterate_active_interfaces_atomic(struct ieee80211_hw *hw,
    u32 iter_flags,
    void (*iterator)(void *data, u8 *mac, struct ieee80211_vif *vif),
    void *data);
void ieee80211_iterate_stations_atomic(struct ieee80211_hw *hw,
    void (*iterator)(void *data, struct ieee80211_sta *sta),
    void *data);

/* used only as incomplete pointer types by the kept code */
struct ieee80211_channel;
struct ieee80211_scan_request;
struct cfg80211_sar_specs;
struct cfg80211_wowlan;
struct cfg80211_ssid;
struct ieee80211_scan_ies;
struct ieee80211_rx_status;
struct ieee80211_tx_control;
struct cfg80211_bitrate_mask;
struct cfg80211_scan_request;
struct cfg80211_match_set;
struct cfg80211_chan_def;
struct wiphy_wowlan_support;

#endif /* _RTW88_MAC80211_COMPAT_H_ */
