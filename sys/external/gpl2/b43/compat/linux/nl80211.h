/*	$NetBSD$	*/
/* the few nl80211/cfg80211/mac80211 types the b43 PHY code looks at */
#ifndef _B43_COMPAT_NL80211_H_
#define _B43_COMPAT_NL80211_H_

#include "b43_compat.h"

enum nl80211_band {
	NL80211_BAND_2GHZ,
	NL80211_BAND_5GHZ,
};

enum nl80211_iftype {
	NL80211_IFTYPE_UNSPECIFIED,
	NL80211_IFTYPE_ADHOC,
	NL80211_IFTYPE_STATION,
	NL80211_IFTYPE_AP,
};

enum nl80211_channel_type {
	NL80211_CHAN_NO_HT,
	NL80211_CHAN_HT20,
	NL80211_CHAN_HT40MINUS,
	NL80211_CHAN_HT40PLUS,
};

enum nl80211_chan_width {
	NL80211_CHAN_WIDTH_20_NOHT,
	NL80211_CHAN_WIDTH_20,
	NL80211_CHAN_WIDTH_40,
};

/* named b43_* so that they never meet NetBSD's net80211 structures */
#define	ieee80211_channel	b43_ieee80211_channel
#define	ieee80211_hw		b43_ieee80211_hw
#define	ieee80211_conf		b43_ieee80211_conf

struct ieee80211_channel {
	enum nl80211_band band;
	u32 center_freq;
	u16 hw_value;
	u32 flags;
	int max_power;		/* dBm */
};
#define	IEEE80211_CHAN_NO_IR	0x0002

struct cfg80211_chan_def {
	struct ieee80211_channel *chan;
	enum nl80211_chan_width width;
	u32 center_freq1;
};

struct ieee80211_conf {
	int power_level;
	struct cfg80211_chan_def chandef;
};

struct ieee80211_hw {
	struct ieee80211_conf conf;
	void *priv;
};

enum nl80211_channel_type
	cfg80211_get_chandef_type(const struct cfg80211_chan_def *);

#endif
