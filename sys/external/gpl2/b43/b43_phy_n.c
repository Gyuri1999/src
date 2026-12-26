/*	$NetBSD$	*/
/*
 * bnw(4): build wrapper for the Linux file dist/phy_n.c, and the transmit
 * calibration that file has but never runs.  dist/phy_n.c differs from
 * Linux in four places, corrected after brcmsmac; with them wrong the
 * calibration can not work:
 *  - b43_nphy_gen_load_samples(): the angle was cut to 16 bits, always 0,
 *    and converted to fixed point once more than cordic_calc_iq() wants;
 *  - b43_nphy_load_samples(): the mask for I was shifted, not the value;
 *  - b43_nphy_cal_tx_iq_lo(): it did not wait for a command to finish
 *    (the test of the busy bits was the wrong way round);
 *  - and the result was not copied from 96 to 80.
 * Linux also never sets txcal_bbmult, the level of the tone, and does not
 * choose a gain for the calibration; bnw_nphy_txcal() does that.
 */
#include <sys/cdefs.h>
#include "b43_compat.h"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wmissing-prototypes"
#pragma GCC diagnostic ignored "-Wstrict-prototypes"
#pragma GCC diagnostic ignored "-Wpointer-arith"
#pragma GCC diagnostic ignored "-Wcast-qual"
#include "dist/phy_n.c"

/*
 * Transmit I/Q and LO calibration.  Linux sets perical to 2, and for that
 * value b43_phy_initn() has only a comment, so the chip sends with the
 * coefficients at zero.  The order follows b43_phy_initn() and brcmsmac's
 * wlc_phy_cal_perical_nphy_run().  "on" false puts zero back.  The caller
 * has suspended the MAC.  PHY revision 7 and later only.
 */
int
bnw_nphy_txcal(struct b43_wldev *dev, bool on)
{
	/* what b43_nphy_tx_cal_phy_setup() changes and does not put back */
	static const u16 rfregs[] = {
		0x078, 0x07a, 0x07d, 0x0e5, 0x0e6, 0x0e7, 0x0ec, 0x0f8, 0x0f9,
		0x0fa, 0x0fb, 0x340, 0x341, 0x342, 0x343, 0x344, 0x345, 0x346,
		0x347,
	};
	static const u16 loftregs[] = {
		R2057_TX0_LOFT_FINE_I, R2057_TX0_LOFT_FINE_Q,
		R2057_TX0_LOFT_COARSE_I, R2057_TX0_LOFT_COARSE_Q,
		R2057_TX1_LOFT_FINE_I, R2057_TX1_LOFT_FINE_Q,
		R2057_TX1_LOFT_COARSE_I, R2057_TX1_LOFT_COARSE_Q,
	};
	struct b43_phy_n *nphy = dev->phy.n;
	const bool pwrctrl = nphy->txpwrctrl;
	const u32 *gaintbl = b43_nphy_get_tx_gain_table(dev);
	u16 gain0[2], dac0[2], papd0[2], bbmult0;
	u16 rf[ARRAY_SIZE(rfregs)], zero[4] = { 0, 0, 0, 0 }, c[16];
	static u16 loft0[ARRAY_SIZE(loftregs)];	/* before the first run */
	static bool loft0_valid;
	struct nphy_txgains target;
	int core, i, r, err = 0;

	if (dev->phy.rev < 7 || dev->phy.rev >= 19)
		return -EOPNOTSUPP;

	b43_nphy_tx_power_ctrl(dev, false);
	if (!loft0_valid) {
		for (i = 0; i < (int)ARRAY_SIZE(loftregs); i++)
			loft0[i] = b43_radio_read(dev, loftregs[i]);
		loft0_valid = true;
	}
	if (on) {
		for (i = 0; i < (int)ARRAY_SIZE(rfregs); i++)
			rf[i] = b43_phy_read(dev, rfregs[i]);
		/*
		 * Gain for the calibration, as wlc_phy_precal_txgain_nphy():
		 * entry 10 of the gain table for radio revisions 3, 4 and 6,
		 * entry 0 for the others.  Put back below.
		 */
		b43_ntab_read_bulk(dev, B43_NTAB16(7, 0x110), 2, gain0);
		bbmult0 = b43_ntab_read(dev, B43_NTAB16(15, 87));
		dac0[0] = b43_phy_read(dev, B43_NPHY_AFECTL_DACGAIN1);
		dac0[1] = b43_phy_read(dev, B43_NPHY_AFECTL_DACGAIN2);
		papd0[0] = b43_phy_read(dev, B43_NPHY_PAPD_EN0);
		papd0[1] = b43_phy_read(dev, B43_NPHY_PAPD_EN1);
		if (gaintbl != NULL) {
			const int radio = dev->phy.radio_rev;
			const u32 g = gaintbl[(radio == 3 || radio == 4 ||
			    radio == 6) ? 10 : 0];
			u16 rg[2];

			rg[0] = rg[1] = (g >> 16) & 0xffff;
			b43_phy_write(dev, B43_NPHY_AFECTL_DACGAIN1,
			    (g >> 8) & 7);
			b43_phy_write(dev, B43_NPHY_AFECTL_DACGAIN2,
			    (g >> 8) & 7);
			b43_ntab_write_bulk(dev, B43_NTAB16(7, 0x110), 2, rg);
			b43_ntab_write(dev, B43_NTAB16(15, 87),
			    (g & 0xff) << 8 | (g & 0xff));
		}
		nphy->txcal_bbmult = b43_ntab_read(dev, B43_NTAB16(15, 87));
		target = b43_nphy_get_tx_gains(dev);
		err = b43_nphy_cal_tx_iq_lo(dev, target, true, false);
		/* undo b43_nphy_tx_cal_radio_setup_rev7() */
		for (core = 0; core < 2; core++) {
			const u16 *save =
			    &nphy->tx_rx_cal_radio_saveregs[core * 11];

			r = core ? 0x20 : 0;
			b43_radio_write(dev, r + R2057_TX0_TX_SSI_MASTER,
			    save[0]);
			b43_radio_write(dev, r + R2057_TX0_IQCAL_VCM_HG,
			    save[1]);
			b43_radio_write(dev, r + R2057_TX0_IQCAL_IDAC, save[2]);
			b43_radio_write(dev, r + R2057_TX0_TSSI_VCM, save[3]);
			b43_radio_write(dev, r + R2057_TX0_TX_SSI_MUX, save[5]);
			if (dev->phy.radio_rev != 5)
				b43_radio_write(dev, r + R2057_TX0_TSSIA,
				    save[6]);
			b43_radio_write(dev, r + R2057_TX0_TSSIG, save[7]);
			b43_radio_write(dev, r + R2057_TX0_TSSI_MISC1, save[8]);
		}
		for (i = 0; i < (int)ARRAY_SIZE(rfregs); i++)
			b43_phy_write(dev, rfregs[i], rf[i]);
		b43_ntab_write_bulk(dev, B43_NTAB16(7, 0x110), 2, gain0);
		b43_ntab_write(dev, B43_NTAB16(15, 87), bbmult0);
		b43_phy_write(dev, B43_NPHY_AFECTL_DACGAIN1, dac0[0]);
		b43_phy_write(dev, B43_NPHY_AFECTL_DACGAIN2, dac0[1]);
		b43_phy_write(dev, B43_NPHY_PAPD_EN0, papd0[0]);
		b43_phy_write(dev, B43_NPHY_PAPD_EN1, papd0[1]);
	}
	if (!on || err) {
		b43_ntab_write_bulk(dev, B43_NTAB16(15, 80), 4, zero);
		b43_ntab_write_bulk(dev, B43_NTAB16(15, 88), 4, zero);
		b43_ntab_write_bulk(dev, B43_NTAB16(15, 85), 2, zero);
		b43_ntab_write_bulk(dev, B43_NTAB16(15, 93), 2, zero);
		for (i = 0; i < (int)ARRAY_SIZE(loftregs); i++)
			b43_radio_write(dev, loftregs[i], loft0[i]);
	}
	b43_nphy_tx_pwr_ctrl_coef_setup(dev);
	b43_nphy_tx_power_ctrl(dev, pwrctrl);

	b43_ntab_read_bulk(dev, B43_NTAB16(15, 80), 16, c);
	printf("bnw: tx calibration %s: %d, table", on ? "run" : "off", err);
	for (i = 0; i < 16; i++)
		printf(" %04x", c[i]);
	printf(", level %04x, LO", nphy->txcal_bbmult);
	for (i = 0; i < (int)ARRAY_SIZE(loftregs); i++)
		printf(" %02x", b43_radio_read(dev, loftregs[i]));
	printf("\n");
	return err;
}

/*
 * Receive gain control.  b43_nphy_gain_ctl_workarounds_rev7() of Linux is
 * empty ("TODO"), so the receiver runs with what the initial values and
 * the chip leave.  brcmsmac has two sets for the 2.4 GHz band and 20 MHz,
 * for other revisions of the 2057 radio than ours (14):
 *  0  as Linux: what was there before
 *  1  wlc_phy_workarounds_nphy_gainctrl_2057_rev6(), also its default
 *  2  wlc_phy_workarounds_nphy_gainctrl_2057_rev5()
 * The caller has suspended the MAC.  buf gets the values in the chip.
 */
int
bnw_nphy_rxgain(struct b43_wldev *dev, int mode, char *buf, size_t len)
{
	static const u16 regs[] = {
		0x01c, 0x032, 0x02b, 0x041, 0x037, 0x2ad, 0x038, 0x2ae,
		0x280, 0x283, 0x289, 0x300, 0x301,
	};
	static const u8 lna1_r6[4] = { 9, 14, 19, 24 };
	static const u8 lna1_r5[4] = { 8, 13, 17, 22 };
	static const u8 lna2_r5[4] = { 0xfe, 7, 11, 15 };	/* -2 */
	static const u8 tia_r5[10] = { 0xfc, 0xff, 2, 5, 5, 5, 5, 5, 5, 5 };
	static const u8 tiab_r5[10] = { 0, 1, 2, 3, 3, 3, 3, 3, 3, 3 };
	static u16 reg0[ARRAY_SIZE(regs)];
	static u8 gain0[2][34], bits0[2][10];	/* 8 to 0x29; 0x20 to 0x29 */
	static bool valid;
	u8 g[34];
	size_t n = 0;
	int c, i;

	if (dev->phy.rev < 7 || dev->phy.rev >= 19)
		return -EOPNOTSUPP;
	if (b43_current_band(dev->wl) != NL80211_BAND_2GHZ || b43_is_40mhz(dev))
		return -EOPNOTSUPP;

	b43_nphy_stay_in_carrier_search(dev, true);
	if (!valid) {
		for (i = 0; i < (int)ARRAY_SIZE(regs); i++)
			reg0[i] = b43_phy_read(dev, regs[i]);
		for (c = 0; c < 2; c++) {
			b43_ntab_read_bulk(dev, B43_NTAB8(c, 8), 34, gain0[c]);
			b43_ntab_read_bulk(dev, B43_NTAB8(2 + c, 0x20), 10,
			    bits0[c]);
		}
		/* what the carrier search has changed for the moment */
		reg0[2] = dev->phy.n->clip_state[0];
		reg0[3] = dev->phy.n->clip_state[1];
		valid = true;
	}
	if (mode >= 0) {
		/* each set starts from the original values */
		for (i = 0; i < (int)ARRAY_SIZE(regs); i++)
			if (regs[i] != 0x02b && regs[i] != 0x041)
				b43_phy_write(dev, regs[i], reg0[i]);
		dev->phy.n->clip_state[0] = reg0[2];
		dev->phy.n->clip_state[1] = reg0[3];
		for (c = 0; c < 2; c++) {
			b43_ntab_write_bulk(dev, B43_NTAB8(c, 8), 34, gain0[c]);
			b43_ntab_write_bulk(dev, B43_NTAB8(2 + c, 0x20), 10,
			    bits0[c]);
		}
	}
	if (mode > 0) {
		b43_phy_set(dev, 0x01c, 1 << 13);
		b43_phy_set(dev, 0x032, 1 << 13);
		b43_phy_maskset(dev, 0x289, 0xff00, 0x46);
	}
	if (mode == 1) {
		for (c = 0; c < 2; c++)
			b43_ntab_write_bulk(dev, B43_NTAB8(c, 8), 4, lna1_r6);
		b43_phy_maskset(dev, 0x283, 0xff00, 0x40);
		b43_phy_maskset(dev, 0x300, 0xffc0, 13);
		b43_phy_maskset(dev, 0x301, 0xffc0, 13);
	} else if (mode == 2) {
		b43_phy_maskset(dev, 0x283, 0xff00, 0x3c);
		b43_phy_maskset(dev, 0x280, 0xff00, 0x3c);
		for (c = 0; c < 2; c++) {
			b43_ntab_write_bulk(dev, B43_NTAB8(c, 8), 4, lna1_r5);
			b43_ntab_write_bulk(dev, B43_NTAB8(c, 0x10), 4,
			    lna2_r5);
			b43_ntab_write_bulk(dev, B43_NTAB8(c, 0x20), 10,
			    tia_r5);
			b43_ntab_write_bulk(dev, B43_NTAB8(2 + c, 0x20), 10,
			    tiab_r5);
		}
		b43_phy_write(dev, 0x037, 0x74);
		b43_phy_write(dev, 0x2ad, 0x74);
		b43_phy_write(dev, 0x038, 0x18);
		b43_phy_write(dev, 0x2ae, 0x18);
		/* 0x2b and 0x41, written when the carrier search ends */
		dev->phy.n->clip_state[0] = 0xe8;
		dev->phy.n->clip_state[1] = 0xe8;
		b43_phy_maskset(dev, 0x300, 0xffc0, 0x12);
		b43_phy_maskset(dev, 0x301, 0xffc0, 0x12);
	}
	b43_ntab_read_bulk(dev, B43_NTAB8(0, 8), 34, g);
	b43_nphy_stay_in_carrier_search(dev, false);
	if (mode >= 0)
		b43_nphy_force_rf_sequence(dev, B43_RFSEQ_RESET2RX);

	for (i = 0; i < (int)ARRAY_SIZE(regs) && n < len; i++)
		n += snprintf(buf + n, len - n, "%x:%04x ", regs[i],
		    b43_phy_read(dev, regs[i]));
	for (i = 0; i < 34 && n < len; i++)
		if (i < 4 || (i >= 8 && i < 12) || i >= 24)
			n += snprintf(buf + n, len - n, "%s%d",
			    i == 0 ? "lna1 " : i == 8 ? " lna2 " :
			    i == 24 ? " tia " : ",", (int)(int8_t)g[i]);
	return 0;
}
