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
