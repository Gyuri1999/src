/*	$NetBSD$	*/

/*
 * Interface between bnw(4) (sys/arch/evbmips/bcm63381/if_bnw.c) and the
 * imported b43 PHY code.  Neither side sees the other's headers.
 */

#ifndef _BNW_PHY_H_
#define _BNW_PHY_H_

struct bnw_phy;

struct bnw_phy_args {
	void		*sc;		/* passed back to the bnw_* accessors */
	const char	*name;		/* device name for messages */
	uint16_t	chip_id;
	uint8_t		chip_rev;
	uint8_t		chip_pkg;
	uint8_t		core_rev;	/* 802.11 core revision */
	uint32_t	cc_addr;	/* ChipCommon backplane address */
	uint32_t	d11_addr;	/* 802.11 core */
	uint32_t	d11_wrap;	/* 802.11 core wrapper */
	const uint8_t	*sprom;		/* SROM rev 8 image, big-endian words */
	size_t		sprom_len;
	uint16_t	fw_rev;
	uint16_t	fw_patch;
};

/* provided by if_bnw.c: 802.11 core registers and raw backplane access */
uint16_t	bnw_reg_read2(void *, uint16_t);
void		bnw_reg_write2(void *, uint16_t, uint16_t);
uint32_t	bnw_reg_read4(void *, uint16_t);
void		bnw_reg_write4(void *, uint16_t, uint32_t);
uint32_t	bnw_bp_read4(void *, uint32_t);
void		bnw_bp_write4(void *, uint32_t, uint32_t);

/* provided by b43_glue.c */
struct bnw_phy *bnw_phy_attach(const struct bnw_phy_args *);
int		bnw_phy_chip_init(struct bnw_phy *, const void *, size_t,
		    const void *, size_t, int);
int		bnw_phy_set_channel(struct bnw_phy *, int);
void		bnw_phy_set_txpower(struct bnw_phy *, int);
int	bnw_phy_txcal(struct bnw_phy *, bool);
int		bnw_phy_rxgain(struct bnw_phy *, int);
#define	BNW_TXSET_TAIL	0x1	/* see bnw_nphy_txset() */
#define	BNW_TXSET_CCK1	0x2
int		bnw_phy_txset(struct bnw_phy *, int);
int		bnw_phy_rxset(struct bnw_phy *, int, u_int, u_int, bool);
int		bnw_phy_rxshow(struct bnw_phy *, char *, size_t);
void		bnw_phy_ucstat(struct bnw_phy *, char *, size_t);
int		bnw_phy_rxtest(struct bnw_phy *, int, unsigned int, uint16_t *);
int		bnw_phy_rx_start(struct bnw_phy *, int);
void		bnw_phy_rx_stop(struct bnw_phy *);
void		bnw_phy_run(struct bnw_phy *);
void		bnw_phy_mac_enable(struct bnw_phy *);
void		bnw_phy_mac_suspend(struct bnw_phy *);
void		bnw_phy_set_addrs(struct bnw_phy *, const uint8_t *,
		    const uint8_t *);
void		bnw_phy_set_opmode(struct bnw_phy *, int, int, int);
int		bnw_phy_beacon_set(struct bnw_phy *, const uint8_t *, size_t);
uint32_t	bnw_phy_beacon_interval(struct bnw_phy *, int, int);
void		bnw_phy_set_slot(struct bnw_phy *, int);
void		bnw_phy_pmq_drain(struct bnw_phy *);
void		bnw_phy_mcast_cookie(struct bnw_phy *, uint16_t);
void		bnw_phy_key_write(struct bnw_phy *, int, int, const uint8_t *,
		    const uint8_t *);
void		bnw_phy_debug(struct bnw_phy *, const char *);
void		bnw_phy_get_macaddr(struct bnw_phy *, uint8_t *);

#endif /* _BNW_PHY_H_ */
