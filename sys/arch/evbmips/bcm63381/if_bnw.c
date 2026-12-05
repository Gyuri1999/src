/*	$NetBSD$	*/

/*
 * bnw: Broadcom BCM43217 (and relatives) 802.11 N-PHY wireless, on an AI
 * (BCMA) backplane behind a PCIe host interface.
 *
 * Stage 1: map BAR0, check PMU/clocks, take the 802.11 core out of
 * reset through its AI wrapper and read the PHY and radio identification.
 * Stage 2 (after root is mounted): load the b43 microcode
 * (/libdata/firmware/bnw/ucode30_mimo.fw, cut from Broadcom's wl driver
 * with b43-fwcutter) into the core and start it.
 * Stage 3: hand the chip to the b43 PHY code (sys/external/gpl2/b43):
 * SPROM image, initial values, PHY and radio init, channel.
 * No interface is attached yet.
 *
 * BAR0 (32 KiB): 0x0000 window 1 (backplane address in config 0x80),
 * 0x1000 window 2 (config 0x84).
 * A core in reset answers with an (imprecise) bus error: never touch the
 * 802.11 core before bnw_core_reset().
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/endian.h>
#include <sys/systm.h>

#include <mips/cache.h>
#include <mips/cpuregs.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcidevs.h>

#include <dev/firmload.h>

#include <external/gpl2/b43/bnw_phy.h>

#define	BNW_PCI_BAR0_WIN	0x80
#define	BNW_PCI_BAR0_WIN2	0x84
#define	BNW_WIN1		0x0000
#define	BNW_WIN2		0x1000
#define	BNW_CC			BNW_WIN1	/* while window 1 is on it */

#define	BNW_ADDR_CC		0x18000000
#define	BNW_ADDR_D11		0x18001000
#define	BNW_ADDR_D11_WRAP	0x18101000

/* ChipCommon */
#define	CC_CHIPID		0x000
#define	CC_CLKCTLST		0x1e0
#define	 CC_CLKCTLST_ALPAVAIL	0x00010000
#define	 CC_CLKCTLST_HTAVAIL	0x00020000
#define	CC_PMUCTL		0x600
#define	CC_PMUCAP		0x604
#define	CC_PMUST		0x608
#define	CC_PMU_RES_STATE	0x60c
#define	CC_PMU_MINRES		0x618
#define	CC_PMU_MAXRES		0x61c

/* AI wrapper */
#define	AI_IOCTL		0x408
#define	 AI_IOCTL_CLK		0x0001
#define	 AI_IOCTL_FGC		0x0002
#define	 AI_IOCTL_PHY_CLKEN	0x0004
#define	 AI_IOCTL_PHY_RESET	0x0008
#define	 AI_IOCTL_PHY_BW_20MHZ	0x0040	/* 20 MHz channel, 80 MHz PHY clock */
#define	 AI_IOCTL_GMODE		0x2000
#define	AI_IOST			0x500
#define	AI_RESETCTL		0x800
#define	 AI_RESETCTL_RESET	0x0001

/* 802.11 core */
#define	D11_MACCTL		0x120
#define	 D11_MACCTL_PSM_RUN	0x00000002
#define	 D11_MACCTL_PSM_JMP0	0x00000004
#define	 D11_MACCTL_IHR_EN	0x00000400
#define	 D11_MACCTL_GMODE	0x80000000
#define	D11_IRQ_REASON		0x128
#define	 D11_IRQ_MAC_SUSPENDED	0x00000001
#define	D11_IRQ_MASK		0x12c
#define	D11_SHM_CTL		0x160
#define	D11_SHM_DATA		0x164
#define	D11_SHM_DATA_UNAL	0x166
#define	D11_CLKCTLST		0x1e0
#define	 D11_CLKCTLST_FORCEHT	0x00000002
#define	 D11_CLKCTLST_PLLREQ	0x00000300	/* 802.11 + PHY PLL */
#define	 D11_CLKCTLST_HTAVAIL	0x00020000
#define	 D11_CLKCTLST_PLLST	0x03000000

/* shared memory routing */
#define	SHM_UCODE		0x0000
#define	SHM_SHARED		0x0001
#define	SHM_SCRATCH		0x0002
#define	SHM_AUTOINC_W		0x0100
#define	SHM_SH_UCODEREV		0x0000
#define	SHM_SH_UCODEPATCH	0x0002
#define	SHM_SH_UCODEDATE	0x0004
#define	SHM_SH_UCODETIME	0x0006

#define	BNW_FW_UCODE		"ucode30_mimo.fw"
#define	BNW_FW_INITVALS		"n16initvals30.fw"
#define	BNW_FW_BSINITVALS	"n16bsinitvals30.fw"
#define	BNW_FW_SPROM		"sprom.bin"
#define	 D11_MACCTL_SHM_EN	0x00000100
#define	 D11_MACCTL_INFRA	0x00020000
#define	D11_RADIO_CTL		0x3d8
#define	D11_RADIO_DATA		0x3da
#define	D11_PHY_VER		0x3e0

struct bnw_softc {
	device_t		sc_dev;
	pci_chipset_tag_t	sc_pc;
	pcitag_t		sc_tag;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	bus_size_t		sc_size;
	int			sc_x16;		/* address fix for 16-bit */
	bool			sc_swap16;
	bool			sc_core_up;
	uint16_t		sc_fwrev, sc_fwpatch;
	uint32_t		sc_chipid;
	uint32_t		sc_win2;	/* backplane address of window 2 */
	uint8_t			sc_d11rev;
	struct bnw_phy		*sc_phy;
	bus_dma_tag_t		sc_dmat;
	bus_dma_segment_t	sc_rxseg;
	uint8_t			*sc_rxkva;
};

static int	bnw_match(device_t, cfdata_t, void *);
static void	bnw_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(bnw, sizeof(struct bnw_softc),
    bnw_match, bnw_attach, NULL, NULL);

static inline uint32_t
bnw_rd4(struct bnw_softc *sc, bus_size_t o)
{
	return bus_space_read_4(sc->sc_bst, sc->sc_bsh, o);
}

static inline void
bnw_wr4(struct bnw_softc *sc, bus_size_t o, uint32_t v)
{
	bus_space_write_4(sc->sc_bst, sc->sc_bsh, o, v);
}

static inline uint16_t
bnw_rd2(struct bnw_softc *sc, bus_size_t o)
{
	uint16_t v = bus_space_read_2(sc->sc_bst, sc->sc_bsh, o ^ sc->sc_x16);

	return sc->sc_swap16 ? bswap16(v) : v;
}

static inline void
bnw_wr2(struct bnw_softc *sc, bus_size_t o, uint16_t v)
{
	bus_space_write_2(sc->sc_bst, sc->sc_bsh, o ^ sc->sc_x16,
	    sc->sc_swap16 ? bswap16(v) : v);
}

/* 802.11 core registers and backplane access for the PHY code */
uint16_t
bnw_reg_read2(void *v, uint16_t o)
{
	return bnw_rd2(v, BNW_WIN1 + o);
}

void
bnw_reg_write2(void *v, uint16_t o, uint16_t val)
{
	bnw_wr2(v, BNW_WIN1 + o, val);
}

uint32_t
bnw_reg_read4(void *v, uint16_t o)
{
	return bnw_rd4(v, BNW_WIN1 + o);
}

void
bnw_reg_write4(void *v, uint16_t o, uint32_t val)
{
	bnw_wr4(v, BNW_WIN1 + o, val);
}

static bus_size_t
bnw_win2(struct bnw_softc *sc, uint32_t addr)
{
	const uint32_t base = addr & ~0xfffU;

	if (sc->sc_win2 != base) {
		pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN2, base);
		sc->sc_win2 = base;
	}
	return BNW_WIN2 + (addr & 0xfff);
}

uint32_t
bnw_bp_read4(void *v, uint32_t addr)
{
	struct bnw_softc *sc = v;

	return bnw_rd4(sc, bnw_win2(sc, addr));
}

void
bnw_bp_write4(void *v, uint32_t addr, uint32_t val)
{
	struct bnw_softc *sc = v;

	bnw_wr4(sc, bnw_win2(sc, addr), val);
}

/*
 * The host bridge returns 32-bit values as they are; find out where the
 * 16-bit halves of a register are, using the chip id (low half of
 * ChipCommon register 0).
 */
static bool
bnw_probe_16bit(struct bnw_softc *sc)
{
	const uint16_t want = bnw_rd4(sc, BNW_CC + CC_CHIPID) & 0xffff;

	for (int x = 0; x <= 2; x += 2) {
		for (int s = 0; s <= 1; s++) {
			sc->sc_x16 = x;
			sc->sc_swap16 = s;
			if (bnw_rd2(sc, BNW_CC + CC_CHIPID) == want) {
				aprint_normal_dev(sc->sc_dev, "16-bit access:"
				    " address ^ %d%s\n", x, s ? ", swapped" : "");
				return true;
			}
		}
	}
	return false;
}

/* As Linux bcma_core_enable() + b43_bcma_phy_reset(). */
static void
bnw_core_reset(struct bnw_softc *sc)
{
	const bus_size_t w = BNW_WIN2;
	uint32_t flags = AI_IOCTL_PHY_CLKEN | AI_IOCTL_PHY_RESET |
	    AI_IOCTL_PHY_BW_20MHZ | AI_IOCTL_GMODE;

	/* into reset */
	if ((bnw_rd4(sc, w + AI_RESETCTL) & AI_RESETCTL_RESET) == 0) {
		bnw_wr4(sc, w + AI_IOCTL, flags);
		(void)bnw_rd4(sc, w + AI_IOCTL);
		delay(10);
		bnw_wr4(sc, w + AI_RESETCTL, AI_RESETCTL_RESET);
		delay(1000);
	}
	/* and out, with the clock forced on meanwhile */
	bnw_wr4(sc, w + AI_IOCTL, AI_IOCTL_CLK | AI_IOCTL_FGC | flags);
	(void)bnw_rd4(sc, w + AI_IOCTL);
	bnw_wr4(sc, w + AI_RESETCTL, 0);
	(void)bnw_rd4(sc, w + AI_RESETCTL);
	delay(1000);
	bnw_wr4(sc, w + AI_IOCTL, AI_IOCTL_CLK | flags);
	(void)bnw_rd4(sc, w + AI_IOCTL);
	delay(2000);

	/* PHY reset: force clock, release PHY reset, unforce */
	flags = bnw_rd4(sc, w + AI_IOCTL);
	bnw_wr4(sc, w + AI_IOCTL, flags | AI_IOCTL_FGC);
	delay(1);
	flags &= ~AI_IOCTL_PHY_RESET;
	bnw_wr4(sc, w + AI_IOCTL, flags | AI_IOCTL_FGC);
	delay(1);
	bnw_wr4(sc, w + AI_IOCTL, flags);
	(void)bnw_rd4(sc, w + AI_IOCTL);
	delay(2000);
}

static void
bnw_shm_ctl(struct bnw_softc *sc, uint16_t routing, uint16_t off)
{
	bnw_wr4(sc, D11_SHM_CTL, ((uint32_t)routing << 16) | off);
}

static uint16_t
bnw_shm_read2(struct bnw_softc *sc, uint16_t routing, uint16_t off)
{
	if (routing == SHM_SHARED) {
		if (off & 3) {
			bnw_shm_ctl(sc, routing, off >> 2);
			return bnw_rd2(sc, D11_SHM_DATA_UNAL);
		}
		off >>= 2;
	}
	bnw_shm_ctl(sc, routing, off);
	return bnw_rd2(sc, D11_SHM_DATA);
}

static void
bnw_shm_write2(struct bnw_softc *sc, uint16_t routing, uint16_t off,
    uint16_t v)
{
	if (routing == SHM_SHARED) {
		if (off & 3) {
			bnw_shm_ctl(sc, routing, off >> 2);
			bnw_wr2(sc, D11_SHM_DATA_UNAL, v);
			return;
		}
		off >>= 2;
	}
	bnw_shm_ctl(sc, routing, off);
	bnw_wr2(sc, D11_SHM_DATA, v);
}

/* A b43 firmware file: 8 byte header, then big-endian words. */
struct bnw_fw_hdr {
	uint8_t		type;		/* 'u' ucode, 'p' pcm, 'i' initvals */
	uint8_t		ver;		/* 1 */
	uint8_t		pad[2];
	uint32_t	size;		/* big-endian; bytes for 'u' */
} __packed;

static int
bnw_fw_load(struct bnw_softc *sc, const char *name, char type,
    uint8_t **bufp, size_t *lenp)
{
	firmware_handle_t fh;
	struct bnw_fw_hdr *h;
	uint8_t *buf;
	size_t len;
	int error;

	if ((error = firmware_open("bnw", name, &fh)) != 0) {
		aprint_error_dev(sc->sc_dev, "can't open firmware %s (%d)\n",
		    name, error);
		return error;
	}
	len = firmware_get_size(fh);
	if (len <= sizeof(*h) || len > 1024 * 1024) {
		firmware_close(fh);
		return EINVAL;
	}
	buf = firmware_malloc(len);
	error = firmware_read(fh, 0, buf, len);
	firmware_close(fh);
	h = (struct bnw_fw_hdr *)buf;
	if (error == 0 && (h->type != type || h->ver != 1 ||
	    (type == 'u' && (be32toh(h->size) != len - sizeof(*h) ||
	    (len & 3) != 0)))) {
		aprint_error_dev(sc->sc_dev, "firmware %s: bad header\n", name);
		error = EINVAL;
	}
	if (error != 0) {
		firmware_free(buf, len);
		return error;
	}
	*bufp = buf;
	*lenp = len;
	return 0;
}

/* As Linux b43_upload_microcode(). */
static int
bnw_ucode_start(struct bnw_softc *sc)
{
	uint8_t *fw;
	size_t fwlen, n;
	uint32_t macctl, irq = 0;
	uint16_t date, time;
	int error, i;

	if ((error = bnw_fw_load(sc, BNW_FW_UCODE, 'u', &fw, &fwlen)) != 0)
		return error;

	/* fast clock, PLLs for MAC and PHY */
	bnw_wr4(sc, D11_CLKCTLST, bnw_rd4(sc, D11_CLKCTLST) |
	    D11_CLKCTLST_FORCEHT | D11_CLKCTLST_PLLREQ);
	for (i = 0; i < 1500; i++) {
		if ((bnw_rd4(sc, D11_CLKCTLST) & (D11_CLKCTLST_HTAVAIL |
		    D11_CLKCTLST_PLLST)) == (D11_CLKCTLST_HTAVAIL |
		    D11_CLKCTLST_PLLST))
			break;
		delay(10);
	}
	aprint_normal_dev(sc->sc_dev, "d11 clkctlst 0x%08x\n",
	    bnw_rd4(sc, D11_CLKCTLST));

	bnw_wr4(sc, D11_IRQ_MASK, 0);
	macctl = bnw_rd4(sc, D11_MACCTL);
	macctl &= ~D11_MACCTL_PSM_RUN;
	macctl |= D11_MACCTL_GMODE | D11_MACCTL_IHR_EN | D11_MACCTL_SHM_EN |
	    D11_MACCTL_INFRA | D11_MACCTL_PSM_JMP0;
	bnw_wr4(sc, D11_MACCTL, macctl);

	for (i = 0; i < 64; i++)
		bnw_shm_write2(sc, SHM_SCRATCH, i, 0);
	for (i = 0; i < 4096; i += 2)
		bnw_shm_write2(sc, SHM_SHARED, i, 0);

	bnw_shm_ctl(sc, SHM_UCODE | SHM_AUTOINC_W, 0);
	for (n = sizeof(struct bnw_fw_hdr); n < fwlen; n += 4) {
		bnw_wr4(sc, D11_SHM_DATA, be32dec(fw + n));
		delay(10);
	}
	firmware_free(fw, fwlen);

	bnw_wr4(sc, D11_IRQ_REASON, 0xffffffff);
	macctl = bnw_rd4(sc, D11_MACCTL);
	bnw_wr4(sc, D11_MACCTL,
	    (macctl & ~D11_MACCTL_PSM_JMP0) | D11_MACCTL_PSM_RUN);

	for (i = 0; i < 100; i++) {
		irq = bnw_rd4(sc, D11_IRQ_REASON);
		if (irq == D11_IRQ_MAC_SUSPENDED)
			break;
		delay(10000);
	}
	if (irq != D11_IRQ_MAC_SUSPENDED) {
		aprint_error_dev(sc->sc_dev, "microcode does not respond "
		    "(irq reason 0x%08x, macctl 0x%08x)\n", irq,
		    bnw_rd4(sc, D11_MACCTL));
		macctl = bnw_rd4(sc, D11_MACCTL);
		bnw_wr4(sc, D11_MACCTL,
		    (macctl & ~D11_MACCTL_PSM_RUN) | D11_MACCTL_PSM_JMP0);
		return ENXIO;
	}
	(void)bnw_rd4(sc, D11_IRQ_REASON);

	sc->sc_fwrev = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODEREV);
	sc->sc_fwpatch = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODEPATCH);
	date = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODEDATE);
	time = bnw_shm_read2(sc, SHM_SHARED, SHM_SH_UCODETIME);
	aprint_normal_dev(sc->sc_dev, "microcode %u.%u (20%02u-%02u-%02u "
	    "%02u:%02u:%02u) running after %d ms\n", sc->sc_fwrev,
	    sc->sc_fwpatch, (date >> 12) & 0xf, (date >> 8) & 0xf,
	    date & 0xff, (time >> 11) & 0x1f, (time >> 5) & 0x3f,
	    time & 0x1f, i * 10);
	return 0;
}

/* a file without b43 header (the SPROM image) */
static int
bnw_file_load(struct bnw_softc *sc, const char *name, uint8_t **bufp,
    size_t *lenp)
{
	firmware_handle_t fh;
	int error;

	if ((error = firmware_open("bnw", name, &fh)) != 0) {
		aprint_error_dev(sc->sc_dev, "can't open %s (%d)\n", name,
		    error);
		return error;
	}
	*lenp = firmware_get_size(fh);
	if (*lenp == 0 || *lenp > 4096) {
		firmware_close(fh);
		return EINVAL;
	}
	*bufp = firmware_malloc(*lenp);
	error = firmware_read(fh, 0, *bufp, *lenp);
	firmware_close(fh);
	if (error != 0)
		firmware_free(*bufp, *lenp);
	return error;
}

/*
 * Receive DMA test, polled: one 64-bit ring on FIFO 0, as Linux b43 sets
 * it up for firmware >= 598 (receive header, then the frame at offset 38).
 * Prints the networks whose beacons arrive on channels 1, 6 and 11.
 */
#define	D11_DMA0_RXCTL		0x220
#define	 DMA64_RXENABLE		0x00000001
#define	 DMA64_RXPARITYDIS	0x00000800
#define	D11_DMA0_RXINDEX	0x224
#define	D11_DMA0_RXRINGLO	0x228
#define	D11_DMA0_RXRINGHI	0x22c
#define	D11_DMA0_RXSTATUS	0x230
#define	D11_DMA0_RXERROR	0x234
#define	DMA64_CTL0_TABLEEND	0x10000000
#define	DMA64_ADDRHI_CMT	0x80000000	/* PCI client mode translation */
#define	BNW_RX_RINGSIZE		8192
#define	BNW_RX_NSLOTS		32
#define	BNW_RX_BUFSIZE		4096
#define	BNW_RX_FRAMEOFF		38
#define	BNW_RX_SIZE		(BNW_RX_RINGSIZE + BNW_RX_NSLOTS * BNW_RX_BUFSIZE)

static void
bnw_rxdma_test(struct bnw_softc *sc)
{
	uint8_t seen[24][6];
	uint32_t *desc, st;
	bus_addr_t pa;
	void *kva;
	pcireg_t cmd;
	int rseg, error, idx = 0, i;

	if ((error = bus_dmamem_alloc(sc->sc_dmat, BNW_RX_SIZE,
	    BNW_RX_RINGSIZE, 0, &sc->sc_rxseg, 1, &rseg, BUS_DMA_NOWAIT)) != 0 ||
	    (error = bus_dmamem_map(sc->sc_dmat, &sc->sc_rxseg, 1, BNW_RX_SIZE,
	    &kva, BUS_DMA_NOWAIT | BUS_DMA_COHERENT)) != 0) {
		aprint_error_dev(sc->sc_dev, "rx dma memory: %d\n", error);
		return;
	}
	pa = sc->sc_rxseg.ds_addr;
	mips_dcache_wbinv_range(MIPS_PHYS_TO_KSEG0(pa), BNW_RX_SIZE);
	sc->sc_rxkva = kva;
	memset(kva, 0, BNW_RX_SIZE);
	desc = kva;
	for (i = 0; i < BNW_RX_NSLOTS; i++) {
		desc[i * 4 + 0] = htole32(i == BNW_RX_NSLOTS - 1 ?
		    DMA64_CTL0_TABLEEND : 0);
		desc[i * 4 + 1] = htole32(BNW_RX_BUFSIZE);
		desc[i * 4 + 2] = htole32(pa + BNW_RX_RINGSIZE +
		    i * BNW_RX_BUFSIZE);
		desc[i * 4 + 3] = htole32(DMA64_ADDRHI_CMT);
	}

	cmd = pci_conf_read(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG);
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    (cmd & 0xffff) | PCI_COMMAND_MASTER_ENABLE);

	bnw_reg_write4(sc, D11_DMA0_RXCTL, 0);
	delay(1000);
	bnw_reg_write4(sc, D11_DMA0_RXCTL, (BNW_RX_FRAMEOFF << 1) |
	    DMA64_RXENABLE | DMA64_RXPARITYDIS);
	bnw_reg_write4(sc, D11_DMA0_RXRINGLO, pa);
	bnw_reg_write4(sc, D11_DMA0_RXRINGHI, DMA64_ADDRHI_CMT);
	bnw_reg_write4(sc, D11_DMA0_RXINDEX, BNW_RX_NSLOTS * 16);
	aprint_normal_dev(sc->sc_dev, "rx dma: ring at 0x%08lx, rxctl 0x%08x "
	    "status 0x%08x error 0x%08x\n", (u_long)pa,
	    bnw_reg_read4(sc, D11_DMA0_RXCTL),
	    bnw_reg_read4(sc, D11_DMA0_RXSTATUS),
	    bnw_reg_read4(sc, D11_DMA0_RXERROR));

	for (int ch = 1; ch <= 11; ch += 5) {
		int nframes = 0, nbeacon = 0, nbad = 0, nseen = 0, dumped = 0;

		if ((error = bnw_phy_rx_start(sc->sc_phy, ch)) != 0) {
			aprint_error_dev(sc->sc_dev, "channel %d: %d\n", ch,
			    error);
			continue;
		}
		for (int t = 0; t < 150; t++) {
			int cur;

			delay(10000);
			st = bnw_reg_read4(sc, D11_DMA0_RXSTATUS);
			cur = (st & 0x1fff) / 16;
			while (idx != cur && cur < BNW_RX_NSLOTS) {
				uint8_t *b = sc->sc_rxkva + BNW_RX_RINGSIZE +
				    idx * BNW_RX_BUFSIZE;
				uint16_t len = le16dec(b);
				uint32_t macst = le32dec(b + 16);
				uint8_t *h = b + BNW_RX_FRAMEOFF +
				    ((macst & 4) ? 2 : 0) + 6;

				nframes++;
				if (dumped < 2) {
					dumped++;
					aprint_normal_dev(sc->sc_dev,
					    "ch %d frame len %u:", ch, len);
					for (i = 0; i < 76; i++)
						aprint_normal("%s%02x",
						    (i & 3) ? "" : " ", b[i]);
					aprint_normal("\n");
				}
				if (macst & 1)
					nbad++;
				else if ((h[0] == 0x80 || h[0] == 0x50) &&
				    len >= 6 + 38 && h[36] == 0 &&
				    h[37] <= 32) {
					char ssid[33];
					int n;

					nbeacon++;
					for (n = 0; n < nseen; n++)
						if (memcmp(seen[n], h + 16,
						    6) == 0)
							break;
					if (n == nseen && nseen < 24) {
						memcpy(seen[nseen++], h + 16,
						    6);
						for (i = 0; i < h[37]; i++)
							ssid[i] = (h[38 + i] >=
							    0x20 && h[38 + i] <
							    0x7f) ? h[38 + i] :
							    '?';
						ssid[i] = '\0';
						aprint_normal_dev(sc->sc_dev,
						    "ch %d: %02x:%02x:%02x:"
						    "%02x:%02x:%02x \"%s\" "
						    "power %d/%d\n", ch,
						    h[16], h[17], h[18], h[19],
						    h[20], h[21], ssid,
						    (int8_t)b[6], (int8_t)b[7]);
					}
				}
				memset(b, 0, 64);
				idx = (idx + 1) % BNW_RX_NSLOTS;
			}
			bnw_reg_write4(sc, D11_DMA0_RXINDEX, idx * 16);
		}
		bnw_phy_rx_stop(sc->sc_phy);
		aprint_normal_dev(sc->sc_dev, "channel %d: %d frames by DMA, "
		    "%d bad FCS, %d beacons from %d networks; rx status "
		    "0x%08x error 0x%08x\n", ch, nframes, nbad, nbeacon,
		    nseen, bnw_reg_read4(sc, D11_DMA0_RXSTATUS),
		    bnw_reg_read4(sc, D11_DMA0_RXERROR));
	}
	bnw_reg_write4(sc, D11_DMA0_RXCTL, 0);
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    cmd & 0xffff);
}

static void
bnw_phy_start(struct bnw_softc *sc)
{
	struct bnw_phy_args a;
	uint8_t *sprom = NULL, *iv = NULL, *bsiv = NULL;
	size_t spromlen = 0, ivlen = 0, bsivlen = 0;
	int error;

	if (bnw_file_load(sc, BNW_FW_SPROM, &sprom, &spromlen) != 0)
		return;
	memset(&a, 0, sizeof(a));
	a.sc = sc;
	a.name = device_xname(sc->sc_dev);
	a.chip_id = sc->sc_chipid & 0xffff;
	a.chip_rev = (sc->sc_chipid >> 16) & 0xf;
	a.chip_pkg = (sc->sc_chipid >> 20) & 0xf;
	a.core_rev = sc->sc_d11rev;
	a.cc_addr = BNW_ADDR_CC;
	a.d11_addr = BNW_ADDR_D11;
	a.d11_wrap = BNW_ADDR_D11_WRAP;
	a.sprom = sprom;
	a.sprom_len = spromlen;
	a.fw_rev = sc->sc_fwrev;
	a.fw_patch = sc->sc_fwpatch;
	sc->sc_phy = bnw_phy_attach(&a);
	firmware_free(sprom, spromlen);
	if (sc->sc_phy == NULL) {
		aprint_error_dev(sc->sc_dev, "PHY attach failed\n");
		return;
	}

	if (bnw_fw_load(sc, BNW_FW_INITVALS, 'i', &iv, &ivlen) != 0)
		return;
	if (bnw_fw_load(sc, BNW_FW_BSINITVALS, 'i', &bsiv, &bsivlen) != 0) {
		firmware_free(iv, ivlen);
		return;
	}
	error = bnw_phy_chip_init(sc->sc_phy, iv, ivlen, bsiv, bsivlen, 1);
	firmware_free(iv, ivlen);
	firmware_free(bsiv, bsivlen);
	if (error != 0) {
		aprint_error_dev(sc->sc_dev, "PHY init failed (%d)\n", error);
		return;
	}
	aprint_normal_dev(sc->sc_dev, "PHY and radio initialized, channel 1; "
	    "macctl 0x%08x\n", bnw_rd4(sc, D11_MACCTL));
	/* is the receiver alive?  count what the microcode sees */
	for (int ch = 1; ch <= 1; ch += 5) {
		uint16_t st[64];

		error = bnw_phy_rxtest(sc->sc_phy, ch, 300, st);
		if (error != 0) {
			aprint_error_dev(sc->sc_dev, "channel %d: failed "
			    "(%d)\n", ch, error);
			continue;
		}
		aprint_normal_dev(sc->sc_dev, "channel %d: macctl 0x%08x, "
		    "microcode statistics:\n", ch, bnw_rd4(sc, D11_MACCTL));
		for (int i = 0; i < 64; i += 16) {
			aprint_normal_dev(sc->sc_dev, " %2d:", i);
			for (int j = i; j < i + 16; j++)
				aprint_normal(" %04x", st[j]);
			aprint_normal("\n");
		}
	}
	bnw_rxdma_test(sc);
}

static void
bnw_mountroot(device_t self)
{
	struct bnw_softc *sc = device_private(self);

	if (sc->sc_core_up && bnw_ucode_start(sc) == 0)
		bnw_phy_start(sc);
}

static int
bnw_match(device_t parent, cfdata_t cf, void *aux)
{
	struct pci_attach_args *pa = aux;

	if (PCI_VENDOR(pa->pa_id) != PCI_VENDOR_BROADCOM)
		return 0;
	switch (PCI_PRODUCT(pa->pa_id)) {
	case 0xa8db:		/* BCM43217 in BCM63xx routers */
	case 0x4358:		/* BCM43227 */
	case 0x4359:		/* BCM43228 */
		return 1;
	}
	return 0;
}

static void
bnw_attach(device_t parent, device_t self, void *aux)
{
	struct bnw_softc *sc = device_private(self);
	struct pci_attach_args *pa = aux;
	uint32_t chipid, clk, ioctl, iost, rst;
	uint16_t phyver, r[3];
	pcireg_t cmd;

	sc->sc_dev = self;
	sc->sc_pc = pa->pa_pc;
	sc->sc_tag = pa->pa_tag;
	sc->sc_dmat = pa->pa_dmat;

	if (pci_mapreg_map(pa, PCI_BAR(0),
	    pci_mapreg_type(pa->pa_pc, pa->pa_tag, PCI_BAR(0)), 0,
	    &sc->sc_bst, &sc->sc_bsh, NULL, &sc->sc_size) != 0) {
		aprint_error(": can't map registers\n");
		return;
	}
	cmd = pci_conf_read(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG);
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    cmd | PCI_COMMAND_MEM_ENABLE);

	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN, BNW_ADDR_CC);
	chipid = bnw_rd4(sc, BNW_CC + CC_CHIPID);
	sc->sc_chipid = chipid;
	aprint_normal(": BCM%u rev %u, pkg %u\n", chipid & 0xffff,
	    (chipid >> 16) & 0xf, (chipid >> 20) & 0xf);

	if (!bnw_probe_16bit(sc)) {
		aprint_error_dev(self, "can't find 16-bit register halves\n");
		return;
	}

	clk = bnw_rd4(sc, BNW_CC + CC_CLKCTLST);
	aprint_normal_dev(self, "cc clkctlst 0x%08x pmuctl 0x%08x cap 0x%08x "
	    "st 0x%08x res 0x%08x min 0x%08x max 0x%08x\n", clk,
	    bnw_rd4(sc, BNW_CC + CC_PMUCTL), bnw_rd4(sc, BNW_CC + CC_PMUCAP),
	    bnw_rd4(sc, BNW_CC + CC_PMUST),
	    bnw_rd4(sc, BNW_CC + CC_PMU_RES_STATE),
	    bnw_rd4(sc, BNW_CC + CC_PMU_MINRES),
	    bnw_rd4(sc, BNW_CC + CC_PMU_MAXRES));

	/* window 2 on the 802.11 core's wrapper: always readable */
	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN2,
	    BNW_ADDR_D11_WRAP);
	sc->sc_win2 = BNW_ADDR_D11_WRAP;
	/* 802.11 core revision of this chip (from its EROM) */
	sc->sc_d11rev = 30;
	ioctl = bnw_rd4(sc, BNW_WIN2 + AI_IOCTL);
	iost = bnw_rd4(sc, BNW_WIN2 + AI_IOST);
	rst = bnw_rd4(sc, BNW_WIN2 + AI_RESETCTL);
	aprint_normal_dev(self, "d11 wrapper before: ioctl 0x%08x iost 0x%08x "
	    "resetctl 0x%08x\n", ioctl, iost, rst);

	if ((clk & CC_CLKCTLST_ALPAVAIL) == 0) {
		aprint_error_dev(self, "no backplane clock (ALP), "
		    "802.11 core left in reset\n");
		return;
	}

	bnw_core_reset(sc);
	ioctl = bnw_rd4(sc, BNW_WIN2 + AI_IOCTL);
	iost = bnw_rd4(sc, BNW_WIN2 + AI_IOST);
	rst = bnw_rd4(sc, BNW_WIN2 + AI_RESETCTL);
	aprint_normal_dev(self, "d11 wrapper after:  ioctl 0x%08x iost 0x%08x "
	    "resetctl 0x%08x\n", ioctl, iost, rst);
	if (rst & AI_RESETCTL_RESET) {
		aprint_error_dev(self, "802.11 core stays in reset\n");
		return;
	}

	/* window 1 on the 802.11 core itself */
	pci_conf_write(sc->sc_pc, sc->sc_tag, BNW_PCI_BAR0_WIN, BNW_ADDR_D11);
	aprint_normal_dev(self, "reading the 802.11 core...\n");
	aprint_normal_dev(self, "d11 macctl 0x%08x clkctlst 0x%08x\n",
	    bnw_rd4(sc, BNW_WIN1 + D11_MACCTL),
	    bnw_rd4(sc, BNW_WIN1 + D11_CLKCTLST));

	phyver = bnw_rd2(sc, BNW_WIN1 + D11_PHY_VER);
	for (int i = 0; i < 3; i++) {
		bnw_wr2(sc, BNW_WIN1 + D11_RADIO_CTL, i);
		r[i] = bnw_rd2(sc, BNW_WIN1 + D11_RADIO_DATA);
	}
	aprint_normal_dev(self, "PHY analog %u type %u rev %u (0x%04x); "
	    "radio 0x%04x rev %u (%04x %04x %04x)\n",
	    (phyver >> 12) & 0xf, (phyver >> 8) & 0xf, phyver & 0xff, phyver,
	    (r[2] << 8) | r[1], r[0] & 0xf, r[0], r[1], r[2]);

	sc->sc_core_up = true;
	config_mountroot(self, bnw_mountroot);
}
