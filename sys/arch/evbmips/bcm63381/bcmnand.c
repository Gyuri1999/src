/*	$NetBSD$	*/

/*
 * bcmnand: the SPI NAND flash of the BCM63381 boards (Winbond W25N01GV,
 * 128 MiB) behind the HS-SPI controller, READ ONLY.
 *
 * This driver holds no command that changes the flash: no write enable,
 * no page program, no block erase, no write of a chip register.  It
 * sends four commands only: read ID (9Fh), get feature (0Fh), page data
 * read (13h, flash array to the chip's own RAM buffer) and read (03h,
 * from that buffer).  Writing is a later, separate step.
 *
 * The chip is on chip select 0.  The controller is used as the stock
 * firmware left it: its driver runs every device through profile 1, and
 * so does this one, with the clock (6.25 MHz) and signal settings found
 * there (about 400 kB/s).  With profile 0, as the boot loader left it,
 * the chip does not answer.  Only the mode register of the profile and
 * the ping-pong 0 command are written, and the interrupts of the
 * controller are masked: the driver polls.
 *
 *	/dev/nand0	the data of all pages, 2048 bytes each
 *	/dev/nand0o	the pages with their 64 spare bytes (2112 each)
 *
 * The chip corrects bit errors itself (ECC-E).  A page that it could not
 * correct is logged and returned as read.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/device.h>
#include <sys/fcntl.h>
#include <sys/kmem.h>
#include <sys/mutex.h>
#include <sys/sysctl.h>
#include <sys/uio.h>

#include <mips/cpuregs.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

/* HS-SPI controller */
#define	HS_GLOBAL_CTRL		0x000
#define	HS_INT_STATUS		0x008
#define	 HS_INT_PING0_DONE	0x00000001
#define	 HS_INT_PING0_ERR	0x00000016	/* ctrl invalid, under, over */
#define	 HS_INT_CLEAR_ALL	0xff001f1f
#define	HS_INT_MASK		0x010
#define	HS_FLASH_CTRL		0x014
#define	HS_PP0_COMMAND		0x080
#define	 HS_PP_START_NOW	1
#define	 HS_PP_PROFILE(n)	((n) << 8)
#define	 HS_PP_SS(n)		((n) << 12)
#define	HS_PP0_STATUS		0x084
#define	HS_PROF_CLK(n)		(0x100 + (n) * 0x20)
#define	HS_PROF_SIGNAL(n)	(0x104 + (n) * 0x20)
#define	HS_PROF_MODE(n)		(0x108 + (n) * 0x20)
#define	 HS_MODE_PREPEND(n)	((uint32_t)(n) << 24)
#define	 HS_MODE_FILL		0xff
#define	HS_FIFO0		0x200
#define	HS_OP_WRITE		(2 << 13)
#define	HS_OP_READ		(3 << 13)
#define	HS_MAX_PREPEND		15
#define	HS_CHUNK		256	/* bytes per transfer; the FIFO has 512 */

/*
 * Which chip select and profile the flash is on, and how the transfer is
 * asked for: hw.bcmnand.* while the driver is being brought up
 * (hw.bcmnand.probe=1 reads the ID again with the values set).
 */
static int	bcmnand_ss = 0;
static int	bcmnand_profile = 1;
static int	bcmnand_op = 3;			/* HS-SPI opcode for a read */
static int	bcmnand_modex = 0;		/* more mode bits */
static struct bcmnand_softc *bcmnand_sc0;
#define	NAND_SS			bcmnand_ss
#define	NAND_PROFILE		bcmnand_profile

/* SPI NAND commands: these four and no others */
#define	NAND_CMD_READ_ID	0x9f
#define	NAND_CMD_GET_FEATURE	0x0f
#define	NAND_CMD_PAGE_READ	0x13
#define	NAND_CMD_READ		0x03

#define	NAND_REG_PROT		0xa0
#define	NAND_REG_CONF		0xb0
#define	 NAND_CONF_ECC		0x10
#define	 NAND_CONF_BUF		0x08
#define	NAND_REG_STATUS		0xc0
#define	 NAND_STATUS_BUSY	0x01
#define	 NAND_STATUS_ECC(s)	(((s) >> 4) & 3)

#define	NAND_PAGE		2048
#define	NAND_SPARE		64
#define	NAND_PAGES		65536
#define	NAND_BLOCK_PAGES	64

struct bcmnand_softc {
	device_t	sc_dev;
	vaddr_t		sc_va;
	kmutex_t	sc_lock;
	bool		sc_ok;
	int		sc_open;
	int		sc_curpage;	/* page in sc_buf, or -1 */
	u_int		sc_eccfix;	/* pages the chip corrected */
	u_int		sc_eccbad;	/* pages it could not */
	uint8_t		*sc_buf;	/* NAND_PAGE + NAND_SPARE */
};

#define	RD(sc, r)	(*(volatile uint32_t *)((sc)->sc_va + (r)))
#define	WR(sc, r, v)	(*(volatile uint32_t *)((sc)->sc_va + (r)) = (v))
#define	FIFO(sc)	((volatile uint8_t *)((sc)->sc_va + HS_FIFO0))

static int	bcmnand_match(device_t, cfdata_t, void *);
static void	bcmnand_attach(device_t, device_t, void *);
struct bcmnand_softc;
static void	bcmnand_identify(struct bcmnand_softc *);

CFATTACH_DECL_NEW(bcmnand, sizeof(struct bcmnand_softc),
    bcmnand_match, bcmnand_attach, NULL, NULL);

extern struct cfdriver bcmnand_cd;

dev_type_open(bcmnandopen);
dev_type_close(bcmnandclose);
dev_type_read(bcmnandread);

const struct cdevsw bcmnand_cdevsw = {
	.d_open = bcmnandopen,
	.d_close = bcmnandclose,
	.d_read = bcmnandread,
	.d_write = nowrite,
	.d_ioctl = noioctl,
	.d_stop = nostop,
	.d_tty = notty,
	.d_poll = nopoll,
	.d_mmap = nommap,
	.d_kqfilter = nokqfilter,
	.d_discard = nodiscard,
	.d_flag = D_OTHER | D_MPSAFE
};

/*
 * One SPI transfer with the chip selected throughout: txlen bytes out,
 * then rxlen bytes in.  With rxlen the bytes out are "prepended" by the
 * controller (at most 15); without, they are a plain write.
 */
static int
bcmnand_xfer(struct bcmnand_softc *sc, const uint8_t *tx, size_t txlen,
    uint8_t *rx, size_t rxlen)
{
	volatile uint8_t *fifo = FIFO(sc);
	uint32_t st = 0;
	uint16_t op;
	size_t i;
	int n;

	if (txlen == 0 || txlen > HS_MAX_PREPEND || rxlen > HS_CHUNK)
		return EINVAL;

	WR(sc, HS_INT_STATUS, HS_INT_CLEAR_ALL);
	if (rxlen > 0) {
		WR(sc, HS_PROF_MODE(NAND_PROFILE),
		    HS_MODE_PREPEND(txlen) | (bcmnand_modex & 0x00ffff00) |
		    HS_MODE_FILL);
		op = (uint16_t)((bcmnand_op & 7) << 13) | (uint16_t)rxlen;
	} else {
		WR(sc, HS_PROF_MODE(NAND_PROFILE),
		    (bcmnand_modex & 0x00ffff00) | HS_MODE_FILL);
		op = HS_OP_WRITE | (uint16_t)txlen;
	}
	fifo[0] = (uint8_t)(op >> 8);
	fifo[1] = (uint8_t)op;
	for (i = 0; i < txlen; i++)
		fifo[2 + i] = tx[i];
	WR(sc, HS_PP0_COMMAND, HS_PP_SS(NAND_SS) |
	    HS_PP_PROFILE(NAND_PROFILE) | HS_PP_START_NOW);

	for (n = 0; n < 20000; n++) {		/* 100 ms at most */
		st = RD(sc, HS_INT_STATUS);
		if (st & HS_INT_PING0_DONE)
			break;
		delay(5);
	}
	if ((st & HS_INT_PING0_DONE) == 0 || (st & HS_INT_PING0_ERR) != 0)
		return EIO;
	for (i = 0; i < rxlen; i++)
		rx[i] = fifo[i];
	return 0;
}

static int
bcmnand_feature(struct bcmnand_softc *sc, uint8_t reg, uint8_t *val)
{
	const uint8_t cmd[2] = { NAND_CMD_GET_FEATURE, reg };

	return bcmnand_xfer(sc, cmd, sizeof(cmd), val, 1);
}

/* a page and its spare bytes into sc_buf */
static int
bcmnand_readpage(struct bcmnand_softc *sc, int page)
{
	uint8_t cmd[4], st = 0;
	size_t off, n;
	int error, i;

	KASSERT(mutex_owned(&sc->sc_lock));
	if (sc->sc_curpage == page)
		return 0;
	sc->sc_curpage = -1;

	cmd[0] = NAND_CMD_PAGE_READ;
	cmd[1] = 0;
	cmd[2] = (uint8_t)(page >> 8);
	cmd[3] = (uint8_t)page;
	if ((error = bcmnand_xfer(sc, cmd, 4, NULL, 0)) != 0)
		return error;
	for (i = 0; i < 2000; i++) {		/* 20 ms at most */
		if ((error = bcmnand_feature(sc, NAND_REG_STATUS, &st)) != 0)
			return error;
		if ((st & NAND_STATUS_BUSY) == 0)
			break;
		delay(10);
	}
	if (st & NAND_STATUS_BUSY)
		return EIO;

	for (off = 0; off < NAND_PAGE + NAND_SPARE; off += n) {
		n = MIN(HS_CHUNK, NAND_PAGE + NAND_SPARE - off);
		cmd[0] = NAND_CMD_READ;
		cmd[1] = (uint8_t)(off >> 8);
		cmd[2] = (uint8_t)off;
		cmd[3] = 0;			/* dummy byte */
		if ((error = bcmnand_xfer(sc, cmd, 4, sc->sc_buf + off,
		    n)) != 0)
			return error;
	}

	switch (NAND_STATUS_ECC(st)) {
	case 0:
		break;
	case 1:
		sc->sc_eccfix++;
		break;
	default:
		if (sc->sc_eccbad++ < 16)
			device_printf(sc->sc_dev,
			    "page %d (block %d): not correctable\n",
			    page, page / NAND_BLOCK_PAGES);
		break;
	}
	sc->sc_curpage = page;
	return 0;
}

static int
bcmnand_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args * const maa = aux;

	return strcmp(maa->ma_name, cf->cf_name) == 0;
}

static void
bcmnand_attach(device_t parent, device_t self, void *aux)
{
	struct bcmnand_softc * const sc = device_private(self);
	struct mainbus_attach_args * const maa = aux;
	sc->sc_dev = self;
	sc->sc_va = MIPS_PHYS_TO_KSEG1(maa->ma_addr);
	sc->sc_curpage = -1;
	mutex_init(&sc->sc_lock, MUTEX_DEFAULT, IPL_NONE);

	aprint_normal(": HS-SPI, global 0x%08x clk 0x%08x signal 0x%08x "
	    "mode 0x%08x\n", RD(sc, HS_GLOBAL_CTRL),
	    RD(sc, HS_PROF_CLK(NAND_PROFILE)),
	    RD(sc, HS_PROF_SIGNAL(NAND_PROFILE)),
	    RD(sc, HS_PROF_MODE(NAND_PROFILE)));

	WR(sc, HS_INT_MASK, 0);		/* polled */
	bcmnand_sc0 = sc;
	bcmnand_identify(sc);
}

/* is the chip there, and in the state the driver reads it in? */
static void
bcmnand_identify(struct bcmnand_softc *sc)
{
	device_t self = sc->sc_dev;
	const uint8_t idcmd[2] = { NAND_CMD_READ_ID, 0 };
	uint8_t id[3] = { 0, 0, 0 }, prot = 0, conf = 0, st = 0;

	sc->sc_ok = false;
	sc->sc_curpage = -1;
	if (bcmnand_xfer(sc, idcmd, sizeof(idcmd), id, sizeof(id)) != 0) {
		device_printf(self, "no answer to read ID (status 0x%08x)\n",
		    RD(sc, HS_INT_STATUS));
		return;
	}
	if (id[0] != 0xef || id[1] != 0xaa || id[2] != 0x21) {
		device_printf(self, "ID %02x %02x %02x is not a W25N01GV\n",
		    id[0], id[1], id[2]);
		return;
	}
	if (bcmnand_feature(sc, NAND_REG_PROT, &prot) != 0 ||
	    bcmnand_feature(sc, NAND_REG_CONF, &conf) != 0 ||
	    bcmnand_feature(sc, NAND_REG_STATUS, &st) != 0) {
		device_printf(self, "status registers do not read\n");
		return;
	}
	device_printf(self, "Winbond W25N01GV, 128 MiB, read only; "
	    "protection 0x%02x configuration 0x%02x status 0x%02x\n",
	    prot, conf, st);
	if ((conf & (NAND_CONF_ECC | NAND_CONF_BUF)) !=
	    (NAND_CONF_ECC | NAND_CONF_BUF)) {
		/* changing it would be a write to the chip: leave it */
		device_printf(self, "ECC or buffer mode is off: "
		    "not reading\n");
		return;
	}
	if (sc->sc_buf == NULL)
		sc->sc_buf = kmem_alloc(NAND_PAGE + NAND_SPARE, KM_SLEEP);
	sc->sc_ok = true;
}


static int
bcmnand_sysctl_probe(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmnand_softc *sc = bcmnand_sc0;
	int error, v = 0;

	node.sysctl_data = &v;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error != 0 || newp == NULL)
		return error;
	if (sc == NULL || (bcmnand_ss & ~7) != 0 || (bcmnand_profile & ~7) != 0)
		return EINVAL;
	mutex_enter(&sc->sc_lock);
	bcmnand_identify(sc);
	mutex_exit(&sc->sc_lock);
	return 0;
}

SYSCTL_SETUP(sysctl_bcmnand_setup, "sysctl hw.bcmnand subtree setup")
{
	const struct sysctlnode *node;

	if (sysctl_createv(clog, 0, NULL, &node, 0, CTLTYPE_NODE, "bcmnand",
	    NULL, NULL, 0, NULL, 0, CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "ss", NULL, NULL, 0, &bcmnand_ss, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "profile", NULL, NULL, 0, &bcmnand_profile, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "op", NULL, NULL, 0, &bcmnand_op, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "modex", NULL, NULL, 0, &bcmnand_modex, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "probe", NULL, bcmnand_sysctl_probe, 0, NULL, 0, CTL_CREATE,
	    CTL_EOL);
}

int
bcmnandopen(dev_t dev, int flag, int mode, struct lwp *l)
{
	struct bcmnand_softc *sc =
	    device_lookup_private(&bcmnand_cd, minor(dev) >> 1);

	if (sc == NULL || !sc->sc_ok)
		return ENXIO;
	if (flag & FWRITE)
		return EROFS;
	return 0;
}

int
bcmnandclose(dev_t dev, int flag, int mode, struct lwp *l)
{

	return 0;
}

int
bcmnandread(dev_t dev, struct uio *uio, int flag)
{
	struct bcmnand_softc *sc =
	    device_lookup_private(&bcmnand_cd, minor(dev) >> 1);
	const size_t psize = (minor(dev) & 1) ? NAND_PAGE + NAND_SPARE :
	    NAND_PAGE;
	size_t poff, n;
	int error = 0, page;

	if (sc == NULL || !sc->sc_ok)
		return ENXIO;
	if (uio->uio_offset < 0)
		return EINVAL;

	while (uio->uio_resid > 0 &&
	    uio->uio_offset < (off_t)psize * NAND_PAGES) {
		page = (int)(uio->uio_offset / psize);
		poff = (size_t)(uio->uio_offset % psize);
		n = MIN(psize - poff, uio->uio_resid);
		mutex_enter(&sc->sc_lock);
		error = bcmnand_readpage(sc, page);
		if (error == 0)
			error = uiomove(sc->sc_buf + poff, n, uio);
		mutex_exit(&sc->sc_lock);
		if (error != 0)
			break;
	}
	return error;
}
