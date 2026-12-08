/*	$NetBSD$	*/

/*
 * bcmnand: the SPI NAND flash of the BCM63381 boards (Winbond W25N01GV,
 * 128 MiB) behind the HS-SPI controller.
 *
 * Everything can be read.  Writing and erasing are refused outside one
 * window, blocks NAND_WR_FIRST to NAND_WR_END - 1 (0x7000000-0x7800000),
 * which lies after the last partition of the stock firmware and was found
 * erased: the boot loader, the stock firmware and its settings cannot be
 * changed through this driver.  The check is made where the program and
 * erase commands are sent.  No register of the chip is written.
 *
 * The chip is on chip select 0.  The controller is used as the stock
 * firmware left it: its driver runs every device through profile 1, and
 * so does this one, with the clock (6.25 MHz) and signal settings found
 * there (about 400 kB/s).  With profile 0, as the boot loader left it,
 * the chip does not answer.  Only the mode register of the profile and
 * the ping-pong 0 command are written, and the interrupts of the
 * controller are masked: the driver polls.
 *
 *	/dev/nand0	the data of all pages, 2048 bytes each; whole pages
 *			can be written to erased pages of the window, and
 *			are read back and compared
 *	/dev/nand0o	the pages with their 64 spare bytes (2112 each)
 *	hw.bcmnand.erase=N	erase block N of the window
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

#define	NAND_SS			0
#define	NAND_PROFILE		1	/* as the stock driver */

static struct bcmnand_softc *bcmnand_sc0;

/* SPI NAND commands */
#define	NAND_CMD_READ_ID	0x9f
#define	NAND_CMD_GET_FEATURE	0x0f
#define	NAND_CMD_SET_FEATURE	0x1f
#define	NAND_CMD_PAGE_READ	0x13
#define	NAND_CMD_READ		0x03
#define	NAND_CMD_WRITE_DISABLE	0x04
#define	NAND_CMD_WRITE_ENABLE	0x06
#define	NAND_CMD_PROG_LOAD	0x02	/* data into the chip buffer */
#define	NAND_CMD_PROG_LOAD_MORE	0x84	/* more of it, buffer kept */
#define	NAND_CMD_PROG_EXEC	0x10	/* chip buffer into a page */
#define	NAND_CMD_BLOCK_ERASE	0xd8

#define	NAND_REG_PROT		0xa0
#define	NAND_REG_CONF		0xb0
#define	 NAND_CONF_ECC		0x10
#define	 NAND_CONF_BUF		0x08
#define	NAND_REG_STATUS		0xc0
#define	 NAND_STATUS_BUSY	0x01
#define	 NAND_STATUS_WEL	0x02
#define	 NAND_STATUS_EFAIL	0x04
#define	 NAND_STATUS_PFAIL	0x08
#define	 NAND_STATUS_ECC(s)	(((s) >> 4) & 3)

#define	NAND_PAGE		2048
#define	NAND_SPARE		64
#define	NAND_PAGES		65536
#define	NAND_BLOCK_PAGES	64

/* the only blocks that may be programmed or erased */
#define	NAND_WR_FIRST		896
#define	NAND_WR_END		960
/*
 * Slot 1 of the stock layout, first kernel block to version head block.
 * Writable only after "sysctl -w hw.bcmnand.slot1=1" (off at boot).
 */
#define	NAND_SLOT1_FIRST	288
#define	NAND_SLOT1_HEAD		425
/*
 * Controller setup as the stock Linux leaves it.  CFE leaves global
 * 0x000d0000 and another clock in profile 1, and the chip then reads as
 * 0xff; so when the ID is wrong these are written and the ID read again.
 */
#define	HS_GLOBAL_STOCK		0x000f0000
#define	HS_PROF_CLK_STOCK	0x00008020
#define	HS_PROF_SIGNAL_STOCK	0x0000e004
static int bcmnand_slot1;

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
	uint8_t		*sc_wbuf;	/* NAND_PAGE, to be written */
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
dev_type_write(bcmnandwrite);

const struct cdevsw bcmnand_cdevsw = {
	.d_open = bcmnandopen,
	.d_close = bcmnandclose,
	.d_read = bcmnandread,
	.d_write = bcmnandwrite,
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

	if (txlen == 0 || rxlen > HS_CHUNK ||
	    txlen > (rxlen > 0 ? HS_MAX_PREPEND : 3 + HS_CHUNK))
		return EINVAL;

	WR(sc, HS_INT_STATUS, HS_INT_CLEAR_ALL);
	if (rxlen > 0) {
		WR(sc, HS_PROF_MODE(NAND_PROFILE),
		    HS_MODE_PREPEND(txlen) | HS_MODE_FILL);
		op = HS_OP_READ | (uint16_t)rxlen;
	} else {
		WR(sc, HS_PROF_MODE(NAND_PROFILE), HS_MODE_FILL);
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

/* wait for the chip to finish; its status in *st */
static int
bcmnand_wait(struct bcmnand_softc *sc, uint8_t *st, int ms)
{
	int error, i;

	for (i = 0; i < ms * 20; i++) {
		if ((error = bcmnand_feature(sc, NAND_REG_STATUS, st)) != 0)
			return error;
		if ((*st & NAND_STATUS_BUSY) == 0)
			return 0;
		delay(50);
	}
	return EIO;
}

static bool
bcmnand_writable(int page)
{
	const int block = page / NAND_BLOCK_PAGES;

	if (page < 0)
		return false;
	if (block >= NAND_WR_FIRST && block < NAND_WR_END)
		return true;
	return bcmnand_slot1 == 1 &&
	    block >= NAND_SLOT1_FIRST && block <= NAND_SLOT1_HEAD;
}

/*
 * Program or erase: write enable, the command with its page address,
 * then the result.  The window is checked here, next to the command.
 */
static int
bcmnand_commit(struct bcmnand_softc *sc, uint8_t op, int page, int ms,
    uint8_t failbit)
{
	const uint8_t wren = NAND_CMD_WRITE_ENABLE;
	const uint8_t wrdi = NAND_CMD_WRITE_DISABLE;
	uint8_t cmd[4], st = 0;
	int error;

	KASSERT(op == NAND_CMD_PROG_EXEC || op == NAND_CMD_BLOCK_ERASE);
	if (!bcmnand_writable(page))
		return EPERM;
	if ((error = bcmnand_xfer(sc, &wren, 1, NULL, 0)) != 0)
		return error;
	if ((error = bcmnand_feature(sc, NAND_REG_STATUS, &st)) != 0 ||
	    (st & (NAND_STATUS_WEL | NAND_STATUS_BUSY)) != NAND_STATUS_WEL) {
		(void)bcmnand_xfer(sc, &wrdi, 1, NULL, 0);
		return error != 0 ? error : EIO;
	}
	cmd[0] = op;
	cmd[1] = 0;
	cmd[2] = (uint8_t)(page >> 8);
	cmd[3] = (uint8_t)page;
	if (!bcmnand_writable((cmd[2] << 8) | cmd[3]))
		return EPERM;
	sc->sc_curpage = -1;
	if ((error = bcmnand_xfer(sc, cmd, 4, NULL, 0)) != 0) {
		(void)bcmnand_xfer(sc, &wrdi, 1, NULL, 0);
		return error;
	}
	if ((error = bcmnand_wait(sc, &st, ms)) != 0)
		return error;
	if (st & failbit) {
		device_printf(sc->sc_dev, "%s of page %d failed, status "
		    "0x%02x\n", op == NAND_CMD_BLOCK_ERASE ? "erase" :
		    "program", page, st);
		return EIO;
	}
	return 0;
}

static int
bcmnand_erase(struct bcmnand_softc *sc, int block)
{

	KASSERT(mutex_owned(&sc->sc_lock));
	if (!bcmnand_writable(block * NAND_BLOCK_PAGES))
		return EPERM;
	return bcmnand_commit(sc, NAND_CMD_BLOCK_ERASE,
	    block * NAND_BLOCK_PAGES, 100, NAND_STATUS_EFAIL);
}

/* sc_wbuf into an erased page of the window, and compare */
static int
bcmnand_program(struct bcmnand_softc *sc, int page)
{
	const uint8_t wren = NAND_CMD_WRITE_ENABLE;
	const uint8_t wrdi = NAND_CMD_WRITE_DISABLE;
	uint8_t cmd[3 + HS_CHUNK];
	size_t off, n, i;
	int error;

	KASSERT(mutex_owned(&sc->sc_lock));
	if (!bcmnand_writable(page))
		return EPERM;
	/* only onto an erased page: no bits are cleared twice */
	sc->sc_curpage = -1;
	if ((error = bcmnand_readpage(sc, page)) != 0)
		return error;
	for (i = 0; i < NAND_PAGE + NAND_SPARE; i++)
		if (sc->sc_buf[i] != 0xff)
			return EEXIST;

	/* the chip takes data only after a write enable */
	if ((error = bcmnand_xfer(sc, &wren, 1, NULL, 0)) != 0)
		return error;

	/*
	 * The data into the buffer of the chip.  The first load fills the
	 * rest of that buffer with ff, the others keep it.  Nothing is
	 * loaded for the spare bytes: the chip adds its ECC there.
	 */
	for (off = 0; off < NAND_PAGE; off += n) {
		n = MIN(HS_CHUNK, NAND_PAGE - off);
		cmd[0] = off == 0 ? NAND_CMD_PROG_LOAD :
		    NAND_CMD_PROG_LOAD_MORE;
		cmd[1] = (uint8_t)(off >> 8);
		cmd[2] = (uint8_t)off;
		memcpy(cmd + 3, sc->sc_wbuf + off, n);
		if ((error = bcmnand_xfer(sc, cmd, 3 + n, NULL, 0)) != 0) {
			(void)bcmnand_xfer(sc, &wrdi, 1, NULL, 0);
			return error;
		}
	}
	if ((error = bcmnand_commit(sc, NAND_CMD_PROG_EXEC, page, 10,
	    NAND_STATUS_PFAIL)) != 0)
		return error;

	if ((error = bcmnand_readpage(sc, page)) != 0)
		return error;
	if (memcmp(sc->sc_buf, sc->sc_wbuf, NAND_PAGE) != 0) {
		device_printf(sc->sc_dev, "page %d reads back different\n",
		    page);
		return EIO;
	}
	return 0;
}

static int
bcmnand_sysctl_erase(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct bcmnand_softc *sc = bcmnand_sc0;
	int error, block = -1;

	node.sysctl_data = &block;
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error != 0 || newp == NULL)
		return error;
	if (sc == NULL || !sc->sc_ok)
		return ENXIO;
	mutex_enter(&sc->sc_lock);
	error = bcmnand_erase(sc, block);
	mutex_exit(&sc->sc_lock);
	return error;
}

SYSCTL_SETUP(sysctl_bcmnand_setup, "sysctl hw.bcmnand subtree setup")
{
	const struct sysctlnode *node;

	if (sysctl_createv(clog, 0, NULL, &node, 0, CTLTYPE_NODE, "bcmnand",
	    NULL, NULL, 0, NULL, 0, CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "slot1", SYSCTL_DESCR("allow writes to slot 1, blocks 288 to 425"),
	    NULL, 0, &bcmnand_slot1, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE, CTLTYPE_INT,
	    "erase", NULL, bcmnand_sysctl_erase, 0, NULL, 0, CTL_CREATE,
	    CTL_EOL);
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
	if (bcmnand_xfer(sc, idcmd, sizeof(idcmd), id, sizeof(id)) != 0 ||
	    id[0] != 0xef || id[1] != 0xaa || id[2] != 0x21) {
		/* not started from the stock Linux: set the controller up */
		device_printf(self, "ID %02x %02x %02x, setting up the "
		    "controller\n", id[0], id[1], id[2]);
		WR(sc, HS_GLOBAL_CTRL, HS_GLOBAL_STOCK);
		WR(sc, HS_PROF_CLK(NAND_PROFILE), HS_PROF_CLK_STOCK);
		WR(sc, HS_PROF_SIGNAL(NAND_PROFILE), HS_PROF_SIGNAL_STOCK);
		id[0] = id[1] = id[2] = 0;
		if (bcmnand_xfer(sc, idcmd, sizeof(idcmd), id,
		    sizeof(id)) != 0) {
			device_printf(self, "no answer to read ID (status "
			    "0x%08x)\n", RD(sc, HS_INT_STATUS));
			return;
		}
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
	device_printf(self, "Winbond W25N01GV, 128 MiB; "
	    "protection 0x%02x configuration 0x%02x status 0x%02x\n",
	    prot, conf, st);
	if ((conf & (NAND_CONF_ECC | NAND_CONF_BUF)) !=
	    (NAND_CONF_ECC | NAND_CONF_BUF)) {
		/*
		 * CFE turns the chip's ECC off (0x08); the vendor Linux
		 * runs with ECC and buffer mode on (0x18).  This register
		 * is volatile; the three one-time-programmable bits stay 0.
		 */
		const uint8_t setf[3] = { NAND_CMD_SET_FEATURE, NAND_REG_CONF,
		    NAND_CONF_ECC | NAND_CONF_BUF };

		if (bcmnand_xfer(sc, setf, sizeof(setf), NULL, 0) != 0 ||
		    bcmnand_feature(sc, NAND_REG_CONF, &conf) != 0 ||
		    conf != (NAND_CONF_ECC | NAND_CONF_BUF)) {
			device_printf(self, "ECC or buffer mode is off "
			    "(0x%02x): not reading\n", conf);
			return;
		}
		device_printf(self, "ECC and buffer mode turned on\n");
	}
	if (sc->sc_buf == NULL) {
		sc->sc_buf = kmem_alloc(NAND_PAGE + NAND_SPARE, KM_SLEEP);
		sc->sc_wbuf = kmem_alloc(NAND_PAGE, KM_SLEEP);
	}
	sc->sc_ok = true;
}


int
bcmnandopen(dev_t dev, int flag, int mode, struct lwp *l)
{
	struct bcmnand_softc *sc =
	    device_lookup_private(&bcmnand_cd, minor(dev) >> 1);

	if (sc == NULL || !sc->sc_ok)
		return ENXIO;
	if ((flag & FWRITE) && (minor(dev) & 1))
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

/* whole pages, onto erased pages of the window */
int
bcmnandwrite(dev_t dev, struct uio *uio, int flag)
{
	struct bcmnand_softc *sc =
	    device_lookup_private(&bcmnand_cd, minor(dev) >> 1);
	int error = 0, page;

	if (sc == NULL || !sc->sc_ok)
		return ENXIO;
	if (minor(dev) & 1)
		return EROFS;
	if (uio->uio_offset < 0 || uio->uio_offset % NAND_PAGE != 0 ||
	    uio->uio_resid % NAND_PAGE != 0)
		return EINVAL;

	while (uio->uio_resid > 0) {
		if (uio->uio_offset >= (off_t)NAND_PAGE * NAND_PAGES)
			return ENOSPC;
		page = (int)(uio->uio_offset / NAND_PAGE);
		if (!bcmnand_writable(page))
			return EPERM;
		mutex_enter(&sc->sc_lock);
		error = uiomove(sc->sc_wbuf, NAND_PAGE, uio);
		if (error == 0)
			error = bcmnand_program(sc, page);
		mutex_exit(&sc->sc_lock);
		if (error != 0)
			break;
	}
	return error;
}
