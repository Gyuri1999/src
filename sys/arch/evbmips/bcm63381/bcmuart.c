/*	$NetBSD$	*/

/*
 * Broadcom BCM63xx on-chip UART (not 16550 compatible).
 *
 * Register layout from the Broadcom UartChannel structure, confirmed on
 * the Speedport Entry 2i: CTL 0x00 (BRGEN/TXEN/RXEN, 8N1), BAUD 0x04,
 * MCTL 0x08 (TX fill 28:24, RX fill 20:16, FIFO thresholds 15:8),
 * IR 0x10 (mask 31:16, status 15:0), FIFO 0x14 (data in 7:0).
 *
 * The baud rate generator is left as CFE and Linux programmed it
 * (115200 8N1); termios speed changes are accepted but ignored.
 *
 * RX is interrupt driven (RXFIFONE, RXTIMEOUT) into a ring buffer that a
 * soft interrupt hands to the line discipline.  TX fills the 16-byte
 * FIFO and enables TXFIFOEMT until the current block is gone.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/device.h>
#include <sys/file.h>
#include <sys/intr.h>
#include <sys/ioctl.h>
#include <sys/kauth.h>
#include <sys/kernel.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/tty.h>

#include <dev/cons.h>

#include <mips/cpuregs.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

#define	BCMUART_RBUF_SIZE	1024	/* power of two */

struct bcmuart_softc {
	device_t		sc_dev;
	struct tty		*sc_tty;
	vaddr_t			sc_va;
	void			*sc_ih;
	void			*sc_si;
	kmutex_t		sc_lock;

	/* RX ring, filled at interrupt level, drained by the softint */
	uint16_t		sc_rbuf[BCMUART_RBUF_SIZE];
	volatile u_int		sc_rput, sc_rget;
	u_int			sc_rovfl;

	/* TX block taken from the tty output queue */
	const u_char		*sc_tba;
	u_int			sc_tbc;		/* bytes left to put in FIFO */
	u_int			sc_tlen;	/* whole block, for ndflush */
	bool			sc_tx_busy;
	bool			sc_tx_done;
};

static int	bcmuart_match(device_t, cfdata_t, void *);
static void	bcmuart_attach(device_t, device_t, void *);
static int	bcmuart_intr(void *);
static void	bcmuart_softintr(void *);
static void	bcmuart_start(struct tty *);
static int	bcmuart_param(struct tty *, struct termios *);

CFATTACH_DECL_NEW(bcmuart, sizeof(struct bcmuart_softc),
    bcmuart_match, bcmuart_attach, NULL, NULL);

extern struct cfdriver bcmuart_cd;

dev_type_open(bcmuartopen);
dev_type_close(bcmuartclose);
dev_type_read(bcmuartread);
dev_type_write(bcmuartwrite);
dev_type_ioctl(bcmuartioctl);
dev_type_stop(bcmuartstop);
dev_type_tty(bcmuarttty);
dev_type_poll(bcmuartpoll);

const struct cdevsw bcmuart_cdevsw = {
	.d_open = bcmuartopen,
	.d_close = bcmuartclose,
	.d_read = bcmuartread,
	.d_write = bcmuartwrite,
	.d_ioctl = bcmuartioctl,
	.d_stop = bcmuartstop,
	.d_tty = bcmuarttty,
	.d_poll = bcmuartpoll,
	.d_mmap = nommap,
	.d_kqfilter = ttykqfilter,
	.d_discard = nodiscard,
	.d_flag = D_TTY
};

/* Console state; the console UART is unit 0. */
static vaddr_t bcmuart_cn_va = MIPS_PHYS_TO_KSEG1(BCM63381_UART0_BASE);
static bool bcmuart_is_console;

#define	RD(va, r)	(*(volatile uint32_t *)((va) + (r)))
#define	WR(va, r, v)	(*(volatile uint32_t *)((va) + (r)) = (v))

/*
 * Polled primitives, usable before and without the attached device.
 */
void
bcmuart_early_putc(int c)
{
	const vaddr_t va = bcmuart_cn_va;
	int timo = 1000000;

	while (UART_MCTL_TXFIFOFILL(RD(va, UART_MCTL)) >=
	    BCM63381_UART_FIFO_SIZE - 1 && --timo > 0)
		continue;
	WR(va, UART_FIFO, (uint32_t)c & 0xff);
}

static void
bcmuart_cnputc(dev_t dev, int c)
{
	const vaddr_t va = bcmuart_cn_va;
	int s, timo;

	s = splhigh();
	bcmuart_early_putc(c);
	/*
	 * Wait until it is on the wire so that a following reset keeps it.
	 * Not by TXFIFOEMT in UART_IR: reading that register takes the event
	 * away from bcmuart_intr(), and the tty then waits for it for good.
	 */
	timo = 1000000;
	while (UART_MCTL_TXFIFOFILL(RD(va, UART_MCTL)) != 0 && --timo > 0)
		continue;
	splx(s);
}

static int
bcmuart_cngetc(dev_t dev)
{
	const vaddr_t va = bcmuart_cn_va;
	int s, c;

	s = splhigh();
	while (UART_MCTL_RXFIFOFILL(RD(va, UART_MCTL)) == 0)
		continue;
	c = UART_FIFO_DATA(RD(va, UART_FIFO));
	splx(s);
	return c;
}

static void
bcmuart_cnpollc(dev_t dev, int on)
{
}

static struct consdev bcmuart_cons = {
	.cn_getc = bcmuart_cngetc,
	.cn_putc = bcmuart_cnputc,
	.cn_pollc = bcmuart_cnpollc,
	.cn_dev = NODEV,
	.cn_pri = CN_REMOTE
};

void
bcmuart_cnattach(paddr_t pa)
{

	bcmuart_cn_va = MIPS_PHYS_TO_KSEG1(pa);
	bcmuart_is_console = true;
	cn_tab = &bcmuart_cons;
}

/*
 * Autoconfiguration.
 */
static int
bcmuart_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args * const maa = aux;

	return strcmp(maa->ma_name, cf->cf_name) == 0;
}

static void
bcmuart_attach(device_t parent, device_t self, void *aux)
{
	struct bcmuart_softc * const sc = device_private(self);
	struct mainbus_attach_args * const maa = aux;
	struct tty *tp;
	uint32_t ctl;
	int maj;

	sc->sc_dev = self;
	sc->sc_va = MIPS_PHYS_TO_KSEG1(maa->ma_addr);
	mutex_init(&sc->sc_lock, MUTEX_DEFAULT, IPL_VM);

	ctl = RD(sc->sc_va, UART_CTL);
	aprint_normal(": BCM63xx UART, ctl 0x%08x baud word %u\n",
	    ctl, RD(sc->sc_va, UART_BAUD));

	/* no interrupts until opened */
	WR(sc->sc_va, UART_IR, 0);

	tp = tty_alloc();
	tp->t_oproc = bcmuart_start;
	tp->t_param = bcmuart_param;
	tp->t_dev = makedev(cdevsw_lookup_major(&bcmuart_cdevsw),
	    device_unit(self));
	sc->sc_tty = tp;
	tty_attach(tp);

	if (bcmuart_is_console && maa->ma_addr == BCM63381_UART0_BASE) {
		maj = cdevsw_lookup_major(&bcmuart_cdevsw);
		cn_tab->cn_dev = makedev(maj, device_unit(self));
		aprint_normal_dev(self, "console\n");
	}

	sc->sc_si = softint_establish(SOFTINT_SERIAL, bcmuart_softintr, sc);
	sc->sc_ih = evbmips_intr_establish(maa->ma_irq, bcmuart_intr, sc);
	if (sc->sc_ih == NULL)
		aprint_error_dev(self, "unable to establish interrupt\n");
}

/*
 * Interrupt handling.
 */
static void
bcmuart_fill_tx(struct bcmuart_softc *sc)
{
	u_int room;

	room = BCM63381_UART_FIFO_SIZE -
	    UART_MCTL_TXFIFOFILL(RD(sc->sc_va, UART_MCTL));
	while (room-- > 0 && sc->sc_tbc > 0) {
		WR(sc->sc_va, UART_FIFO, *sc->sc_tba++);
		sc->sc_tbc--;
	}
}

static int
bcmuart_intr(void *arg)
{
	struct bcmuart_softc * const sc = arg;
	uint32_t ir, mctl, d;
	u_int put;
	bool kick = false;

	mutex_spin_enter(&sc->sc_lock);

	ir = RD(sc->sc_va, UART_IR);

	/* drain the receive FIFO */
	put = sc->sc_rput;
	while (UART_MCTL_RXFIFOFILL(mctl = RD(sc->sc_va, UART_MCTL)) > 0) {
		d = RD(sc->sc_va, UART_FIFO);
		/*
		 * An unpowered adapter holds the line low: breaks without
		 * end.  Echoing them would keep the CPU busy for good.
		 */
		if ((d & UART_FIFO_ANYERR) != 0)
			continue;
		if (((put + 1) & (BCMUART_RBUF_SIZE - 1)) == sc->sc_rget) {
			sc->sc_rovfl++;
			continue;
		}
		sc->sc_rbuf[put] = UART_FIFO_DATA(d);
		put = (put + 1) & (BCMUART_RBUF_SIZE - 1);
		kick = true;
	}
	sc->sc_rput = put;

	/* transmit */
	if (sc->sc_tx_busy &&
	    ((ir & UART_IR_STAT(UART_INT_TXFIFOEMT)) != 0 ||
	    UART_MCTL_TXFIFOFILL(mctl) == 0)) {
		if (sc->sc_tbc > 0) {
			bcmuart_fill_tx(sc);
		} else {
			/* block done: stop TX interrupts */
			WR(sc->sc_va, UART_IR, UART_IR_MASK(UART_INT_RXFIFONE));
			sc->sc_tx_busy = false;
			sc->sc_tx_done = true;
			kick = true;
		}
	}

	mutex_spin_exit(&sc->sc_lock);

	if (kick)
		softint_schedule(sc->sc_si);
	return 1;
}

static void
bcmuart_softintr(void *arg)
{
	struct bcmuart_softc * const sc = arg;
	struct tty * const tp = sc->sc_tty;
	u_int get;
	int c;

	get = sc->sc_rget;
	while (get != sc->sc_rput) {
		c = sc->sc_rbuf[get];
		get = (get + 1) & (BCMUART_RBUF_SIZE - 1);
		sc->sc_rget = get;
		if (tp->t_state & TS_ISOPEN)
			(*tp->t_linesw->l_rint)(c, tp);
	}

	mutex_spin_enter(&sc->sc_lock);
	if (sc->sc_tx_done) {
		u_int len = sc->sc_tlen;

		sc->sc_tx_done = false;
		mutex_spin_exit(&sc->sc_lock);

		ttylock(tp);
		tp->t_state &= ~TS_BUSY;
		if (tp->t_state & TS_FLUSH)
			tp->t_state &= ~TS_FLUSH;
		else
			ndflush(&tp->t_outq, len);
		ttyunlock(tp);
		(*tp->t_linesw->l_start)(tp);
		return;
	}
	mutex_spin_exit(&sc->sc_lock);
}

/*
 * tty glue.
 */
static void
bcmuart_start(struct tty *tp)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(tp->t_dev));
	int s;

	s = spltty();
	if (tp->t_state & (TS_BUSY | TS_TIMEOUT | TS_TTSTOP))
		goto out;
	if (!ttypull(tp))
		goto out;

	tp->t_state |= TS_BUSY;

	mutex_spin_enter(&sc->sc_lock);
	sc->sc_tba = tp->t_outq.c_cf;
	sc->sc_tbc = sc->sc_tlen = ndqb(&tp->t_outq, 0);
#ifdef BCMUART_POLLED_TX
	/* bring-up: send the block by polling, finish in the softint */
	while (sc->sc_tbc > 0)
		bcmuart_fill_tx(sc);
	sc->sc_tx_done = true;
	mutex_spin_exit(&sc->sc_lock);
	softint_schedule(sc->sc_si);
#else
	sc->sc_tx_busy = true;
	bcmuart_fill_tx(sc);
	WR(sc->sc_va, UART_IR, UART_IR_MASK(UART_INT_RXFIFONE |
	    UART_INT_TXFIFOEMT));
	mutex_spin_exit(&sc->sc_lock);
#endif
out:
	splx(s);
}

static int
bcmuart_param(struct tty *tp, struct termios *t)
{

	/* Fixed 115200 8N1 as programmed by the boot loader. */
	tp->t_ispeed = tp->t_ospeed = BCM63381_UART_BAUD;
	tp->t_cflag = t->c_cflag;
	return 0;
}

int
bcmuartopen(dev_t dev, int flag, int mode, struct lwp *l)
{
	struct bcmuart_softc *sc;
	struct tty *tp;
	int error, s;

	sc = device_lookup_private(&bcmuart_cd, minor(dev));
	if (sc == NULL)
		return ENXIO;
	tp = sc->sc_tty;

	if (kauth_authorize_device_tty(l->l_cred, KAUTH_DEVICE_TTY_OPEN, tp))
		return EBUSY;

	s = spltty();
	if ((tp->t_state & TS_ISOPEN) == 0 && tp->t_wopen == 0) {
		struct termios t;

		tp->t_dev = dev;
		t.c_ispeed = t.c_ospeed = BCM63381_UART_BAUD;
		t.c_cflag = TTYDEF_CFLAG;
		tp->t_iflag = TTYDEF_IFLAG;
		tp->t_oflag = TTYDEF_OFLAG;
		tp->t_lflag = TTYDEF_LFLAG;
		ttychars(tp);
		(void)bcmuart_param(tp, &t);
		ttsetwater(tp);
		tp->t_state |= TS_CARR_ON;

		mutex_spin_enter(&sc->sc_lock);
		sc->sc_rget = sc->sc_rput = 0;
		WR(sc->sc_va, UART_IR, UART_IR_MASK(UART_INT_RXFIFONE));
		mutex_spin_exit(&sc->sc_lock);
	}
	splx(s);

	error = ttyopen(tp, 0, (flag & O_NONBLOCK) != 0);
	if (error == 0)
		error = (*tp->t_linesw->l_open)(dev, tp);
	return error;
}

int
bcmuartclose(dev_t dev, int flag, int mode, struct lwp *l)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(dev));
	struct tty * const tp = sc->sc_tty;

	(*tp->t_linesw->l_close)(tp, flag);
	ttyclose(tp);

	/* The console keeps its RX interrupt so that DDB break works. */
	if (!bcmuart_is_console || device_unit(sc->sc_dev) != 0) {
		mutex_spin_enter(&sc->sc_lock);
		WR(sc->sc_va, UART_IR, 0);
		mutex_spin_exit(&sc->sc_lock);
	}
	return 0;
}

int
bcmuartread(dev_t dev, struct uio *uio, int flag)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(dev));
	struct tty * const tp = sc->sc_tty;

	return (*tp->t_linesw->l_read)(tp, uio, flag);
}

int
bcmuartwrite(dev_t dev, struct uio *uio, int flag)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(dev));
	struct tty * const tp = sc->sc_tty;

	return (*tp->t_linesw->l_write)(tp, uio, flag);
}

int
bcmuartpoll(dev_t dev, int events, struct lwp *l)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(dev));
	struct tty * const tp = sc->sc_tty;

	return (*tp->t_linesw->l_poll)(tp, events, l);
}

int
bcmuartioctl(dev_t dev, u_long cmd, void *data, int flag, struct lwp *l)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(dev));
	struct tty * const tp = sc->sc_tty;
	int error;

	error = (*tp->t_linesw->l_ioctl)(tp, cmd, data, flag, l);
	if (error != EPASSTHROUGH)
		return error;
	error = ttioctl(tp, cmd, data, flag, l);
	if (error != EPASSTHROUGH)
		return error;

	switch (cmd) {
	case TIOCSBRK:
	case TIOCCBRK:
	case TIOCSDTR:
	case TIOCCDTR:
		return 0;
	default:
		return EPASSTHROUGH;
	}
}

void
bcmuartstop(struct tty *tp, int flag)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(tp->t_dev));

	mutex_spin_enter(&sc->sc_lock);
	if (sc->sc_tx_busy) {
		/* drop the rest of the block; the FIFO drains on its own */
		sc->sc_tbc = 0;
		if ((tp->t_state & TS_TTSTOP) == 0)
			tp->t_state |= TS_FLUSH;
	}
	mutex_spin_exit(&sc->sc_lock);
}

struct tty *
bcmuarttty(dev_t dev)
{
	struct bcmuart_softc * const sc =
	    device_lookup_private(&bcmuart_cd, minor(dev));

	return sc->sc_tty;
}
