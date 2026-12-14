/*	$NetBSD$	*/

/*-
 * Copyright (c) 2026 The NetBSD Foundation, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * SPI NOR flash behind the RTL8672-family SPI controller.
 *
 * The controller sits at 0xB8001200.  Software drives the chip select and
 * moves 1..4 bytes per access of the data register.  Two layouts of the
 * control/status (SFCSR) and data (SFDR) registers exist ("FC": 0x04/0x08,
 * "CD": 0x08/0x0c); the idle status register is recognised by its value.
 *
 * Reads use READ (0x03).  Writes are limited, in this driver and not only
 * by partition flags, to a scratch window at the end of the chip that the
 * stock firmware leaves blank: sector erase (0x20) and page program (0x02)
 * are refused anywhere else.  The status register is never written; if its
 * block protection bits are set, writing is refused altogether.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/buf.h>
#include <sys/bufq.h>
#include <sys/errno.h>
#include <sys/mutex.h>

#include <mips/cpuregs.h>
#include <mips/locore.h>		/* DELAY */

#include <dev/flash/flash.h>

#include <evbmips/rtl8672/autoconf.h>
#include <evbmips/rtl8672/rtl8672reg.h>

#define	SFCSR_CS(i)		((uint32_t)(i) << 30)	/* 1: CS0, 3: none */
#define	SFCSR_LEN(i)		((uint32_t)(i) << 28)	/* bytes - 1 */
#define	SFCSR_READY		(1U << 27)

#define	CMD_RDSR		0x05
#define	CMD_READ		0x03
#define	CMD_RDID		0x9f
#define	CMD_WREN		0x06
#define	CMD_SE			0x20	/* 4 KB sector erase */
#define	CMD_PP			0x02	/* page program */
#define	SR_WIP			0x01
#define	SR_WEL			0x02
#define	SR_BP			0x3c	/* block protection */

#define	RTFLASH_SECTOR		4096
#define	RTFLASH_PAGE		256

/* The only place this driver writes: the last 64 KB, blank in the stock image. */
#define	RTFLASH_SCRATCH_OFF	0x7f0000
#define	RTFLASH_SCRATCH_SIZE	0x010000

#define	RTFLASH_SPIN		1000000

struct rtflash_part {
	const char	*name;
	flash_off_t	 off;
	flash_size_t	 size;
	bool		 writable;
};

/* The stock firmware's layout (/proc/mtd); the first entry is the chip. */
static const struct rtflash_part rtflash_parts[] = {
	{ "whole_flash",	0x000000,	0,		false },
	{ "bootloader",		0x000000,	0x020000,	false },
	{ "userconfig",		0x020000,	0x060000,	false },
	{ "kernel1",		0x080000,	0x240000,	false },
	{ "filesystem1",	0x2c0000,	0x540000,	false },
	{ "scratch",		RTFLASH_SCRATCH_OFF, RTFLASH_SCRATCH_SIZE, true },
};

struct rtflash_softc {
	device_t		sc_dev;
	volatile uint32_t	*sc_csr;
	volatile uint32_t	*sc_dr;
	flash_size_t		sc_size;
	bool			sc_wp;		/* chip protects blocks */
	kmutex_t		sc_lock;
	struct flash_interface	sc_if;
};

static int	rtflash_match(device_t, cfdata_t, void *);
static void	rtflash_attach(device_t, device_t, void *);

static int	rtflash_read(device_t, flash_off_t, size_t, size_t *,
		    uint8_t *);
static int	rtflash_write(device_t, flash_off_t, size_t, size_t *,
		    const uint8_t *);
static int	rtflash_erase(device_t, struct flash_erase_instruction *);
static int	rtflash_isbad(device_t, flash_off_t, bool *);
static int	rtflash_markbad(device_t, flash_off_t);
static int	rtflash_sync(device_t);
static int	rtflash_submit(device_t, struct buf *);

CFATTACH_DECL_NEW(rtflash, sizeof(struct rtflash_softc),
    rtflash_match, rtflash_attach, NULL, NULL);

static int
rtflash_match(device_t parent, cfdata_t cf, void *aux)
{
	struct mainbus_attach_args *ma = aux;

	return strcmp(ma->ma_name, cf->cf_name) == 0 ? 10 : 0;
}

static int
rtflash_wait_ready(struct rtflash_softc *sc)
{
	int i;

	for (i = 0; i < RTFLASH_SPIN; i++)
		if (*sc->sc_csr & SFCSR_READY)
			return 0;
	return ETIMEDOUT;
}

static void
rtflash_deselect(struct rtflash_softc *sc)
{

	(void)rtflash_wait_ready(sc);
	*sc->sc_csr = SFCSR_LEN(3) | SFCSR_CS(3) | SFCSR_READY;
}

/* Wait while a write the stock firmware started may still be running. */
static int
rtflash_wait_idle(struct rtflash_softc *sc)
{
	int i, error = ETIMEDOUT;

	rtflash_deselect(sc);
	*sc->sc_csr = SFCSR_LEN(0) | SFCSR_CS(1) | SFCSR_READY;
	*sc->sc_dr = CMD_RDSR << 24;
	for (i = 0; i < RTFLASH_SPIN; i++) {
		if (rtflash_wait_ready(sc) != 0)
			break;
		if ((*sc->sc_dr & (SR_WIP << 24)) == 0) {
			error = 0;
			break;
		}
	}
	rtflash_deselect(sc);
	return error;
}

static int
rtflash_rdsr(struct rtflash_softc *sc, uint8_t *sr)
{
	int error;

	rtflash_deselect(sc);
	*sc->sc_csr = SFCSR_LEN(0) | SFCSR_CS(1) | SFCSR_READY;
	*sc->sc_dr = CMD_RDSR << 24;
	error = rtflash_wait_ready(sc);
	*sr = *sc->sc_dr >> 24;
	rtflash_deselect(sc);
	return error;
}

/* Poll the status register until a program or erase is over. */
static int
rtflash_wait_done(struct rtflash_softc *sc, u_int usec)
{
	uint8_t sr;
	int error;

	for (;;) {
		if ((error = rtflash_rdsr(sc, &sr)) != 0)
			return error;
		if ((sr & SR_WIP) == 0)
			return 0;
		if (usec < 10)
			return ETIMEDOUT;
		DELAY(10);
		usec -= 10;
	}
}

static int
rtflash_wren(struct rtflash_softc *sc)
{
	uint8_t sr;
	int error;

	rtflash_deselect(sc);
	*sc->sc_csr = SFCSR_LEN(0) | SFCSR_CS(1) | SFCSR_READY;
	*sc->sc_dr = CMD_WREN << 24;
	rtflash_deselect(sc);
	if ((error = rtflash_rdsr(sc, &sr)) != 0)
		return error;
	return (sr & SR_WEL) ? 0 : EIO;
}

static bool
rtflash_in_scratch(flash_off_t off, size_t len)
{

	return off >= RTFLASH_SCRATCH_OFF &&
	    off <= RTFLASH_SCRATCH_OFF + RTFLASH_SCRATCH_SIZE &&
	    len <= (size_t)(RTFLASH_SCRATCH_OFF + RTFLASH_SCRATCH_SIZE - off);
}

static int
rtflash_erase_sector(struct rtflash_softc *sc, flash_off_t off)
{
	int error;

	if ((error = rtflash_wait_done(sc, 1000)) != 0 ||
	    (error = rtflash_wren(sc)) != 0)
		return error;
	*sc->sc_csr = SFCSR_LEN(3) | SFCSR_CS(1) | SFCSR_READY;
	*sc->sc_dr = (CMD_SE << 24) | (off & 0xffffff);
	rtflash_deselect(sc);
	return rtflash_wait_done(sc, 2000000);	/* datasheets: < 400 ms */
}

/* Program len (1..256) bytes at off, all within one page. */
static int
rtflash_program_page(struct rtflash_softc *sc, flash_off_t off,
    const uint8_t *data, size_t len)
{
	uint32_t w;
	size_t i, n;
	int error;

	if ((error = rtflash_wait_done(sc, 1000)) != 0 ||
	    (error = rtflash_wren(sc)) != 0)
		return error;
	(void)rtflash_wait_ready(sc);
	*sc->sc_csr = SFCSR_LEN(3) | SFCSR_CS(1) | SFCSR_READY;
	*sc->sc_dr = (CMD_PP << 24) | (off & 0xffffff);
	for (i = 0; i < len; i += n) {
		n = MIN(4, len - i);
		w = (uint32_t)data[i] << 24;
		if (n > 1) w |= (uint32_t)data[i + 1] << 16;
		if (n > 2) w |= (uint32_t)data[i + 2] << 8;
		if (n > 3) w |= (uint32_t)data[i + 3];
		if ((error = rtflash_wait_ready(sc)) != 0)
			break;
		*sc->sc_csr = SFCSR_LEN(n - 1) | SFCSR_CS(1) | SFCSR_READY;
		*sc->sc_dr = w;
	}
	rtflash_deselect(sc);
	if (error == 0)
		error = rtflash_wait_done(sc, 100000);	/* < 5 ms */
	return error;
}

static uint32_t
rtflash_rdid(struct rtflash_softc *sc)
{
	uint32_t id;

	rtflash_deselect(sc);
	*sc->sc_csr = SFCSR_LEN(0) | SFCSR_CS(1) | SFCSR_READY;
	*sc->sc_dr = CMD_RDID << 24;
	(void)rtflash_wait_ready(sc);
	*sc->sc_csr = SFCSR_LEN(3) | SFCSR_CS(1) | SFCSR_READY;
	(void)rtflash_wait_ready(sc);
	id = *sc->sc_dr >> 8;			/* maker, type, capacity */
	rtflash_deselect(sc);
	return id & 0xffffff;
}

/* Read len bytes at off; off and len are multiples of 4, buf is aligned. */
static int
rtflash_read_words(struct rtflash_softc *sc, flash_off_t off, size_t len,
    uint32_t *buf)
{
	int error;

	if ((error = rtflash_wait_idle(sc)) != 0)
		return error;
	*sc->sc_csr = SFCSR_LEN(3) | SFCSR_CS(1) | SFCSR_READY;
	*sc->sc_dr = (CMD_READ << 24) | (off & 0xffffff);
	for (; len > 0; len -= 4) {
		if ((error = rtflash_wait_ready(sc)) != 0)
			break;
		*buf++ = *sc->sc_dr;
		*sc->sc_csr = SFCSR_LEN(3) | SFCSR_CS(1) | SFCSR_READY;
	}
	rtflash_deselect(sc);
	return error;
}

static void
rtflash_attach(device_t parent, device_t self, void *aux)
{
	struct rtflash_softc *sc = device_private(self);
	struct mainbus_attach_args *ma = aux;
	volatile uint32_t *regs =
	    (volatile uint32_t *)MIPS_PHYS_TO_KSEG1(ma->ma_addr);
	struct flash_attach_args faa;
	uint32_t r[4], id, head[4];
	size_t i;

	sc->sc_dev = self;
	mutex_init(&sc->sc_lock, MUTEX_DEFAULT, IPL_NONE);

	for (i = 0; i < 4; i++)
		r[i] = regs[i];
	aprint_naive("\n");
	aprint_normal(": SPI flash controller, read only\n");
	aprint_normal_dev(self, "regs %08x %08x %08x %08x\n",
	    r[0], r[1], r[2], r[3]);

	/* The idle status register shows no chip selected and ready. */
#define	IDLE(v)	(((v) & (SFCSR_CS(3) | SFCSR_READY)) == \
		    (SFCSR_CS(3) | SFCSR_READY))
	if (IDLE(r[2]) && !IDLE(r[1])) {
		sc->sc_csr = &regs[2];		/* "CD" */
		sc->sc_dr = &regs[3];
	} else if (IDLE(r[1])) {
		sc->sc_csr = &regs[1];		/* "FC" */
		sc->sc_dr = &regs[2];
	} else {
		aprint_error_dev(self, "no idle status register, giving up\n");
		return;
	}
#undef IDLE
	aprint_normal_dev(self, "status register at +%#x\n",
	    (unsigned)((sc->sc_csr - regs) * 4));

	id = rtflash_rdid(sc);
	if (id == 0 || id == 0xffffff) {
		aprint_error_dev(self, "no JEDEC id (%06x), giving up\n", id);
		return;
	}
	/* Capacity code is log2 of the size for the usual vendors. */
	if ((id & 0xff) >= 0x10 && (id & 0xff) <= 0x18)
		sc->sc_size = (flash_size_t)1 << (id & 0xff);
	else
		sc->sc_size = 8 * 1024 * 1024;
	aprint_normal_dev(self, "JEDEC id %06x, %ju KB\n", id,
	    (uintmax_t)sc->sc_size / 1024);

	{
		uint8_t sr;

		if (rtflash_rdsr(sc, &sr) == 0) {
			sc->sc_wp = (sr & SR_BP) != 0;
			aprint_normal_dev(self, "status %02x%s\n", sr,
			    sc->sc_wp ? ", blocks protected: no writing" : "");
		} else {
			sc->sc_wp = true;
			aprint_error_dev(self, "cannot read status\n");
		}
	}
	if (rtflash_read_words(sc, 0, sizeof(head), head) == 0)
		aprint_normal_dev(self, "first words %08x %08x %08x %08x\n",
		    head[0], head[1], head[2], head[3]);

	sc->sc_if.read = rtflash_read;
	sc->sc_if.write = rtflash_write;
	sc->sc_if.erase = rtflash_erase;
	sc->sc_if.block_isbad = rtflash_isbad;
	sc->sc_if.block_markbad = rtflash_markbad;
	sc->sc_if.sync = rtflash_sync;
	sc->sc_if.submit = rtflash_submit;
	sc->sc_if.page_size = RTFLASH_PAGE;
	sc->sc_if.erasesize = RTFLASH_SECTOR;
	sc->sc_if.writesize = 1;
	sc->sc_if.minor = 0;
	sc->sc_if.type = FLASH_TYPE_NOR;

	for (i = 0; i < __arraycount(rtflash_parts); i++) {
		const struct rtflash_part *p = &rtflash_parts[i];

		memset(&faa, 0, sizeof(faa));
		faa.flash_if = &sc->sc_if;
		faa.partinfo.part_name = p->name;
		faa.partinfo.part_offset = p->off;
		faa.partinfo.part_size = p->size != 0 ? p->size : sc->sc_size;
		faa.partinfo.part_flags =
		    p->writable && !sc->sc_wp ? 0 : FLASH_PART_READONLY;
		if (faa.partinfo.part_offset + faa.partinfo.part_size >
		    sc->sc_size)
			continue;
		config_found(self, &faa, NULL, CFARGS(.iattr = "flashbus"));
	}
}

static int
rtflash_read(device_t self, flash_off_t off, size_t len, size_t *retlen,
    uint8_t *buf)
{
	struct rtflash_softc *sc = device_private(self);
	uint32_t tmp[64];
	size_t done = 0;
	int error = 0;

	*retlen = 0;
	if (off > sc->sc_size || len > sc->sc_size - off)
		return EINVAL;

	mutex_enter(&sc->sc_lock);
	while (done < len) {
		const flash_off_t a = (off + done) & ~(flash_off_t)3;
		const size_t skip = (off + done) - a;
		size_t n = MIN(sizeof(tmp), roundup(skip + len - done, 4));

		if ((error = rtflash_read_words(sc, a, n, tmp)) != 0)
			break;
		n = MIN(n - skip, len - done);
		memcpy(buf + done, (uint8_t *)tmp + skip, n);
		done += n;
	}
	mutex_exit(&sc->sc_lock);
	*retlen = done;
	return error;
}

static int
rtflash_write(device_t self, flash_off_t off, size_t len, size_t *retlen,
    const uint8_t *buf)
{
	struct rtflash_softc *sc = device_private(self);
	size_t done = 0, n;
	int error = 0;

	*retlen = 0;
	if (sc->sc_wp || !rtflash_in_scratch(off, len))
		return EROFS;

	mutex_enter(&sc->sc_lock);
	while (done < len) {
		const flash_off_t a = off + done;

		n = MIN(len - done, RTFLASH_PAGE - (size_t)(a % RTFLASH_PAGE));
		if ((error = rtflash_program_page(sc, a, buf + done, n)) != 0)
			break;
		done += n;
	}
	mutex_exit(&sc->sc_lock);
	*retlen = done;
	return error;
}

static int
rtflash_erase(device_t self, struct flash_erase_instruction *ei)
{
	struct rtflash_softc *sc = device_private(self);
	flash_off_t a;
	int error = 0;

	if (sc->sc_wp || ei->ei_len <= 0 ||
	    !rtflash_in_scratch(ei->ei_addr, (size_t)ei->ei_len))
		return EROFS;
	if (ei->ei_addr % RTFLASH_SECTOR != 0 ||
	    ei->ei_len % RTFLASH_SECTOR != 0)
		return EINVAL;

	mutex_enter(&sc->sc_lock);
	for (a = ei->ei_addr; a < ei->ei_addr + ei->ei_len;
	    a += RTFLASH_SECTOR)
		if ((error = rtflash_erase_sector(sc, a)) != 0)
			break;
	mutex_exit(&sc->sc_lock);

	ei->ei_state = error ? FLASH_ERASE_FAILED : FLASH_ERASE_DONE;
	if (ei->ei_callback != NULL)
		ei->ei_callback(ei);
	return error;
}

static int
rtflash_isbad(device_t self, flash_off_t off, bool *bad)
{

	*bad = false;
	return 0;
}

static int
rtflash_markbad(device_t self, flash_off_t off)
{

	return EROFS;
}

static int
rtflash_sync(device_t self)
{

	return 0;
}

static int
rtflash_submit(device_t self, struct buf *bp)
{
	size_t done;

	if ((bp->b_flags & B_READ) == 0) {
		bp->b_error = rtflash_write(self,
		    (flash_off_t)bp->b_rawblkno * DEV_BSIZE, bp->b_bcount,
		    &done, bp->b_data);
		bp->b_resid = bp->b_bcount - done;
	} else {
		bp->b_error = rtflash_read(self,
		    (flash_off_t)bp->b_rawblkno * DEV_BSIZE, bp->b_bcount,
		    &done, bp->b_data);
		bp->b_resid = bp->b_bcount - done;
	}
	biodone(bp);
	return 0;
}
