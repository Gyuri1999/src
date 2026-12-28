/*	$NetBSD$	*/

/*
 * spupdate: put a new NetBSD into flash slot 1 of the Speedport Entry 2i.
 *
 *	spupdate check FILE		print what FILE is, or what is wrong
 *	spupdate write FILE STATE	install it, progress in STATE
 *	spupdate next			what the next start will run
 *	spupdate info			which systems are in slot 1
 *	spupdate ok			the running one has come up
 *	spupdate back			start the one before from now on
 *
 * The running system lives in RAM, so its place in flash can be written
 * while it works.  Only slot 1 (blocks 288 to 425) is written; the boot
 * loader and the stock firmware in slot 0 are read, never written, and
 * bcmnand refuses to write them anyway.
 *
 * Slot 1 is started by CFE only when its version head (block 425) and the
 * two CRCs in it are right.  So the order is: check the file, check that
 * the stock firmware could start, erase the head, write and compare the
 * kernel, and last write the head.  Whenever the power goes in between,
 * CFE starts the stock firmware.
 *
 * The system that runs during an update is kept: its container goes to
 * block 352 and the first stage starts it when the new one does not come up
 * in three tries (loader/stage1/bootlog.h in the lab repository).  What the
 * first stage has to know is in block 900:
 *
 *	page 0	 0 "SPBI", 4 CRC of the container of the new system A, 8 flash
 *		 address, length and CRC of the kept one B or 0, 60 CRC-32
 *		 of bytes 0-59; 64 version of A[96], 160 version of B[96],
 *		 2044 CRC-32 of bytes 0-2043
 *	page 1..  0 "SPBL", 4 kind (1 try, 2 ok, 3 given up), 8 CRC of A,
 *		 60 CRC-32 of bytes 0-59
 *
 * FILE (tools/mkupdate.py), numbers big-endian, header of 512 bytes:
 *	  0  "SPFWUPD1"
 *	  8  size of the header, size of the rest
 *	 16  SHA-256 of the rest
 *	 48  board name[32], 80 version[64], 144 date[32]
 *	480  SHA-256 of the first 480 bytes
 *	512  what CFE unpacks: load address, entry, size, LZMA stream
 * The sums find damage, they are not a signature.
 */

#include <sys/types.h>
#include <sys/param.h>
#ifndef SIM
#include <sys/sysctl.h>
#endif

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <lzma.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <zlib.h>

#ifdef SIM		/* tools/test_spupdate.py: a file as the flash */
#include <CommonCrypto/CommonDigest.h>
#define SHA256_CTX	CC_SHA256_CTX
#define SHA256_Init	CC_SHA256_Init
#define SHA256_Update(c, p, n)	CC_SHA256_Update(c, p, (CC_LONG)(n))
#define SHA256_Final	CC_SHA256_Final
#define FLASH_DEV	getenv("SIM_FLASH")
#else
#include <sha2.h>
#define FLASH_DEV	"/dev/nand0"
#endif

#define BOARD		"speedport-entry-2i"
#define HDRSIZE		512
#define MAXFILE		(6 * 1024 * 1024)

#define PAGE		2048
#define BLOCK		131072
#define SLOT0		0x00f00000u
#define SLOT1		0x02400000u
#define KOFF		0x20u		/* container, after the magic */
#define FSOFF		0x1a0000u
#define FSLEN		0xf80000u
#define HEADOFF		0x1120000u
#define HEADBLK(slot)	((int)(((slot) + HEADOFF) / BLOCK))
#define LOADADDR	0x80010000u
#define MAXUNPACK	0x1700000u	/* CFE's limit */

#define LOGBLK		900
#define BBLK		352		/* the kept system */
#define BMAX		((uint32_t)(HEADBLK(SLOT1) - BBLK) * BLOCK)
#define L_TRY		1
#define L_OK		2
#define L_FELL		3
#define VERLEN		96

static const uint8_t kmagic[16] = {
	0x33, 0x33, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xcc,
	0x88, 0x88, 0x88, 0x88, 0xdd, 0xdd, 0xdd, 0xdd
};
static const uint8_t hmagic[16] = {
	0x33, 0x33, 0x33, 0x33, 0x66, 0x66, 0x66, 0x66,
	0x99, 0x99, 0x99, 0x99, 0xcc, 0xcc, 0xcc, 0xcc
};

static int flash = -1;
static const char *statefile;
static bool head_gone;		/* slot 1 does not start at the moment */

static uint32_t
get32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 |
	    (uint32_t)p[2] << 8 | p[3];
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

/* ---- progress ---- */

static void
state(const char *step, int pct, const char *error)
{
	char tmp[1024];
	FILE *f;

	if (statefile == NULL)
		return;
	snprintf(tmp, sizeof(tmp), "%s.new", statefile);
	if ((f = fopen(tmp, "w")) == NULL)
		return;
	fprintf(f, "step=%s\npct=%d\n", step, pct);
	if (error != NULL)
		fprintf(f, "error=%s\nold=%s\n", error,
		    head_gone ? "gone" : "kept");
	if (fclose(f) == 0)
		(void)rename(tmp, statefile);
}

static void slot1_writable(int);

static void __attribute__((__noreturn__))
fail(const char *what)
{
	int e = errno;

	slot1_writable(0);
	state("error", 0, what);
	fprintf(stderr, "spupdate: %s (%s)\n", what, strerror(e));
	exit(1);
}

/* ---- flash ---- */

/*
 * WINDOW (hardware test): the blocks that would be written are moved to
 * the test window of bcmnand, so that everything runs but slot 1 stays.
 */
static int
place(int block)
{
#ifdef WINDOW
	if (block >= 288 && block < 288 + 56)
		return block - 288 + 898;
	if (block == 425)
		return 958;
#endif
	return block;
}

#ifdef SIM
/* the power goes, or a write fails, at the n-th page or erase */
static void
sim_event(void)
{
	static int n;
	const char *s;

	n++;
	if ((s = getenv("SIM_CUT")) != NULL && atoi(s) == n)
		_exit(99);
}
#endif

static void
slot1_writable(int on)
{
#if !defined(SIM) && !defined(WINDOW)
	if (sysctlbyname("hw.bcmnand.slot1", NULL, NULL, &on, sizeof(on)) < 0
	    && on)
		fail("device");
#else
	(void)on;
#endif
}

static bool
flash_read(uint8_t *buf, int block)
{
	return pread(flash, buf, BLOCK, (off_t)place(block) * BLOCK) == BLOCK;
}

static bool
may_write(int block)
{
	return block == LOGBLK ||
	    (block >= (int)(SLOT1 / BLOCK) && block <= HEADBLK(SLOT1));
}

static bool
flash_erase(int block)
{
	static uint8_t buf[BLOCK];

	if (!may_write(block))
		return false;
#ifdef SIM
	sim_event();
	memset(buf, 0xff, sizeof(buf));
	if (pwrite(flash, buf, BLOCK, (off_t)block * BLOCK) != BLOCK)
		return false;
#else
	int b = place(block);

	if (sysctlbyname("hw.bcmnand.erase", NULL, NULL, &b, sizeof(b)) < 0)
		return false;
#endif
	if (!flash_read(buf, block))
		return false;
	for (size_t i = 0; i < BLOCK; i++)
		if (buf[i] != 0xff)
			return false;
	return true;
}

/* erase, write, read back and compare; a second try after a failure */
static bool
flash_write(int block, const uint8_t *data)
{
	static uint8_t buf[BLOCK];
	int try;
	size_t off;

	if (!may_write(block))
		return false;
	for (try = 0; try < 2; try++) {
		if (!flash_erase(block))
			continue;
		for (off = 0; off < BLOCK; off += PAGE) {
#ifdef SIM
			sim_event();
#endif
			if (pwrite(flash, data + off, PAGE,
			    (off_t)place(block) * BLOCK + (off_t)off) != PAGE)
				break;
		}
		if (off == BLOCK && flash_read(buf, block) &&
		    memcmp(buf, data, BLOCK) == 0)
			return true;
	}
	return false;
}

/*
 * CFE reads the blocks of a slot one after the other, so a bad block in
 * the part to be written cannot be stepped over.  The maker marks one in
 * the first spare byte of its first or second page.
 */
static bool
block_bad(int block)
{
#ifdef SIM
	const char *s = getenv("SIM_BAD");

	return s != NULL && atoi(s) == block;
#else
	uint8_t p[2112 * 2];
	int fd, b = place(block);
	ssize_t n;

	if ((fd = open(FLASH_DEV "o", O_RDONLY)) < 0)
		fail("device");
	n = pread(fd, p, sizeof(p), (off_t)b * 64 * 2112);
	close(fd);
	return n != (ssize_t)sizeof(p) || p[2048] != 0xff ||
	    p[2112 + 2048] != 0xff;
#endif
}

/* CRC of len bytes at a flash address */
static bool
flash_crc(uint32_t addr, uint32_t len, uint32_t *crc, const char *step,
    int p0, int p1)
{
	static uint8_t buf[BLOCK];
	uint32_t done = 0, off, n;
	uLong c = crc32(0, NULL, 0);

	while (done < len) {
		off = (addr + done) % BLOCK;
		n = MIN(BLOCK - off, len - done);
		if (!flash_read(buf, (int)((addr + done) / BLOCK)))
			return false;
		c = crc32(c, buf + off, n);
		done += n;
		state(step, p0 + (int)((uint64_t)(p1 - p0) * done / len),
		    NULL);
	}
	*crc = (uint32_t)c;
	return true;
}

/* a version head that CFE would accept for this slot */
static bool
head_ok(const uint8_t *h, uint32_t slot)
{
	return memcmp(h + 0xc4, hmagic, 16) == 0 &&
	    crc32(crc32(0, NULL, 0), h, 0x1fc) == get32(h + 0x1fc) &&
	    get32(h + 0xb8) == 0 && get32(h + 0x1f0) == slot;
}

/* ---- the file ---- */

static uint8_t *file;		/* header and the rest */
static uint32_t paylen;

static void
printstr(char *out, size_t size, const uint8_t *in, size_t len)
{
	/* only what is safe to show in the dashboard */
	size_t i;

	for (i = 0; i < len && i + 1 < size && in[i] != '\0'; i++)
		out[i] = in[i] >= 0x20 && in[i] < 0x7f && in[i] != '"' &&
		    in[i] != '\\' && in[i] != '<' ? (char)in[i] : '?';
	out[i] = '\0';
}

static bool
sum_ok(const uint8_t *p, size_t len, const uint8_t *want)
{
	uint8_t md[32];
	SHA256_CTX c;

	SHA256_Init(&c);
	SHA256_Update(&c, p, len);
	SHA256_Final(md, &c);
	return memcmp(md, want, 32) == 0;
}

/* unpack it as CFE will, and look at the result */
static bool
unpack_ok(const uint8_t *in, size_t inlen)
{
	static uint8_t out[65536];
	uint8_t first[16];
	uint64_t total = 0;
	lzma_stream s = LZMA_STREAM_INIT;
	lzma_ret r;
	size_t n;

	/* properties, dictionary and size, as the stock kernel has them */
	if (inlen < 13 || in[0] != 0x6d ||
	    memcmp(in + 1, "\x00\x00\x40\x00", 4) != 0 ||
	    memcmp(in + 9, "\0\0\0\0", 4) != 0)
		return false;
	if (lzma_alone_decoder(&s, 32 << 20) != LZMA_OK)
		return false;
	s.next_in = in;
	s.avail_in = inlen;
	do {
		s.next_out = out;
		s.avail_out = sizeof(out);
		r = lzma_code(&s, LZMA_FINISH);
		n = sizeof(out) - s.avail_out;
		if (total == 0 && n >= sizeof(first))
			memcpy(first, out, sizeof(first));
		total += n;
	} while (r == LZMA_OK && total <= MAXUNPACK && n > 0);
	n = s.avail_in;
	lzma_end(&s);
	return r == LZMA_STREAM_END && n == 0 && total >= 65536 &&
	    total <= MAXUNPACK && total == ((uint32_t)in[5] |
	    (uint32_t)in[6] << 8 | (uint32_t)in[7] << 16 |
	    (uint32_t)in[8] << 24) &&
	    memcmp(first + 8, "SPB1", 4) == 0 && get32(first + 12) == total;
}

static const char *
file_load(const char *path)
{
	char board[33];
	uint8_t *p;
	ssize_t n;
	size_t len = 0;
	int fd;

	if ((fd = open(path, O_RDONLY)) < 0)
		return "nofile";
	if ((file = malloc(MAXFILE + 1)) == NULL) {
		close(fd);
		return "memory";
	}
	while (len < MAXFILE + 1 &&
	    (n = read(fd, file + len, MAXFILE + 1 - len)) > 0)
		len += (size_t)n;
	close(fd);
	if (len > MAXFILE)
		return "size";
	if (len < HDRSIZE + 1024 || memcmp(file, "SPFWUPD1", 8) != 0 ||
	    get32(file + 8) != HDRSIZE)
		return "format";
	if (!sum_ok(file, 480, file + 480))
		return "sum";
	printstr(board, sizeof(board), file + 48, 32);
	if (strcmp(board, BOARD) != 0)
		return "board";
	paylen = get32(file + 12);
	if (paylen != len - HDRSIZE)
		return "short";
	p = file + HDRSIZE;
	if (!sum_ok(p, paylen, file + 16))
		return "sum";
	if (get32(p) != LOADADDR || get32(p + 4) != LOADADDR ||
	    get32(p + 8) != paylen - 12 || !unpack_ok(p + 12, paylen - 12))
		return "content";
	return NULL;
}

static int
cmd_check(const char *path)
{
	char v[65], d[33];
	const char *bad;

	if ((bad = file_load(path)) != NULL) {
		printf("error=%s\n", bad);
		return 1;
	}
	printstr(v, sizeof(v), file + 80, 64);
	printstr(d, sizeof(d), file + 144, 32);
	printf("version=%s\ndate=%s\nsize=%u\n", v, d,
	    (unsigned)(paylen + HDRSIZE));
	return 0;
}

/* ---- the two systems in slot 1 ---- */

struct slot1 {
	uint8_t		*a;		/* container of A, or NULL */
	uint32_t	alen, acrc;
	bool		info;		/* page 0 is about this A */
	uint32_t	baddr, blen, bcrc;
	char		aver[VERLEN], bver[VERLEN];
	int		tries, end;	/* end: first free page */
	bool		ok, fell;
};

static uint32_t
crc_of(const uint8_t *p, size_t n)
{
	return (uint32_t)crc32(crc32(0, NULL, 0), p, (uInt)n);
}

/* first line of kern.version */
static void
running_version(char *v, size_t size)
{
#ifdef SIM
	const char *s = getenv("SIM_VERSION");

	strlcpy(v, s != NULL ? s : "", size);
#else
	size_t len = size;

	if (sysctlbyname("kern.version", v, &len, NULL, 0) != 0)
		v[0] = '\0';
	v[size - 1] = '\0';
#endif
	v[strcspn(v, "\n")] = '\0';
}

/*
 * The version line of the kernel in a container: unpack what CFE unpacks,
 * then the kernel behind the first stage in it.
 */
static bool
container_version(const uint8_t *c, uint32_t len, char *v, size_t size)
{
	static const char tag[] = "NetBSD ";
	lzma_options_lzma opt;
	lzma_filter f[2] = { { .id = LZMA_FILTER_LZMA1, .options = &opt },
	    { .id = LZMA_VLI_UNKNOWN } };
	uint8_t *img = NULL, *k = NULL, *p, *e;
	uint32_t raw, klen, clen, off;
	lzma_stream s = LZMA_STREAM_INIT;
	size_t n, inpos, outpos;
	bool found = false;
	lzma_ret r;

	v[0] = '\0';
	if (len < 64 || get32(c) != LOADADDR || get32(c + 8) != len - 12)
		return false;
	raw = (uint32_t)c[17] | (uint32_t)c[18] << 8 | (uint32_t)c[19] << 16 |
	    (uint32_t)c[20] << 24;
	if (raw < 65536 || raw > MAXUNPACK || (img = malloc(raw)) == NULL)
		return false;
	if (lzma_alone_decoder(&s, 32 << 20) != LZMA_OK)
		goto out;
	s.next_in = c + 12;
	s.avail_in = len - 12;
	s.next_out = img;
	s.avail_out = raw;
	r = lzma_code(&s, LZMA_FINISH);
	n = raw - s.avail_out;
	lzma_end(&s);
	if ((r != LZMA_STREAM_END && r != LZMA_OK) || n != raw)
		goto out;

	/* "SPBP", load, entry, size, CRC, packed size, CRC, properties */
	for (off = 16; off + 32 < raw && off < 0x20000; off += 16)
		if (get32(img + off) == 0x53504250)
			break;
	if (off + 32 >= raw || off >= 0x20000)
		goto out;
	klen = get32(img + off + 12);
	clen = get32(img + off + 20);
	if (klen > 0x1000000 || clen > raw - off - 32 ||
	    lzma_lzma_preset(&opt, 9) ||
	    (k = malloc(klen)) == NULL)
		goto out;
	n = get32(img + off + 28);
	opt.lc = (uint32_t)n % 9;
	opt.lp = (uint32_t)n / 9 % 5;
	opt.pb = (uint32_t)n / 45;
	opt.dict_size = 1 << 24;
	inpos = outpos = 0;
	r = lzma_raw_buffer_decode(f, NULL, img + off + 32, &inpos, clen, k,
	    &outpos, klen);
	if (outpos != klen || crc_of(k, klen) != get32(img + off + 16))
		goto out;
	for (p = k, e = k + klen - VERLEN; p < e; p++) {
		if ((p = memchr(p, tag[0], (size_t)(e - p))) == NULL)
			break;
		if (memcmp(p, tag, sizeof(tag) - 1) != 0 ||
		    p[7] < '0' || p[7] > '9')
			continue;
		for (n = 0; n + 1 < size && p[n] >= ' ' && p[n] < 0x7f; n++)
			v[n] = (char)p[n];
		v[n] = '\0';
		/* "NetBSD 11.1_STABLE (BCM63381_MD) #129: Sun Dec ..." */
		if (strstr(v, ") #") != NULL && strstr(v, ": ") != NULL) {
			found = true;
			break;
		}
	}
	if (!found)
		v[0] = '\0';
out:
	free(img);
	free(k);
	return found;
}

static uint8_t *
flash_get(uint32_t addr, uint32_t len)
{
	const uint32_t blocks = howmany(len, BLOCK);
	uint8_t *p = malloc((size_t)blocks * BLOCK);

	for (uint32_t i = 0; p != NULL && i < blocks; i++)
		if (!flash_read(p + (size_t)i * BLOCK,
		    (int)(addr / BLOCK + i))) {
			free(p);
			return NULL;
		}
	return p;
}

static bool
rec_ok(const uint8_t *p, const char *magic)
{
	return memcmp(p, magic, 4) == 0 && crc_of(p, 60) == get32(p + 60);
}

static void
slot1_look(struct slot1 *s, bool contents)
{
	static uint8_t h[BLOCK], l[BLOCK];
	const uint8_t *p;
	uint8_t *q;
	uint32_t len;

	memset(s, 0, sizeof(*s));
	if (!flash_read(h, HEADBLK(SLOT1)) || !flash_read(l, LOGBLK) ||
	    !head_ok(h, SLOT1))
		return;
	s->acrc = get32(h + 0x3c);
	s->alen = len = get32(h + 0x34);
	if (contents && get32(h + 0x38) == KOFF && len > 1024 &&
	    len <= MAXFILE &&
	    (q = flash_get(SLOT1, KOFF + len)) != NULL) {
		if (crc_of(q + KOFF, len) == s->acrc)
			s->a = q + KOFF;	/* never freed */
		else
			free(q);
	}
	if (rec_ok(l, "SPBI") && get32(l + 4) == s->acrc &&
	    crc_of(l, 2044) == get32(l + 2044)) {
		s->info = true;
		if (get32(l + 8) == (uint32_t)BBLK * BLOCK &&
		    get32(l + 12) <= BMAX) {
			s->baddr = get32(l + 8);
			s->blen = get32(l + 12);
			s->bcrc = get32(l + 16);
		}
		memcpy(s->aver, l + 64, VERLEN - 1);
		memcpy(s->bver, l + 64 + VERLEN, VERLEN - 1);
	}
	for (int i = 1; i < BLOCK / PAGE; i++) {
		size_t k;

		p = l + i * PAGE;
		for (k = 0; k < 64 && p[k] == 0xff; k++)
			continue;
		if (k == 64) {
			s->end = i;
			break;
		}
		if (!rec_ok(p, "SPBL") || get32(p + 8) != s->acrc)
			continue;
		switch (get32(p + 4)) {
		case L_TRY:	s->tries++; break;
		case L_OK:	s->ok = true; break;
		case L_FELL:	s->fell = true; break;
		}
	}
}

/* one more record */
static bool
log_add(const struct slot1 *s, uint32_t kind)
{
	uint8_t p[PAGE], back[PAGE];
	const off_t at = (off_t)LOGBLK * BLOCK + (off_t)s->end * PAGE;

	if (s->end == 0)
		return false;
	memset(p, 0xff, sizeof(p));
	memset(p, 0, 64);
	memcpy(p, "SPBL", 4);
	put32(p + 4, kind);
	put32(p + 8, s->acrc);
	put32(p + 60, crc_of(p, 60));
	return pwrite(flash, p, PAGE, at) == PAGE &&
	    pread(flash, back, PAGE, at) == PAGE &&
	    memcmp(p, back, PAGE) == 0;
}

static int
cmd_info(void)
{
	struct slot1 s;
	char run[256];

	if ((flash = open(FLASH_DEV, O_RDONLY)) < 0)
		return 1;
	slot1_look(&s, false);
	running_version(run, sizeof(run));
	printf("info=%s\ntries=%d\nok=%s\nfell=%s\nnew=%s\nprev=%s\n"
	    "running=%s\n", s.info ? "yes" : "no", s.tries,
	    s.ok ? "yes" : "no", s.fell ? "yes" : "no", s.aver,
	    s.blen != 0 ? s.bver : "",
	    !s.info ? "unknown" : strncmp(run, s.aver, VERLEN - 1) == 0 ?
	    "new" : s.blen != 0 && strncmp(run, s.bver, VERLEN - 1) == 0 ?
	    "prev" : "other");
	return 0;
}

/* the running system has come up: no more tries */
static int
cmd_ok(void)
{
	struct slot1 s;
	char run[256];

	if ((flash = open(FLASH_DEV, O_RDWR)) < 0)
		return 1;
	slot1_look(&s, false);
	running_version(run, sizeof(run));
	if (!s.info || s.ok || s.fell ||
	    strncmp(run, s.aver, VERLEN - 1) != 0)
		return 0;
	return log_add(&s, L_OK) ? 0 : 1;
}

/* from the next start on the one before, until the next update */
static int
cmd_back(void)
{
	struct slot1 s;

	if ((flash = open(FLASH_DEV, O_RDWR)) < 0)
		return 1;
	slot1_look(&s, false);
	if (!s.info || s.blen == 0 || s.fell)
		return 1;
	return log_add(&s, L_FELL) ? 0 : 1;
}

/* ---- write ---- */

static int
cmd_write(const char *path)
{
	static uint8_t head[BLOCK], buf[BLOCK];
	static uint8_t info[BLOCK];
	uint32_t klen, crc, fscrc, off, n;
	const char *bad;
	int blocks, first = SLOT1 / BLOCK, i, kblocks = 0;
	struct slot1 s;
	char run[256], ver[VERLEN];
	const uint8_t *keep = NULL;	/* to be written as B */
	uint32_t blen = 0, bcrc = 0;

	state("check", 0, NULL);
	if ((bad = file_load(path)) != NULL)
		fail(bad);
	klen = KOFF + paylen;
	blocks = (int)howmany(klen, BLOCK);
	if (first + blocks > BBLK)
		fail("size");
	if (!container_version(file + HDRSIZE, paylen, ver, sizeof(ver)))
		ver[0] = '\0';
	if ((flash = open(FLASH_DEV, O_RDWR)) < 0)
		fail("device");

	/* 1. the stock firmware must be able to start if this stops */
	state("fallback", 2, NULL);
	if (!flash_read(head, HEADBLK(SLOT0)) || !head_ok(head, SLOT0) ||
	    !flash_read(buf, SLOT0 / BLOCK) ||
	    memcmp(buf, kmagic, sizeof(kmagic)) != 0 ||
	    get32(head + 0x34) > FSOFF || get32(head + 0x38) != KOFF ||
	    get32(head + 0x40) != FSLEN || get32(head + 0x44) != FSOFF)
		fail("fallback");
	if (!flash_crc(SLOT0 + KOFF, get32(head + 0x34), &crc, "fallback",
	    2, 5) || crc != get32(head + 0x3c) ||
	    !flash_crc(SLOT0 + FSOFF, FSLEN, &crc, "fallback", 5, 38) ||
	    crc != get32(head + 0x48))
		fail("fallback");

	/* 2. no bad block where we write */
	for (i = 0; i < blocks; i++)
		if (block_bad(first + i))
			fail("badblock");
	if (block_bad(HEADBLK(SLOT1)))
		fail("badblock");

	/*
	 * Keep the system that runs now, since it does: it is A, or B when
	 * A was given up.  Without one (started from RAM) the update goes
	 * on, and only the stock firmware is behind it.
	 */
	state("keep", 39, NULL);
	slot1_look(&s, true);
	running_version(run, sizeof(run));
	if (run[0] != '\0' && s.a != NULL && s.aver[0] == '\0')
		(void)container_version(s.a, s.alen, s.aver, sizeof(s.aver));
	if (s.a != NULL && s.aver[0] != '\0' &&
	    strncmp(run, s.aver, VERLEN - 1) == 0) {
		keep = s.a;
		blen = s.alen;
		bcrc = s.acrc;
		memcpy(s.bver, s.aver, VERLEN);
		kblocks = (int)howmany(blen, BLOCK);
		for (i = 0; i < kblocks; i++)
			if (block_bad(BBLK + i)) {
				blen = 0;
				break;
			}
	} else if (s.blen != 0 && s.bver[0] != '\0' &&
	    strncmp(run, s.bver, VERLEN - 1) == 0) {
		uint8_t *q = flash_get(s.baddr, s.blen);

		if (q != NULL && crc_of(q, s.blen) == s.bcrc) {
			blen = s.blen;		/* stays where it is */
			bcrc = s.bcrc;
		}
		free(q);
	}
	if (block_bad(LOGBLK) || ver[0] == '\0')
		blen = 0;

	/* 3. slot 1 stops being a choice for CFE */
	slot1_writable(1);
	state("write", 40, NULL);
	head_gone = true;
	if (!flash_erase(HEADBLK(SLOT1)) && !flash_erase(HEADBLK(SLOT1)))
		fail("erase");

	/* 4. the kernel: magic, zeros up to KOFF, the container, ff */
	for (i = 0, off = 0; i < blocks; i++, off += BLOCK) {
		memset(buf, 0xff, BLOCK);
		if (i == 0) {
			memset(buf, 0, KOFF);
			memcpy(buf, kmagic, sizeof(kmagic));
			n = MIN(paylen, BLOCK - KOFF);
			memcpy(buf + KOFF, file + HDRSIZE, n);
		} else {
			n = MIN(klen - off, BLOCK);
			memcpy(buf, file + HDRSIZE + off - KOFF, n);
		}
		if (!flash_write(first + i, buf))
			fail("write");
		state("write", 40 + 12 * (i + 1) / blocks, NULL);
	}
	for (i = 0, off = 0; blen != 0 && keep != NULL && i < kblocks;
	    i++, off += BLOCK) {
		memset(buf, 0xff, BLOCK);
		memcpy(buf, keep + off, MIN(blen - off, BLOCK));
		if (!flash_write(BBLK + i, buf))
			blen = 0;	/* go on without */
		state("write", 52 + 10 * (i + 1) / kblocks, NULL);
	}

	/*
	 * 5. what is in flash now: the kernel against the file, and the
	 * CRC of the file system area.  Our kernel runs on into that area
	 * and nobody mounts it, but CFE compares its CRC.
	 */
	if (!flash_crc(SLOT1 + KOFF, paylen, &crc, "verify", 62, 67) ||
	    crc != crc32(crc32(0, NULL, 0), file + HDRSIZE, paylen))
		fail("verify");
	if (!flash_crc(SLOT1 + FSOFF, FSLEN, &fscrc, "verify", 67, 97))
		fail("verify");

	/*
	 * 6. the head, made from the one of slot 0: the two stock heads
	 * differ only in the slot address and the CRC.  The larger number
	 * makes CFE take this slot first.
	 */
	put32(head + 0x34, paylen);
	put32(head + 0x38, KOFF);
	put32(head + 0x3c, crc);
	put32(head + 0x40, FSLEN);
	put32(head + 0x44, FSOFF);
	put32(head + 0x48, fscrc);
	put32(head + 0xf0, HEADOFF);
	put32(head + 0x1e8, SLOT0);
	put32(head + 0x1ec, SLOT1);
	put32(head + 0x1f0, SLOT1);
	put32(head + 0x1f4, get32(head + 0x1f4) + 1);
	put32(head + 0x1fc, (uint32_t)crc32(crc32(0, NULL, 0), head, 0x1fc));
	if (!head_ok(head, SLOT1))
		fail("head");

	/*
	 * 7. what the first stage has to know; an empty log.  When this
	 * does not work, the new system is started as if it had proved
	 * itself: page 0 does not fit it then.
	 */
	memset(info, 0xff, sizeof(info));
	memset(info, 0, PAGE);
	memcpy(info, "SPBI", 4);
	put32(info + 4, crc);
	if (blen != 0) {
		put32(info + 8, (uint32_t)BBLK * BLOCK);
		put32(info + 12, blen);
		put32(info + 16, bcrc);
		memcpy(info + 64 + VERLEN, s.bver, VERLEN - 1);
	}
	put32(info + 60, crc_of(info, 60));
	memcpy(info + 64, ver, strlen(ver));
	put32(info + 2044, crc_of(info, 2044));
	if (!flash_erase(LOGBLK) && !flash_erase(LOGBLK))
		warnx("log not erased");
	else if (ver[0] != '\0' && pwrite(flash, info, PAGE,
	    (off_t)LOGBLK * BLOCK) != PAGE)
		warnx("log not written");

	state("head", 98, NULL);
	if (!flash_write(HEADBLK(SLOT1), head))
		fail("write");
	head_gone = false;
	slot1_writable(0);
	close(flash);
	state("done", 100, NULL);
	return 0;
}

/* netbsd: slot 1 holds a system that is not the stock one */
static int
cmd_next(void)
{
	static uint8_t h0[BLOCK], h1[BLOCK];
	const char *what = "unknown";

	if ((flash = open(FLASH_DEV, O_RDONLY)) >= 0 &&
	    flash_read(h0, HEADBLK(SLOT0)) && flash_read(h1, HEADBLK(SLOT1)))
		what = head_ok(h1, SLOT1) &&
		    get32(h1 + 0x3c) != get32(h0 + 0x3c) ? "netbsd" : "stock";
	printf("%s\n", what);
	return 0;
}

int
main(int argc, char **argv)
{
	if (argc == 3 && strcmp(argv[1], "check") == 0)
		return cmd_check(argv[2]);
	if (argc == 4 && strcmp(argv[1], "write") == 0) {
		/* nothing but the power should stop a write half way */
		signal(SIGHUP, SIG_IGN);
		signal(SIGINT, SIG_IGN);
		signal(SIGTERM, SIG_IGN);
		signal(SIGPIPE, SIG_IGN);
		statefile = argv[3];
		return cmd_write(argv[2]);
	}
	if (argc == 2 && strcmp(argv[1], "next") == 0)
		return cmd_next();
	if (argc == 2 && strcmp(argv[1], "info") == 0)
		return cmd_info();
	if (argc == 2 && strcmp(argv[1], "ok") == 0)
		return cmd_ok();
	if (argc == 2 && strcmp(argv[1], "back") == 0)
		return cmd_back();
	fprintf(stderr, "usage: spupdate check file | write file state | "
	    "next | info | ok | back\n");
	return 2;
}
