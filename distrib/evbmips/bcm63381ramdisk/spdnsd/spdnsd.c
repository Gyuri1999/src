/*	$NetBSD$	*/

/*
 * spdnsd: a small DNS forwarder for the Speedport NetBSD image.
 *
 * Answers A queries for local names itself (the router's own name and
 * the hostnames in the spdhcpd lease file, with or without ".domain"),
 * and relays every other query over UDP to the upstream servers from
 * resolv.conf (re-read when it changes) or from -u.  Names in the block
 * file (-b, one per line, re-read when it changes) and every name below
 * them are answered with 0.0.0.0.  No cache yet.
 *
 * usage: spdnsd [-a listen-addr] [-b blockfile] [-h hostname=addr] [-n domain]
 *               [-l leasefile] [-r resolv.conf] [-u upstream]... [-f]
 */

#include <sys/types.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>

#include <netinet/in.h>
#include <arpa/inet.h>

#include <ctype.h>
#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#define	MAXUP		4
#define	NPEND		256
#define	PEND_TTL	5		/* seconds to wait for an upstream */
#define	RESEND1		600		/* ms: ask again, */
#define	RESEND2		1700		/* and once more (stubs wait 2 s or more) */
#define	PEND_MSG	512		/* longer queries are not repeated */
#define	LOCAL_TTL	60
#define	MAXMSG		1500

struct pend {
	struct sockaddr_in	client;
	uint16_t		cid;	/* client's query id */
	uint16_t		uid;	/* id used upstream */
	time_t			when;	/* 0 = free */
	uint64_t		sent;	/* ms */
	int			resent;
	size_t			len;	/* 0 = not kept */
	uint8_t			msg[PEND_MSG];
};

static struct pend	pend[NPEND];
static struct in_addr	up[MAXUP];
static int		nup, fixedup;
static const char	*resolvconf = "/etc/resolv.conf";
static const char	*leasefile = "/tmp/dhcpd.leases";
static const char	*domain = "lan";
static char		myname[64] = "speedport";
static struct in_addr	myaddr;
static time_t		resolv_mtime = -1;
static const char	*blockfile;
static time_t		block_mtime = -1;
static char		**blocked;
static int		nblocked;
/* a large ready-made list (-B): one buffer, sorted pointers into it */
static const char	*bigfile;
static time_t		big_mtime = -1;
static char		*bigbuf, **big;
static size_t		nbig;
/* counters for the dashboard (-s) */
static const char	*statsfile;
static unsigned long	nquery, nblockhit;
static time_t		stats_written;
static int		lsock, usock;

static time_t
now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec;
}

static uint64_t
now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void
load_resolv(void)
{
	struct stat st;
	char line[256], *p, *a;
	FILE *f;
	struct in_addr in;

	if (fixedup || stat(resolvconf, &st) < 0 || st.st_mtime == resolv_mtime)
		return;
	resolv_mtime = st.st_mtime;
	if ((f = fopen(resolvconf, "r")) == NULL)
		return;
	nup = 0;
	while (fgets(line, sizeof(line), f) != NULL && nup < MAXUP) {
		p = line;
		if (strncmp(p, "nameserver", 10) != 0 || !isspace((u_char)p[10]))
			continue;
		for (p += 10; isspace((u_char)*p); p++)
			;
		for (a = p; *p && !isspace((u_char)*p); p++)
			;
		*p = '\0';
		/* never forward to ourselves */
		if (inet_aton(a, &in) && in.s_addr != myaddr.s_addr &&
		    in.s_addr != htonl(INADDR_LOOPBACK) && in.s_addr != 0)
			up[nup++] = in;
	}
	fclose(f);
	syslog(LOG_INFO, "%d upstream server(s) from %s", nup, resolvconf);
}

static void
load_block(void)
{
	struct stat st;
	char line[300], *p, *e;
	FILE *f;
	int i;

	if (blockfile == NULL)
		return;
	if (stat(blockfile, &st) < 0) {
		st.st_mtime = 0;	/* file removed: empty list */
	}
	if (st.st_mtime == block_mtime)
		return;
	block_mtime = st.st_mtime;
	for (i = 0; i < nblocked; i++)
		free(blocked[i]);
	free(blocked);
	blocked = NULL;
	nblocked = 0;
	if ((f = fopen(blockfile, "r")) == NULL)
		return;
	while (fgets(line, sizeof(line), f) != NULL) {
		for (p = line; isspace((u_char)*p); p++)
			;
		for (e = p; *e && !isspace((u_char)*e); e++)
			*e = tolower((u_char)*e);
		*e = '\0';
		if (*p == '\0' || *p == '#')
			continue;
		char **nb = realloc(blocked, (nblocked + 1) * sizeof(*nb));
		if (nb == NULL)
			break;
		blocked = nb;
		if ((blocked[nblocked] = strdup(p)) != NULL)
			nblocked++;
	}
	fclose(f);
	syslog(LOG_INFO, "%d blocked name(s)", nblocked);
}

static int
cmpname(const void *a, const void *b)
{
	return strcmp(*(char * const *)a, *(char * const *)b);
}

static void
load_big(void)
{
	struct stat st;
	char *p, *e, *end;
	size_t cap = 0;
	int fd;

	if (bigfile == NULL)
		return;
	if (stat(bigfile, &st) < 0)
		st.st_mtime = 0, st.st_size = 0;
	if (st.st_mtime == big_mtime)
		return;
	big_mtime = st.st_mtime;
	free(bigbuf);
	free(big);
	bigbuf = NULL;
	big = NULL;
	nbig = 0;
	if (st.st_size == 0 || st.st_size > 16 * 1024 * 1024 ||
	    (fd = open(bigfile, O_RDONLY)) < 0)
		return;
	if ((bigbuf = malloc((size_t)st.st_size + 1)) == NULL ||
	    read(fd, bigbuf, (size_t)st.st_size) != st.st_size) {
		close(fd);
		free(bigbuf);
		bigbuf = NULL;
		return;
	}
	close(fd);
	end = bigbuf + st.st_size;
	*end = '\0';
	for (p = bigbuf; p < end; p = e + 1) {
		if ((e = memchr(p, '\n', (size_t)(end - p))) == NULL)
			e = end;
		*e = '\0';
		if (*p == '\0')
			continue;
		if (nbig == cap) {
			char **nb;

			cap = cap ? cap * 2 : 4096;
			if ((nb = realloc(big, cap * sizeof(*nb))) == NULL)
				break;
			big = nb;
		}
		big[nbig++] = p;
	}
	if (nbig > 1)
		qsort(big, nbig, sizeof(*big), cmpname);
	syslog(LOG_INFO, "%zu name(s) in the list", nbig);
}

/* the name itself or any parent of it is in the large list */
static bool
in_big(const char *name)
{
	const char *p;

	load_big();
	if (nbig == 0)
		return false;
	for (p = name; p != NULL && strchr(p, '.') != NULL; ) {
		if (bsearch(&p, big, nbig, sizeof(*big), cmpname) != NULL)
			return true;
		if ((p = strchr(p, '.')) != NULL)
			p++;
	}
	return false;
}

static void
write_stats(bool force)
{
	time_t now = time(NULL);
	FILE *f;

	if (statsfile == NULL || (!force && now - stats_written < 2))
		return;
	stats_written = now;
	if ((f = fopen(statsfile, "w")) == NULL)
		return;
	fprintf(f, "queries=%lu\nblocked=%lu\nlist=%zu\nown=%d\n", nquery,
	    nblockhit, nbig, nblocked);
	fclose(f);
}

/* name (lower case) is a blocked name or below one */
static bool
is_blocked(const char *name)
{
	size_t nl = strlen(name), bl;
	int i;

	if (in_big(name))
		return true;
	load_block();
	for (i = 0; i < nblocked; i++) {
		bl = strlen(blocked[i]);
		if (nl == bl ? strcmp(name, blocked[i]) == 0 :
		    nl > bl && name[nl - bl - 1] == '.' &&
		    strcmp(name + nl - bl, blocked[i]) == 0)
			return true;
	}
	return false;
}

/*
 * Turn the question name at q into a dotted lower-case string.
 * Returns the offset just past the name, or 0 if malformed.
 */
static size_t
qname(const uint8_t *msg, size_t len, size_t off, char *out, size_t outsz)
{
	size_t o = 0;
	u_int n;

	while (off < len) {
		n = msg[off++];
		if (n == 0) {
			out[o] = '\0';
			return off;
		}
		if (n > 63 || off + n > len || o + n + 2 > outsz)
			return 0;
		if (o > 0)
			out[o++] = '.';
		while (n--)
			out[o++] = tolower(msg[off++]);
	}
	return 0;
}

/* Name -> address for local hosts; false if not ours. */
static bool
lookup_local(const char *name, struct in_addr *a)
{
	char base[256], line[256], mac[32], ip[32], host[64];
	size_t dl = strlen(domain), nl = strlen(name);
	long long left;
	FILE *f;
	bool found = false;

	strlcpy(base, name, sizeof(base));
	if (nl > dl + 1 && base[nl - dl - 1] == '.' &&
	    strcasecmp(base + nl - dl, domain) == 0)
		base[nl - dl - 1] = '\0';
	if (strchr(base, '.') != NULL)
		return false;

	if (strcasecmp(base, myname) == 0 || strcasecmp(base, "router") == 0) {
		*a = myaddr;
		return true;
	}
	if ((f = fopen(leasefile, "r")) == NULL)
		return false;
	while (!found && fgets(line, sizeof(line), f) != NULL)
		if (sscanf(line, "%31s %31s %lld %63s", mac, ip, &left,
		    host) == 4 && strcasecmp(host, base) == 0 &&
		    inet_aton(ip, a))
			found = true;
	fclose(f);
	return found;
}

/* Answer a query ourselves: rcode, and an A record if a != NULL. */
static void
answer(uint8_t *msg, size_t qend, int rcode, const struct in_addr *a,
    const struct sockaddr_in *to)
{
	uint8_t *p = msg + qend;

	msg[2] = 0x84 | (msg[2] & 0x01);	/* QR, AA, keep RD */
	msg[3] = 0x80 | rcode;			/* RA */
	msg[4] = 0; msg[5] = 1;			/* QDCOUNT */
	msg[6] = 0; msg[7] = a != NULL;		/* ANCOUNT */
	memset(msg + 8, 0, 4);			/* NS, AR */
	if (a != NULL) {
		*p++ = 0xc0; *p++ = 12;		/* name: pointer to question */
		*p++ = 0; *p++ = 1;		/* A */
		*p++ = 0; *p++ = 1;		/* IN */
		*p++ = 0; *p++ = 0; *p++ = 0; *p++ = LOCAL_TTL;
		*p++ = 0; *p++ = 4;
		memcpy(p, a, 4);
		p += 4;
	}
	(void)sendto(lsock, msg, p - msg, 0, (const void *)to, sizeof(*to));
}

/* to all servers; how many it could be sent to */
static int
ask(const uint8_t *msg, size_t n)
{
	struct sockaddr_in to;
	int i, sent;

	memset(&to, 0, sizeof(to));
	to.sin_len = sizeof(to);
	to.sin_family = AF_INET;
	to.sin_port = htons(53);
	for (i = sent = 0; i < nup; i++) {
		to.sin_addr = up[i];
		if (sendto(usock, msg, n, 0, (void *)&to, sizeof(to)) >= 0)
			sent++;
	}
	return sent;
}

/*
 * A query or its answer can get lost, above all on a Wi-Fi uplink, and
 * many clients ask again only after 5 s.  Ask again for them; the first
 * answer wins.  Returns the time in ms until the next one is due, or -1.
 */
static int
resend(void)
{
	const uint64_t t = now_ms();
	int next = -1;

	for (int i = 0; i < NPEND; i++) {
		struct pend *pe = &pend[i];
		uint64_t due;

		if (pe->when == 0 || pe->len == 0 || pe->resent >= 2)
			continue;
		due = pe->sent + (pe->resent == 0 ? RESEND1 : RESEND2);
		if (due <= t) {
			pe->resent++;
			(void)ask(pe->msg, pe->len);
			if (pe->resent >= 2)
				continue;
			due = pe->sent + RESEND2;
		}
		if (next < 0 || due < t + next)
			next = due > t ? (int)(due - t) : 1;
	}
	return next;
}

static void
from_client(void)
{
	uint8_t msg[MAXMSG];
	struct sockaddr_in from;
	socklen_t fl = sizeof(from);
	char name[256];
	struct in_addr a;
	struct pend *pe;
	size_t qend;
	ssize_t n;
	uint16_t qtype;
	time_t t = now();
	int i;

	n = recvfrom(lsock, msg, sizeof(msg), 0, (void *)&from, &fl);
	if (n < 12 || (msg[2] & 0x80))		/* too short or a response */
		return;
	if (msg[4] != 0 || msg[5] != 1 ||
	    (qend = qname(msg, n, 12, name, sizeof(name))) == 0 ||
	    qend + 4 > (size_t)n)
		return;
	qtype = msg[qend] << 8 | msg[qend + 1];
	qend += 4;

	nquery++;
	if (is_blocked(name)) {
		nblockhit++;
		write_stats(false);
		a.s_addr = INADDR_ANY;
		answer(msg, qend, 0, qtype == 1 ? &a : NULL, &from);
		return;
	}
	write_stats(false);
	if (lookup_local(name, &a)) {
		answer(msg, qend, 0, qtype == 1 ? &a : NULL, &from);
		return;
	}
	/* bare single-label names and our own domain stop here */
	if (strchr(name, '.') == NULL || (strlen(name) > strlen(domain) &&
	    strcasecmp(name + strlen(name) - strlen(domain), domain) == 0 &&
	    name[strlen(name) - strlen(domain) - 1] == '.')) {
		answer(msg, qend, 3, NULL, &from);	/* NXDOMAIN */
		return;
	}

	load_resolv();
	if (nup == 0) {
		answer(msg, qend, 2, NULL, &from);	/* SERVFAIL */
		return;
	}
	for (i = 0, pe = NULL; i < NPEND; i++)
		if (pend[i].when == 0 || t - pend[i].when > PEND_TTL) {
			pe = &pend[i];
			break;
		}
	if (pe == NULL)
		return;				/* overloaded: drop */
	pe->client = from;
	pe->cid = msg[0] << 8 | msg[1];
	/* low byte: slot; high byte: random, against spoofed answers */
	pe->uid = (arc4random() & 0xff00) | (uint16_t)(pe - pend);
	pe->when = t;
	msg[0] = pe->uid >> 8;
	msg[1] = pe->uid & 0xff;

	pe->sent = now_ms();
	pe->resent = 0;
	pe->len = (size_t)n <= sizeof(pe->msg) ? (size_t)n : 0;
	memcpy(pe->msg, msg, pe->len);
	/* kept also when it cannot be sent now: the uplink may be back soon */
	if (ask(msg, n) == 0 && pe->len == 0)
		pe->when = 0;
}

static void
from_upstream(void)
{
	uint8_t msg[MAXMSG];
	struct sockaddr_in from;
	socklen_t fl = sizeof(from);
	struct pend *pe;
	ssize_t n;
	uint16_t id;
	int i;

	n = recvfrom(usock, msg, sizeof(msg), 0, (void *)&from, &fl);
	if (n < 12 || (msg[2] & 0x80) == 0)
		return;
	for (i = 0; i < nup; i++)
		if (up[i].s_addr == from.sin_addr.s_addr)
			break;
	if (i == nup)
		return;				/* not from a server we asked */
	id = msg[0] << 8 | msg[1];
	pe = &pend[id & 0xff];
	if (pe->when == 0 || pe->uid != id)
		return;
	msg[0] = pe->cid >> 8;
	msg[1] = pe->cid & 0xff;
	(void)sendto(lsock, msg, n, 0, (void *)&pe->client,
	    sizeof(pe->client));
	pe->when = 0;			/* first answer wins */
}

static int
udpsock(struct in_addr a, int port)
{
	struct sockaddr_in sin;
	int s, on = 1;

	if ((s = socket(AF_INET, SOCK_DGRAM, 0)) < 0)
		err(1, "socket");
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
	memset(&sin, 0, sizeof(sin));
	sin.sin_len = sizeof(sin);
	sin.sin_family = AF_INET;
	sin.sin_port = htons(port);
	sin.sin_addr = a;
	if (bind(s, (void *)&sin, sizeof(sin)) < 0)
		err(1, "bind %s:%d", inet_ntoa(a), port);
	return s;
}

static void
usage(void)
{

	fprintf(stderr, "usage: spdnsd [-a listen-addr] [-b blockfile] [-h name=addr] "
	    "[-n domain] [-l leasefile] [-r resolv.conf] [-u server]... [-f]\n");
	exit(1);
}

int
main(int argc, char **argv)
{
	struct in_addr listen_on = { INADDR_ANY }, any = { INADDR_ANY };
	struct pollfd pfd[2];
	char *eq;
	int ch, fg = 0;

	while ((ch = getopt(argc, argv, "a:B:b:fh:l:n:r:s:u:")) != -1) {
		switch (ch) {
		case 'a':
			if (inet_aton(optarg, &listen_on) == 0)
				usage();
			break;
		case 'B':
			bigfile = optarg;
			break;
		case 'b':
			blockfile = optarg;
			break;
		case 's':
			statsfile = optarg;
			break;
		case 'f':
			fg = 1;
			break;
		case 'h':
			if ((eq = strchr(optarg, '=')) == NULL)
				usage();
			*eq++ = '\0';
			strlcpy(myname, optarg, sizeof(myname));
			if (inet_aton(eq, &myaddr) == 0)
				usage();
			break;
		case 'l':
			leasefile = optarg;
			break;
		case 'n':
			domain = optarg;
			break;
		case 'r':
			resolvconf = optarg;
			break;
		case 'u':
			if (nup == MAXUP || inet_aton(optarg, &up[nup]) == 0)
				usage();
			nup++;
			fixedup = 1;
			break;
		default:
			usage();
		}
	}
	if (myaddr.s_addr == 0)
		myaddr = listen_on;

	lsock = udpsock(listen_on, 53);
	usock = udpsock(any, 0);

	openlog("spdnsd", LOG_PID | (fg ? LOG_PERROR : 0), LOG_DAEMON);
	if (!fg && daemon(0, 0) < 0)
		err(1, "daemon");
	load_resolv();
	syslog(LOG_INFO, "listening on %s:53, local names %s.%s",
	    inet_ntoa(listen_on), myname, domain);

	pfd[0].fd = lsock;
	pfd[1].fd = usock;
	pfd[0].events = pfd[1].events = POLLIN;
	for (;;) {
		if (poll(pfd, 2, resend()) < 0) {
			if (errno != EINTR)
				syslog(LOG_ERR, "poll: %m");
			continue;
		}
		if (pfd[0].revents & POLLIN)
			from_client();
		if (pfd[1].revents & POLLIN)
			from_upstream();
	}
}
