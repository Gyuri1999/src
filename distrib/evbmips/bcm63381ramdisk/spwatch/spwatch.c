/*	$NetBSD$	*/

/*
 * spwatch: is the Internet there?  Every 5 seconds an echo request to the
 * gateway and to two addresses on the Internet; what came back is kept for
 * 24 hours in buckets of 5 minutes, with a list of the outages.  It also sets
 * the clock by SNTP, since the router has no battery for it.
 *
 *	spwatch [-f] [-n ntp-server]
 *	spwatch -l [-f] [-P pin] [-I pin] [-W pin] [-L pin] [-E pin]
 *		[-R button]
 *
 * The second form shows the state on the LEDs (power, Internet, Wi-Fi, LAN,
 * fault; see leds() below) and tells rc.router when the cable of the WAN
 * port goes and comes.  With -R (bit of hw.led.buttons) a button held for
 * 10 seconds puts the factory settings back; all LEDs blink from 3 on.
 *
 * Everything is written to /tmp/watch.json for the dashboard and is lost at
 * a restart: the flash is not worn out for it.  Times are kept by the
 * monotonic clock, so they stay right when the clock is set.
 */

#include <sys/param.h>
#include <sys/socket.h>
#include <sys/time.h>
#ifdef __NetBSD__
#include <sys/sysctl.h>
#include <net/if.h>
#include <ifaddrs.h>
#endif

#include <netinet/in.h>
#include <arpa/inet.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifndef __NetBSD__		/* so that it can be tried on the build host */
#define SOCK_CLOEXEC	0
#define ICMP_SOCK	SOCK_DGRAM
#else
#define ICMP_SOCK	SOCK_RAW
#endif

#define WANSTATE	"/tmp/wan.state"
#define OUTFILE		"/tmp/watch.json"
#define PERIOD		5		/* s between two rounds */
#define ANSWER		2000		/* ms to wait for the answers */
#define BUCKET		300		/* s */
#define NBUCKET		288		/* 24 hours */
#define NOUT		50
#define FAILS		3		/* rounds without an answer: outage */
#define GRACE		90		/* s for the first connection */
#define NTP_AGAIN	(6 * 3600)
#define NTP_RETRY	60
#define NTP_UNIX	2208988800U
#define NTP_OLDEST	1767225600	/* 2026: earlier is not believed */

struct bucket {
	time_t		start;		/* monotonic; 0: not used */
	uint32_t	sum, max;	/* 0.1 ms */
	uint32_t	rounds;		/* with an answer */
	uint32_t	sent, got;	/* requests, answers */
};

struct outage {
	time_t		start, end;	/* monotonic; end 0: not over */
	const char	*kind;
};

static struct bucket	bk[NBUCKET];
static struct outage	outs[NOUT];
static int		nout;		/* all since the start */
static int		fails;
static bool		seen;		/* the Internet was there once */
static time_t		began;
static time_t		failstart;
static const char	*failkind;
static time_t		ntp_at;		/* monotonic; 0: never */
static long		ntp_ms;
static volatile sig_atomic_t stop;

static time_t
mono(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + 1;		/* never 0 */
}

static int64_t
mono_us(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

/*
 * One round: lat the best answer from the Internet in 0.1 ms or -1, lost of
 * sent requests; up what dhcpcd says, gw whether the gateway answered.
 */
static void
record(time_t now, int lat, u_int sent, u_int got, bool up, bool gw)
{
	struct bucket *b = &bk[now / BUCKET % NBUCKET];
	time_t start = now / BUCKET * BUCKET;

	if (began == 0)
		began = now;
	if (lat >= 0)
		seen = true;
	else if (!seen && now - began < GRACE)
		return;
	if (start == 0)
		start = 1;
	if (b->start != start) {
		memset(b, 0, sizeof(*b));
		b->start = start;
	}
	b->sent += sent;
	if (lat >= 0) {
		b->sum += (uint32_t)lat;
		b->rounds++;
		if ((uint32_t)lat > b->max)
			b->max = (uint32_t)lat;
	}
	b->got += got;

	if (lat >= 0) {
		if (fails >= FAILS && nout > 0)
			outs[(nout - 1) % NOUT].end = now;
		fails = 0;
		return;
	}
	if (fails++ == 0)
		failstart = now;
	/* the nearest thing that fails */
	failkind = !up ? "wan" : !gw ? "gw" : "net";
	if (fails == FAILS) {
		outs[nout % NOUT].start = failstart;
		outs[nout % NOUT].end = 0;
		outs[nout % NOUT].kind = failkind;
		nout++;
	}
}

static void
output(FILE *f, time_t now, time_t wall)
{
	const char *sep = "";

	fprintf(f, "{\"now\":%lld,\"down\":%s,\"ntp\":%lld,\"ntp_ms\":%ld,"
	    "\"b\":[", (long long)wall, fails >= FAILS ? "true" : "false",
	    ntp_at ? (long long)(wall - (now - ntp_at)) : 0LL, ntp_ms);
	for (int k = NBUCKET - 1; k >= 0; k--) {
		time_t t = now - (time_t)k * BUCKET;

		if (t <= 0)
			continue;
		const int i = (int)(t / BUCKET % NBUCKET);
		const struct bucket *b = &bk[i];
		time_t start = t / BUCKET * BUCKET;

		if (b->start != (start ? start : 1) || b->sent == 0)
			continue;
		/* time, mean and highest 0.1 ms (-1: no answer), loss in % */
		fprintf(f, "%s[%lld,%ld,%ld,%u]", sep,
		    (long long)(wall - (now - b->start)),
		    b->rounds ? (long)(b->sum / b->rounds) : -1L,
		    b->rounds ? (long)b->max : -1L,
		    (b->sent - b->got) * 100 / b->sent);
		sep = ",";
	}
	fprintf(f, "],\"o\":[");
	sep = "";
	for (int i = nout > NOUT ? nout - NOUT : 0; i < nout; i++) {
		const struct outage *o = &outs[i % NOUT];

		fprintf(f, "%s[%lld,%lld,\"%s\",%d]", sep,
		    (long long)(wall - (now - o->start)),
		    (long long)((o->end ? o->end : now) - o->start), o->kind,
		    o->end == 0);
		sep = ",";
	}
	fprintf(f, "]}\n");
}

static void
save(void)
{
	FILE *f = fopen(OUTFILE ".new", "w");

	if (f == NULL)
		return;
	output(f, mono(), time(NULL));
	if (fclose(f) == 0)
		rename(OUTFILE ".new", OUTFILE);
	else
		unlink(OUTFILE ".new");
}

/* state and gateway of the uplink, from dhcpcd-hook */
static bool
wan_state(struct in_addr *gw)
{
	char l[256];
	bool up = false;
	FILE *f = fopen(WANSTATE, "r");

	gw->s_addr = 0;
	if (f == NULL)
		return false;
	while (fgets(l, sizeof(l), f) != NULL) {
		l[strcspn(l, " \n")] = '\0';
		if (strcmp(l, "state=up") == 0)
			up = true;
		else if (strncmp(l, "router=", 7) == 0)
			(void)inet_pton(AF_INET, l + 7, gw);
	}
	fclose(f);
	return up;
}

static uint16_t
cksum(const uint8_t *p, size_t len)
{
	uint32_t s = 0;

	for (; len > 1; p += 2, len -= 2)
		s += (uint32_t)p[0] << 8 | p[1];
	while (s >> 16)
		s = (s & 0xffff) + (s >> 16);
	return (uint16_t)~s;
}

/*
 * Echo request: 8 bytes of header, 8 bytes that only we know.  The answer
 * is one of ours if address, sequence number and these bytes are right.
 */
static void
ping_send(int s, struct in_addr to, uint16_t id, uint16_t seq,
    const uint8_t *cookie)
{
	struct sockaddr_in sin;
	uint8_t p[16] = { 8 };
	uint16_t c;

	p[4] = id >> 8; p[5] = id & 0xff;
	p[6] = seq >> 8; p[7] = seq & 0xff;
	memcpy(p + 8, cookie, 8);
	c = cksum(p, sizeof(p));
	p[2] = c >> 8; p[3] = c & 0xff;
	memset(&sin, 0, sizeof(sin));
	sin.sin_family = AF_INET;
	sin.sin_addr = to;
	(void)sendto(s, p, sizeof(p), 0, (struct sockaddr *)&sin, sizeof(sin));
}

static bool
ping_match(const uint8_t *p, size_t len, uint16_t seq, const uint8_t *cookie)
{
	size_t hl;

	if (len < 20 || (p[0] >> 4) != 4)
		return false;
	hl = (size_t)(p[0] & 15) * 4;
	if (hl < 20 || len < hl + 16)
		return false;
	p += hl;
	return p[0] == 0 && p[1] == 0 && (p[6] << 8 | p[7]) == seq &&
	    memcmp(p + 8, cookie, 8) == 0;
}

static void
ping_round(int s)
{
	static uint16_t seq;
	struct in_addr to[3];		/* gateway, two on the Internet */
	bool have[3] = { false, false, false }, up;
	uint8_t cookie[8], buf[256];
	struct sockaddr_in from;
	socklen_t fl;
	struct pollfd pfd = { .fd = s, .events = POLLIN };
	int64_t t0, left;
	int best = -1;
	ssize_t n;

	up = wan_state(&to[0]);
	inet_pton(AF_INET, "1.1.1.1", &to[1]);
	inet_pton(AF_INET, "9.9.9.9", &to[2]);
	have[0] = to[0].s_addr == 0;
	arc4random_buf(cookie, sizeof(cookie));
	seq++;
	t0 = mono_us();
	for (int i = 0; i < 3; i++)
		if (!have[i])
			ping_send(s, to[i], (uint16_t)getpid(), seq, cookie);
	if (to[0].s_addr == 0)
		up = false;
	while (!stop && !(have[0] && have[1] && have[2]) &&
	    (left = ANSWER - (mono_us() - t0) / 1000) > 0) {
		if (poll(&pfd, 1, (int)left) <= 0)
			continue;
		fl = sizeof(from);
		n = recvfrom(s, buf, sizeof(buf), 0,
		    (struct sockaddr *)&from, &fl);
		if (n <= 0 || !ping_match(buf, (size_t)n, seq, cookie))
			continue;
		for (int i = 0; i < 3; i++) {
			if (have[i] || from.sin_addr.s_addr != to[i].s_addr)
				continue;
			have[i] = true;
			if (i > 0 && best < 0)
				best = (int)((mono_us() - t0) / 100);
		}
	}
	record(mono(), best, 2, (u_int)have[1] + have[2], up,
	    have[0] && to[0].s_addr != 0);
}

/* the "since" of the uplink moves with the clock */
static void
move_since(const char *path, long long by)
{
	char l[256], tmp[64];
	FILE *f, *o;

	if ((f = fopen(path, "r")) == NULL)
		return;
	snprintf(tmp, sizeof(tmp), "%s.w", path);
	if ((o = fopen(tmp, "w")) == NULL) {
		fclose(f);
		return;
	}
	while (fgets(l, sizeof(l), f) != NULL) {
		if (strncmp(l, "since=", 6) == 0)
			fprintf(o, "since=%lld\n", atoll(l + 6) + by);
		else
			fputs(l, o);
	}
	fclose(f);
	if (fclose(o) == 0)
		rename(tmp, path);
	else
		unlink(tmp);
}

/*
 * The answer of an SNTP server: us to add to our clock.  tx is what we sent
 * as transmit time (random), t1 and t4 our clock then and now, in us.
 */
static bool
ntp_parse(const uint8_t *p, size_t len, const uint8_t *tx, int64_t t1,
    int64_t t4, int64_t *off)
{
	int64_t t[2];

	if (len < 48 || (p[0] & 7) != 4 || (p[0] >> 6) == 3 || p[1] == 0 ||
	    p[1] > 15 || memcmp(p + 24, tx, 8) != 0)
		return false;
	for (int i = 0; i < 2; i++) {
		const uint8_t *q = p + 32 + 8 * i;
		uint32_t s = (uint32_t)q[0] << 24 | q[1] << 16 | q[2] << 8 |
		    q[3];
		uint32_t f = (uint32_t)q[4] << 24 | q[5] << 16 | q[6] << 8 |
		    q[7];
		int64_t u = (int64_t)s - NTP_UNIX;

		if (u < 0)
			u += (int64_t)1 << 32;		/* after 2036 */
		if (u < NTP_OLDEST)
			return false;
		t[i] = u * 1000000 + (int64_t)(((uint64_t)f * 1000000) >> 32);
	}
	*off = ((t[0] - t1) + (t[1] - t4)) / 2;
	return true;
}

static int64_t
wall_us(void)
{
	struct timeval tv;

	gettimeofday(&tv, NULL);
	return (int64_t)tv.tv_sec * 1000000 + tv.tv_usec;
}

static bool
ntp_set(const char *server)
{
	struct addrinfo hints, *ai;
	struct pollfd pfd;
	struct timeval tv;
	uint8_t q[48] = { 0x23 }, a[128];	/* version 4, client */
	int64_t t1, m1, off;
	ssize_t n;
	int s;

	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_DGRAM;
	if (getaddrinfo(server, "123", &hints, &ai) != 0)
		return false;
	s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	if (s < 0 || connect(s, ai->ai_addr, ai->ai_addrlen) < 0) {
		freeaddrinfo(ai);
		if (s >= 0)
			close(s);
		return false;
	}
	freeaddrinfo(ai);
	arc4random_buf(q + 40, 8);
	t1 = wall_us();
	m1 = mono_us();
	n = send(s, q, sizeof(q), 0);
	pfd.fd = s;
	pfd.events = POLLIN;
	if (n != sizeof(q) || poll(&pfd, 1, 3000) <= 0)
		n = -1;
	else
		n = recv(s, a, sizeof(a), 0);
	close(s);
	if (n < 0 || !ntp_parse(a, (size_t)n, q + 40, t1,
	    t1 + (mono_us() - m1), &off))
		return false;
	ntp_ms = (long)(off / 1000);
	ntp_at = mono();
#ifdef __NetBSD__
	if (off > -500000 && off < 500000) {
		tv.tv_sec = off / 1000000;
		tv.tv_usec = (suseconds_t)(off % 1000000);
		if (tv.tv_usec < 0) {
			tv.tv_sec--;
			tv.tv_usec += 1000000;
		}
		(void)adjtime(&tv, NULL);
	} else {
		t1 = wall_us() + off;
		tv.tv_sec = t1 / 1000000;
		tv.tv_usec = (suseconds_t)(t1 % 1000000);
		if (settimeofday(&tv, NULL) != 0) {
			warn("settimeofday");
			ntp_at = 0;
			return false;
		}
		move_since(WANSTATE, off / 1000000);
		move_since("/tmp/wan2.state", off / 1000000);
	}
#else
	(void)tv;
#endif
	printf("clock: %s, off by %ld ms\n", server, ntp_ms);
	fflush(stdout);
	return true;
}

/* ---- LEDs ---- */

enum { L_POWER, L_INET, L_WIFI, L_LAN, L_ERR, NLED };
enum { OFF, ON, SLOW, FAST };

struct state {
	bool	updating;	/* the flash is written */
	bool	uplink;		/* cable or Wi-Fi of the uplink is there */
	bool	up;		/* it has an address */
	bool	down;		/* spwatch: no answer from the Internet */
	bool	ap, client;	/* own access point; station of another one */
	bool	joined;		/* that station has its network */
	bool	fallback;	/* access point because it was not found */
	bool	lan, traffic;
};

/*
 *		on			slow		fast
 * power	running					update: keep the power
 * Internet	works			link only
 * Wi-Fi	on the air, joined	searching, own access point meanwhile
 * LAN		a cable					traffic
 * fault	no Internet
 */
static void
led_modes(const struct state *s, int *m)
{
	const bool inet = s->uplink && s->up && !s->down;

	m[L_POWER] = s->updating ? FAST : ON;
	m[L_INET] = inet ? ON : s->uplink ? SLOW : OFF;
	m[L_WIFI] = s->fallback || (s->client && !s->joined) ? SLOW :
	    s->ap || s->client ? ON : OFF;
	m[L_LAN] = !s->lan ? OFF : s->traffic ? FAST : ON;
	m[L_ERR] = inet ? OFF : ON;
}

/*
 * The link of the WAN port: 1 when rc.router has to be told that it is gone
 * (three seconds without, and the address is still there: dhcpcd did not
 * notice), 2 when it is back after that, 0 otherwise.
 */
static int
wan_link(bool link, bool up)
{
	static int gone;
	static bool told;

	if (link) {
		gone = 0;
		if (told) {
			told = false;
			return 2;
		}
	} else if (!told && ++gone >= 3 && up) {
		told = true;
		return 1;
	}
	return 0;
}

/*
 * The reset button, looked at once a second: 1 from 3 seconds on (show it),
 * 2 once after 10.  It must have been seen released before, so that one that
 * is stuck does not do it at every start.
 */
static int
reset_held(bool pressed)
{
	static int held = -1;

	if (!pressed)
		held = 0;
	else if (held >= 0 && held < 11)
		held++;
	return held == 10 ? 2 : held >= 3 && held < 10 ? 1 : 0;
}

/*
 * Is there a cable in a LAN port?  ports is hw.bcmeth0.ports, "100F - - 10H"
 * for the ports 0 to 3; the one of the WAN does not count.  (The link of
 * bcmeth0 itself is always up, see bcmeth.c.)
 */
static bool
lan_cable(const char *ports, int wan)
{
	for (int p = 0; *ports != '\0'; p++) {
		const size_t l = strcspn(ports, " ");

		if (p != wan && l > 0 && *ports != '-')
			return true;
		ports += l;
		ports += strspn(ports, " ");
	}
	return false;
}

/* does the file have this text? */
static bool
has(const char *path, const char *text)
{
	char b[256];
	ssize_t n;
	int fd = open(path, O_RDONLY | O_CLOEXEC);

	if (fd < 0)
		return false;
	n = read(fd, b, sizeof(b) - 1);
	close(fd);
	if (n < 0)
		return false;
	b[n] = '\0';
	return strstr(b, text) != NULL;
}

#ifdef __NetBSD__
static bool
iflink(const struct ifaddrs *ifa, const char *name, uint64_t *pkts)
{
	const struct if_data *d;

	for (; ifa != NULL; ifa = ifa->ifa_next)
		if (ifa->ifa_addr != NULL && ifa->ifa_data != NULL &&
		    ifa->ifa_addr->sa_family == AF_LINK &&
		    strcmp(ifa->ifa_name, name) == 0) {
			d = ifa->ifa_data;
			if (pkts != NULL)
				*pkts = d->ifi_ipackets + d->ifi_opackets;
			return d->ifi_link_state == LINK_STATE_UP;
		}
	return false;
}

static void
led_set(int pin, int mode)
{
	char name[32];

	snprintf(name, sizeof(name), "hw.led.gpio%d", pin);
	(void)sysctlbyname(name, NULL, NULL, &mode, sizeof(mode));
}

static int
leds(const int *pin, int resetbtn)
{
	static const int all[] = { 31, 32, 33, 34, 35, 39, 42 };
	int m[NLED], last[NLED] = { -1, -1, -1, -1, -1 };
	uint64_t pkts = 0, before = 0;
	struct ifaddrs *ifa;
	struct in_addr gw;
	struct state s;
	bool any = false, wifi, wan, used;
	char ports[64];
	int wanport;
	size_t len;

	for (int i = 0; i < NLED; i++)
		any = any || pin[i] != 0;
	for (size_t k = 0; any && k < __arraycount(all); k++) {
		used = false;
		for (int i = 0; i < NLED; i++)
			used = used || pin[i] == all[k];
		if (!used)
			led_set(all[k], OFF);
	}
	while (!stop) {
		if (getifaddrs(&ifa) != 0)
			ifa = NULL;
		memset(&s, 0, sizeof(s));
		wifi = has("/tmp/uplink", "bnw0");
		wan = iflink(ifa, "wan0", NULL);
		s.up = wan_state(&gw);
		s.client = access("/var/run/wpa_supplicant.pid", F_OK) == 0;
		s.joined = s.client && iflink(ifa, "bnw0", NULL);
		s.uplink = wifi ? s.joined : wan;
		s.down = has(OUTFILE, "\"down\":true");
		s.fallback = access("/tmp/wifi.fallback", F_OK) == 0;
		s.ap = access("/var/run/hostapd.pid", F_OK) == 0;
		(void)iflink(ifa, "bcmeth0", &pkts);
		len = sizeof(ports) - 1;
		memset(ports, 0, sizeof(ports));
		wanport = -1;
		(void)sysctlbyname("hw.bcmeth0.ports", ports, &len, NULL, 0);
		len = sizeof(wanport);
		(void)sysctlbyname("hw.bcmeth0.wan_port", &wanport, &len,
		    NULL, 0);
		s.lan = lan_cable(ports, wanport);
		s.traffic = pkts != before;
		before = pkts;
		s.updating = has("/tmp/update.state", "step=write") ||
		    has("/tmp/update.state", "step=head");
		if (ifa != NULL)
			freeifaddrs(ifa);
		led_modes(&s, m);
		if (resetbtn != 0 && (!has("/tmp/update.state", "step=") ||
		    has("/tmp/update.state", "step=done") ||
		    has("/tmp/update.state", "step=error"))) {
			int btn = 0;

			len = sizeof(btn);
			(void)sysctlbyname("hw.led.buttons", &btn, &len,
			    NULL, 0);
			switch (reset_held((btn & resetbtn) != 0)) {
			case 1:
				for (int i = 0; i < NLED; i++)
					m[i] = FAST;
				break;
			case 2:
				(void)system("/bin/sh /etc/rc.router factory");
				break;
			}
		}
		for (int i = 0; i < NLED; i++)
			if (pin[i] != 0 && m[i] != last[i]) {
				led_set(pin[i], m[i]);
				last[i] = m[i];
			}
		if (!wifi)
			switch (wan_link(wan, s.up)) {
			case 1:
				(void)system("/bin/sh /etc/rc.router wanlost");
				break;
			case 2:
				(void)system("/bin/sh /etc/rc.router wanback");
				break;
			}
		sleep(1);
	}
	return 0;
}
#else
static int
leds(const int *pin, int resetbtn)
{

	(void)pin;
	(void)resetbtn;
	return 1;
}
#endif

static void
onsig(int sig)
{

	stop = 1;
}

int
main(int argc, char **argv)
{
	static const char *servers[] = { "pool.ntp.org",
	    "time.cloudflare.com" };
	const char *own = NULL;
	bool fg = false, led = false;
	int pin[NLED] = { 0 }, resetbtn = 0;
	time_t next, ntp_next = 0;
	int c, s, turn = 0;

	while ((c = getopt(argc, argv, "fln:P:I:W:L:E:R:")) != -1)
		switch (c) {
		case 'f':	fg = true; break;
		case 'n':	own = optarg; break;
		case 'l':	led = true; break;
		case 'P':	pin[L_POWER] = atoi(optarg); break;
		case 'I':	pin[L_INET] = atoi(optarg); break;
		case 'W':	pin[L_WIFI] = atoi(optarg); break;
		case 'L':	pin[L_LAN] = atoi(optarg); break;
		case 'E':	pin[L_ERR] = atoi(optarg); break;
		case 'R':	resetbtn = atoi(optarg); break;
		default:
			fprintf(stderr, "usage: spwatch [-f] [-n server]\n");
			return 1;
		}
	if (led) {
		if (!fg && daemon(0, 0) < 0)
			err(1, "daemon");
		signal(SIGTERM, onsig);
		signal(SIGINT, onsig);
		return leds(pin, resetbtn);
	}
	if ((s = socket(AF_INET, ICMP_SOCK | SOCK_CLOEXEC, IPPROTO_ICMP)) < 0)
		err(1, "socket");
	if (!fg && daemon(0, 0) < 0)
		err(1, "daemon");
	signal(SIGTERM, onsig);
	signal(SIGINT, onsig);
	signal(SIGPIPE, SIG_IGN);

	while (!stop) {
		next = mono() + PERIOD;
		ping_round(s);
		if (fails == 0 && mono() >= ntp_next) {
			const char *sv = own ? own : servers[turn++ % 2];

			ntp_next = mono() + (ntp_set(sv) ? NTP_AGAIN :
			    NTP_RETRY);
			next = mono() + PERIOD;
		}
		save();
		while (!stop && mono() < next)
			sleep(1);
	}
	unlink(OUTFILE);
	return 0;
}
