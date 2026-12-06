/*	$NetBSD$	*/

/*
 * spmqtt: publish the router's state to an MQTT broker, with the discovery
 * messages Home Assistant needs to show it as one device.
 *
 *	spmqtt [-f] -h broker [-p port] [-u user] [-P passfile] [-n name]
 *	    [-t seconds] [-w wan-if] [-l lan-if]
 *
 * MQTT 3.1.1 over plain TCP, QoS 0 only, and it only publishes: nothing
 * on the broker can make the router do anything.
 *
 *	speedport/<id>/availability	online | offline (last will), retained
 *	speedport/<id>/state		one JSON object, every -t seconds
 *	homeassistant/<kind>/<id>/<key>/config	discovery, retained
 *
 * <id> is "speedport_" and the LAN MAC address.  What happened last
 * (connected, refused, ...) is kept in /tmp/spmqtt.state for the dashboard.
 */

#include <sys/param.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>

#include <net/if.h>
#include <net/if_dl.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <netdb.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifdef __NetBSD__
#include <sys/sched.h>
#include <uvm/uvm_extern.h>
#endif

#ifndef __NetBSD__		/* so that it can be tried on the build host */
#define SOCK_CLOEXEC	0
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL	0
#endif
#define __arraycount(a)	(sizeof(a) / sizeof((a)[0]))
#endif

#define STATEFILE	"/tmp/spmqtt.state"
#define LEASEFILE	"/tmp/dhcpd.leases"
#define HOSTAPDPID	"/var/run/hostapd.pid"
#define KEEPALIVE	120		/* seconds, sent in CONNECT */
#define RETRY		15		/* seconds between attempts */
#define MAXPKT		2048

static const char *broker, *port = "1883", *user, *passfile;
static const char *name = "speedport", *wanif = "wan0", *lanif = "bcmeth0";
static int interval = 30;
static char id[32] = "speedport";
static volatile sig_atomic_t stop;

static void
onsig(int sig)
{
	(void)sig;
	stop = 1;
}

/* what the dashboard shows; the log gets the same line once per change */
static void
state(const char *fmt, ...)
{
	static char last[128];
	char s[128];
	va_list ap;
	FILE *f;

	va_start(ap, fmt);
	vsnprintf(s, sizeof(s), fmt, ap);
	va_end(ap);
	if (strcmp(s, last) == 0)
		return;
	strlcpy(last, s, sizeof(last));
	fprintf(stderr, "%s\n", s);
	if ((f = fopen(STATEFILE ".tmp", "w")) != NULL) {
		fprintf(f, "%s\n", s);
		fclose(f);
		rename(STATEFILE ".tmp", STATEFILE);
	}
}

/*
 * MQTT packets.
 */
struct pkt {
	u_char	d[MAXPKT];
	size_t	n;
	bool	over;
};

static void
p8(struct pkt *p, u_int v)
{
	if (p->n < sizeof(p->d))
		p->d[p->n++] = (u_char)v;
	else
		p->over = true;
}

static void
pbytes(struct pkt *p, const void *s, size_t l)
{
	if (l > sizeof(p->d) - p->n) {
		p->over = true;
		return;
	}
	memcpy(p->d + p->n, s, l);
	p->n += l;
}

/* a string with its 16-bit length in front */
static void
pstr(struct pkt *p, const char *s)
{
	size_t l = strlen(s);

	if (l > 0xffff) {
		p->over = true;
		return;
	}
	p8(p, l >> 8);
	p8(p, l & 0xff);
	pbytes(p, s, l);
}

static bool
writeall(int fd, const void *buf, size_t len)
{
	const u_char *b = buf;
	ssize_t n;

	while (len > 0) {
		n = send(fd, b, len, MSG_NOSIGNAL);
		if (n < 0 && errno == EINTR)
			continue;
		if (n <= 0)
			return false;
		b += n;
		len -= (size_t)n;
	}
	return true;
}

/* fixed header (type and flags, remaining length) and the body */
static bool
psend(int fd, u_int first, const struct pkt *p)
{
	u_char h[5];
	size_t hl = 0, l = p->n;

	if (p->over)
		return false;
	h[hl++] = (u_char)first;
	do {
		h[hl] = l & 0x7f;
		l >>= 7;
		if (l > 0)
			h[hl] |= 0x80;
		hl++;
	} while (l > 0);
	return writeall(fd, h, hl) && writeall(fd, p->d, p->n);
}

static bool
publish(int fd, const char *topic, const char *payload, bool retain)
{
	struct pkt p;

	p.n = 0;
	p.over = false;
	pstr(&p, topic);
	pbytes(&p, payload, strlen(payload));
	return psend(fd, 0x30 | (retain ? 1 : 0), &p);
}

static char *
password(void)
{
	static char pw[256];
	FILE *f;

	pw[0] = '\0';
	if (passfile == NULL || (f = fopen(passfile, "r")) == NULL)
		return NULL;
	if (fgets(pw, sizeof(pw), f) == NULL)
		pw[0] = '\0';
	fclose(f);
	pw[strcspn(pw, "\r\n")] = '\0';
	return pw[0] != '\0' ? pw : NULL;
}

static const char *
refusal(int code)
{
	switch (code) {
	case 1:	return "protocol version";
	case 2:	return "client name";
	case 3:	return "broker not ready";
	case 4:	return "wrong user or password";
	/* mosquitto answers 5, not 4, to a wrong password */
	case 5:	return "user or password not accepted";
	default: return "unknown reason";
	}
}

/* connected and accepted socket, or -1 */
static int
mqtt_connect(const char *avail)
{
	struct addrinfo hints, *res, *r;
	struct timeval tv = { 10, 0 };
	struct pkt p;
	u_char ack[4];
	const char *pw;
	ssize_t n;
	int fd = -1, e;

	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_STREAM;
	if ((e = getaddrinfo(broker, port, &hints, &res)) != 0) {
		state("cannot find %s", broker);
		return -1;
	}
	for (r = res; r != NULL; r = r->ai_next) {
		fd = socket(r->ai_family, r->ai_socktype | SOCK_CLOEXEC,
		    r->ai_protocol);
		if (fd < 0)
			continue;
		setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
		setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
		if (connect(fd, r->ai_addr, r->ai_addrlen) == 0)
			break;
		e = errno;
		close(fd);
		fd = -1;
		errno = e;
	}
	freeaddrinfo(res);
	if (fd < 0) {
		state("no answer from %s:%s (%s)", broker, port,
		    strerror(errno));
		return -1;
	}

	pw = user != NULL ? password() : NULL;
	p.n = 0;
	p.over = false;
	pstr(&p, "MQTT");
	p8(&p, 4);			/* protocol level: 3.1.1 */
	/* clean session, will (retained, QoS 0), user name, password */
	p8(&p, 0x02 | 0x04 | 0x20 | (user != NULL ? 0x80 : 0) |
	    (pw != NULL ? 0x40 : 0));
	p8(&p, KEEPALIVE >> 8);
	p8(&p, KEEPALIVE & 0xff);
	pstr(&p, id);			/* client identifier */
	pstr(&p, avail);		/* will topic */
	pstr(&p, "offline");		/* will message */
	if (user != NULL)
		pstr(&p, user);
	if (pw != NULL)
		pstr(&p, pw);
	if (!psend(fd, 0x10, &p)) {
		state("%s:%s closed the connection", broker, port);
		close(fd);
		return -1;
	}
	for (size_t got = 0; got < sizeof(ack); got += (size_t)n) {
		n = recv(fd, ack + got, sizeof(ack) - got, 0);
		if (n < 0 && errno == EINTR) {
			n = 0;
			if (!stop)
				continue;
		}
		if (n <= 0) {
			state("%s:%s does not speak MQTT", broker, port);
			close(fd);
			return -1;
		}
	}
	if (ack[0] != 0x20 || ack[1] != 2) {
		state("%s:%s does not speak MQTT", broker, port);
		close(fd);
		return -1;
	}
	if (ack[3] != 0) {
		state("refused by %s: %s", broker, refusal(ack[3]));
		close(fd);
		return -1;
	}
	return fd;
}

/*
 * Discovery: one retained message per entity, all in one device.
 */
struct entity {
	const char *kind, *key, *label, *extra;
};

static const struct entity entities[] = {
	{ "sensor", "uptime", "Uptime", "\"device_class\":\"duration\","
	    "\"unit_of_measurement\":\"s\",\"entity_category\":\"diagnostic\"," },
	{ "sensor", "load", "Load", "\"state_class\":\"measurement\","
	    "\"icon\":\"mdi:gauge\"," },
	{ "sensor", "cpu", "CPU", "\"state_class\":\"measurement\","
	    "\"unit_of_measurement\":\"%\",\"icon\":\"mdi:chip\"," },
	{ "sensor", "mem_free", "Free memory", "\"device_class\":\"data_size\","
	    "\"state_class\":\"measurement\",\"unit_of_measurement\":\"MB\"," },
	{ "sensor", "clients", "Clients", "\"state_class\":\"measurement\","
	    "\"icon\":\"mdi:devices\"," },
	{ "sensor", "wan_ip", "WAN address", "\"icon\":\"mdi:ip-network\"," },
	{ "sensor", "wan_down", "WAN download", "\"device_class\":\"data_rate\","
	    "\"state_class\":\"measurement\","
	    "\"unit_of_measurement\":\"kbit/s\"," },
	{ "sensor", "wan_up", "WAN upload", "\"device_class\":\"data_rate\","
	    "\"state_class\":\"measurement\","
	    "\"unit_of_measurement\":\"kbit/s\"," },
	{ "sensor", "wan_rx", "WAN received", "\"device_class\":\"data_size\","
	    "\"state_class\":\"total_increasing\","
	    "\"unit_of_measurement\":\"MB\"," },
	{ "sensor", "wan_tx", "WAN sent", "\"device_class\":\"data_size\","
	    "\"state_class\":\"total_increasing\","
	    "\"unit_of_measurement\":\"MB\"," },
	{ "binary_sensor", "wan", "WAN", "\"device_class\":\"connectivity\","
	    "\"payload_on\":\"ON\",\"payload_off\":\"OFF\"," },
	{ "binary_sensor", "wifi", "Wi-Fi", "\"payload_on\":\"ON\","
	    "\"payload_off\":\"OFF\",\"icon\":\"mdi:wifi\"," },
};

static bool
discovery(int fd, const char *stopic, const char *avail)
{
	char topic[160], body[900], rel[64] = "";
	size_t len = sizeof(rel);

	sysctlbyname("kern.osrelease", rel, &len, NULL, 0);
	for (size_t i = 0; i < __arraycount(entities); i++) {
		const struct entity *e = &entities[i];

		snprintf(topic, sizeof(topic), "homeassistant/%s/%s/%s/config",
		    e->kind, id, e->key);
		snprintf(body, sizeof(body),
		    "{\"name\":\"%s\",\"unique_id\":\"%s_%s\","
		    "\"state_topic\":\"%s\",\"availability_topic\":\"%s\","
		    "\"value_template\":\"{{ value_json.%s }}\",%s"
		    "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\","
		    "\"manufacturer\":\"ZTE\",\"model\":\"Speedport Entry 2i\","
		    "\"sw_version\":\"NetBSD %s\"}}",
		    e->label, id, e->key, stopic, avail, e->key, e->extra,
		    id, name, rel);
		if (!publish(fd, topic, body, true))
			return false;
	}
	return true;
}

/*
 * The state.
 */
struct ifinfo {
	bool		up, link;
	uint64_t	rx, tx;
	char		ip[INET_ADDRSTRLEN];
};

static void
ifinfo(const char *ifname, struct ifinfo *s)
{
	struct ifaddrs *ifa, *i;

	memset(s, 0, sizeof(*s));
	if (getifaddrs(&ifa) < 0)
		return;
	for (i = ifa; i != NULL; i = i->ifa_next) {
		if (i->ifa_addr == NULL || strcmp(i->ifa_name, ifname) != 0)
			continue;
		if (i->ifa_addr->sa_family == AF_LINK && i->ifa_data != NULL) {
			const struct if_data *d = i->ifa_data;

			s->up = (i->ifa_flags & IFF_UP) != 0;
#ifdef LINK_STATE_UP
			s->link = d->ifi_link_state == LINK_STATE_UP;
#else
			s->link = (i->ifa_flags & IFF_RUNNING) != 0;
#endif
			s->rx = d->ifi_ibytes;
			s->tx = d->ifi_obytes;
		} else if (i->ifa_addr->sa_family == AF_INET &&
		    s->ip[0] == '\0') {
			inet_ntop(AF_INET, &((struct sockaddr_in *)
			    (void *)i->ifa_addr)->sin_addr, s->ip,
			    sizeof(s->ip));
		}
	}
	freeifaddrs(ifa);
}

/* the LAN MAC address makes the name Home Assistant knows the router by */
static void
make_id(void)
{
	struct ifaddrs *ifa, *i;

	if (getifaddrs(&ifa) < 0)
		return;
	for (i = ifa; i != NULL; i = i->ifa_next) {
		const struct sockaddr_dl *sdl = (void *)i->ifa_addr;
		const u_char *m;

		if (i->ifa_addr == NULL || i->ifa_addr->sa_family != AF_LINK ||
		    strcmp(i->ifa_name, lanif) != 0 || sdl->sdl_alen != 6)
			continue;
		m = (const u_char *)sdl->sdl_data + sdl->sdl_nlen;
		snprintf(id, sizeof(id), "speedport_%02x%02x%02x%02x%02x%02x",
		    m[0], m[1], m[2], m[3], m[4], m[5]);
		break;
	}
	freeifaddrs(ifa);
}

/* leases that have not run out; see spdhcpd: "mac ip secs-left [host]" */
static int
clients(void)
{
	struct stat st;
	char line[256], mac[32], ip[32];
	long left;
	FILE *f;
	int n = 0;

	if ((f = fopen(LEASEFILE, "r")) == NULL)
		return 0;
	if (fstat(fileno(f), &st) == 0)
		while (fgets(line, sizeof(line), f) != NULL)
			if (sscanf(line, "%31s %31s %ld", mac, ip, &left) == 3 &&
			    left > (long)(time(NULL) - st.st_mtime))
				n++;
	fclose(f);
	return n;
}

static void
make_state(char *out, size_t size)
{
	static struct ifinfo pw;
	static struct timeval pt;
	struct ifinfo w;
	struct timeval now, boot = { 0, 0 };
	double la[3] = { 0, 0, 0 }, dt, down = 0, up = 0, cpu = 0, memfree = 0;
	size_t len;

	gettimeofday(&now, NULL);
	len = sizeof(boot);
	sysctlbyname("kern.boottime", &boot, &len, NULL, 0);
	getloadavg(la, 3);
#ifdef __NetBSD__
	{
		static uint64_t pcp[CPUSTATES];
		struct uvmexp_sysctl u;
		uint64_t cp[CPUSTATES], tot = 0;

		len = sizeof(u);
		if (sysctlbyname("vm.uvmexp2", &u, &len, NULL, 0) == 0)
			memfree = (double)((u.free + u.filepages) *
			    u.pagesize) / 1048576.0;
		len = sizeof(cp);
		if (sysctlbyname("kern.cp_time", cp, &len, NULL, 0) == 0) {
			for (int i = 0; i < CPUSTATES; i++)
				tot += cp[i] - pcp[i];
			if (tot > 0)
				cpu = 100.0 * (double)(tot -
				    (cp[CP_IDLE] - pcp[CP_IDLE])) / (double)tot;
			memcpy(pcp, cp, sizeof(pcp));
		}
	}
#endif
	ifinfo(wanif, &w);
	dt = (double)(now.tv_sec - pt.tv_sec) +
	    (double)(now.tv_usec - pt.tv_usec) / 1e6;
	if (pt.tv_sec != 0 && dt > 0 && w.rx >= pw.rx && w.tx >= pw.tx) {
		down = (double)(w.rx - pw.rx) * 8.0 / 1000.0 / dt;
		up = (double)(w.tx - pw.tx) * 8.0 / 1000.0 / dt;
	}
	pw = w;
	pt = now;

	snprintf(out, size,
	    "{\"uptime\":%lld,\"load\":%.2f,\"cpu\":%.1f,\"mem_free\":%.1f,"
	    "\"clients\":%d,\"wan\":\"%s\",\"wan_ip\":\"%s\","
	    "\"wan_down\":%.1f,\"wan_up\":%.1f,\"wan_rx\":%.2f,"
	    "\"wan_tx\":%.2f,\"wifi\":\"%s\"}",
	    (long long)(now.tv_sec - boot.tv_sec), la[0], cpu, memfree,
	    clients(), w.link && w.ip[0] != '\0' ? "ON" : "OFF",
	    w.ip[0] != '\0' ? w.ip : "none", down, up,
	    (double)w.rx / 1048576.0, (double)w.tx / 1048576.0,
	    access(HOSTAPDPID, F_OK) == 0 ? "ON" : "OFF");
}

/* wait, but notice a broker that went away; false when it did */
static bool
idle(int fd, int secs)
{
	struct pollfd pfd = { .fd = fd, .events = POLLIN };
	time_t end = time(NULL) + secs;
	u_char junk[64];
	int left;

	while (!stop && (left = (int)(end - time(NULL))) > 0) {
		if (poll(&pfd, 1, left * 1000) <= 0)
			continue;
		if (recv(fd, junk, sizeof(junk), MSG_DONTWAIT) == 0 ||
		    (pfd.revents & (POLLERR | POLLHUP)))
			return false;
	}
	return true;
}

static void
usage(void)
{
	fprintf(stderr, "usage: spmqtt [-f] -h broker [-p port] [-u user] "
	    "[-P passfile] [-n name]\n\t[-t seconds] [-w wan-if] [-l lan-if]\n");
	exit(1);
}

int
main(int argc, char **argv)
{
	char avail[64], stopic[64], js[512];
	bool fg = false;
	int c, fd;

	while ((c = getopt(argc, argv, "fh:l:n:P:p:t:u:w:")) != -1)
		switch (c) {
		case 'f':	fg = true; break;
		case 'h':	broker = optarg; break;
		case 'l':	lanif = optarg; break;
		case 'n':	name = optarg; break;
		case 'P':	passfile = optarg; break;
		case 'p':	port = optarg; break;
		case 't':	interval = atoi(optarg); break;
		case 'u':	user = optarg; break;
		case 'w':	wanif = optarg; break;
		default:	usage();
		}
	if (broker == NULL || interval < 5 || interval > KEEPALIVE / 2)
		usage();
	if (user != NULL && *user == '\0')
		user = NULL;
	if (!fg && daemon(0, 0) < 0)
		err(1, "daemon");
	signal(SIGTERM, onsig);
	signal(SIGINT, onsig);
	signal(SIGPIPE, SIG_IGN);

	make_id();
	snprintf(avail, sizeof(avail), "speedport/%s/availability", id);
	snprintf(stopic, sizeof(stopic), "speedport/%s/state", id);
	make_state(js, sizeof(js));	/* first sample for the rates */

	while (!stop) {
		if ((fd = mqtt_connect(avail)) < 0) {
			for (int i = 0; i < RETRY && !stop; i++)
				sleep(1);
			continue;
		}
		if (discovery(fd, stopic, avail) &&
		    publish(fd, avail, "online", true)) {
			state("connected to %s:%s", broker, port);
			do {
				make_state(js, sizeof(js));
				if (!publish(fd, stopic, js, false))
					break;
			} while (idle(fd, interval) && !stop);
		}
		if (stop) {
			/* a clean goodbye does not send the will */
			static const u_char bye[2] = { 0xe0, 0 };

			publish(fd, avail, "offline", true);
			writeall(fd, bye, sizeof(bye));
			state("stopped");
		} else
			state("lost %s:%s, trying again", broker, port);
		close(fd);
		for (int i = 0; i < RETRY && !stop; i++)
			sleep(1);
	}
	return 0;
}
