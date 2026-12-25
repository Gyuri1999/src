/*	$NetBSD$	*/

/*
 * spdhcpd: a small DHCP server for the Speedport NetBSD image.
 *
 * One interface, one address pool, leases kept in memory and written to a
 * text file for the dashboard ("mac ip seconds-left hostname" per line).
 * Requests arrive on a UDP socket; replies to clients without an address
 * go out as broadcast Ethernet frames through bpf(4), as clients cannot
 * receive anything else yet.
 *
 * usage: spdhcpd -i ifname -r first-last [-t lease-seconds] [-d dns] [-s fixed]
 *                [-n domain] [-l leasefile] [-f]
 */

#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>

#include <net/bpf.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_ether.h>
#include <netinet/in.h>
#include <netinet/in_systm.h>
#include <netinet/ip.h>
#include <netinet/udp.h>
#include <arpa/inet.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <ifaddrs.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#define	BOOTREQUEST	1
#define	BOOTREPLY	2
#define	DHCP_MAGIC	0x63825363

#define	DHCPDISCOVER	1
#define	DHCPOFFER	2
#define	DHCPREQUEST	3
#define	DHCPDECLINE	4
#define	DHCPACK		5
#define	DHCPNAK		6
#define	DHCPRELEASE	7
#define	DHCPINFORM	8

#define	OPT_PAD		0
#define	OPT_NETMASK	1
#define	OPT_ROUTER	3
#define	OPT_DNS		6
#define	OPT_HOSTNAME	12
#define	OPT_DOMAIN	15
#define	OPT_BCAST	28
#define	OPT_REQIP	50
#define	OPT_LEASE	51
#define	OPT_MSGTYPE	53
#define	OPT_SERVERID	54
#define	OPT_RENEW	58
#define	OPT_REBIND	59
#define	OPT_END		255

struct dhcp {
	uint8_t		op, htype, hlen, hops;
	uint32_t	xid;
	uint16_t	secs, flags;
	struct in_addr	ciaddr, yiaddr, siaddr, giaddr;
	uint8_t		chaddr[16];
	char		sname[64];
	char		file[128];
	uint32_t	magic;
	uint8_t		options[312];
} __packed;

#define	DHCP_MINLEN	(sizeof(struct dhcp) - 312 + 4)

#define	MAXLEASE	256
#define	OFFER_HOLD	60		/* seconds an offered address is held */

struct lease {
	uint8_t		mac[ETHER_ADDR_LEN];
	struct in_addr	ip;
	time_t		expire;		/* monotonic; 0 = free */
	char		host[33];
};

static struct lease	leases[MAXLEASE];
static int		nlease;
static const char	*ifname;
static uint8_t		mymac[ETHER_ADDR_LEN];
static struct in_addr	myip, mymask, dns, first, last;
static uint32_t		leasetime = 86400;
static const char	*domain = "lan";
static const char	*leasefile = "/tmp/dhcpd.leases";
static const char	*fixedfile;
static int		bpf = -1, usock = -1;
static unsigned int	myindex;	/* of the interface we serve */

static bool	in_pool(struct in_addr);

/* addresses kept for one device each (-s file: "mac address" lines) */
#define	MAXFIXED	32
static struct {
	uint8_t		mac[ETHER_ADDR_LEN];
	struct in_addr	ip;
} fixed[MAXFIXED];
static int		nfixed;

static void
load_fixed(const char *path)
{
	char line[128], mac[32], ip[32];
	struct ether_addr *ea;
	struct in_addr a;
	FILE *f;

	if ((f = fopen(path, "r")) == NULL)
		return;
	while (nfixed < MAXFIXED && fgets(line, sizeof(line), f) != NULL) {
		if (sscanf(line, "%31s %31s", mac, ip) != 2 ||
		    (ea = ether_aton(mac)) == NULL || inet_aton(ip, &a) == 0)
			continue;
		memcpy(fixed[nfixed].mac, ea, ETHER_ADDR_LEN);
		fixed[nfixed++].ip = a;
	}
	fclose(f);
}

/* the address kept for this device, or 0 */
static in_addr_t
fixed_for(const uint8_t *mac)
{
	int i;

	for (i = 0; i < nfixed; i++)
		if (memcmp(fixed[i].mac, mac, ETHER_ADDR_LEN) == 0)
			return fixed[i].ip.s_addr;
	return 0;
}

/* is this address kept for another device? */
static bool
fixed_other(struct in_addr ip, const uint8_t *mac)
{
	int i;

	for (i = 0; i < nfixed; i++)
		if (fixed[i].ip.s_addr == ip.s_addr)
			return memcmp(fixed[i].mac, mac, ETHER_ADDR_LEN) != 0;
	return false;
}

static time_t
now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec;
}

static void
save_leases(void)
{
	char tmp[256];
	FILE *f;
	time_t t = now();
	int i;

	snprintf(tmp, sizeof(tmp), "%s.new", leasefile);
	if ((f = fopen(tmp, "w")) == NULL)
		return;
	for (i = 0; i < nlease; i++) {
		struct lease *l = &leases[i];
		if (l->expire <= t)
			continue;
		fprintf(f, "%s %s %lld %s\n", ether_ntoa((void *)l->mac),
		    inet_ntoa(l->ip), (long long)(l->expire - t),
		    l->host[0] ? l->host : "-");
	}
	fclose(f);
	rename(tmp, leasefile);
}

/* Take over the leases a previous run wrote (after a restart). */
static void
load_leases(void)
{
	char line[256], mac[32], ip[32], host[64];
	long long left;
	struct ether_addr *ea;
	struct in_addr a;
	FILE *f;

	if ((f = fopen(leasefile, "r")) == NULL)
		return;
	while (nlease < MAXLEASE && fgets(line, sizeof(line), f) != NULL) {
		if (sscanf(line, "%31s %31s %lld %63s", mac, ip, &left,
		    host) != 4 || left <= 0 || (ea = ether_aton(mac)) == NULL ||
		    inet_aton(ip, &a) == 0 || !in_pool(a))
			continue;
		memcpy(leases[nlease].mac, ea, ETHER_ADDR_LEN);
		leases[nlease].ip = a;
		leases[nlease].expire = now() + left;
		strlcpy(leases[nlease].host, strcmp(host, "-") ? host : "",
		    sizeof(leases[nlease].host));
		nlease++;
	}
	fclose(f);
}

static struct lease *
lease_by_mac(const uint8_t *mac)
{
	int i;

	for (i = 0; i < nlease; i++)
		if (memcmp(leases[i].mac, mac, ETHER_ADDR_LEN) == 0)
			return &leases[i];
	return NULL;
}

static struct lease *
lease_by_ip(struct in_addr ip)
{
	int i;

	for (i = 0; i < nlease; i++)
		if (leases[i].ip.s_addr == ip.s_addr)
			return &leases[i];
	return NULL;
}

static bool
in_pool(struct in_addr ip)
{
	uint32_t a = ntohl(ip.s_addr);

	return a >= ntohl(first.s_addr) && a <= ntohl(last.s_addr) &&
	    ip.s_addr != myip.s_addr;
}

/* Find or make the lease for this client; want = address it asks for. */
static struct lease *
lease_get(const uint8_t *mac, struct in_addr want)
{
	struct lease *l, *o;
	time_t t = now();
	uint32_t a;
	in_addr_t fx = fixed_for(mac);

	if (fx != 0) {
		/* its own address, whoever holds it now and whatever it asks */
		if ((o = lease_by_ip((struct in_addr){ fx })) != NULL &&
		    memcmp(o->mac, mac, ETHER_ADDR_LEN) != 0)
			memset(o, 0, sizeof(*o));
		if ((l = lease_by_mac(mac)) == NULL) {
			int i;
			for (i = 0; i < nlease; i++)
				if (leases[i].expire <= t)
					break;
			if (i == MAXLEASE)
				return NULL;
			if (i == nlease)
				nlease++;
			l = &leases[i];
			memset(l, 0, sizeof(*l));
			memcpy(l->mac, mac, ETHER_ADDR_LEN);
		}
		l->ip.s_addr = fx;
		return l;
	}

	if ((l = lease_by_mac(mac)) != NULL) {
		if (want.s_addr == 0 || want.s_addr == l->ip.s_addr)
			return l;
		/* client wants another address: give it if free */
		if (in_pool(want) && !fixed_other(want, mac) &&
		    ((o = lease_by_ip(want)) == NULL || o->expire <= t)) {
			if (o != NULL)
				o->ip.s_addr = 0, o->expire = 0;
			l->ip = want;
		}
		return l;
	}

	/* new client: its wish, else the first free address */
	if (want.s_addr == 0 || !in_pool(want) || fixed_other(want, mac) ||
	    ((o = lease_by_ip(want)) != NULL && o->expire > t)) {
		want.s_addr = 0;
		for (a = ntohl(first.s_addr); a <= ntohl(last.s_addr); a++) {
			struct in_addr c = { htonl(a) };
			if (c.s_addr == myip.s_addr || fixed_other(c, mac))
				continue;
			if ((o = lease_by_ip(c)) == NULL || o->expire <= t) {
				want = c;
				break;
			}
		}
		if (want.s_addr == 0)
			return NULL;		/* pool exhausted */
	}
	if ((o = lease_by_ip(want)) != NULL) {
		l = o;				/* reuse the expired slot */
	} else if (nlease < MAXLEASE) {
		l = &leases[nlease++];
	} else {
		int i;
		for (i = 0, l = NULL; i < nlease; i++)
			if (leases[i].expire <= t) {
				l = &leases[i];
				break;
			}
		if (l == NULL)
			return NULL;
	}
	memset(l, 0, sizeof(*l));
	memcpy(l->mac, mac, ETHER_ADDR_LEN);
	l->ip = want;
	return l;
}

/* Find option code in the request; returns length or -1. */
static int
getopt_dhcp(const struct dhcp *d, size_t len, int code, const uint8_t **val)
{
	const uint8_t *p = d->options, *e = (const uint8_t *)d + len;

	while (p < e) {
		if (*p == OPT_PAD) {
			p++;
			continue;
		}
		if (*p == OPT_END || p + 1 >= e || p + 2 + p[1] > e)
			break;
		if (*p == code) {
			*val = p + 2;
			return p[1];
		}
		p += 2 + p[1];
	}
	return -1;
}

static uint8_t *
putopt(uint8_t *p, int code, const void *val, int len)
{

	*p++ = code;
	*p++ = len;
	memcpy(p, val, len);
	return p + len;
}

static uint16_t
cksum(const void *buf, size_t len)
{
	const uint16_t *w = buf;
	uint32_t sum = 0;

	for (; len > 1; len -= 2)
		sum += *w++;
	if (len)
		sum += *(const uint8_t *)w << 8;
	sum = (sum >> 16) + (sum & 0xffff);
	sum += sum >> 16;
	return ~sum;
}

/* Broadcast frame from us to everyone, built by hand for bpf(4). */
static void
send_bcast(const struct dhcp *r, size_t len)
{
	struct {
		struct ether_header	eh;
		struct ip		ip;
		struct udphdr		udp;
		struct dhcp		d;
	} __packed pkt;
	size_t tot = sizeof(struct ip) + sizeof(struct udphdr) + len;

	memset(&pkt, 0, sizeof(pkt));
	memset(pkt.eh.ether_dhost, 0xff, ETHER_ADDR_LEN);
	memcpy(pkt.eh.ether_shost, mymac, ETHER_ADDR_LEN);
	pkt.eh.ether_type = htons(ETHERTYPE_IP);
	pkt.ip.ip_v = 4;
	pkt.ip.ip_hl = sizeof(struct ip) >> 2;
	pkt.ip.ip_len = htons(tot);
	pkt.ip.ip_ttl = 64;
	pkt.ip.ip_p = IPPROTO_UDP;
	pkt.ip.ip_src = myip;
	pkt.ip.ip_dst.s_addr = INADDR_BROADCAST;
	pkt.ip.ip_sum = cksum(&pkt.ip, sizeof(struct ip));
	pkt.udp.uh_sport = htons(67);
	pkt.udp.uh_dport = htons(68);
	pkt.udp.uh_ulen = htons(sizeof(struct udphdr) + len);
	memcpy(&pkt.d, r, len);
	if (write(bpf, &pkt, sizeof(struct ether_header) + tot) < 0)
		syslog(LOG_ERR, "bpf write: %m");
}

static void
reply(const struct dhcp *q, int type, struct lease *l)
{
	struct dhcp r;
	uint8_t *p;
	uint32_t v;
	size_t len;
	struct sockaddr_in to;
	struct in_addr bc;

	memset(&r, 0, sizeof(r));
	r.op = BOOTREPLY;
	r.htype = 1;
	r.hlen = ETHER_ADDR_LEN;
	r.xid = q->xid;
	r.flags = q->flags;
	r.ciaddr = q->ciaddr;
	if (l != NULL && type != DHCPNAK)
		r.yiaddr = l->ip;
	r.giaddr = q->giaddr;
	memcpy(r.chaddr, q->chaddr, sizeof(r.chaddr));
	r.magic = htonl(DHCP_MAGIC);

	p = r.options;
	*p++ = OPT_MSGTYPE; *p++ = 1; *p++ = type;
	p = putopt(p, OPT_SERVERID, &myip, 4);
	if (type != DHCPNAK) {
		if (type != DHCPACK || l != NULL) {
			v = htonl(leasetime);
			p = putopt(p, OPT_LEASE, &v, 4);
			v = htonl(leasetime / 2);
			p = putopt(p, OPT_RENEW, &v, 4);
			v = htonl(leasetime / 8 * 7);
			p = putopt(p, OPT_REBIND, &v, 4);
		}
		p = putopt(p, OPT_NETMASK, &mymask, 4);
		bc.s_addr = myip.s_addr | ~mymask.s_addr;
		p = putopt(p, OPT_BCAST, &bc, 4);
		p = putopt(p, OPT_ROUTER, &myip, 4);
		p = putopt(p, OPT_DNS, &dns, 4);
		p = putopt(p, OPT_DOMAIN, domain, strlen(domain));
	}
	*p++ = OPT_END;
	len = p - (uint8_t *)&r;
	if (len < 300)
		len = 300;		/* BOOTP minimum, some clients care */

	if (q->ciaddr.s_addr != 0 && type != DHCPNAK) {
		/* renewing client has an address: plain UDP to it */
		memset(&to, 0, sizeof(to));
		to.sin_len = sizeof(to);
		to.sin_family = AF_INET;
		to.sin_port = htons(68);
		to.sin_addr = q->ciaddr;
		if (sendto(usock, &r, len, 0, (void *)&to, sizeof(to)) < 0)
			syslog(LOG_ERR, "sendto %s: %m", inet_ntoa(q->ciaddr));
	} else
		send_bcast(&r, len);
}

static void
handle(struct dhcp *q, size_t len)
{
	const uint8_t *v;
	struct lease *l;
	struct in_addr want, sid;
	int n, type;
	const char *mac;

	if (len < DHCP_MINLEN || q->op != BOOTREQUEST || q->htype != 1 ||
	    q->hlen != ETHER_ADDR_LEN || ntohl(q->magic) != DHCP_MAGIC)
		return;
	if (getopt_dhcp(q, len, OPT_MSGTYPE, &v) != 1)
		return;
	type = *v;
	mac = ether_ntoa((void *)q->chaddr);

	want.s_addr = 0;
	if (getopt_dhcp(q, len, OPT_REQIP, &v) == 4)
		memcpy(&want, v, 4);
	else if (q->ciaddr.s_addr != 0)
		want = q->ciaddr;

	switch (type) {
	case DHCPDISCOVER:
		if ((l = lease_get(q->chaddr, want)) == NULL) {
			syslog(LOG_WARNING, "no free address for %s", mac);
			return;
		}
		if (l->expire < now() + OFFER_HOLD)
			l->expire = now() + OFFER_HOLD;
		syslog(LOG_INFO, "offer %s to %s", inet_ntoa(l->ip), mac);
		reply(q, DHCPOFFER, l);
		break;

	case DHCPREQUEST:
		/* an answer to another server's offer is none of our business */
		if (getopt_dhcp(q, len, OPT_SERVERID, &v) == 4) {
			memcpy(&sid, v, 4);
			if (sid.s_addr != myip.s_addr)
				return;
		}
		if (fixed_for(q->chaddr) != 0)
			(void)lease_get(q->chaddr, want);
		l = lease_by_mac(q->chaddr);
		if (l == NULL || (want.s_addr != 0 &&
		    want.s_addr != l->ip.s_addr)) {
			/* rebooting client: accept its old address if free */
			if (want.s_addr != 0 && in_pool(want))
				l = lease_get(q->chaddr, want);
			if (l == NULL || l->ip.s_addr != want.s_addr) {
				syslog(LOG_INFO, "nak %s for %s",
				    inet_ntoa(want), mac);
				reply(q, DHCPNAK, NULL);
				return;
			}
		}
		l->expire = now() + leasetime;
		l->host[0] = '\0';
		if ((n = getopt_dhcp(q, len, OPT_HOSTNAME, &v)) > 0) {
			int i;
			if (n > (int)sizeof(l->host) - 1)
				n = sizeof(l->host) - 1;
			for (i = 0; i < n; i++)
				l->host[i] = (v[i] > ' ' && v[i] < 0x7f &&
				    v[i] != '/') ? v[i] : '_';
			l->host[n] = '\0';
		}
		syslog(LOG_INFO, "ack %s to %s (%s)", inet_ntoa(l->ip), mac,
		    l->host[0] ? l->host : "-");
		reply(q, DHCPACK, l);
		save_leases();
		break;

	case DHCPRELEASE:
	case DHCPDECLINE:
		if ((l = lease_by_mac(q->chaddr)) != NULL) {
			syslog(LOG_INFO, "%s %s by %s",
			    type == DHCPRELEASE ? "release" : "decline",
			    inet_ntoa(l->ip), mac);
			if (type == DHCPDECLINE)	/* someone has it */
				memset(l->mac, 0xfe, ETHER_ADDR_LEN),
				l->expire = now() + 600;
			else
				l->expire = 0;
			save_leases();
		}
		break;

	case DHCPINFORM:
		reply(q, DHCPACK, NULL);
		break;
	}
}

static void
ifsetup(void)
{
	struct ifaddrs *ifa, *i;
	struct ifreq ifr;
	u_int one = 1;
	char dev[16];
	int n;

	/* fails with ENOMEM when an interface changes while it reads the list */
	for (n = 0; getifaddrs(&ifa) < 0; n++) {
		if (errno != ENOMEM || n == 20)
			err(1, "getifaddrs");
		usleep(100000);
	}
	for (i = ifa; i != NULL; i = i->ifa_next) {
		if (strcmp(i->ifa_name, ifname) != 0 || i->ifa_addr == NULL)
			continue;
		if (i->ifa_addr->sa_family == AF_LINK) {
			struct sockaddr_dl *sdl = (void *)i->ifa_addr;
			memcpy(mymac, LLADDR(sdl), ETHER_ADDR_LEN);
		} else if (i->ifa_addr->sa_family == AF_INET &&
		    myip.s_addr == 0) {
			myip = ((struct sockaddr_in *)i->ifa_addr)->sin_addr;
			mymask = ((struct sockaddr_in *)i->ifa_netmask)->sin_addr;
		}
	}
	freeifaddrs(ifa);
	if (myip.s_addr == 0)
		errx(1, "%s has no IPv4 address", ifname);

	for (n = 0; n < 16 && bpf < 0; n++) {
		snprintf(dev, sizeof(dev), "/dev/bpf%d", n);
		bpf = open(dev, O_WRONLY);
	}
	if (bpf < 0 && (bpf = open("/dev/bpf", O_WRONLY)) < 0)
		err(1, "bpf");
	memset(&ifr, 0, sizeof(ifr));
	strlcpy(ifr.ifr_name, ifname, sizeof(ifr.ifr_name));
	if (ioctl(bpf, BIOCSETIF, &ifr) < 0)
		err(1, "BIOCSETIF %s", ifname);
	(void)ioctl(bpf, BIOCSHDRCMPLT, &one);
}

static void
usage(void)
{

	fprintf(stderr, "usage: spdhcpd -i ifname -r first-last "
	    "[-t seconds] [-d dns] [-n domain] [-l leasefile] [-f]\n");
	exit(1);
}

int
main(int argc, char **argv)
{
	struct sockaddr_in sin;
	struct dhcp q;
	char *dash;
	int ch, on = 1, fg = 0;
	ssize_t n;

	while ((ch = getopt(argc, argv, "d:fi:l:n:r:s:t:")) != -1) {
		switch (ch) {
		case 'd':
			if (inet_aton(optarg, &dns) == 0)
				usage();
			break;
		case 'f':
			fg = 1;
			break;
		case 'i':
			ifname = optarg;
			break;
		case 'l':
			leasefile = optarg;
			break;
		case 's':
			fixedfile = optarg;
			break;
		case 'n':
			domain = optarg;
			break;
		case 'r':
			if ((dash = strchr(optarg, '-')) == NULL)
				usage();
			*dash++ = '\0';
			if (inet_aton(optarg, &first) == 0 ||
			    inet_aton(dash, &last) == 0)
				usage();
			break;
		case 't':
			leasetime = strtoul(optarg, NULL, 10);
			if (leasetime < 120)
				leasetime = 120;
			break;
		default:
			usage();
		}
	}
	if (ifname == NULL || first.s_addr == 0 ||
	    ntohl(last.s_addr) < ntohl(first.s_addr))
		usage();

	ifsetup();
	if (fixedfile != NULL)
		load_fixed(fixedfile);
	if (dns.s_addr == 0)
		dns = myip;

	if ((usock = socket(AF_INET, SOCK_DGRAM, 0)) < 0)
		err(1, "socket");
	setsockopt(usock, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
	/* one server per LAN: share the port, take only our interface */
	setsockopt(usock, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on));
	setsockopt(usock, IPPROTO_IP, IP_RECVIF, &on, sizeof(on));
	myindex = if_nametoindex(ifname);
	setsockopt(usock, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
	memset(&sin, 0, sizeof(sin));
	sin.sin_len = sizeof(sin);
	sin.sin_family = AF_INET;
	sin.sin_port = htons(67);
	if (bind(usock, (void *)&sin, sizeof(sin)) < 0)
		err(1, "bind port 67");

	openlog("spdhcpd", LOG_PID | (fg ? LOG_PERROR : 0), LOG_DAEMON);
	if (!fg && daemon(0, 0) < 0)
		err(1, "daemon");
	syslog(LOG_INFO, "serving %s on %s, pool %s-", inet_ntoa(myip),
	    ifname, inet_ntoa(first));
	syslog(LOG_INFO, "... %s, lease %us", inet_ntoa(last), leasetime);
	load_leases();
	save_leases();

	for (;;) {
		struct iovec iov = { &q, sizeof(q) };
		char cbuf[128];
		struct msghdr mh = { .msg_iov = &iov, .msg_iovlen = 1,
		    .msg_control = cbuf, .msg_controllen = sizeof(cbuf) };
		struct cmsghdr *cm;
		unsigned int rcvif = 0;

		n = recvmsg(usock, &mh, 0);
		if (n < 0) {
			if (errno != EINTR)
				syslog(LOG_ERR, "recv: %m");
			continue;
		}
		for (cm = CMSG_FIRSTHDR(&mh); cm != NULL;
		    cm = CMSG_NXTHDR(&mh, cm))
			if (cm->cmsg_level == IPPROTO_IP &&
			    cm->cmsg_type == IP_RECVIF)
				rcvif = ((struct sockaddr_dl *)(void *)
				    CMSG_DATA(cm))->sdl_index;
		if (rcvif != 0 && myindex != 0 && rcvif != myindex)
			continue;
		handle(&q, n);
	}
}
