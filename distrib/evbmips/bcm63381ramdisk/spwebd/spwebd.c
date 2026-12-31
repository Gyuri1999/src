/*	$NetBSD$	*/

/*
 * spwebd: small web dashboard for the Speedport NetBSD router.
 *
 * Serves one page (/etc/spwebd.html) and a JSON API on the LAN address:
 *
 *	GET  /api/status	system, ports, WAN, traffic, DHCP clients, settings
 *	POST /api/key		set the panel password (first time: no key needed)
 *	POST /api/dhcp		on, first, last, lease
 *	POST /api/wanport	port (-1..3)
 *	POST /api/lan1		mask: LAN ports of the second LAN (Internet from Wi-Fi)
 *	POST /api/passports	mask: LAN ports switched only among themselves
 *	POST /api/wifi		on, ssid, chan, psk (empty: keep the stored one),
 *				mode (ap, client), upssid, uppsk: the network to join
 *	POST /api/mqtt		on, host, port, user, pass (empty: keep the stored one)
 *	POST /api/block		list (one name per line)
 *	POST /api/label		what goes on the label: factory name and
 *				passwords (made the first time, or with new=yes;
 *				psk, key: these instead)
 *	POST /api/setup		the questions of the first start are done
 *	POST /api/factory	settings away, restart as from the factory
 *	POST /api/reboot
 *
 * Every API call needs the header X-Panel-Key with the password from
 * /etc/spwebd.key (compared in constant time); POSTs also need
 * X-Requested-With, so another web site cannot send them from a browser.
 * The Host header must name this router, against DNS rebinding.
 * Until a password is set, /api/status only reports {"setup":true}.
 *
 * Settings are kept in /etc/router.conf (shell variables) and applied with
 * "sh /etc/rc.router <part>".  One request at a time, Connection: close.
 *
 * usage: spwebd [-f] [-a addr] [-c router.conf] [-k keyfile] [-p page]
 *        spwebd -S | -L   settings as one file to stdout, from stdin
 *        spwebd -W | -R   settings into the flash, out of the flash
 *        spwebd -F        factory name and passwords (label) into /etc
 *        spwebd -X        settings out of the flash, and restart
 */

#include <sys/types.h>
#include <sys/param.h>
#include <sys/ioctl.h>
#include <sys/reboot.h>
#include <sys/sched.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/wait.h>

#include <net/if.h>
#include <net/if_dl.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <net80211/ieee80211.h>
#include <net80211/ieee80211_ioctl.h>
#include <uvm/uvm_extern.h>

#include <ctype.h>
#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <netdb.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#define MAXREQ		65536	/* header + body */
#define MAXKV		96
#define BLOCKFILE	"/etc/spdnsd.block"
#define LEASEFILE	"/tmp/dhcpd.leases"
#define WANSTATE	"/tmp/wan.state"
#define RESOLV		"/etc/resolv.conf"

static const char *listen_addr = "192.168.1.1";
static const char *conffile = "/etc/router.conf";
/* "saved" or "error": the settings and the flash (see flash_save) */
#define FLASH_STATE	"/tmp/flash.state"
#define CFG_MAXFILE	32768
static const char *keyfile = "/etc/spwebd.key";
static const char *pskfile = "/etc/wifi.psk";
static const char *mqttpass = "/etc/mqtt.pass";
static const char *upconf = "/etc/wpa_up.conf";	/* for wpa_supplicant */
static const char *upssidfile = "/etc/wifi_up.ssid";
#define MQTTSTATE	"/tmp/spmqtt.state"
static const char *pagefile = "/etc/spwebd.html";
static char myname[MAXHOSTNAMELEN];

/* growing output buffer */
struct buf {
	char	*p;
	size_t	len, cap;
};

static void
bput(struct buf *b, const char *s, size_t n)
{
	if (b->len + n + 1 > b->cap) {
		size_t c = b->cap ? b->cap : 4096;
		while (c < b->len + n + 1)
			c *= 2;
		char *np = realloc(b->p, c);
		if (np == NULL)
			return;
		b->p = np;
		b->cap = c;
	}
	memcpy(b->p + b->len, s, n);
	b->len += n;
	b->p[b->len] = '\0';
}

static void __printflike(2, 3)
bprintf(struct buf *b, const char *fmt, ...)
{
	char tmp[512];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
	va_end(ap);
	if (n > 0)
		bput(b, tmp, MIN((size_t)n, sizeof(tmp) - 1));
}

/* JSON string literal */
static void
bstr(struct buf *b, const char *s)
{
	char e[8];

	bput(b, "\"", 1);
	for (; s != NULL && *s; s++) {
		u_char c = (u_char)*s;
		if (c == '"' || c == '\\') {
			e[0] = '\\';
			e[1] = (char)c;
			bput(b, e, 2);
		} else if (c < 0x20) {
			snprintf(e, sizeof(e), "\\u%04x", c);
			bput(b, e, 6);
		} else
			bput(b, s, 1);
	}
	bput(b, "\"", 1);
}

/* "name":"value", */
static void
bkv(struct buf *b, const char *k, const char *v)
{
	bstr(b, k);
	bput(b, ":", 1);
	bstr(b, v);
	bput(b, ",", 1);
}

static void
bend(struct buf *b, char close)
{
	if (b->len > 0 && b->p[b->len - 1] == ',')
		b->p[b->len - 1] = close;
	else
		bput(b, &close, 1);
}

static char *
readfile(const char *path, size_t max)
{
	struct buf b = { NULL, 0, 0 };
	char tmp[1024];
	ssize_t n;
	int fd;

	if ((fd = open(path, O_RDONLY | O_CLOEXEC)) < 0)
		return NULL;
	while (b.len < max && (n = read(fd, tmp, sizeof(tmp))) > 0)
		bput(&b, tmp, (size_t)n);
	close(fd);
	if (b.p == NULL)
		b.p = strdup("");
	return b.p;
}

static bool
writefile(const char *path, const char *data, mode_t mode)
{
	char tmp[PATH_MAX];
	size_t len = strlen(data);
	int fd;

	snprintf(tmp, sizeof(tmp), "%s.new", path);
	if ((fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, mode)) < 0)
		return false;
	if (write(fd, data, len) != (ssize_t)len) {
		close(fd);
		unlink(tmp);
		return false;
	}
	close(fd);
	return rename(tmp, path) == 0;
}

/* ---- key=value lists: router.conf, wan.state, form bodies ---- */

struct kv {
	int	n;
	char	*k[MAXKV], *v[MAXKV];
};

static const char *
kv_get(const struct kv *kv, const char *k)
{
	for (int i = 0; i < kv->n; i++)
		if (strcmp(kv->k[i], k) == 0)
			return kv->v[i];
	return NULL;
}

static void
kv_set(struct kv *kv, const char *k, const char *v)
{
	for (int i = 0; i < kv->n; i++)
		if (strcmp(kv->k[i], k) == 0) {
			free(kv->v[i]);
			kv->v[i] = strdup(v);
			return;
		}
	if (kv->n < MAXKV) {
		kv->k[kv->n] = strdup(k);
		kv->v[kv->n++] = strdup(v);
	}
}

static void
kv_free(struct kv *kv)
{
	for (int i = 0; i < kv->n; i++) {
		free(kv->k[i]);
		free(kv->v[i]);
	}
	kv->n = 0;
}

/* NAME=value lines; # comments, optional quotes */
static void
kv_load(struct kv *kv, const char *path)
{
	char *data, *line, *next, *eq, *v;
	size_t l;

	if ((data = readfile(path, 8192)) == NULL)
		return;
	for (line = data; line != NULL; line = next) {
		if ((next = strchr(line, '\n')) != NULL)
			*next++ = '\0';
		while (isspace((u_char)*line))
			line++;
		if (*line == '#' || (eq = strchr(line, '=')) == NULL)
			continue;
		*eq = '\0';
		v = eq + 1;
		l = strlen(v);
		while (l > 0 && isspace((u_char)v[l - 1]))
			v[--l] = '\0';
		if (l >= 2 && (v[0] == '"' || v[0] == '\'') && v[l - 1] == v[0]) {
			v[l - 1] = '\0';
			v++;
		}
		kv_set(kv, line, v);
	}
	free(data);
}

static int
hexval(int c)
{
	if (isdigit(c))
		return c - '0';
	c = tolower(c);
	return c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

/* application/x-www-form-urlencoded, decoded in place */
static void
kv_form(struct kv *kv, char *s)
{
	char *pair, *next, *eq, *r, *w;

	for (pair = s; pair != NULL && *pair; pair = next) {
		if ((next = strchr(pair, '&')) != NULL)
			*next++ = '\0';
		for (r = w = pair; *r; r++) {
			if (*r == '+')
				*w++ = ' ';
			else if (*r == '%' && hexval((u_char)r[1]) >= 0 &&
			    hexval((u_char)r[2]) >= 0) {
				*w++ = (char)(hexval((u_char)r[1]) * 16 +
				    hexval((u_char)r[2]));
				r += 2;
			} else
				*w++ = *r;
		}
		*w = '\0';
		if ((eq = strchr(pair, '=')) == NULL)
			continue;
		*eq = '\0';
		kv_set(kv, pair, eq + 1);
	}
}

static bool
conf_save(const struct kv *kv)
{
	struct buf b = { NULL, 0, 0 };
	bool ok;

	bprintf(&b, "# Router settings, written by spwebd.\n"
	    "# Lives in RAM until the image can store it in flash.\n");
	/* the file is read by sh: quote a value that has a space */
	for (int i = 0; i < kv->n; i++)
		bprintf(&b, strchr(kv->v[i], ' ') != NULL ? "%s='%s'\n" :
		    "%s=%s\n", kv->k[i], kv->v[i]);
	ok = b.p != NULL && writefile(conffile, b.p, 0644);
	free(b.p);
	return ok;
}

/* ---- status ---- */

static void
status_system(struct buf *b)
{
	struct timeval boot;
	struct uvmexp_sysctl u;
	static uint64_t pcp[CPUSTATES];
	uint64_t cp[CPUSTATES], tot = 0;
	uint64_t physmem = 0;
	double la[3];
	char s[64];
	size_t len;

	bprintf(b, "\"system\":{");
	bkv(b, "hostname", myname);
	len = sizeof(s);
	if (sysctlbyname("kern.osrelease", s, &len, NULL, 0) == 0)
		bkv(b, "release", s);
	len = sizeof(s);
	if (sysctlbyname("hw.model", s, &len, NULL, 0) == 0)
		bkv(b, "cpu", s);
	len = sizeof(boot);
	if (sysctlbyname("kern.boottime", &boot, &len, NULL, 0) == 0)
		bprintf(b, "\"uptime\":%lld,",
		    (long long)(time(NULL) - boot.tv_sec));
	if (getloadavg(la, 3) == 3)
		bprintf(b, "\"load\":[%.2f,%.2f,%.2f],", la[0], la[1], la[2]);
	len = sizeof(physmem);
	sysctlbyname("hw.physmem64", &physmem, &len, NULL, 0);
	len = sizeof(u);
	if (sysctlbyname("vm.uvmexp2", &u, &len, NULL, 0) == 0)
		bprintf(b, "\"mem\":{\"total\":%llu,\"free\":%llu,"
		    "\"file\":%llu},", (unsigned long long)physmem,
		    (unsigned long long)(u.free * u.pagesize),
		    (unsigned long long)(u.filepages * u.pagesize));
	len = sizeof(cp);
	if (sysctlbyname("kern.cp_time", cp, &len, NULL, 0) == 0) {
		for (int i = 0; i < CPUSTATES; i++)
			tot += cp[i] - pcp[i];
		if (tot > 0)
			bprintf(b, "\"cpu_busy\":%.1f,", 100.0 *
			    (double)(tot - (cp[CP_IDLE] - pcp[CP_IDLE])) /
			    (double)tot);
		memcpy(pcp, cp, sizeof(pcp));
	}
	bprintf(b, "\"now\":%lld", (long long)time(NULL));
	bput(b, "},", 2);
}

static void
status_ifs(struct buf *b)
{
	struct ifaddrs *ifa, *i;
	char addr[INET_ADDRSTRLEN], mask[INET_ADDRSTRLEN];

	if (getifaddrs(&ifa) < 0)
		return;
	bprintf(b, "\"ifs\":{");
	for (i = ifa; i != NULL; i = i->ifa_next) {
		if (i->ifa_addr == NULL || i->ifa_addr->sa_family != AF_LINK ||
		    (i->ifa_flags & IFF_LOOPBACK) || i->ifa_data == NULL)
			continue;
		const struct if_data *d = i->ifa_data;
		const struct sockaddr_dl *sdl = (void *)i->ifa_addr;
		const u_char *m = (const u_char *)CLLADDR(sdl);
		bstr(b, i->ifa_name);
		bprintf(b, ":{\"up\":%s,\"link\":%s,\"rx\":%llu,\"tx\":%llu,"
		    "\"rxp\":%llu,\"txp\":%llu,\"err\":%llu,",
		    (i->ifa_flags & IFF_UP) ? "true" : "false",
		    d->ifi_link_state == LINK_STATE_UP ? "true" : "false",
		    (unsigned long long)d->ifi_ibytes,
		    (unsigned long long)d->ifi_obytes,
		    (unsigned long long)d->ifi_ipackets,
		    (unsigned long long)d->ifi_opackets,
		    (unsigned long long)(d->ifi_ierrors + d->ifi_oerrors));
		if (sdl->sdl_alen == 6)
			bprintf(b, "\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",",
			    m[0], m[1], m[2], m[3], m[4], m[5]);
		/* first IPv4 address of the same interface */
		for (struct ifaddrs *j = ifa; j != NULL; j = j->ifa_next) {
			if (j->ifa_addr == NULL ||
			    j->ifa_addr->sa_family != AF_INET ||
			    strcmp(j->ifa_name, i->ifa_name) != 0)
				continue;
			inet_ntop(AF_INET,
			    &((struct sockaddr_in *)(void *)j->ifa_addr)->sin_addr,
			    addr, sizeof(addr));
			bkv(b, "ip", addr);
			if (j->ifa_netmask != NULL) {
				inet_ntop(AF_INET, &((struct sockaddr_in *)
				    (void *)j->ifa_netmask)->sin_addr,
				    mask, sizeof(mask));
				bkv(b, "mask", mask);
			}
			break;
		}
		bend(b, '}');
		bput(b, ",", 1);
	}
	freeifaddrs(ifa);
	bend(b, '}');
	bput(b, ",", 1);
}

static void
status_ports(struct buf *b)
{
	char s[64];
	size_t len = sizeof(s);
	int wan = -1;

	if (sysctlbyname("hw.bcmeth0.ports", s, &len, NULL, 0) == 0)
		bkv(b, "ports", s);
	len = sizeof(wan);
	if (sysctlbyname("hw.bcmeth0.wan_port", &wan, &len, NULL, 0) == 0)
		bprintf(b, "\"wan_port\":%d,", wan);
	len = sizeof(wan);
	if (sysctlbyname("hw.bcmeth0.lan1_ports", &wan, &len, NULL, 0) == 0)
		bprintf(b, "\"lan1_ports\":%d,", wan);
	len = sizeof(wan);
	if (sysctlbyname("hw.bcmeth0.pass_ports", &wan, &len, NULL, 0) == 0)
		bprintf(b, "\"pass_ports\":%d,", wan);
	len = sizeof(wan);
	if (sysctlbyname("hw.bcmeth0.mirror_ports", &wan, &len, NULL, 0) == 0)
		bprintf(b, "\"mirror_ports\":%d,", wan);
	len = sizeof(wan);
	if (sysctlbyname("hw.bcmeth0.mirror_to", &wan, &len, NULL, 0) == 0)
		bprintf(b, "\"mirror_to\":%d,", wan);
}

static void
status_file_kv(struct buf *b, const char *name, const char *path)
{
	struct kv kv = { 0 };

	kv_load(&kv, path);
	bstr(b, name);
	bput(b, ":{", 2);
	for (int i = 0; i < kv.n; i++)
		if (strcmp(kv.k[i], "WIFI_PSK") != 0)	/* never sent */
			bkv(b, kv.k[i], kv.v[i]);
	bend(b, '}');
	bput(b, ",", 1);
	kv_free(&kv);
}

/* Wi-Fi: is a passphrase stored, is the access point running */
/* bytes per LAN device, counted by the kernel (hw.ifgw.acct) */
static void
status_acct(struct buf *b)
{
	struct {
		uint32_t addr, last;
		uint64_t rx, tx;
	} t[64];
	size_t len = sizeof(t), i;
	char ip[INET_ADDRSTRLEN];
	struct timespec up;
	struct in_addr a;

	clock_gettime(CLOCK_MONOTONIC, &up);
	if (sysctlbyname("hw.ifgw.acct", t, &len, NULL, 0) != 0)
		return;
	bprintf(b, "\"acct\":[");
	for (i = 0; i < len / sizeof(t[0]); i++) {
		if (t[i].addr == 0)
			continue;
		a.s_addr = t[i].addr;
		if (inet_ntop(AF_INET, &a, ip, sizeof(ip)) == NULL)
			continue;
		bprintf(b, "{\"ip\":\"%s\",\"rx\":%llu,\"tx\":%llu,"
		    "\"idle\":%lld},", ip,
		    (unsigned long long)t[i].rx, (unsigned long long)t[i].tx,
		    (long long)(up.tv_sec - (time_t)t[i].last));
	}
	bend(b, ']');
	bput(b, ",", 1);
}

static bool
printable(const char *s, size_t min, size_t max)
{
	size_t l = strlen(s);

	if (l < min || l > max)
		return false;
	for (; *s; s++)
		if ((u_char)*s < 0x20 || (u_char)*s > 0x7e)
			return false;
	return true;
}

/*
 * The networks the Wi-Fi may join, in wpa_up.conf: wpa_supplicant takes the
 * one with the highest priority of those in range, the last one chosen in
 * the dashboard.  Its name is also in wifi_up.ssid.
 */
#define MAXUPNET	8

struct upnet {
	char	ssid[33];
	char	psk[64];
};

static int
upnets_load(struct upnet *t)
{
	char *f = readfile(upconf, 8192), *l, *next, *e;
	int n = 0;

	if (f == NULL)
		return 0;
	memset(t, 0, MAXUPNET * sizeof(*t));
	for (l = f; l != NULL && n < MAXUPNET; l = next) {
		if ((next = strchr(l, '\n')) != NULL)
			*next++ = '\0';
		while (*l == '\t' || *l == ' ')
			l++;
		if (strncmp(l, "ssid=", 5) == 0) {
			u_int c;
			int i = 0;

			for (l += 5; i < 32 && sscanf(l, "%2x", &c) == 1 &&
			    l[1] != '\0'; l += 2)
				t[n].ssid[i++] = (char)c;
			t[n].ssid[i] = '\0';
		} else if (strncmp(l, "psk=\"", 5) == 0 &&
		    (e = strrchr(l + 5, '"')) != NULL) {
			*e = '\0';
			strlcpy(t[n].psk, l + 5, sizeof(t[n].psk));
		} else if (*l == '}') {
			if (t[n].ssid[0] != '\0' && t[n].psk[0] != '\0')
				n++;
			else
				memset(&t[n], 0, sizeof(t[n]));
		}
	}
	explicit_memset(f, 0, strlen(f));
	free(f);
	return n;
}

static bool
upnets_save(const struct upnet *t, int n)
{
	struct buf b = { NULL, 0, 0 };
	char name[40];
	bool ok;

	if (n == 0) {
		unlink(upssidfile);
		return unlink(upconf) == 0 || errno == ENOENT;
	}
	for (int i = 0; i < n; i++) {
		bprintf(&b, "network={\n\tssid=");
		for (const char *p = t[i].ssid; *p; p++)
			bprintf(&b, "%02x", (u_char)*p);
		bprintf(&b, "\n\tscan_ssid=1\n\tkey_mgmt=WPA-PSK\n"
		    "\tproto=RSN\n\tpsk=\"%s\"\n\tpriority=%d\n}\n",
		    t[i].psk, n - i);
	}
	snprintf(name, sizeof(name), "%s\n", t[0].ssid);
	ok = b.p != NULL && writefile(upconf, b.p, 0600) &&
	    writefile(upssidfile, name, 0644);
	free(b.p);
	return ok;
}

static int
upnets_find(const struct upnet *t, int n, const char *ssid)
{

	for (int i = 0; i < n; i++)
		if (strcmp(t[i].ssid, ssid) == 0)
			return i;
	return -1;
}

static void
status_wifi(struct buf *b)
{
	char *up = readfile(upssidfile, 64), *ul = readfile("/tmp/uplink", 32);

	if (up != NULL)
		up[strcspn(up, "\n")] = '\0';
	if (ul != NULL)
		ul[strcspn(ul, "\n")] = '\0';
	bprintf(b, "\"wifi_psk\":%s,\"wifi_up\":%s,\"wifi_client\":%s,",
	    access(pskfile, F_OK) == 0 ? "true" : "false",
	    access("/var/run/hostapd.pid", F_OK) == 0 ? "true" : "false",
	    access("/var/run/wpa_supplicant.pid", F_OK) == 0 ? "true" : "false");
	bprintf(b, "\"wifi_fallback\":%s,",
	    access("/tmp/wifi.fallback", F_OK) == 0 ? "true" : "false");
	/* the network to join (never its passphrase), the Internet interface */
	bkv(b, "wifi_upssid", up != NULL && access(upconf, F_OK) == 0 ? up : "");
	bkv(b, "uplink", ul != NULL && *ul != '\0' ? ul : "wan0");
	/* the one it is on, and all it knows */
	{
		struct ieee80211_nwid nw;
		struct ifreq ifr;
		struct upnet t[MAXUPNET];
		char now[IEEE80211_NWID_LEN + 1] = "";
		int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0), n;

		memset(&ifr, 0, sizeof(ifr));
		memset(&nw, 0, sizeof(nw));
		strlcpy(ifr.ifr_name, "bnw0", sizeof(ifr.ifr_name));
		ifr.ifr_data = (void *)&nw;
		if (s >= 0 && ioctl(s, SIOCG80211NWID, &ifr) == 0 &&
		    nw.i_len <= IEEE80211_NWID_LEN) {
			memcpy(now, nw.i_nwid, nw.i_len);
			now[nw.i_len] = '\0';
		}
		if (s >= 0)
			close(s);
		if (printable(now, 1, 32))
			bkv(b, "wifi_now", now);
		n = upnets_load(t);
		bprintf(b, "\"wifi_nets\":[");
		for (int i = 0; i < n; i++) {
			bstr(b, t[i].ssid);
			bput(b, ",", 1);
		}
		explicit_memset(t, 0, sizeof(t));
		bend(b, ']');
		bput(b, ",", 1);
	}
	free(up);
	free(ul);
}

/* what spmqtt said last, and whether a broker password is stored */
static void
status_mqtt(struct buf *b)
{
	char *st = readfile(MQTTSTATE, 256);

	if (st != NULL)
		st[strcspn(st, "\n")] = '\0';
	bprintf(b, "\"mqtt_pass\":%s,\"mqtt_up\":%s,",
	    access(mqttpass, F_OK) == 0 ? "true" : "false",
	    access("/var/run/spmqtt.pid", F_OK) == 0 ? "true" : "false");
	bkv(b, "mqtt_state", st != NULL ? st : "");
	free(st);
}

static void
status_dns(struct buf *b)
{
	char *r = readfile(RESOLV, 4096), *line, *next, ns[64];

	bprintf(b, "\"dns\":[");
	for (line = r; line != NULL; line = next) {
		if ((next = strchr(line, '\n')) != NULL)
			*next++ = '\0';
		if (sscanf(line, "nameserver %63s", ns) == 1) {
			bstr(b, ns);
			bput(b, ",", 1);
		}
	}
	free(r);
	bend(b, ']');
	bput(b, ",", 1);
}

/* lease file: "mac ip secs-left [host]" per line, secs relative to mtime */
static void
status_leases(struct buf *b)
{
	struct stat st;
	char *data = readfile(LEASEFILE, 32768), *line, *next;
	char mac[32], ip[32], host[80];
	long left;
	int n;

	bprintf(b, "\"leases\":[");
	if (data != NULL && stat(LEASEFILE, &st) == 0) {
		for (line = data; line != NULL; line = next) {
			if ((next = strchr(line, '\n')) != NULL)
				*next++ = '\0';
			host[0] = '\0';
			n = sscanf(line, "%31s %31s %ld %79s", mac, ip, &left,
			    host);
			if (n < 3)
				continue;
			left -= (long)(time(NULL) - st.st_mtime);
			if (left <= 0)
				continue;
			bput(b, "{", 1);
			bkv(b, "mac", mac);
			bkv(b, "ip", ip);
			bkv(b, "host", host);
			bprintf(b, "\"left\":%ld},", left);
		}
	}
	free(data);
	bend(b, ']');
	bput(b, ",", 1);
}

static void
status_block(struct buf *b)
{
	char *data = readfile(BLOCKFILE, 65536);

	bkv(b, "block", data != NULL ? data : "");
	free(data);
}

/* ---- HTTP ---- */

struct req {
	char	*method, *path;
	char	*host, *key, *xrw;
	char	*body;
	size_t	bodylen;
};

/* the request being answered, for the log line written by reply() */
static const char *cur_method, *cur_path;

/* the request may have changed settings: save them when it is done */
static bool cfg_changed;

/*
 * One line per request on stderr (rc.router sends it to /tmp/spwebd.log):
 * time, method, path, status.  Never the body or the key.  The status
 * polls that succeed are left out, the page asks every few seconds.
 */
static void
logreq(int code)
{
	char path[65];
	time_t now = time(NULL);
	struct tm tm;
	size_t i;

	if (cur_method == NULL || cur_path == NULL)
		return;
	if (code == 200 && strcmp(cur_method, "GET") == 0 &&
	    strcmp(cur_path, "/api/status") == 0)
		return;
	for (i = 0; i < sizeof(path) - 1 && cur_path[i] != '\0'; i++)
		path[i] = isprint((u_char)cur_path[i]) ? cur_path[i] : '?';
	path[i] = '\0';
	localtime_r(&now, &tm);
	fprintf(stderr, "%02d:%02d:%02d %.8s %s %d\n", tm.tm_hour, tm.tm_min,
	    tm.tm_sec, cur_method, path, code);
	cur_method = cur_path = NULL;
}

static void
reply(int fd, int code, const char *type, const char *body, size_t len)
{
	struct buf h = { NULL, 0, 0 };
	const char *msg;

	logreq(code);

	switch (code) {
	case 200: msg = "OK"; break;
	case 400: msg = "Bad Request"; break;
	case 401: msg = "Unauthorized"; break;
	case 403: msg = "Forbidden"; break;
	case 404: msg = "Not Found"; break;
	case 405: msg = "Method Not Allowed"; break;
	case 413: msg = "Payload Too Large"; break;
	default: msg = "Internal Server Error"; break;
	}
	bprintf(&h, "HTTP/1.0 %d %s\r\nContent-Type: %s\r\n"
	    "Content-Length: %zu\r\nConnection: close\r\n"
	    "Cache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n"
	    "X-Frame-Options: DENY\r\n"
	    "Content-Security-Policy: default-src 'self'; "
	    "style-src 'unsafe-inline'; script-src 'unsafe-inline'; "
	    /* the page fetches ready-made block lists from there */
	    "connect-src 'self' https://raw.githubusercontent.com\r\n\r\n",
	    code, msg, type, len);
	if (h.p != NULL) {
		(void)write(fd, h.p, h.len);
		size_t off = 0;
		while (off < len) {
			ssize_t n = write(fd, body + off, len - off);
			if (n <= 0)
				break;
			off += (size_t)n;
		}
	}
	free(h.p);
}

static void
reply_json(int fd, int code, const char *json)
{
	reply(fd, code, "application/json; charset=utf-8", json, strlen(json));
}

static void
reply_err(int fd, int code, const char *what)
{
	struct buf b = { NULL, 0, 0 };

	bput(&b, "{", 1);
	bkv(&b, "error", what);
	bend(&b, '}');
	reply_json(fd, code, b.p != NULL ? b.p : "{}");
	free(b.p);
}

/* Host header must be our address or name (port 80 optional) */
static bool
host_ok(const char *h)
{
	char name[MAXHOSTNAMELEN + 8], fq[MAXHOSTNAMELEN + 8];
	const char *dom;
	size_t l;
	struct kv conf = { 0 };
	bool ok;

	if (h == NULL)
		return false;
	strlcpy(name, h, sizeof(name));
	l = strlen(name);
	if (l > 3 && strcmp(name + l - 3, ":80") == 0)
		name[l - 3] = '\0';
	for (char *p = name; *p; p++)
		*p = (char)tolower((u_char)*p);
	kv_load(&conf, conffile);
	dom = kv_get(&conf, "DOMAIN");
	snprintf(fq, sizeof(fq), "%s.%s", myname, dom != NULL ? dom : "lan");
	ok = strcmp(name, listen_addr) == 0 || strcmp(name, myname) == 0 ||
	    strcmp(name, fq) == 0;
	kv_free(&conf);
	return ok;
}

static char *
key_load(void)
{
	char *k = readfile(keyfile, 256);
	size_t l;

	if (k == NULL)
		return NULL;
	l = strlen(k);
	while (l > 0 && isspace((u_char)k[l - 1]))
		k[--l] = '\0';
	if (l == 0) {
		free(k);
		return NULL;
	}
	return k;
}

static bool
key_eq(const char *a, const char *b)
{
	size_t la = strlen(a), lb = strlen(b), n = MAX(la, lb);
	u_char d = la != lb;

	for (size_t i = 0; i < n; i++)
		d |= (u_char)(i < la ? a[i] : 0) ^ (u_char)(i < lb ? b[i] : 0);
	return d == 0;
}

static bool
valid_ip(const char *s, struct in_addr *a)
{
	return s != NULL && inet_pton(AF_INET, s, a) == 1;
}

static bool
num(const char *s, long lo, long hi, long *v)
{
	char *e;

	if (s == NULL || *s == '\0')
		return false;
	errno = 0;
	*v = strtol(s, &e, 10);
	return errno == 0 && *e == '\0' && *v >= lo && *v <= hi;
}

static int
run_rc(const char *part)
{
	char cmd[64];

	snprintf(cmd, sizeof(cmd), "/bin/sh /etc/rc.router %s", part);
	return system(cmd);
}

static void	status_adblock(struct buf *);
static void	status_tables(struct buf *);
static void	status_vpn(struct buf *);
static void	status_devices(struct buf *);

static void
api_status(int fd, bool setup)
{
	struct buf b = { NULL, 0, 0 };

	bput(&b, "{", 1);
	if (setup) {
		bprintf(&b, "\"setup\":true,");
		bkv(&b, "hostname", myname);
	} else {
		/* rc.router: do not take the Wi-Fi away from somebody here */
		int sfd = open("/tmp/panel.seen", O_WRONLY | O_CREAT | O_CLOEXEC,
		    0600);

		if (sfd >= 0)
			close(sfd);
		status_system(&b);
		status_ifs(&b);
		status_ports(&b);
		status_file_kv(&b, "wan", WANSTATE);
		status_file_kv(&b, "wan2", "/tmp/wan2.state");
		status_dns(&b);
		status_leases(&b);
		status_acct(&b);
		status_file_kv(&b, "conf", conffile);
		status_wifi(&b);
		status_mqtt(&b);
		status_block(&b);
		status_adblock(&b);
		status_tables(&b);
		status_vpn(&b);
		status_devices(&b);
		{
			char *fs = readfile(FLASH_STATE, 16);

			if (fs != NULL && fs[0] != '\0') {
				fs[strcspn(fs, "\n")] = '\0';
				bkv(&b, "flash", fs);
			}
			free(fs);
		}
	}
	bend(&b, '}');
	if (b.p == NULL)
		reply_err(fd, 500, "nomem");
	else
		reply_json(fd, 200, b.p);
	free(b.p);
}

/*
 * For a small display on the LAN, without the password: whether things
 * work, counters, no names, addresses or settings.  Off unless SCREEN_ON.
 *
 *	inet	0 no uplink, 1 uplink but no answer from the Internet, 2 works
 *	wifi	0 off, 1 on the air or joined, 2 searching, 3 own access
 *		point because the other network was not found
 *	rx, tx	bytes on the uplink; the display makes speeds of them
 *	upd	progress of an update, or -1
 */
static void
api_screen(int fd)
{
	struct buf b = { NULL, 0, 0 };
	struct kv conf = { 0 }, wan = { 0 }, upd = { 0 };
	struct ifaddrs *ifa, *i;
	struct timeval boot;
	struct uvmexp_sysctl u;
	static uint64_t pcp[CPUSTATES];
	uint64_t cp[CPUSTATES], tot = 0;
	unsigned long long rx = 0, tx = 0;
	const bool client = access("/var/run/wpa_supplicant.pid", F_OK) == 0;
	const bool ap = access("/var/run/hostapd.pid", F_OK) == 0;
	const bool fb = access("/tmp/wifi.fallback", F_OK) == 0;
	bool link = false, joined = false, up;
	char *ul = readfile("/tmp/uplink", 32), *w, *leases, *line, *next;
	char name[16] = "wan0", ver[256] = "";
	const char *s;
	struct stat st;
	int n = 0, inet;
	long left;
	size_t len;

	kv_load(&conf, conffile);
	s = kv_get(&conf, "SCREEN_ON");
	if (s == NULL || strcmp(s, "yes") != 0) {
		kv_free(&conf);
		free(ul);
		reply_err(fd, 404, "off");
		return;
	}
	kv_free(&conf);
	if (ul != NULL && strncmp(ul, "bnw0", 4) == 0)
		strlcpy(name, "bnw0", sizeof(name));
	free(ul);
	if (getifaddrs(&ifa) == 0) {
		for (i = ifa; i != NULL; i = i->ifa_next) {
			const struct if_data *d = i->ifa_data;

			if (i->ifa_addr == NULL || d == NULL ||
			    i->ifa_addr->sa_family != AF_LINK)
				continue;
			if (strcmp(i->ifa_name, "bnw0") == 0)
				joined = client &&
				    d->ifi_link_state == LINK_STATE_UP;
			if (strcmp(i->ifa_name, name) != 0)
				continue;
			link = d->ifi_link_state == LINK_STATE_UP;
			rx = d->ifi_ibytes;
			tx = d->ifi_obytes;
		}
		freeifaddrs(ifa);
	}
	kv_load(&wan, WANSTATE);
	s = kv_get(&wan, "state");
	up = link && s != NULL && strcmp(s, "up") == 0;
	kv_free(&wan);
	w = readfile("/tmp/watch.json", 256);
	inet = !up ? 0 : w != NULL && strstr(w, "\"down\":true") != NULL ?
	    1 : 2;
	free(w);

	leases = readfile(LEASEFILE, 32768);
	if (leases != NULL && stat(LEASEFILE, &st) == 0)
		for (line = leases; line != NULL; line = next) {
			if ((next = strchr(line, '\n')) != NULL)
				*next++ = '\0';
			if (sscanf(line, "%*s %*s %ld", &left) == 1 &&
			    left > (long)(time(NULL) - st.st_mtime))
				n++;
		}
	free(leases);

	bprintf(&b, "{\"v\":1,\"inet\":%d,\"wifi\":%d,\"clients\":%d,"
	    "\"rx\":%llu,\"tx\":%llu,", inet,
	    fb ? 3 : client && !joined ? 2 : ap || client ? 1 : 0, n, rx, tx);
	len = sizeof(boot);
	if (sysctlbyname("kern.boottime", &boot, &len, NULL, 0) == 0)
		bprintf(&b, "\"uptime\":%lld,",
		    (long long)(time(NULL) - boot.tv_sec));
	len = sizeof(u);
	if (sysctlbyname("vm.uvmexp2", &u, &len, NULL, 0) == 0 && u.npages > 0)
		bprintf(&b, "\"mem\":%d,", (int)(100 - (u.free +
		    u.filepages) * 100 / u.npages));
	len = sizeof(cp);
	if (sysctlbyname("kern.cp_time", cp, &len, NULL, 0) == 0) {
		for (int k = 0; k < CPUSTATES; k++)
			tot += cp[k] - pcp[k];
		if (tot > 0)
			bprintf(&b, "\"cpu\":%d,", (int)(100 *
			    (tot - (cp[CP_IDLE] - pcp[CP_IDLE])) / tot));
		memcpy(pcp, cp, sizeof(pcp));
	}
	len = sizeof(ver);
	if (sysctlbyname("kern.version", ver, &len, NULL, 0) == 0 &&
	    (s = strchr(ver, '#')) != NULL)
		bprintf(&b, "\"ver\":%d,", atoi(s + 1));
	kv_load(&upd, "/tmp/update.state");
	s = kv_get(&upd, "step");
	bprintf(&b, "\"upd\":%d}", s != NULL && strcmp(s, "error") != 0 &&
	    kv_get(&upd, "pct") != NULL ? atoi(kv_get(&upd, "pct")) : -1);
	kv_free(&upd);
	reply_json(fd, 200, b.p != NULL ? b.p : "{}");
	free(b.p);
}

static void
api_dhcp(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	struct in_addr lan, a1, a2;
	const char *on = kv_get(f, "on");
	char range[40];
	long lease;

	kv_load(&conf, conffile);
	if (!valid_ip(kv_get(&conf, "LAN_IP"), &lan) ||
	    !valid_ip(kv_get(f, "first"), &a1) ||
	    !valid_ip(kv_get(f, "last"), &a2) ||
	    !num(kv_get(f, "lease"), 300, 7 * 86400, &lease) ||
	    on == NULL || (strcmp(on, "yes") != 0 && strcmp(on, "no") != 0)) {
		kv_free(&conf);
		reply_err(fd, 400, "invalid");
		return;
	}
	/* same /24 as the LAN, first <= last, not the router itself */
	uint32_t l = ntohl(lan.s_addr), x = ntohl(a1.s_addr),
	    y = ntohl(a2.s_addr);
	if ((x & ~0xffU) != (l & ~0xffU) || (y & ~0xffU) != (l & ~0xffU) ||
	    x > y || (x & 0xff) == 0 || (y & 0xff) == 255 ||
	    (l >= x && l <= y)) {
		kv_free(&conf);
		reply_err(fd, 400, "range");
		return;
	}
	snprintf(range, sizeof(range), "%s-%s", kv_get(f, "first"),
	    kv_get(f, "last"));
	kv_set(&conf, "DHCP_ON", on);
	kv_set(&conf, "DHCP_RANGE", range);
	snprintf(range, sizeof(range), "%ld", lease);
	kv_set(&conf, "DHCP_LEASE", range);
	if (!conf_save(&conf)) {
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	run_rc("dhcp");
	reply_json(fd, 200, "{\"saved\":true}");
}

static void
api_wanport(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	long port;
	int p;
	char s[8];

	if (!num(kv_get(f, "port"), -1, 3, &port)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	p = (int)port;
	if (sysctlbyname("hw.bcmeth0.wan_port", NULL, NULL, &p,
	    sizeof(p)) < 0) {
		reply_err(fd, 500, "sysctl");
		return;
	}
	kv_load(&conf, conffile);
	snprintf(s, sizeof(s), "%d", p);
	kv_set(&conf, "WAN_PORT", s);
	conf_save(&conf);
	kv_free(&conf);
	reply_json(fd, 200, "{\"saved\":true}");
}

/*
 * Wi-Fi access point.  The network name goes into router.conf, which sh
 * reads, and into hostapd.conf, so it is limited to letters, digits,
 * space, '-', '_' and '.'.  The passphrase is kept apart in /etc/wifi.psk
 * (mode 600) and is never sent back; printable ASCII, 8 to 63 characters
 * as WPA2 wants.  The panel does not start an open network.
 */
/*
 * The network to join as a client: one wpa_supplicant network block.
 * The name goes in as hex, so nothing in it can break out of the file;
 * a quoted passphrase ends at the last quote of its line.
 */
/* this network first; without a passphrase it must be a known one */
static bool
upconf_save(const char *ssid, const char *psk)
{
	struct upnet t[MAXUPNET + 1], x;
	int n = upnets_load(t), i = upnets_find(t, n, ssid);
	bool ok;

	memset(&x, 0, sizeof(x));
	if (i >= 0)
		x = t[i];
	else if (psk == NULL)
		return false;
	else
		i = n < MAXUPNET ? n++ : n - 1;	/* the oldest goes */
	strlcpy(x.ssid, ssid, sizeof(x.ssid));
	if (psk != NULL)
		strlcpy(x.psk, psk, sizeof(x.psk));
	memmove(&t[1], &t[0], (size_t)i * sizeof(t[0]));
	t[0] = x;
	ok = upnets_save(t, n);
	explicit_memset(t, 0, sizeof(t));
	explicit_memset(&x, 0, sizeof(x));
	return ok;
}

/* forget one of the networks */
static void
api_wifinet(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	struct upnet t[MAXUPNET];
	const char *ssid = kv_get(f, "forget"), *on, *mode;
	int n = upnets_load(t), i;
	bool client, ok;

	i = ssid == NULL ? -1 : upnets_find(t, n, ssid);
	kv_load(&conf, conffile);
	on = kv_get(&conf, "WIFI_ON");
	mode = kv_get(&conf, "WIFI_MODE");
	client = on != NULL && strcmp(on, "yes") == 0 && mode != NULL &&
	    strcmp(mode, "ap") != 0;
	kv_free(&conf);
	if (i < 0 || (client && n == 1)) {
		explicit_memset(t, 0, sizeof(t));
		reply_err(fd, 400, i < 0 ? "invalid" : "lastnet");
		return;
	}
	n--;
	memmove(&t[i], &t[i + 1], (size_t)(n - i) * sizeof(t[0]));
	ok = upnets_save(t, n);
	explicit_memset(t, 0, sizeof(t));
	if (!ok) {
		reply_err(fd, 500, "save");
		return;
	}
	reply_json(fd, 200, "{\"saved\":true}");
	if (client)
		run_rc("wifi on");
}

/*
 * Ports of the second LAN.  rc.router sets the switch, the addresses and
 * the DHCP server, and restarts the Wi-Fi client, which then serves this
 * LAN only.
 */
static void
api_lan1(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	long mask;
	int m, old = 0;
	size_t len = sizeof(old);
	char s[8];

	if (!num(kv_get(f, "mask"), 0, 15, &mask)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	/* let the driver judge the mask, then put the old one back */
	m = (int)mask;
	if (sysctlbyname("hw.bcmeth0.lan1_ports", &old, &len, &m,
	    sizeof(m)) < 0) {
		reply_err(fd, errno == EINVAL ? 400 : 500,
		    errno == EINVAL ? "lan1ports" : "sysctl");
		return;
	}
	kv_load(&conf, conffile);
	snprintf(s, sizeof(s), "%d", m);
	kv_set(&conf, "LAN1_PORTS", s);
	if (!conf_save(&conf)) {
		kv_free(&conf);
		(void)sysctlbyname("hw.bcmeth0.lan1_ports", NULL, NULL, &old,
		    sizeof(old));
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	reply_json(fd, 200, "{\"saved\":true}");
	run_rc("lan1");
}

/*
 * Ports taken away from the router: they are switched among themselves,
 * for a second router and the machines that use it.  The driver refuses
 * a single port and the WAN port.
 */
/*
 * Port mirroring (tap): the traffic of the ports in the mask is copied
 * to a port (0-3), to the router itself (8) or nowhere (-1).
 */
static void
api_mirror(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	long mask, to;
	int m, t, off = -1;
	char s[8];

	if (!num(kv_get(f, "mask"), 0, 15, &mask) ||
	    !num(kv_get(f, "to"), -1, 8, &to) || (to > 3 && to != 8) ||
	    (to >= 0 && to <= 3 && (mask & (1L << to)) != 0) ||
	    (to != -1 && mask == 0)) {
		reply_err(fd, 400, "mirror");
		return;
	}
	m = to == -1 ? 0 : (int)mask;
	t = (int)to;
	/* off first, so that no half-set combination is ever active */
	if (sysctlbyname("hw.bcmeth0.mirror_to", NULL, NULL, &off,
	    sizeof(off)) < 0 ||
	    sysctlbyname("hw.bcmeth0.mirror_ports", NULL, NULL, &m,
	    sizeof(m)) < 0 ||
	    sysctlbyname("hw.bcmeth0.mirror_to", NULL, NULL, &t,
	    sizeof(t)) < 0) {
		reply_err(fd, errno == EINVAL ? 400 : 500,
		    errno == EINVAL ? "mirror" : "sysctl");
		return;
	}
	kv_load(&conf, conffile);
	snprintf(s, sizeof(s), "%d", m);
	kv_set(&conf, "MIRROR_PORTS", s);
	snprintf(s, sizeof(s), "%d", t);
	kv_set(&conf, "MIRROR_TO", s);
	conf_save(&conf);
	kv_free(&conf);
	if (t == 8)
		(void)system("/sbin/ifconfig mon0 up");
	reply_json(fd, 200, "{\"saved\":true}");
}

static void
api_passports(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	long mask;
	int m;
	char s[8];

	if (!num(kv_get(f, "mask"), 0, 15, &mask)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	m = (int)mask;
	if (sysctlbyname("hw.bcmeth0.pass_ports", NULL, NULL, &m,
	    sizeof(m)) < 0) {
		reply_err(fd, errno == EINVAL ? 400 : 500,
		    errno == EINVAL ? "passports" : "sysctl");
		return;
	}
	kv_load(&conf, conffile);
	snprintf(s, sizeof(s), "%d", m);
	kv_set(&conf, "PASS_PORTS", s);
	conf_save(&conf);
	kv_free(&conf);
	reply_json(fd, 200, "{\"saved\":true}");
}

static void
api_wifi(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	const char *on = kv_get(f, "on"), *ssid = kv_get(f, "ssid");
	const char *psk = kv_get(f, "psk"), *p;
	const char *mode = kv_get(f, "mode"), *upssid = kv_get(f, "upssid");
	const char *uppsk = kv_get(f, "uppsk"), *uprate = kv_get(f, "uprate");
	const char *setup = kv_get(f, "setup");
	bool client, repeater;
	char s[8];
	size_t l;
	long chan;

	/* what the page asked for, without the values that are secret */
	if (mode == NULL)
		mode = "ap";
	repeater = strcmp(mode, "repeater") == 0;
	client = repeater || strcmp(mode, "client") == 0;
	fprintf(stderr, "wifi: on=%s mode=%s psk=%s uppsk=%s\n",
	    on == NULL ? "-" : strcmp(on, "yes") == 0 ? "yes" :
	    strcmp(on, "no") == 0 ? "no" : "?",
	    repeater ? "repeater" : client ? "client" : "ap",
	    psk != NULL && *psk != '\0' ? "given" : "none",
	    uppsk != NULL && *uppsk != '\0' ? "given" : "none");
	if (!client && strcmp(mode, "ap") != 0) {
		reply_err(fd, 400, "invalid");
		return;
	}

	if (on == NULL || (strcmp(on, "yes") != 0 && strcmp(on, "no") != 0) ||
	    ssid == NULL || !num(kv_get(f, "chan"), 1, 11, &chan)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	/* highest rate from the other network; not given: as it was */
	if (uprate != NULL && strcmp(uprate, "0") != 0 &&
	    strcmp(uprate, "11") != 0 && strcmp(uprate, "12") != 0 &&
	    strcmp(uprate, "24") != 0 && strcmp(uprate, "36") != 0 &&
	    strcmp(uprate, "48") != 0 && strcmp(uprate, "54") != 0) {
		reply_err(fd, 400, "invalid");
		return;
	}
	l = strlen(ssid);
	if (l == 0 || l > 32 || ssid[0] == ' ' || ssid[l - 1] == ' ') {
		reply_err(fd, 400, "ssid");
		return;
	}
	for (p = ssid; *p; p++)
		if (!isalnum((u_char)*p) && strchr(" -_.", *p) == NULL) {
			reply_err(fd, 400, "ssid");
			return;
		}
	if (psk != NULL && *psk != '\0') {
		l = strlen(psk);
		if (l < 8 || l > 63) {
			reply_err(fd, 400, "psklen");
			return;
		}
		for (p = psk; *p; p++)
			if ((u_char)*p < 0x20 || (u_char)*p > 0x7e) {
				reply_err(fd, 400, "pskchars");
				return;
			}
		struct buf b = { NULL, 0, 0 };
		bprintf(&b, "%s\n", psk);
		if (b.p == NULL || !writefile(pskfile, b.p, 0600)) {
			free(b.p);
			reply_err(fd, 500, "save");
			return;
		}
		free(b.p);
	} else if ((!client || repeater) && strcmp(on, "yes") == 0 &&
	    access(pskfile, F_OK) != 0) {
		reply_err(fd, 400, "nopsk");
		return;
	}
	/* the network to join: a new name needs its passphrase */
	if (upssid != NULL && *upssid != '\0') {
		struct upnet t[MAXUPNET];
		const bool known = upnets_find(t, upnets_load(t), upssid) >= 0;

		explicit_memset(t, 0, sizeof(t));
		if (!printable(upssid, 1, 32)) {
			reply_err(fd, 400, "upssid");
			return;
		}
		if (uppsk != NULL && *uppsk != '\0') {
			if (!printable(uppsk, 8, 63)) {
				reply_err(fd, 400, "psklen");
				return;
			}
			if (!upconf_save(upssid, uppsk)) {
				reply_err(fd, 500, "save");
				return;
			}
		} else if (!known) {
			reply_err(fd, 400, "uppsk");
			return;
		} else if (!upconf_save(upssid, NULL)) {
			reply_err(fd, 500, "save");
			return;
		}
	}
	if (client && strcmp(on, "yes") == 0 && access(upconf, F_OK) != 0) {
		reply_err(fd, 400, "noup");
		return;
	}
	kv_load(&conf, conffile);
	kv_set(&conf, "WIFI_ON", on);
	kv_set(&conf, "WIFI_MODE", repeater ? "repeater" :
	    client ? "client" : "ap");
	if (uprate != NULL)
		kv_set(&conf, "WIFI_UPRATE", uprate);
	kv_set(&conf, "WIFI_SSID", ssid);
	snprintf(s, sizeof(s), "%ld", chan);
	kv_set(&conf, "WIFI_CHAN", s);
	if (setup != NULL && strcmp(setup, "done") == 0)
		kv_set(&conf, "SETUP", "done");
	if (!conf_save(&conf)) {
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	/* answer first: the browser may be on the Wi-Fi that restarts */
	reply_json(fd, 200, "{\"saved\":true}");
	run_rc(strcmp(on, "yes") == 0 ? "wifi on" : "wifi off");
}

static bool	valid_name(const char *);

/*
 * The broker Home Assistant listens to.  The values go to router.conf,
 * which sh reads, so the user name is held to harmless characters; the
 * password goes to its own file and never comes back out.
 */
static void
api_mqtt(int fd, struct kv *f)
{
	struct kv conf = { 0 };
	const char *on = kv_get(f, "on"), *host = kv_get(f, "host");
	const char *user = kv_get(f, "user"), *pass = kv_get(f, "pass"), *p;
	struct in_addr a;
	char s[8];
	long port;

	if (user == NULL)
		user = "";
	if (on == NULL || (strcmp(on, "yes") != 0 && strcmp(on, "no") != 0) ||
	    host == NULL || !num(kv_get(f, "port"), 1, 65535, &port)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	if (*host != '\0' && !valid_ip(host, &a) && !valid_name(host)) {
		reply_err(fd, 400, "mqtthost");
		return;
	}
	if (*host == '\0' && strcmp(on, "yes") == 0) {
		reply_err(fd, 400, "mqtthost");
		return;
	}
	if (strlen(user) > 64) {
		reply_err(fd, 400, "mqttuser");
		return;
	}
	for (p = user; *p; p++)
		if (!isalnum((u_char)*p) && strchr("-_.@", *p) == NULL) {
			reply_err(fd, 400, "mqttuser");
			return;
		}
	if (*user == '\0') {
		/* no user, no password */
		unlink(mqttpass);
	} else if (pass != NULL && *pass != '\0') {
		if (strlen(pass) > 128) {
			reply_err(fd, 400, "mqttpass");
			return;
		}
		for (p = pass; *p; p++)
			if ((u_char)*p < 0x20 || (u_char)*p > 0x7e) {
				reply_err(fd, 400, "mqttpass");
				return;
			}
		struct buf b = { NULL, 0, 0 };
		bprintf(&b, "%s\n", pass);
		if (b.p == NULL || !writefile(mqttpass, b.p, 0600)) {
			free(b.p);
			reply_err(fd, 500, "save");
			return;
		}
		free(b.p);
	}
	kv_load(&conf, conffile);
	kv_set(&conf, "MQTT_ON", on);
	kv_set(&conf, "MQTT_HOST", host);
	snprintf(s, sizeof(s), "%ld", port);
	kv_set(&conf, "MQTT_PORT", s);
	kv_set(&conf, "MQTT_USER", user);
	if (!conf_save(&conf)) {
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	reply_json(fd, 200, "{\"saved\":true}");
	run_rc("mqtt");
}

static bool
valid_name(const char *s)
{
	size_t l = strlen(s);

	if (l == 0 || l > 253 || s[0] == '.' || s[0] == '-' ||
	    strchr(s, '.') == NULL)
		return false;
	for (; *s; s++)
		if (!isalnum((u_char)*s) && *s != '-' && *s != '.' &&
		    *s != '_')
			return false;
	return true;
}

static void
api_block(int fd, struct kv *f)
{
	const char *list = kv_get(f, "list");
	struct buf out = { NULL, 0, 0 }, bad = { NULL, 0, 0 };
	char *copy, *line, *next, *p;
	int n = 0;

	if (list == NULL || strlen(list) > 60000) {
		reply_err(fd, 400, "invalid");
		return;
	}
	copy = strdup(list);
	for (line = copy; line != NULL; line = next) {
		next = strpbrk(line, "\r\n ,");
		if (next != NULL)
			*next++ = '\0';
		for (p = line; *p; p++)
			*p = (char)tolower((u_char)*p);
		if (*line == '\0')
			continue;
		if (!valid_name(line)) {
			if (bad.len == 0)
				bstr(&bad, line);
			continue;
		}
		bprintf(&out, "%s\n", line);
		n++;
	}
	free(copy);
	if (bad.len > 0) {
		struct buf r = { NULL, 0, 0 };
		bprintf(&r, "{\"error\":\"name\",\"name\":%s}", bad.p);
		reply_json(fd, 400, r.p != NULL ? r.p : "{}");
		free(r.p);
	} else if (!writefile(BLOCKFILE, out.p != NULL ? out.p : "", 0644))
		reply_err(fd, 500, "save");
	else {
		char r[48];
		snprintf(r, sizeof(r), "{\"saved\":true,\"count\":%d}", n);
		reply_json(fd, 200, r);
	}
	free(out.p);
	free(bad.p);
}

/*
 * A ready-made block list, fetched by the browser and sent here in
 * parts: part=start, then part=more with names separated by "!", then
 * part=end.  spdnsd reads /tmp/adblock.list when it changes.
 */
#define ADLIST		"/tmp/adblock.list"
#define ADLIST_NEW	"/tmp/adblock.new"
#define ADINFO		"/tmp/adblock.info"

static void
api_adlist(int fd, struct kv *f)
{
	const char *part = kv_get(f, "part"), *data = kv_get(f, "data");
	const char *name = kv_get(f, "name");
	long count = 0;
	char r[64], *copy, *n, *next, *p;
	struct stat sb;
	FILE *o;
	int c;

	if (part == NULL) {
		reply_err(fd, 400, "invalid");
		return;
	}
	if (strcmp(part, "clear") == 0) {
		unlink(ADLIST);
		unlink(ADLIST_NEW);
		unlink(ADINFO);
		reply_json(fd, 200, "{\"saved\":true,\"count\":0}");
		return;
	}
	if (strcmp(part, "start") == 0) {
		if (!writefile(ADLIST_NEW, "", 0644)) {
			reply_err(fd, 500, "save");
			return;
		}
	} else if (strcmp(part, "more") == 0 && data != NULL) {
		/* only after a start, and not without end (RAM disk) */
		if (stat(ADLIST_NEW, &sb) < 0 || sb.st_size > 8 * 1024 * 1024 ||
		    (o = fopen(ADLIST_NEW, "a")) == NULL) {
			reply_err(fd, 500, "save");
			return;
		}
		copy = strdup(data);
		for (n = copy; n != NULL; n = next) {
			if ((next = strchr(n, '!')) != NULL)
				*next++ = '\0';
			for (p = n; *p; p++)
				*p = (char)tolower((u_char)*p);
			if (!valid_name(n))
				continue;
			fprintf(o, "%s\n", n);
			count++;
		}
		free(copy);
		fclose(o);
	} else if (strcmp(part, "end") == 0) {
		if ((o = fopen(ADLIST_NEW, "r")) != NULL) {
			while ((c = getc(o)) != EOF)
				if (c == '\n')
					count++;
			fclose(o);
		}
		if (name == NULL || !printable(name, 1, 64) || count == 0 ||
		    rename(ADLIST_NEW, ADLIST) < 0) {
			unlink(ADLIST_NEW);
			reply_err(fd, 400, "adlist");
			return;
		}
		if ((o = fopen(ADINFO, "w")) != NULL) {
			fprintf(o, "name=%s\ncount=%ld\ntime=%lld\n", name, count,
			    (long long)time(NULL));
			fclose(o);
		}
	} else {
		reply_err(fd, 400, "invalid");
		return;
	}
	snprintf(r, sizeof(r), "{\"saved\":true,\"count\":%ld}", count);
	reply_json(fd, 200, r);
}

/*
 * Internet off for one device: its address goes into the npf table
 * "blocked" (and the file the table is loaded from on every reload).
 * The device still reaches the router itself.
 */
#define NPFBLOCKED	"/etc/npf.blocked"

static void
api_devblock(int fd, struct kv *f)
{
	const char *ip = kv_get(f, "ip"), *on = kv_get(f, "on");
	char *old, *line, *next, cmd[96];
	struct buf out = { NULL, 0, 0 };
	struct in_addr a;
	bool add;
	int n = 0;

	if (ip == NULL || on == NULL || !valid_ip(ip, &a) ||
	    (strcmp(on, "yes") != 0 && strcmp(on, "no") != 0)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	add = strcmp(on, "yes") == 0;
	old = readfile(NPFBLOCKED, 8192);
	for (line = old; line != NULL; line = next) {
		if ((next = strchr(line, '\n')) != NULL)
			*next++ = '\0';
		if (*line == '\0' || strcmp(line, ip) == 0)
			continue;
		bprintf(&out, "%s\n", line);
		n++;
	}
	free(old);
	if (add && n >= 64) {
		free(out.p);
		reply_err(fd, 400, "full");
		return;
	}
	if (add)
		bprintf(&out, "%s\n", ip);
	if (!writefile(NPFBLOCKED, out.p != NULL ? out.p : "", 0644)) {
		free(out.p);
		reply_err(fd, 500, "save");
		return;
	}
	free(out.p);
	/* ip is digits and dots only (valid_ip) */
	snprintf(cmd, sizeof(cmd), "/sbin/npfctl table blocked %s %s "
	    ">/dev/null 2>&1", add ? "add" : "rem", ip);
	(void)system(cmd);
	reply_json(fd, 200, "{\"saved\":true}");
}

static void
status_adblock(struct buf *b)
{
	char *data = readfile(NPFBLOCKED, 8192), *line, *next;

	status_file_kv(b, "adlist", ADINFO);
	status_file_kv(b, "dnsstats", "/tmp/spdnsd.stats");
	bprintf(b, "\"blocked_ips\":[");
	for (line = data; line != NULL; line = next) {
		if ((next = strchr(line, '\n')) != NULL)
			*next++ = '\0';
		if (*line == '\0')
			continue;
		bstr(b, line);
		bput(b, ",", 1);
	}
	free(data);
	bend(b, ']');
	bput(b, ",", 1);
}

/*
 * Small tables kept as text, one entry a line, for rc.router and
 * spdhcpd: port forwards (/etc/fwd.conf: "proto port address port") and
 * addresses kept for a device (/etc/dhcp.static: "mac address").
 */
#define FWDCONF		"/etc/fwd.conf"
#define DHCPSTATIC	"/etc/dhcp.static"
#define MAXLINES	64

/*
 * Drop the lines that start with the words in key, add line if not
 * NULL.  0: saved, 1: table full, -1: could not write.
 */
static int
lines_edit(const char *path, const char *key, const char *line)
{
	char *old = readfile(path, 8192), *l, *next;
	struct buf out = { NULL, 0, 0 };
	size_t kl = strlen(key);
	int n = 0;
	bool ok;

	for (l = old; l != NULL; l = next) {
		if ((next = strchr(l, '\n')) != NULL)
			*next++ = '\0';
		if (*l == '\0' || (strncmp(l, key, kl) == 0 &&
		    (l[kl] == ' ' || l[kl] == '\0')))
			continue;
		bprintf(&out, "%s\n", l);
		n++;
	}
	free(old);
	if (line != NULL && n >= MAXLINES) {
		free(out.p);
		return 1;
	}
	if (line != NULL)
		bprintf(&out, "%s\n", line);
	ok = writefile(path, out.p != NULL ? out.p : "", 0644);
	free(out.p);
	return ok ? 0 : -1;
}

/* does a line of the file have this word, outside the entry of key? */
static bool
lines_has(const char *path, const char *key, const char *word)
{
	char *data = readfile(path, 8192), *l, *next, *w;
	size_t kl = strlen(key), wl = strlen(word);
	bool found = false;

	for (l = data; l != NULL && !found; l = next) {
		if ((next = strchr(l, '\n')) != NULL)
			*next++ = '\0';
		if (strncmp(l, key, kl) == 0 && (l[kl] == ' ' || l[kl] == '\0'))
			continue;
		for (w = l; (w = strstr(w, word)) != NULL; w += wl)
			if ((w == l || w[-1] == ' ') &&
			    (w[wl] == ' ' || w[wl] == '\0')) {
				found = true;
				break;
			}
	}
	free(data);
	return found;
}

static void
status_lines(struct buf *b, const char *name, const char *path)
{
	char *data = readfile(path, 8192), *l, *next;

	bprintf(b, "\"%s\":[", name);
	for (l = data; l != NULL; l = next) {
		if ((next = strchr(l, '\n')) != NULL)
			*next++ = '\0';
		if (*l == '\0')
			continue;
		bstr(b, l);
		bput(b, ",", 1);
	}
	free(data);
	bend(b, ']');
	bput(b, ",", 1);
}

static void
status_tables(struct buf *b)
{
	status_lines(b, "forwards", FWDCONF);
	status_lines(b, "statics", DHCPSTATIC);
	status_lines(b, "limits", "/etc/limits.conf");
}

/* an address of the LAN that a device can have */
static bool
lan_host(const char *s)
{
	struct kv conf = { 0 };
	struct in_addr lan, a;
	bool ok;

	kv_load(&conf, conffile);
	ok = valid_ip(kv_get(&conf, "LAN_IP"), &lan) && valid_ip(s, &a) &&
	    (ntohl(a.s_addr) & ~0xffU) == (ntohl(lan.s_addr) & ~0xffU) &&
	    a.s_addr != lan.s_addr && (ntohl(a.s_addr) & 0xff) != 0 &&
	    (ntohl(a.s_addr) & 0xff) != 255;
	kv_free(&conf);
	return ok;
}

static bool
yesno(const char *s)
{
	return s != NULL && (strcmp(s, "yes") == 0 || strcmp(s, "no") == 0);
}

static void
lines_reply(int fd, int r, const char *rc)
{
	if (r > 0)
		reply_err(fd, 400, "full");
	else if (r < 0)
		reply_err(fd, 500, "save");
	else {
		run_rc(rc);
		reply_json(fd, 200, "{\"saved\":true}");
	}
}

/* A port of the Internet side to a device of the LAN. */
static void
api_forward(int fd, struct kv *f)
{
	const char *proto = kv_get(f, "proto"), *on = kv_get(f, "on");
	const char *ip = kv_get(f, "ip");
	char key[24], line[64];
	long ext, port;

	if (proto == NULL || (strcmp(proto, "tcp") != 0 &&
	    strcmp(proto, "udp") != 0) || !yesno(on) ||
	    !num(kv_get(f, "ext"), 1, 65535, &ext)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	snprintf(key, sizeof(key), "%s %ld", proto, ext);
	if (strcmp(on, "no") == 0) {
		lines_reply(fd, lines_edit(FWDCONF, key, NULL), "npf");
		return;
	}
	if (!num(kv_get(f, "port"), 1, 65535, &port)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	if (ip == NULL || !lan_host(ip)) {
		reply_err(fd, 400, "lanip");
		return;
	}
	snprintf(line, sizeof(line), "%s %s %ld", key, ip, port);
	lines_reply(fd, lines_edit(FWDCONF, key, line), "npf");
}

/* Always the same address for a device. */
static void
api_static(int fd, struct kv *f)
{
	const char *mac = kv_get(f, "mac"), *on = kv_get(f, "on");
	const char *ip = kv_get(f, "ip");
	char m[18], line[40];
	int i;

	if (mac == NULL || strlen(mac) != 17 || !yesno(on)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	for (i = 0; i < 17; i++) {
		if (i % 3 == 2 ? mac[i] != ':' : !isxdigit((u_char)mac[i])) {
			reply_err(fd, 400, "invalid");
			return;
		}
		m[i] = (char)tolower((u_char)mac[i]);
	}
	m[17] = '\0';
	if (strcmp(on, "no") == 0) {
		lines_reply(fd, lines_edit(DHCPSTATIC, m, NULL), "dhcp");
		return;
	}
	if (ip == NULL || !lan_host(ip)) {
		reply_err(fd, 400, "lanip");
		return;
	}
	if (lines_has(DHCPSTATIC, m, ip)) {
		reply_err(fd, 400, "ipused");
		return;
	}
	snprintf(line, sizeof(line), "%s %s", m, ip);
	lines_reply(fd, lines_edit(DHCPSTATIC, m, line), "dhcp");
}

/*
 * Devices seen on the LAN side: the ARP table, kept in a file for a few
 * seconds because every status request is a new process.
 */
#define ARPCACHE	"/tmp/arp.cache"

static void
status_arp(struct buf *b)
{
	struct buf o = { NULL, 0, 0 };
	char line[256], ip[64], mac[32], ifn[32], *data;
	struct stat st;
	FILE *p;

	if (stat(ARPCACHE, &st) == 0 && time(NULL) - st.st_mtime < 8 &&
	    (data = readfile(ARPCACHE, 16384)) != NULL) {
		bput(b, data, strlen(data));
		free(data);
		return;
	}
	bprintf(&o, "\"arp\":[");
	if ((p = popen("/usr/sbin/arp -an 2>/dev/null", "r")) != NULL) {
		while (fgets(line, sizeof(line), p) != NULL) {
			/* ? (192.168.1.100) at aa:bb:cc:dd:ee:ff on bcmeth0 ... */
			if (sscanf(line, "%*s (%63[0-9.]) at %31s on %31s", ip,
			    mac, ifn) != 3 || strlen(mac) < 11 ||
			    strchr(mac, ':') == NULL ||
			    strncmp(ifn, "wan", 3) == 0)
				continue;
			bprintf(&o, "{\"ip\":\"%s\",\"mac\":\"%s\",\"if\":\"%s\"},",
			    ip, mac, ifn);
		}
		pclose(p);
	}
	bend(&o, ']');
	bput(&o, ",", 1);
	if (o.p != NULL) {
		(void)writefile(ARPCACHE, o.p, 0644);
		bput(b, o.p, o.len);
	}
	free(o.p);
}

/*
 * What the user says a device is: /etc/devices.conf, lines
 * "mac kind name" (kind iot, normal or auto; the name may have spaces).
 */
#define DEVICESCONF	"/etc/devices.conf"

static void
status_devices(struct buf *b)
{
	status_arp(b);
	status_lines(b, "devtags", DEVICESCONF);
}

static void
api_devtag(int fd, struct kv *f)
{
	const char *mac = kv_get(f, "mac"), *kind = kv_get(f, "kind");
	const char *name = kv_get(f, "name"), *p;
	char m[18], line[80];
	int i;

	if (name == NULL)
		name = "";
	if (mac == NULL || strlen(mac) != 17 || kind == NULL ||
	    (strcmp(kind, "iot") != 0 && strcmp(kind, "normal") != 0 &&
	    strcmp(kind, "auto") != 0) || strlen(name) > 40) {
		reply_err(fd, 400, "invalid");
		return;
	}
	for (i = 0; i < 17; i++) {
		if (i % 3 == 2 ? mac[i] != ':' : !isxdigit((u_char)mac[i])) {
			reply_err(fd, 400, "invalid");
			return;
		}
		m[i] = (char)tolower((u_char)mac[i]);
	}
	m[17] = '\0';
	for (p = name; *p; p++)
		if ((u_char)*p < 0x20 || *p == 0x7f) {
			reply_err(fd, 400, "invalid");
			return;
		}
	snprintf(line, sizeof(line), "%s %s %s", m, kind, name);
	i = lines_edit(DEVICESCONF, m, strcmp(kind, "auto") == 0 &&
	    name[0] == '\0' ? NULL : line);
	if (i > 0)
		reply_err(fd, 400, "full");
	else if (i < 0)
		reply_err(fd, 500, "save");
	else
		reply_json(fd, 200, "{\"saved\":true}");
}

/* A device held to a speed, in kbit/s; 0 and 0 take the limit away. */
#define LIMITSCONF	"/etc/limits.conf"

static void
api_limit(int fd, struct kv *f)
{
	const char *ip = kv_get(f, "ip");
	struct in_addr a;
	char line[64];
	long down, up;
	int r;

	if (!valid_ip(ip, &a) || a.s_addr == 0 ||
	    !num(kv_get(f, "down"), 0, 1000000, &down) ||
	    !num(kv_get(f, "up"), 0, 1000000, &up) ||
	    (down != 0 && down < 64) || (up != 0 && up < 64)) {
		reply_err(fd, 400, "limit");
		return;
	}
	snprintf(line, sizeof(line), "%s %ld %ld", ip, down, up);
	r = lines_edit(LIMITSCONF, ip, down == 0 && up == 0 ? NULL : line);
	lines_reply(fd, r, "limits");
}

/* The LAN kept out of the network the uplink is in. */
static void
api_screenon(int fd, struct kv *f)
{
	const char *on = kv_get(f, "on");
	struct kv conf = { 0 };

	if (!yesno(on)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	kv_load(&conf, conffile);
	kv_set(&conf, "SCREEN_ON", on);
	if (conf_save(&conf))
		reply_json(fd, 200, "{\"saved\":true}");
	else
		reply_err(fd, 500, "save");
	kv_free(&conf);
}

static void
api_isolate(int fd, struct kv *f)
{
	const char *on = kv_get(f, "on");
	struct kv conf = { 0 };

	if (!yesno(on)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	kv_load(&conf, conffile);
	kv_set(&conf, "ISOLATE", on);
	if (!conf_save(&conf)) {
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	run_rc("npf");
	reply_json(fd, 200, "{\"saved\":true}");
}

/* DNS servers of our choice (up to 3), or none: those the WAN gives. */
static void
api_dnsup(int fd, struct kv *f)
{
	const char *servers = kv_get(f, "servers");
	struct kv conf = { 0 };
	struct in_addr a;
	char *copy, *p, *next;
	int n = 0;

	if (servers == NULL || strlen(servers) > 50) {
		reply_err(fd, 400, "invalid");
		return;
	}
	copy = strdup(servers);
	for (p = copy; p != NULL && *p != '\0'; p = next) {
		if ((next = strchr(p, ',')) != NULL)
			*next++ = '\0';
		if (!valid_ip(p, &a) || a.s_addr == 0 || ++n > 3) {
			free(copy);
			reply_err(fd, 400, "dnsup");
			return;
		}
	}
	free(copy);
	if (n == 0 && servers[0] != '\0') {
		reply_err(fd, 400, "dnsup");
		return;
	}
	kv_load(&conf, conffile);
	kv_set(&conf, "DNS_UP", servers);
	if (!conf_save(&conf)) {
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	run_rc("dns");
	reply_json(fd, 200, "{\"saved\":true}");
}

/* The name of the router on the LAN (name.lan). */
static void
api_hostname(int fd, struct kv *f)
{
	const char *name = kv_get(f, "name"), *p;
	struct kv conf = { 0 };
	size_t l = name != NULL ? strlen(name) : 0;

	if (l == 0 || l > 32 || name[0] == '-' || name[l - 1] == '-') {
		reply_err(fd, 400, "hostname");
		return;
	}
	for (p = name; *p; p++)
		if (!(*p >= 'a' && *p <= 'z') && !isdigit((u_char)*p) &&
		    *p != '-') {
			reply_err(fd, 400, "hostname");
			return;
		}
	kv_load(&conf, conffile);
	kv_set(&conf, "HOSTNAME", name);
	if (!conf_save(&conf)) {
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	run_rc("name");
	reply_json(fd, 200, "{\"saved\":true}");
}

/* old prefix ("192.168.1.") to new at the start of each word of a file */
static bool
reprefix(const char *path, const char *old, const char *new)
{
	struct buf b = { NULL, 0, 0 };
	char *data = readfile(path, CFG_MAXFILE), *p;
	const size_t l = strlen(old);
	bool ok;

	if (data == NULL)
		return true;		/* not there */
	bput(&b, "", 0);
	for (p = data; *p != '\0';) {
		if ((p == data || isspace((u_char)p[-1])) &&
		    strncmp(p, old, l) == 0) {
			bput(&b, new, strlen(new));
			p += l;
		} else
			bput(&b, p++, 1);
	}
	ok = b.p != NULL && (strcmp(b.p, data) == 0 ||
	    writefile(path, b.p, 0644));
	free(b.p);
	free(data);
	return ok;
}

/*
 * The LAN gets the address ip: in router.conf with the DHCP range, and in
 * the lists that have addresses of its devices.  Used from the next start.
 */
static bool
lan_move(const char *ip)
{
	static const char *lists[] = { "/etc/dhcp.static",
	    "/etc/limits.conf", "/etc/fwd.conf", "/etc/npf.blocked" };
	struct kv conf = { 0 };
	const char *old, *r;
	char o[20], n[20], range[64];
	unsigned int a, b;
	bool ok = true;

	kv_load(&conf, conffile);
	old = kv_get(&conf, "LAN_IP");
	if (old == NULL || strlen(old) > 15 || strrchr(old, '.') == NULL) {
		kv_free(&conf);
		return false;
	}
	strlcpy(o, old, sizeof(o));
	strrchr(o, '.')[1] = '\0';
	strlcpy(n, ip, sizeof(n));
	strrchr(n, '.')[1] = '\0';
	r = kv_get(&conf, "DHCP_RANGE");
	if (r != NULL && sscanf(r, "%*u.%*u.%*u.%u-%*u.%*u.%*u.%u",
	    &a, &b) == 2 && a < 256 && b < 256) {
		snprintf(range, sizeof(range), "%s%u-%s%u", n, a, n, b);
		kv_set(&conf, "DHCP_RANGE", range);
	}
	kv_set(&conf, "LAN_IP", ip);
	for (size_t i = 0; strcmp(o, n) != 0 && i < __arraycount(lists); i++)
		ok = reprefix(lists[i], o, n) && ok;
	ok = ok && conf_save(&conf);
	kv_free(&conf);
	return ok;
}

/* same /24? */
static bool
same_net(const char *s, struct in_addr a)
{
	struct in_addr b;

	return valid_ip(s, &b) &&
	    (ntohl(a.s_addr) & ~0xffU) == (ntohl(b.s_addr) & ~0xffU);
}

static void
api_lanip(int fd, struct kv *f)
{
	struct kv conf = { 0 }, wan = { 0 };
	const char *ip = kv_get(f, "ip"), *r, *bad = NULL;
	unsigned int x, y;
	struct in_addr a;
	char s[INET_ADDRSTRLEN];
	uint32_t v;

	if (!valid_ip(ip, &a)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	v = ntohl(a.s_addr);
	kv_load(&conf, conffile);
	kv_load(&wan, WANSTATE);
	r = kv_get(&conf, "DHCP_RANGE");
	if (!((v >> 24) == 10 || (v >> 20) == 0xac1 || (v >> 16) == 0xc0a8) ||
	    (v & 0xff) == 0 || (v & 0xff) == 255)
		bad = "private";
	else if (same_net(kv_get(&wan, "ip"), a) ||
	    same_net(kv_get(&wan, "router"), a))
		bad = "wannet";		/* the network of the uplink */
	else if (same_net(kv_get(&conf, "LAN1_IP"), a))
		bad = "lan1net";
	else if (r != NULL && sscanf(r, "%*u.%*u.%*u.%u-%*u.%*u.%*u.%u",
	    &x, &y) == 2 && (v & 0xff) >= x && (v & 0xff) <= y)
		bad = "inrange";
	kv_free(&conf);
	kv_free(&wan);
	if (bad != NULL) {
		reply_err(fd, 400, bad);
		return;
	}
	inet_ntop(AF_INET, &a, s, sizeof(s));
	if (!lan_move(s)) {
		reply_err(fd, 500, "save");
		return;
	}
	reply_json(fd, 200, "{\"saved\":true}");
}

/* Which LED is which: the pins for the five purposes, empty for none. */
static bool
led_pin(const char *s)
{
	static const char *pins[] = { "31", "32", "33", "34", "35", "39",
	    "42" };

	for (size_t i = 0; i < __arraycount(pins); i++)
		if (strcmp(s, pins[i]) == 0)
			return true;
	return false;
}

static void
api_leds(int fd, struct kv *f)
{
	static const char *form[] = { "power", "inet", "wifi", "lan", "err" };
	static const char *name[] = { "LED_POWER", "LED_INET", "LED_WIFI",
	    "LED_LAN", "LED_ERR" };
	struct kv conf = { 0 };
	const char *v[5];

	for (int i = 0; i < 5; i++) {
		if ((v[i] = kv_get(f, form[i])) == NULL)
			v[i] = "";
		if (*v[i] != '\0' && !led_pin(v[i])) {
			reply_err(fd, 400, "invalid");
			return;
		}
		for (int k = 0; k < i; k++)
			if (*v[i] != '\0' && strcmp(v[i], v[k]) == 0) {
				reply_err(fd, 400, "twice");
				return;
			}
	}
	kv_load(&conf, conffile);
	for (int i = 0; i < 5; i++)
		kv_set(&conf, name[i], v[i]);
	if (!conf_save(&conf)) {
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	run_rc("leds");
	reply_json(fd, 200, "{\"saved\":true}");
}

/*
 * WireGuard VPN.  The keys go to files only root reads; the rest to
 * router.conf.  The server name is resolved here, wgconfig wants an
 * address.
 */
#define VPNKEY		"/etc/vpn.key"
#define VPNPSK		"/etc/vpn.psk"

/* a WireGuard key: 32 bytes in base64 */
static bool
valid_wgkey(const char *s)
{
	if (s == NULL || strlen(s) != 44 || s[43] != '=')
		return false;
	for (int i = 0; i < 43; i++)
		if (!isalnum((u_char)s[i]) && s[i] != '+' && s[i] != '/')
			return false;
	return true;
}

static void
status_vpn(struct buf *b)
{
	char line[160], hs[64] = "";
	bool up = access("/tmp/vpn.up", F_OK) == 0;
	FILE *p;

	if (up && (p = popen("/usr/sbin/wgconfig wg0 show peer vpn "
	    "2>/dev/null", "r")) != NULL) {
		while (fgets(line, sizeof(line), p) != NULL) {
			char *v = strstr(line, "latest-handshake: ");
			if (v != NULL) {
				strlcpy(hs, v + 18, sizeof(hs));
				hs[strcspn(hs, "\n")] = '\0';
			}
		}
		pclose(p);
	}
	bprintf(b, "\"vpn_key\":%s,\"vpn_up\":%s,",
	    access(VPNKEY, F_OK) == 0 ? "true" : "false",
	    up ? "true" : "false");
	bkv(b, "vpn_handshake", hs);
}

static void
api_vpn(int fd, struct kv *f)
{
	const char *on = kv_get(f, "on"), *key = kv_get(f, "key");
	const char *psk = kv_get(f, "psk"), *addr = kv_get(f, "addr");
	const char *peer = kv_get(f, "peer"), *host = kv_get(f, "host");
	const char *dns = kv_get(f, "dns");
	struct kv conf = { 0 };
	struct addrinfo hints, *res;
	struct in_addr a;
	char ip[20], ep[64], cidr[24], *sl;
	long port, bits = 32;

	if (!yesno(on)) {
		reply_err(fd, 400, "invalid");
		return;
	}
	kv_load(&conf, conffile);
	if (strcmp(on, "no") == 0)
		goto save;

	if (key != NULL && *key != '\0') {
		if (!valid_wgkey(key))
			goto badkey;
	} else if (access(VPNKEY, F_OK) != 0)
		goto badkey;
	if (psk != NULL && *psk != '\0' && !valid_wgkey(psk))
		goto badkey;
	if (!valid_wgkey(peer))
		goto badkey;
	/* our address in the tunnel: a.b.c.d or a.b.c.d/bits */
	if (addr == NULL || strlen(addr) >= sizeof(cidr))
		goto badaddr;
	strlcpy(cidr, addr, sizeof(cidr));
	if ((sl = strchr(cidr, '/')) != NULL) {
		*sl++ = '\0';
		if (!num(sl, 8, 32, &bits))
			goto badaddr;
	}
	if (!valid_ip(cidr, &a) || a.s_addr == 0)
		goto badaddr;
	strlcpy(ip, cidr, sizeof(ip));
	snprintf(cidr, sizeof(cidr), "%s/%ld", ip, bits);
	if (host == NULL || (!valid_ip(host, &a) && !valid_name(host)) ||
	    !num(kv_get(f, "port"), 1, 65535, &port)) {
		kv_free(&conf);
		reply_err(fd, 400, "vpnhost");
		return;
	}
	if (dns != NULL && *dns != '\0' && !valid_ip(dns, &a)) {
		kv_free(&conf);
		reply_err(fd, 400, "dnsup");
		return;
	}
	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_DGRAM;
	if (getaddrinfo(host, NULL, &hints, &res) != 0) {
		kv_free(&conf);
		reply_err(fd, 400, "vpnresolve");
		return;
	}
	inet_ntop(AF_INET, &((struct sockaddr_in *)(void *)res->ai_addr)->
	    sin_addr, ip, sizeof(ip));
	freeaddrinfo(res);
	snprintf(ep, sizeof(ep), "%s:%ld", ip, port);

	if (key != NULL && *key != '\0' && !writefile(VPNKEY, key, 0600))
		goto nosave;
	if (psk != NULL && *psk != '\0') {
		if (!writefile(VPNPSK, psk, 0600))
			goto nosave;
	} else if (key != NULL && *key != '\0')
		unlink(VPNPSK);		/* a new connection without one */
	kv_set(&conf, "VPN_ADDR", cidr);
	kv_set(&conf, "VPN_PEER", peer);
	kv_set(&conf, "VPN_HOST", host);
	kv_set(&conf, "VPN_ENDPOINT", ep);
	kv_set(&conf, "VPN_DNS", dns != NULL ? dns : "");
save:
	kv_set(&conf, "VPN_ON", on);
	if (!conf_save(&conf)) {
nosave:
		kv_free(&conf);
		reply_err(fd, 500, "save");
		return;
	}
	kv_free(&conf);
	run_rc("vpn");
	reply_json(fd, 200, "{\"saved\":true}");
	return;
badkey:
	kv_free(&conf);
	reply_err(fd, 400, "vpnkey");
	return;
badaddr:
	kv_free(&conf);
	reply_err(fd, 400, "vpnaddr");
}

static void
api_key(int fd, struct kv *f)
{
	const char *k = kv_get(f, "new");
	char line[80];
	size_t l;

	if (k == NULL || (l = strlen(k)) < 6 || l > 64) {
		reply_err(fd, 400, "length");
		return;
	}
	for (const char *p = k; *p; p++)
		if ((u_char)*p < 0x21 || (u_char)*p > 0x7e) {
			reply_err(fd, 400, "chars");
			return;
		}
	snprintf(line, sizeof(line), "%s\n", k);
	if (!writefile(keyfile, line, 0600))
		reply_err(fd, 500, "save");
	else
		reply_json(fd, 200, "{\"saved\":true}");
}

/* read the whole request (headers + Content-Length body) */
/* ---- all settings as one text file ---- */

/*
 * Backup and restore from the dashboard, and the form in which the
 * settings will be kept in flash:
 *
 *	SPCFG 1
 *	F name mode		a file of /etc ...
 *	 line			... its lines, each after one space
 *	N			(the last line had no newline)
 *	E crc32			of everything before this line, in hex
 *
 * Only the files below are packed and accepted.  The file holds the
 * passwords and keys of the router, as they are in /etc.
 */
static const struct cfgfile {
	const char *name;
	mode_t mode;
} cfgfiles[] = {
	{ "router.conf", 0644 },	/* conffile */
	{ "spwebd.key", 0600 },		/* keyfile */
	{ "wifi.psk", 0600 },
	{ "wifi_up.ssid", 0644 },
	{ "wpa_up.conf", 0600 },
	{ "fwd.conf", 0644 },
	{ "dhcp.static", 0644 },
	{ "limits.conf", 0644 },
	{ "devices.conf", 0644 },
	{ "npf.blocked", 0644 },
	{ "spdnsd.block", 0644 },
	{ "vpn.key", 0600 },
	{ "vpn.psk", 0600 },
	{ "mqtt.pass", 0600 },
};
#define NCFG		__arraycount(cfgfiles)

static const char *
cfg_path(size_t i, char *tmp, size_t size)
{
	if (i == 0)
		return conffile;
	if (i == 1)
		return keyfile;
	snprintf(tmp, size, "/etc/%s", cfgfiles[i].name);
	return tmp;
}

static uint32_t
cfg_crc(const char *p, size_t len)
{
	uint32_t c = 0xffffffff;

	while (len-- > 0) {
		c ^= (u_char)*p++;
		for (int i = 0; i < 8; i++)
			c = (c >> 1) ^ (0xedb88320 & -(c & 1));
	}
	return ~c;
}

static void
cfg_pack(struct buf *b)
{
	char tmp[PATH_MAX], *data, *p, *nl;

	bprintf(b, "SPCFG 1\n");
	for (size_t i = 0; i < NCFG; i++) {
		data = readfile(cfg_path(i, tmp, sizeof(tmp)), CFG_MAXFILE);
		if (data == NULL)
			continue;
		bprintf(b, "F %s %o\n", cfgfiles[i].name,
		    (unsigned)cfgfiles[i].mode);
		for (p = data; *p != '\0'; p = nl + 1) {
			bput(b, " ", 1);
			if ((nl = strchr(p, '\n')) == NULL) {
				bput(b, p, strlen(p));
				bput(b, "\nN\n", 3);
				break;
			}
			bput(b, p, (size_t)(nl - p) + 1);
		}
		free(data);
	}
	bprintf(b, "E %08x\n", (unsigned)cfg_crc(b->p, b->len));
}

/*
 * Check a packed file and, with write, put its files in place: files of
 * the list that it does not hold are removed.  withkey: the panel
 * password too (not from the dashboard, where it would lock out the
 * browser that is doing the restore).  NULL, or what is wrong.
 */
static const char *
cfg_unpack(char *text, bool write, bool withkey)
{
	struct buf out[NCFG];
	bool seen[NCFG];
	char tmp[PATH_MAX], *line, *next, *end;
	const char *bad = NULL;
	size_t cur = NCFG;
	unsigned long crc;

	memset(out, 0, sizeof(out));
	memset(seen, 0, sizeof(seen));
	if (strncmp(text, "SPCFG 1\n", 8) != 0)
		return "format";
	/* the last line: E crc */
	if ((end = strstr(text, "\nE ")) == NULL)
		return "end";
	for (;;) {
		char *e2 = strstr(end + 1, "\nE ");
		if (e2 == NULL)
			break;
		end = e2;
	}
	crc = strtoul(end + 3, &next, 16);
	if (next != end + 11 || (*next != '\n' && *next != '\0'))
		return "end";
	if (crc != cfg_crc(text, (size_t)(end + 1 - text)))
		return "crc";
	end[1] = '\0';

	for (line = text + 8; *line != '\0'; line = next) {
		if ((next = strchr(line, '\n')) == NULL) {
			bad = "format";
			break;
		}
		*next++ = '\0';
		if (line[0] == 'F' && line[1] == ' ') {
			char *name = line + 2, *sp = strchr(name, ' ');

			if (sp != NULL)
				*sp = '\0';
			for (cur = 0; cur < NCFG; cur++)
				if (strcmp(cfgfiles[cur].name, name) == 0)
					break;
			if (cur == NCFG || seen[cur]) {
				bad = "file";
				break;
			}
			seen[cur] = true;
			bput(&out[cur], "", 0);
		} else if (line[0] == ' ' && cur < NCFG) {
			bput(&out[cur], line + 1, strlen(line + 1));
			bput(&out[cur], "\n", 1);
			if (out[cur].len > CFG_MAXFILE) {
				bad = "size";
				break;
			}
		} else if (strcmp(line, "N") == 0 && cur < NCFG &&
		    out[cur].len > 0) {
			out[cur].p[--out[cur].len] = '\0';
		} else {
			bad = "format";
			break;
		}
	}
	if (bad == NULL && !seen[0])
		bad = "file";		/* no router.conf: not a backup */
	for (size_t i = 0; bad == NULL && write && i < NCFG; i++) {
		const char *path = cfg_path(i, tmp, sizeof(tmp));

		if (i == 1 && !withkey)
			continue;
		if (!seen[i])
			unlink(path);
		else if (!writefile(path, out[i].p != NULL ? out[i].p : "",
		    cfgfiles[i].mode))
			bad = "save";
	}
	for (size_t i = 0; i < NCFG; i++)
		free(out[i].p);
	return bad;
}

/*
 * The packed settings in flash: two copies in two blocks of the window
 * that bcmnand lets be written (see the driver), each "SPFLASH n\n" and
 * the packed file.  A save erases the block of the older copy and
 * writes copy n + 1 there, so that one good copy is always left; the
 * load takes the good copy with the larger n.
 */
#define FLASH_DEV	"/dev/nand0"
#define FLASH_BLOCK	131072
#define FLASH_PAGE	2048
#define FLASH_MAX	65536
static const int flash_blocks[2] = { 896, 897 };

/* copy i: its packed file (to be freed) and number, or NULL */
static char *
flash_read(int fd, int i, unsigned long *seq)
{
	char *buf, *body, *copy, *e;
	ssize_t n;

	if ((buf = malloc(FLASH_MAX + 1)) == NULL)
		return NULL;
	n = pread(fd, buf, FLASH_MAX, (off_t)flash_blocks[i] * FLASH_BLOCK);
	if (n != FLASH_MAX || strncmp(buf, "SPFLASH ", 8) != 0) {
		free(buf);
		return NULL;
	}
	buf[FLASH_MAX] = '\0';
	*seq = strtoul(buf + 8, &e, 10);
	if (e == buf + 8 || *e != '\n') {
		free(buf);
		return NULL;
	}
	body = strdup(e + 1);
	free(buf);
	/* cfg_unpack changes what it reads: check a copy */
	if (body == NULL || (copy = strdup(body)) == NULL ||
	    cfg_unpack(copy, false, false) != NULL) {
		free(body);
		body = NULL;
		copy = NULL;
	}
	if (body != NULL)
		free(copy);
	return body;
}

/* the newer good copy: its index or -1 */
static int
flash_best(int fd, char **body, unsigned long *seq)
{
	unsigned long sq[2] = { 0, 0 };
	char *b[2];
	int best;

	b[0] = flash_read(fd, 0, &sq[0]);
	b[1] = flash_read(fd, 1, &sq[1]);
	if (b[0] != NULL && (b[1] == NULL || sq[0] > sq[1]))
		best = 0;
	else if (b[1] != NULL)
		best = 1;
	else
		best = -1;
	if (best >= 0) {
		*body = b[best];
		*seq = sq[best];
		free(b[1 - best]);
	}
	return best;
}

static void
flash_state(const char *what)
{
	(void)writefile(FLASH_STATE, what, 0644);
}

/* the settings of /etc into flash, if they differ from what is there */
static const char *
flash_save(void)
{
	struct buf b = { NULL, 0, 0 }, out = { NULL, 0, 0 };
	unsigned long seq = 0;
	const char *bad = NULL;
	char *old = NULL, *chk;
	size_t len;
	int fd, best, target;

	if ((fd = open(FLASH_DEV, O_RDWR | O_CLOEXEC)) < 0)
		return "device";
	cfg_pack(&b);
	if (b.p == NULL) {
		close(fd);
		return "memory";
	}
	best = flash_best(fd, &old, &seq);
	if (best >= 0 && strncmp(old, b.p, b.len) == 0 &&
	    (old[b.len] == '\0' || (u_char)old[b.len] == 0xff)) {
		free(old);
		free(b.p);
		close(fd);
		flash_state("saved\n");
		return NULL;			/* nothing new */
	}
	free(old);
	target = best == 0 ? 1 : 0;

	bprintf(&out, "SPFLASH %lu\n", seq + 1);
	bput(&out, b.p, b.len);
	free(b.p);
	while (out.p != NULL && out.len % FLASH_PAGE != 0)
		bput(&out, "\xff", 1);
	len = out.len;
	if (out.p == NULL)
		bad = "memory";
	else if (len > FLASH_MAX)
		bad = "size";
	else if (sysctlbyname("hw.bcmnand.erase", NULL, NULL,
	    &flash_blocks[target], sizeof(int)) < 0)
		bad = "erase";
	else if (pwrite(fd, out.p, len,
	    (off_t)flash_blocks[target] * FLASH_BLOCK) != (ssize_t)len)
		bad = "write";
	else if ((chk = flash_read(fd, target, &seq)) == NULL)
		bad = "verify";
	else
		free(chk);
	free(out.p);
	close(fd);
	flash_state(bad == NULL ? "saved\n" : "error\n");
	return bad;
}

/* the newer copy in flash into /etc, with the panel password */
static const char *
flash_load(void)
{
	unsigned long seq;
	const char *bad;
	char *body;
	int fd;

	if ((fd = open(FLASH_DEV, O_RDONLY | O_CLOEXEC)) < 0)
		return "device";
	if (flash_best(fd, &body, &seq) < 0) {
		close(fd);
		return "empty";
	}
	close(fd);
	bad = cfg_unpack(body, true, true);
	free(body);
	if (bad == NULL)
		flash_state("saved\n");
	return bad;
}

/*
 * The factory record: name of the Wi-Fi, its passphrase and the password
 * of the dashboard, as they are printed on the label under the router.  It
 * has a block of its own, so that it outlives the settings: a router with
 * no settings starts with these (spwebd -F, from rc.router).  They are made
 * here, at random, when the dashboard asks for the label the first time;
 * without them such a router has no Wi-Fi and asks for a password over
 * the cable.
 *
 *	SPFACT 1
 *	name=value ...
 *	E crc32
 */
#define FACT_BLOCK	898

struct factory {
	char	ssid[33], psk[64], key[65];
};

static bool
fact_parse(char *s, struct factory *f)
{
	struct kv kv = { 0 };
	const char *ssid, *psk, *key;
	char *end, *e, *line, *next, *eq;
	bool ok;

	if (strncmp(s, "SPFACT 1\n", 9) != 0 ||
	    (end = strstr(s, "\nE ")) == NULL)
		return false;
	if (strtoul(end + 3, &e, 16) != cfg_crc(s, (size_t)(end + 1 - s)) ||
	    e != end + 11 || *e != '\n')
		return false;
	end[1] = '\0';
	for (line = s + 9; *line != '\0'; line = next) {
		next = strchr(line, '\n');
		*next++ = '\0';
		if ((eq = strchr(line, '=')) != NULL) {
			*eq = '\0';
			kv_set(&kv, line, eq + 1);
		}
	}
	ssid = kv_get(&kv, "ssid");
	psk = kv_get(&kv, "psk");
	key = kv_get(&kv, "key");
	ok = ssid != NULL && psk != NULL && key != NULL &&
	    *ssid != '\0' && strlen(ssid) < sizeof(f->ssid) &&
	    strlen(psk) >= 8 && strlen(psk) < sizeof(f->psk) &&
	    strlen(key) >= 6 && strlen(key) < sizeof(f->key);
	if (ok) {
		strlcpy(f->ssid, ssid, sizeof(f->ssid));
		strlcpy(f->psk, psk, sizeof(f->psk));
		strlcpy(f->key, key, sizeof(f->key));
	}
	kv_free(&kv);
	return ok;
}

static void
fact_format(struct buf *b, const struct factory *f)
{
	bprintf(b, "SPFACT 1\nssid=%s\npsk=%s\nkey=%s\n", f->ssid, f->psk,
	    f->key);
	bprintf(b, "E %08x\n", (unsigned)cfg_crc(b->p, b->len));
}

/* 1: read, 0: there is none, -1: the flash cannot be read */
static int
fact_read(int fd, struct factory *f)
{
	char page[FLASH_PAGE + 1];
	ssize_t n;
	int r;

	n = pread(fd, page, FLASH_PAGE, (off_t)FACT_BLOCK * FLASH_BLOCK);
	if (n != FLASH_PAGE)
		return -1;
	page[FLASH_PAGE] = '\0';
	r = fact_parse(page, f);
	explicit_memset(page, 0, sizeof(page));
	return r;
}

/* no 0 O 1 l i: somebody has to read it from a label and type it */
static void
fact_random(char *s, size_t n)
{
	static const char set[] = "abcdefghjkmnpqrstuvwxyz23456789";

	while (n-- > 0)
		*s++ = set[arc4random_uniform(sizeof(set) - 1)];
	*s = '\0';
}

static void
fact_make(struct factory *f, const u_char *mac)
{
	snprintf(f->ssid, sizeof(f->ssid), "NetBSD-%02X%02X", mac[4], mac[5]);
	fact_random(f->psk, 12);
	fact_random(f->key, 10);
}

/* passwords somebody chose for the label; NULL or empty: as it is */
static const char *
fact_choose(struct factory *f, const char *psk, const char *key)
{
	if (psk != NULL && *psk != '\0') {
		if (strlen(psk) < 8 || strlen(psk) >= sizeof(f->psk))
			return "psklen";
		for (const char *p = psk; *p; p++)
			if ((u_char)*p < 0x20 || (u_char)*p > 0x7e)
				return "pskchars";
	}
	if (key != NULL && *key != '\0') {
		if (strlen(key) < 6 || strlen(key) >= sizeof(f->key))
			return "length";
		for (const char *p = key; *p; p++)
			if ((u_char)*p < 0x21 || (u_char)*p > 0x7e)
				return "chars";
	}
	if (psk != NULL && *psk != '\0')
		strlcpy(f->psk, psk, sizeof(f->psk));
	if (key != NULL && *key != '\0')
		strlcpy(f->key, key, sizeof(f->key));
	return NULL;
}

static const char *
fact_write(int fd, const struct factory *f)
{
	struct buf b = { NULL, 0, 0 };
	struct factory chk;
	const int block = FACT_BLOCK;
	const char *bad = NULL;

	fact_format(&b, f);
	while (b.p != NULL && b.len % FLASH_PAGE != 0)
		bput(&b, "\xff", 1);
	if (b.p == NULL)
		return "memory";
	if (sysctlbyname("hw.bcmnand.erase", NULL, NULL, &block,
	    sizeof(block)) < 0)
		bad = "erase";
	else if (pwrite(fd, b.p, b.len, (off_t)block * FLASH_BLOCK) !=
	    (ssize_t)b.len)
		bad = "write";
	else {
		memset(&chk, 0, sizeof(chk));
		if (fact_read(fd, &chk) != 1 ||
		    strcmp(chk.ssid, f->ssid) != 0 ||
		    strcmp(chk.psk, f->psk) != 0 ||
		    strcmp(chk.key, f->key) != 0)
			bad = "verify";
		explicit_memset(&chk, 0, sizeof(chk));
	}
	explicit_memset(b.p, 0, b.len);
	free(b.p);
	return bad;
}

static bool
lan_mac(u_char *mac)
{
	struct ifaddrs *ifa, *i;
	bool ok = false;

	if (getifaddrs(&ifa) != 0)
		return false;
	for (i = ifa; i != NULL && !ok; i = i->ifa_next)
		if (i->ifa_addr != NULL && i->ifa_addr->sa_family == AF_LINK &&
		    strcmp(i->ifa_name, "bcmeth0") == 0) {
			const struct sockaddr_dl *dl =
			    (const void *)i->ifa_addr;

			if (dl->sdl_alen == 6) {
				memcpy(mac, CLLADDR(dl), 6);
				ok = true;
			}
		}
	freeifaddrs(ifa);
	return ok;
}

static void
api_label(int fd, struct kv *form)
{
	struct buf b = { NULL, 0, 0 };
	struct factory f;
	const char *new = kv_get(form, "new"), *bad = NULL;
	const char *psk = kv_get(form, "psk"), *key = kv_get(form, "key");
	bool make, own;
	u_char mac[6];
	int nfd, r;

	if ((nfd = open(FLASH_DEV, O_RDWR | O_CLOEXEC)) < 0) {
		reply_err(fd, 500, "device");
		return;
	}
	memset(&f, 0, sizeof(f));
	r = fact_read(nfd, &f);
	make = r != 1 || (new != NULL && strcmp(new, "yes") == 0);
	own = (psk != NULL && *psk != '\0') || (key != NULL && *key != '\0');
	if (make) {
		if (!lan_mac(mac))
			bad = "mac";
		else
			fact_make(&f, mac);
	}
	if (bad == NULL && own && (bad = fact_choose(&f, psk, key)) != NULL) {
		close(nfd);
		explicit_memset(&f, 0, sizeof(f));
		reply_err(fd, 400, bad);
		return;
	}
	if (bad == NULL && (make || own))
		bad = fact_write(nfd, &f);
	close(nfd);
	if (bad != NULL)
		reply_err(fd, 500, bad);
	else {
		bput(&b, "{", 1);
		bkv(&b, "ssid", f.ssid);
		bkv(&b, "psk", f.psk);
		bkv(&b, "key", f.key);
		bend(&b, '}');
		if (b.p == NULL)
			reply_err(fd, 500, "memory");
		else {
			reply_json(fd, 200, b.p);
			explicit_memset(b.p, 0, b.len);
		}
		free(b.p);
	}
	explicit_memset(&f, 0, sizeof(f));
}

/* spwebd -F: /etc as from the factory, over the settings of the image */
static const char *
fact_apply(void)
{
	struct kv conf = { 0 };
	struct factory f;
	char line[80];
	bool ok;
	int fd, r;

	if ((fd = open(FLASH_DEV, O_RDONLY | O_CLOEXEC)) < 0)
		return "device";
	memset(&f, 0, sizeof(f));
	r = fact_read(fd, &f);
	close(fd);
	if (r != 1)
		return r == 0 ? "no label" : "read";
	snprintf(line, sizeof(line), "%s\n", f.psk);
	ok = writefile(pskfile, line, 0600);
	snprintf(line, sizeof(line), "%s\n", f.key);
	ok = ok && writefile(keyfile, line, 0600);
	explicit_memset(line, 0, sizeof(line));
	kv_load(&conf, conffile);
	kv_set(&conf, "WIFI_ON", "yes");
	kv_set(&conf, "WIFI_MODE", "ap");
	kv_set(&conf, "WIFI_SSID", f.ssid);
	kv_set(&conf, "SETUP", "new");
	explicit_memset(&f, 0, sizeof(f));
	ok = ok && conf_save(&conf);
	kv_free(&conf);
	return ok ? NULL : "save";
}

/* both copies of the settings; the factory record stays */
static const char *
flash_forget(void)
{
	const char *bad = NULL;

	for (size_t i = 0; i < __arraycount(flash_blocks); i++)
		if (sysctlbyname("hw.bcmnand.erase", NULL, NULL,
		    &flash_blocks[i], sizeof(int)) < 0)
			bad = "erase";
	return bad;
}

static void
api_setup(int fd)
{
	struct kv conf = { 0 };
	bool ok;

	kv_load(&conf, conffile);
	kv_set(&conf, "SETUP", "done");
	ok = conf_save(&conf);
	kv_free(&conf);
	if (ok)
		reply_json(fd, 200, "{\"saved\":true}");
	else
		reply_err(fd, 500, "save");
}

static void
api_backup(int fd)
{
	struct buf b = { NULL, 0, 0 };

	cfg_pack(&b);
	if (b.p == NULL)
		reply_err(fd, 500, "memory");
	else
		reply(fd, 200, "application/octet-stream", b.p, b.len);
	free(b.p);
}

/* the body is the packed file itself, not a form */
static void
api_restore(int fd, const char *body)
{
	const char *bad;
	char *copy;

	/* first only a check, so that a bad file changes nothing */
	if ((copy = strdup(body)) == NULL) {
		reply_err(fd, 500, "memory");
		return;
	}
	bad = cfg_unpack(copy, false, false);
	free(copy);
	if (bad == NULL && (copy = strdup(body)) != NULL) {
		bad = cfg_unpack(copy, true, false);
		free(copy);
	}
	if (bad != NULL) {
		reply_err(fd, strcmp(bad, "save") == 0 ? 500 : 400, bad);
		return;
	}
	/* the address stays, and with it those of the devices */
	if (!lan_move(listen_addr))
		syslog(LOG_ERR, "restore: LAN address");
	reply_json(fd, 200, "{\"saved\":true}");
	/* the services again, after the answer has gone */
	(void)system("/bin/sh /etc/rc.router apply >>/tmp/apply.log 2>&1 &");
}

/* spwebd -S: the packed settings to stdout; -L: from stdin into /etc */
static int
cfg_cli(bool load)
{
	struct buf b = { NULL, 0, 0 };
	char tmp[1024];
	const char *bad;
	ssize_t n;

	if (!load) {
		cfg_pack(&b);
		if (b.p == NULL || write(STDOUT_FILENO, b.p, b.len) !=
		    (ssize_t)b.len)
			return 1;
		return 0;
	}
	while (b.len < MAXREQ && (n = read(STDIN_FILENO, tmp, sizeof(tmp))) > 0)
		bput(&b, tmp, (size_t)n);
	if (b.p == NULL)
		errx(1, "settings: empty");
	if ((bad = cfg_unpack(b.p, true, true)) != NULL)
		errx(1, "settings: %s", bad);
	return 0;
}

/* ---- technician tools ---- */

/*
 * One tool runs at a time, in the background, so the dashboard keeps
 * answering.  A supervisor child starts the program (always with execv,
 * never through a shell), sends its output to TOOLOUT and stops it at
 * the time limit.  The page polls GET /api/tool for the text.
 */
#define TOOLOUT		"/tmp/tool.out"
#define TOOLPCAP	"/tmp/capture.pcap"
#define TOOLTAIL	24576

static pid_t	tool_pid;
static char	tool_name[16];
static time_t	tool_started;
static int	listen_fd = -1;

static bool
tool_running(void)
{
	int st;
	pid_t r;

	if (tool_pid <= 0)
		return false;
	r = waitpid(tool_pid, &st, WNOHANG);
	if (r == tool_pid || (r < 0 && errno == ECHILD)) {
		tool_pid = 0;
		return false;
	}
	return true;
}

static void
tool_stop(void)
{
	int i;

	if (!tool_running())
		return;
	kill(-tool_pid, SIGTERM);
	for (i = 0; i < 15 && tool_running(); i++)
		usleep(100000);
	if (tool_running()) {
		kill(-tool_pid, SIGKILL);
		(void)waitpid(tool_pid, NULL, 0);
		tool_pid = 0;
	}
}

/* name or address to addresses, and an address back to a name */
static void
tool_dns(const char *target, const char *unused)
{
	struct addrinfo hints, *res, *ai;
	struct timeval t0, t1;
	char host[NI_MAXHOST];
	int e;

	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_STREAM;
	gettimeofday(&t0, NULL);
	e = getaddrinfo(target, NULL, &hints, &res);
	gettimeofday(&t1, NULL);
	printf("%s: ", target);
	if (e != 0) {
		printf("%s\n", gai_strerror(e));
	} else {
		printf("\n");
		for (ai = res; ai != NULL; ai = ai->ai_next) {
			if (getnameinfo(ai->ai_addr, ai->ai_addrlen, host,
			    sizeof(host), NULL, 0, NI_NUMERICHOST) == 0)
				printf("  address %s\n", host);
			if (getnameinfo(ai->ai_addr, ai->ai_addrlen, host,
			    sizeof(host), NULL, 0, NI_NAMEREQD) == 0)
				printf("  name    %s\n", host);
		}
		freeaddrinfo(res);
	}
	printf("answer in %ld ms\n", (long)((t1.tv_sec - t0.tv_sec) * 1000 +
	    (t1.tv_usec - t0.tv_usec) / 1000));
}

/* IPv4 address, netmask and broadcast address of an interface */
static bool
if_inet(const char *ifname, struct in_addr *addr, struct in_addr *mask,
    struct in_addr *brd)
{
	struct ifaddrs *ifa, *i;
	bool ok = false;

	if (getifaddrs(&ifa) != 0)
		return false;
	for (i = ifa; i != NULL && !ok; i = i->ifa_next) {
		if (strcmp(i->ifa_name, ifname) != 0 || i->ifa_addr == NULL ||
		    i->ifa_addr->sa_family != AF_INET ||
		    i->ifa_netmask == NULL)
			continue;
		*addr = ((struct sockaddr_in *)(void *)i->ifa_addr)->sin_addr;
		*mask = ((struct sockaddr_in *)(void *)i->ifa_netmask)->sin_addr;
		brd->s_addr = addr->s_addr | ~mask->s_addr;
		ok = true;
	}
	freeifaddrs(ifa);
	return ok;
}

/*
 * Every address of the interface's network gets one small UDP packet,
 * which makes the kernel ask for it with ARP; then the ARP table shows
 * who is there, also devices that do not answer ping.
 */
static void
tool_sweep(const char *ifname, const char *unused)
{
	struct in_addr addr, mask, brd;
	struct sockaddr_in sin;
	char line[256], tag[32];
	uint32_t net, last, h;
	int s, n = 0;
	FILE *f;

	if (!if_inet(ifname, &addr, &mask, &brd)) {
		printf("%s has no IPv4 address\n", ifname);
		return;
	}
	/* at most 254 addresses around our own */
	if (ntohl(mask.s_addr) < 0xffffff00U)
		mask.s_addr = htonl(0xffffff00U);
	net = ntohl(addr.s_addr & mask.s_addr);
	last = net | ~ntohl(mask.s_addr);
	if ((s = socket(AF_INET, SOCK_DGRAM, 0)) < 0)
		return;
	memset(&sin, 0, sizeof(sin));
	sin.sin_len = sizeof(sin);
	sin.sin_family = AF_INET;
	sin.sin_port = htons(9);
	for (h = net + 1; h < last; h++) {
		if (h == ntohl(addr.s_addr))
			continue;
		sin.sin_addr.s_addr = htonl(h);
		(void)sendto(s, "", 1, 0, (struct sockaddr *)&sin, sizeof(sin));
		if ((h & 3) == 0)
			usleep(10000);
	}
	close(s);
	sleep(2);
	sin.sin_addr.s_addr = htonl(net);
	printf("network %s/%d on %s\n", inet_ntoa(sin.sin_addr),
	    32 - (ffs((int)ntohl(mask.s_addr)) - 1), ifname);
	snprintf(tag, sizeof(tag), " on %s ", ifname);
	if ((f = popen("/usr/sbin/arp -an", "r")) == NULL)
		return;
	while (fgets(line, sizeof(line), f) != NULL) {
		char *ip = strchr(line, '('), *e, *at;

		if (strstr(line, tag) == NULL || strstr(line, "incomplete") ||
		    ip == NULL || (e = strchr(ip, ')')) == NULL ||
		    (at = strstr(e, " at ")) == NULL)
			continue;
		*e = '\0';
		at += 4;
		at[strcspn(at, " \n")] = '\0';
		printf("  %-16s %s\n", ip + 1, at);
		n++;
	}
	pclose(f);
	printf("%d device%s answered\n", n, n == 1 ? "" : "s");
}

/* Wake-on-LAN magic packet to the interface's broadcast address */
static void
tool_wol(const char *mac, const char *ifname)
{
	struct in_addr addr, mask, brd;
	struct sockaddr_in sin;
	unsigned int m[6];
	u_char pkt[102];
	int s, i, on = 1;

	if (sscanf(mac, "%2x:%2x:%2x:%2x:%2x:%2x", &m[0], &m[1], &m[2], &m[3],
	    &m[4], &m[5]) != 6 || !if_inet(ifname, &addr, &mask, &brd) ||
	    (s = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
		printf("cannot send on %s\n", ifname);
		return;
	}
	memset(pkt, 0xff, 6);
	for (i = 6; i < (int)sizeof(pkt); i++)
		pkt[i] = (u_char)m[i % 6];
	setsockopt(s, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
	memset(&sin, 0, sizeof(sin));
	sin.sin_len = sizeof(sin);
	sin.sin_family = AF_INET;
	sin.sin_port = htons(9);
	sin.sin_addr = brd;
	for (i = 0; i < 3; i++) {
		if (sendto(s, pkt, sizeof(pkt), 0, (struct sockaddr *)&sin,
		    sizeof(sin)) < 0) {
			printf("send: %s\n", strerror(errno));
			break;
		}
		usleep(100000);
	}
	close(s);
	if (i == 3)
		printf("magic packet for %s sent 3 times to %s on %s\n", mac,
		    inet_ntoa(brd), ifname);
}

/*
 * Who hands out addresses here?  One DHCPDISCOVER from a made-up client,
 * then every server that offers is listed.  More than one answer on a
 * network usually means a forgotten router or access point.
 */
static void
tool_dhcp(const char *ifname, const char *unused)
{
	struct in_addr addr, mask, brd, a;
	struct sockaddr_in sin, from;
	struct timeval tv, end, now;
	u_char pkt[548], buf[1500], *o, *oe;
	uint32_t xid, seen[16];
	socklen_t fl;
	fd_set rf;
	ssize_t n;
	int s, on = 1, nseen = 0, i;
	bool own;

	if (!if_inet(ifname, &addr, &mask, &brd)) {
		printf("%s has no IPv4 address\n", ifname);
		return;
	}
	/* our own server on this interface does not hear our question */
	own = (strcmp(ifname, "bcmeth0") == 0 &&
	    access("/var/run/spdhcpd.pid", F_OK) == 0) ||
	    (strcmp(ifname, "lan1") == 0 &&
	    access("/var/run/spdhcpd1.pid", F_OK) == 0);
	if ((s = socket(AF_INET, SOCK_DGRAM, 0)) < 0)
		return;
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
	setsockopt(s, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on));
	setsockopt(s, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
	memset(&sin, 0, sizeof(sin));
	sin.sin_len = sizeof(sin);
	sin.sin_family = AF_INET;
	sin.sin_port = htons(68);
	if (bind(s, (struct sockaddr *)&sin, sizeof(sin)) < 0) {
		printf("cannot listen on the DHCP client port: %s\n",
		    strerror(errno));
		return;
	}
	xid = arc4random();
	memset(pkt, 0, sizeof(pkt));
	pkt[0] = 1;			/* BOOTREQUEST */
	pkt[1] = 1;			/* Ethernet */
	pkt[2] = 6;
	memcpy(pkt + 4, &xid, 4);
	pkt[10] = 0x80;			/* answer by broadcast */
	pkt[28] = 0x02;			/* made-up client address */
	arc4random_buf(pkt + 29, 5);
	memcpy(pkt + 236, "\x63\x82\x53\x63", 4);
	o = pkt + 240;
	*o++ = 53; *o++ = 1; *o++ = 1;	/* DHCPDISCOVER */
	*o++ = 55; *o++ = 3; *o++ = 1; *o++ = 3; *o++ = 6;
	*o++ = 255;
	sin.sin_port = htons(67);
	sin.sin_addr = brd;
	if (sendto(s, pkt, 300, 0, (struct sockaddr *)&sin, sizeof(sin)) < 0) {
		printf("send: %s\n", strerror(errno));
		return;
	}
	printf("asked on %s (%s), waiting 5 s\n", ifname, inet_ntoa(brd));
	fflush(stdout);
	gettimeofday(&end, NULL);
	end.tv_sec += 5;
	for (;;) {
		gettimeofday(&now, NULL);
		if (!timercmp(&now, &end, <))
			break;
		timersub(&end, &now, &tv);
		FD_ZERO(&rf);
		FD_SET(s, &rf);
		if (select(s + 1, &rf, NULL, NULL, &tv) <= 0)
			break;
		fl = sizeof(from);
		n = recvfrom(s, buf, sizeof(buf), 0, (struct sockaddr *)&from,
		    &fl);
		if (n < 244 || buf[0] != 2 || memcmp(buf + 4, &xid, 4) != 0 ||
		    memcmp(buf + 236, "\x63\x82\x53\x63", 4) != 0)
			continue;
		uint32_t server = from.sin_addr.s_addr, router = 0, dns = 0;
		uint32_t lease = 0, nm = 0;
		for (o = buf + 240, oe = buf + n; o < oe && *o != 255; ) {
			if (*o == 0) {
				o++;
				continue;
			}
			if (o + 2 > oe || o + 2 + o[1] > oe)
				break;
			if (o[1] >= 4) {
				if (*o == 54) memcpy(&server, o + 2, 4);
				else if (*o == 3) memcpy(&router, o + 2, 4);
				else if (*o == 6) memcpy(&dns, o + 2, 4);
				else if (*o == 1) memcpy(&nm, o + 2, 4);
				else if (*o == 51) memcpy(&lease, o + 2, 4);
			}
			o += 2 + o[1];
		}
		for (i = 0; i < nseen && seen[i] != server; i++)
			;
		if (i < nseen || nseen == 16)
			continue;
		seen[nseen++] = server;
		a.s_addr = server;
		printf("server %s%s\n", inet_ntoa(a),
		    server == addr.s_addr ? "  (this router)" : "");
		memcpy(&a, buf + 16, 4);
		printf("  offers  %s", inet_ntoa(a));
		a.s_addr = nm;
		printf(" mask %s\n", inet_ntoa(a));
		a.s_addr = router;
		printf("  gateway %s", inet_ntoa(a));
		a.s_addr = dns;
		printf("  dns %s  lease %u s\n", inet_ntoa(a),
		    (unsigned)ntohl(lease));
		fflush(stdout);
	}
	close(s);
	if (own && nseen == 0)
		printf("only this router gives addresses here, "
		    "as it should be\n");
	else if (own)
		printf("WARNING: %d other DHCP server%s besides this router\n",
		    nseen, nseen == 1 ? "" : "s");
	else if (nseen == 0)
		printf("no DHCP server answered\n");
	else if (nseen == 1)
		printf("1 DHCP server, as it should be\n");
	else
		printf("WARNING: %d DHCP servers answer on this network\n",
		    nseen);
}

static bool
tool_start(int cfd, const char *name, char *const argv[], int secs,
    void (*fn)(const char *, const char *), const char *arg1,
    const char *arg2)
{
	pid_t pid, kid;
	int out, i, st;

	tool_stop();
	unlink(TOOLOUT);
	if ((pid = fork()) < 0)
		return false;
	if (pid > 0) {
		tool_pid = pid;
		strlcpy(tool_name, name, sizeof(tool_name));
		tool_started = time(NULL);
		return true;
	}
	/* supervisor */
	setsid();
	close(cfd);
	if (listen_fd >= 0)
		close(listen_fd);
	if ((out = open(TOOLOUT, O_WRONLY | O_CREAT | O_TRUNC, 0600)) < 0)
		_exit(1);
	dup2(out, STDOUT_FILENO);
	dup2(out, STDERR_FILENO);
	if (out > STDERR_FILENO)
		close(out);
	if ((kid = fork()) == 0) {
		if (argv != NULL) {
			execv(argv[0], argv);
			printf("%s: %s\n", argv[0], strerror(errno));
		} else {
			fn(arg1, arg2);
			fflush(stdout);
		}
		_exit(127);
	}
	if (kid < 0)
		_exit(1);
	for (i = 0; i < secs * 5; i++) {
		if (waitpid(kid, &st, WNOHANG) != 0)
			_exit(0);
		usleep(200000);
	}
	kill(kid, SIGTERM);
	for (i = 0; i < 10; i++) {
		if (waitpid(kid, &st, WNOHANG) != 0)
			break;
		usleep(100000);
	}
	if (i == 10) {
		kill(kid, SIGKILL);
		(void)waitpid(kid, &st, 0);
	}
	dprintf(STDOUT_FILENO, "\n-- stopped at the %d s limit --\n", secs);
	_exit(0);
}

static bool
valid_ifname(const char *s)
{
	size_t i, l = strlen(s);

	if (l == 0 || l >= IFNAMSIZ)
		return false;
	for (i = 0; i < l; i++)
		if (!isalnum((u_char)s[i]))
			return false;
	return if_nametoindex(s) != 0;
}

/* pcap filter text: one argument for tcpdump, plain characters only */
static bool
valid_filter(const char *s)
{
	if (strlen(s) > 120)
		return false;
	for (; *s; s++)
		if (!isalnum((u_char)*s) && strchr(" .:/()!=<>&|-[]", *s) == NULL)
			return false;
	return true;
}

static void
api_tool(int fd, struct kv *f)
{
	const char *tool = kv_get(f, "tool"), *target = kv_get(f, "target");
	const char *iface = kv_get(f, "iface"), *filter = kv_get(f, "filter");
	static char a1[64], a2[64], a3[300];
	char *argv[20];
	struct in_addr a;
	long port, secs, count;
	int n = 0, limit = 20;
	void (*fn)(const char *, const char *) = NULL;
	const char *arg1 = target, *arg2 = NULL;
	unsigned int m[6];

	if (tool == NULL) {
		reply_err(fd, 400, "invalid");
		return;
	}
	if (target == NULL)
		target = "";
	if (strcmp(tool, "stop") == 0) {
		tool_stop();
		reply_json(fd, 200, "{\"stopped\":true}");
		return;
	}
	if (strcmp(tool, "ping") == 0 || strcmp(tool, "trace") == 0 ||
	    strcmp(tool, "port") == 0 || strcmp(tool, "dns") == 0) {
		if (!valid_ip(target, &a) && !valid_name(target)) {
			reply_err(fd, 400, "target");
			return;
		}
	}
	if (strcmp(tool, "ping") == 0) {
		argv[n++] = __UNCONST("/sbin/ping");
		argv[n++] = __UNCONST("-n");
		argv[n++] = __UNCONST("-c");
		argv[n++] = __UNCONST("5");
		argv[n++] = __UNCONST("-w");
		argv[n++] = __UNCONST("10");
		argv[n++] = __UNCONST(target);
		limit = 15;
	} else if (strcmp(tool, "trace") == 0) {
		argv[n++] = __UNCONST("/usr/sbin/traceroute");
		argv[n++] = __UNCONST("-n");
		argv[n++] = __UNCONST("-q");
		argv[n++] = __UNCONST("1");
		argv[n++] = __UNCONST("-w");
		argv[n++] = __UNCONST("2");
		argv[n++] = __UNCONST("-m");
		argv[n++] = __UNCONST("20");
		argv[n++] = __UNCONST(target);
		limit = 50;
	} else if (strcmp(tool, "port") == 0) {
		if (!num(kv_get(f, "port"), 1, 65535, &port)) {
			reply_err(fd, 400, "port");
			return;
		}
		snprintf(a1, sizeof(a1), "%ld", port);
		argv[n++] = __UNCONST("/usr/bin/nc");
		argv[n++] = __UNCONST("-z");
		argv[n++] = __UNCONST("-v");
		argv[n++] = __UNCONST("-w");
		argv[n++] = __UNCONST("3");
		argv[n++] = __UNCONST(target);
		argv[n++] = a1;
		limit = 8;
	} else if (strcmp(tool, "dns") == 0) {
		fn = tool_dns;
		limit = 12;
	} else if (strcmp(tool, "sweep") == 0 || strcmp(tool, "dhcpd") == 0 ||
	    strcmp(tool, "wol") == 0 || strcmp(tool, "lldp") == 0 ||
	    strcmp(tool, "vlan") == 0) {
		if (iface == NULL || !valid_ifname(iface)) {
			reply_err(fd, 400, "iface");
			return;
		}
		strlcpy(a2, iface, sizeof(a2));
		if (strcmp(tool, "sweep") == 0) {
			fn = tool_sweep;
			arg1 = a2;
			limit = 15;
		} else if (strcmp(tool, "dhcpd") == 0) {
			fn = tool_dhcp;
			arg1 = a2;
			limit = 10;
		} else if (strcmp(tool, "wol") == 0) {
			if (strlen(target) != 17 || sscanf(target,
			    "%2x:%2x:%2x:%2x:%2x:%2x", &m[0], &m[1], &m[2],
			    &m[3], &m[4], &m[5]) != 6) {
				reply_err(fd, 400, "mac");
				return;
			}
			fn = tool_wol;
			arg2 = a2;
			limit = 5;
		} else {
			bool lldp = strcmp(tool, "lldp") == 0;

			argv[n++] = __UNCONST("/usr/sbin/tcpdump");
			argv[n++] = __UNCONST("-n");
			argv[n++] = __UNCONST(lldp ? "-v" : "-e");
			argv[n++] = __UNCONST("-l");
			argv[n++] = __UNCONST("-i");
			argv[n++] = a2;
			argv[n++] = __UNCONST("-s");
			argv[n++] = __UNCONST("1500");
			argv[n++] = __UNCONST("-c");
			argv[n++] = __UNCONST(lldp ? "1" : "40");
			/* LLDP, or CDP's multicast address */
			argv[n++] = __UNCONST(lldp ? "ether proto 0x88cc or "
			    "ether dst 01:00:0c:cc:cc:cc" : "vlan");
			limit = lldp ? 65 : 20;
		}
	} else if (strcmp(tool, "scan") == 0) {
		/* rc.router brings the radio up for it when the Wi-Fi is off */
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("scan");
	} else if (strcmp(tool, "radio") == 0) {
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("radio");
	} else if (strcmp(tool, "rxgain") == 0) {
		if (strlen(target) != 1 || *target < '0' || *target > '5') {
			reply_err(fd, 400, "target");
			return;
		}
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("rxgain");
		argv[n++] = __UNCONST(target);
	} else if (strcmp(tool, "txset") == 0) {
		if (strlen(target) != 1 || *target < '0' || *target > '3') {
			reply_err(fd, 400, "target");
			return;
		}
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("txset");
		argv[n++] = __UNCONST(target);
	} else if (strcmp(tool, "led") == 0) {
		/* "33 1": pin and 0 off, 1 on, 2 slow, 3 fast */
		strlcpy(a1, target, sizeof(a1));
		if (strlen(a1) != 4 || a1[2] != ' ' || a1[3] < '0' ||
		    a1[3] > '3' || (a1[2] = '\0', !led_pin(a1))) {
			reply_err(fd, 400, "target");
			return;
		}
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("led");
		argv[n++] = a1;
		argv[n++] = a1 + 3;
	} else if (strcmp(tool, "logs") == 0) {
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("logs");
	} else if (strcmp(tool, "wmm") == 0) {
		if (strcmp(target, "0") != 0 && strcmp(target, "1") != 0) {
			reply_err(fd, 400, "target");
			return;
		}
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("wmm");
		argv[n++] = __UNCONST(target);
	} else if (strcmp(tool, "stacap") == 0) {
		if (strncmp(target, "0x", 2) != 0 || strlen(target) > 7 ||
		    target[2] == '\0' || strspn(target + 2,
		    "0123456789abcdef") != strlen(target + 2)) {
			reply_err(fd, 400, "target");
			return;
		}
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("stacap");
		argv[n++] = __UNCONST(target);
	} else if (strcmp(tool, "rxset") == 0) {
		if (*target == '\0' || strlen(target) > 120 ||
		    strspn(target, "0123456789abcdeft.=,") != strlen(target)) {
			reply_err(fd, 400, "target");
			return;
		}
		argv[n++] = __UNCONST("/bin/sh");
		argv[n++] = __UNCONST("/etc/rc.router");
		argv[n++] = __UNCONST("rxset");
		argv[n++] = __UNCONST(target);
	} else if (strcmp(tool, "klog") == 0) {
		argv[n++] = __UNCONST("/sbin/dmesg");
	} else if (strcmp(tool, "arp") == 0) {
		argv[n++] = __UNCONST("/usr/sbin/arp");
		argv[n++] = __UNCONST("-an");
	} else if (strcmp(tool, "routes") == 0) {
		argv[n++] = __UNCONST("/usr/bin/netstat");
		argv[n++] = __UNCONST("-rnf");
		argv[n++] = __UNCONST("inet");
	} else if (strcmp(tool, "ifs") == 0) {
		argv[n++] = __UNCONST("/usr/bin/netstat");
		argv[n++] = __UNCONST("-in");
	} else if (strcmp(tool, "conns") == 0) {
		argv[n++] = __UNCONST("/sbin/npfctl");
		argv[n++] = __UNCONST("list");
	} else if (strcmp(tool, "sniff") == 0 || strcmp(tool, "capture") == 0) {
		bool pcap = strcmp(tool, "capture") == 0;

		if (iface == NULL || !valid_ifname(iface) ||
		    !num(kv_get(f, "secs"), 1, 120, &secs) ||
		    (filter != NULL && !valid_filter(filter))) {
			reply_err(fd, 400, "capture");
			return;
		}
		/* never the dashboard's own traffic */
		if (filter != NULL && *filter != '\0')
			snprintf(a3, sizeof(a3), "not (host %s and tcp port 80)"
			    " and (%s)", listen_addr, filter);
		else
			snprintf(a3, sizeof(a3), "not (host %s and tcp port 80)",
			    listen_addr);
		count = pcap ? 5000 : 300;
		snprintf(a1, sizeof(a1), "%ld", count);
		strlcpy(a2, iface, sizeof(a2));
		argv[n++] = __UNCONST("/usr/sbin/tcpdump");
		argv[n++] = __UNCONST("-n");
		argv[n++] = __UNCONST("-i");
		argv[n++] = a2;
		argv[n++] = __UNCONST("-c");
		argv[n++] = a1;
		if (pcap) {
			unlink(TOOLPCAP);
			argv[n++] = __UNCONST("-s");
			argv[n++] = __UNCONST("0");
			argv[n++] = __UNCONST("-U");
			argv[n++] = __UNCONST("-w");
			argv[n++] = __UNCONST(TOOLPCAP);
		} else {
			argv[n++] = __UNCONST("-l");
			argv[n++] = __UNCONST("-q");
		}
		argv[n++] = a3;
		limit = (int)secs;
	} else {
		reply_err(fd, 400, "tool");
		return;
	}
	argv[n] = NULL;
	fprintf(stderr, "tool: %s\n", tool);
	if (!tool_start(fd, tool, fn != NULL ? NULL : argv, limit, fn, arg1,
	    arg2))
		reply_err(fd, 500, "fork");
	else
		reply_json(fd, 200, "{\"started\":true}");
}

static void
api_tool_get(int fd)
{
	struct buf b = { NULL, 0, 0 };
	struct stat st;
	bool run = tool_running();
	char *out = NULL;
	int o;

	if ((o = open(TOOLOUT, O_RDONLY)) >= 0) {
		if (fstat(o, &st) == 0 && (out = malloc(TOOLTAIL + 1)) != NULL) {
			ssize_t n;
			if (st.st_size > TOOLTAIL)
				lseek(o, st.st_size - TOOLTAIL, SEEK_SET);
			n = read(o, out, TOOLTAIL);
			out[n > 0 ? n : 0] = '\0';
		}
		close(o);
	}
	bput(&b, "{", 1);
	bprintf(&b, "\"running\":%s,", run ? "true" : "false");
	bkv(&b, "tool", tool_name);
	bprintf(&b, "\"secs\":%ld,", tool_started ?
	    (long)(time(NULL) - tool_started) : 0L);
	bprintf(&b, "\"pcap\":%lld,", stat(TOOLPCAP, &st) == 0 ?
	    (long long)st.st_size : 0LL);
	bkv(&b, "out", out != NULL ? out : "");
	bend(&b, '}');
	free(out);
	if (b.p == NULL)
		reply_err(fd, 500, "nomem");
	else
		reply_json(fd, 200, b.p);
	free(b.p);
}

/* the capture file, for Wireshark */
static void
api_pcap(int fd)
{
	struct stat st;
	char *p = NULL;
	ssize_t n = -1;
	int o;

	if (tool_running() && strcmp(tool_name, "capture") == 0) {
		reply_err(fd, 400, "running");
		return;
	}
	if ((o = open(TOOLPCAP, O_RDONLY)) >= 0) {
		if (fstat(o, &st) == 0 && st.st_size > 0 &&
		    st.st_size <= 16 * 1024 * 1024 &&
		    (p = malloc((size_t)st.st_size)) != NULL)
			n = read(o, p, (size_t)st.st_size);
		close(o);
	}
	if (n <= 0)
		reply_err(fd, 404, "nocapture");
	else
		reply(fd, 200, "application/vnd.tcpdump.pcap", p, (size_t)n);
	free(p);
}

/* ---- a new system in flash ---- */

/*
 * The dashboard sends the file in pieces (POST /api/update/data/OFFSET),
 * so that one long request does not hold up everybody else.  spupdate
 * checks and writes it; it runs on its own and the page polls
 * GET /api/update for its state.
 */
#define UPDFILE		"/tmp/update.spfw"
#define UPDSTATE	"/tmp/update.state"
#define UPDMAX		(6 * 1024 * 1024)
#define SPUPDATE	"/usr/sbin/spupdate"

static pid_t	update_pid;

static bool
update_running(void)
{
	int st;
	pid_t r;

	if (update_pid <= 0)
		return false;
	r = waitpid(update_pid, &st, WNOHANG);
	if (r == update_pid || (r < 0 && errno == ECHILD)) {
		update_pid = 0;
		return false;
	}
	return true;
}

/* the key=value output of spupdate as a JSON object, with its exit code */
static void
api_update_check(int fd)
{
	struct buf b = { NULL, 0, 0 };
	char line[160], *v;
	FILE *p;

	if ((p = popen(SPUPDATE " check " UPDFILE " 2>/dev/null", "r")) ==
	    NULL) {
		reply_err(fd, 500, "check");
		return;
	}
	bput(&b, "{", 1);
	while (fgets(line, sizeof(line), p) != NULL) {
		line[strcspn(line, "\n")] = '\0';
		if ((v = strchr(line, '=')) == NULL)
			continue;
		*v++ = '\0';
		bkv(&b, line, v);
	}
	bend(&b, '}');
	if (pclose(p) != 0)
		unlink(UPDFILE);
	reply_json(fd, 200, b.p != NULL ? b.p : "{}");
	free(b.p);
}

static void
api_update_get(int fd)
{
	struct buf b = { NULL, 0, 0 };
	char line[64], ver[256];
	size_t len = sizeof(ver);
	bool running = update_running();
	FILE *p;

	bprintf(&b, "{\"running\":%s,", running ? "true" : "false");
	if (sysctlbyname("kern.version", ver, &len, NULL, 0) == 0) {
		ver[sizeof(ver) - 1] = '\0';
		ver[strcspn(ver, "\n")] = '\0';
		bkv(&b, "version", ver);
	}
	/* not while it writes: this reads the flash too */
	if (!running &&
	    (p = popen(SPUPDATE " next 2>/dev/null", "r")) != NULL) {
		if (fgets(line, sizeof(line), p) != NULL) {
			line[strcspn(line, "\n")] = '\0';
			bkv(&b, "next", line);
		}
		pclose(p);
	}
	/* the two systems in flash: which run, which was given up */
	if (!running &&
	    (p = popen(SPUPDATE " info 2>/dev/null", "r")) != NULL) {
		while (fgets(ver, sizeof(ver), p) != NULL) {
			char *eq = strchr(ver, '=');

			ver[strcspn(ver, "\n")] = '\0';
			if (eq == NULL)
				continue;
			*eq = '\0';
			if (strcmp(ver, "new") == 0 ||
			    strcmp(ver, "prev") == 0 ||
			    strcmp(ver, "running") == 0 ||
			    strcmp(ver, "fell") == 0 ||
			    strcmp(ver, "ok") == 0) {
				strlcpy(line, "slot_", sizeof(line));
				strlcat(line, ver, sizeof(line));
				bkv(&b, line, eq + 1);
			}
		}
		pclose(p);
	}
	status_file_kv(&b, "state", UPDSTATE);
	bend(&b, '}');
	reply_json(fd, 200, b.p != NULL ? b.p : "{}");
	free(b.p);
}

static void
api_update_data(int fd, const struct req *r, const char *offstr)
{
	struct stat sb;
	long off;
	bool good;
	int o;

	if (!num(offstr, 0, UPDMAX, &off) || r->bodylen == 0 ||
	    off + (long)r->bodylen > UPDMAX) {
		reply_err(fd, 400, "size");
		return;
	}
	if ((o = open(UPDFILE, O_WRONLY | O_CLOEXEC | O_NOFOLLOW |
	    (off == 0 ? O_CREAT | O_TRUNC : O_APPEND), 0600)) < 0) {
		reply_err(fd, 500, "save");
		return;
	}
	/* the pieces in their order, none twice */
	good = fstat(o, &sb) == 0 && sb.st_size == off &&
	    write(o, r->body, r->bodylen) == (ssize_t)r->bodylen;
	close(o);
	if (good)
		reply_json(fd, 200, "{\"saved\":true}");
	else
		reply_err(fd, 400, "order");
}

static void
api_update_write(int fd)
{
	char *argv[] = { __UNCONST(SPUPDATE), __UNCONST("write"),
	    __UNCONST(UPDFILE), __UNCONST(UPDSTATE), NULL };
	int o;

	if (access(UPDFILE, R_OK) < 0) {
		reply_err(fd, 400, "nofile");
		return;
	}
	if (!writefile(UPDSTATE, "step=check\npct=0\n", 0600)) {
		reply_err(fd, 500, "save");
		return;
	}
	syslog(LOG_NOTICE, "update of the system in flash started");
	if ((update_pid = fork()) == 0) {
		setsid();
		if ((o = open("/tmp/update.log", O_WRONLY | O_CREAT |
		    O_TRUNC, 0600)) >= 0) {
			dup2(o, STDOUT_FILENO);
			dup2(o, STDERR_FILENO);
		}
		/* the sockets close on exec */
		execv(argv[0], argv);
		_exit(127);
	}
	if (update_pid < 0) {
		update_pid = 0;
		reply_err(fd, 500, "fork");
		return;
	}
	reply_json(fd, 200, "{\"started\":true}");
}

static int
read_req(int fd, char *buf, size_t size, struct req *r)
{
	size_t len = 0, clen = 0;
	char *hend = NULL, *line, *next, *colon, *v;
	ssize_t n;

	memset(r, 0, sizeof(*r));
	for (;;) {
		if (len >= size - 1)
			return 413;
		n = read(fd, buf + len, size - 1 - len);
		if (n <= 0)
			return -1;
		len += (size_t)n;
		buf[len] = '\0';
		if (hend == NULL && (hend = strstr(buf, "\r\n\r\n")) != NULL) {
			*hend = '\0';
			hend += 4;
			/* request line */
			line = buf;
			if ((next = strstr(line, "\r\n")) != NULL) {
				*next = '\0';
				next += 2;
			}
			r->method = strsep(&line, " ");
			r->path = strsep(&line, " ");
			if (r->method == NULL || r->path == NULL)
				return 400;
			for (line = next; line != NULL; line = next) {
				if ((next = strstr(line, "\r\n")) != NULL) {
					*next = '\0';
					next += 2;
				}
				if ((colon = strchr(line, ':')) == NULL)
					continue;
				*colon = '\0';
				for (v = colon + 1; *v == ' ' || *v == '\t'; v++)
					;
				if (strcasecmp(line, "Host") == 0)
					r->host = v;
				else if (strcasecmp(line, "X-Panel-Key") == 0)
					r->key = v;
				else if (strcasecmp(line, "X-Requested-With") == 0)
					r->xrw = v;
				else if (strcasecmp(line, "Content-Length") == 0) {
					long l;
					if (!num(v, 0, (long)size, &l))
						return 400;
					clen = (size_t)l;
				}
			}
			if ((size_t)(hend - buf) + clen >= size)
				return 413;
		}
		if (hend != NULL && (size_t)(buf + len - hend) >= clen) {
			r->body = hend;
			r->bodylen = clen;
			hend[clen] = '\0';
			return 0;
		}
	}
}

static void
handle(int fd)
{
	static char buf[MAXREQ];
	struct req r;
	struct kv form = { 0 };
	char *key, *page;
	bool get, post;
	int e;

	cur_method = cur_path = NULL;
	if ((e = read_req(fd, buf, sizeof(buf), &r)) != 0) {
		if (e > 0)
			reply_err(fd, e, "request");
		return;
	}
	cur_method = r.method;
	cur_path = r.path;
	if (!host_ok(r.host)) {
		reply_err(fd, 403, "host");
		return;
	}
	get = strcmp(r.method, "GET") == 0;
	post = strcmp(r.method, "POST") == 0;

	if (strcmp(r.path, "/") == 0 || strcmp(r.path, "/index.html") == 0) {
		if (!get) {
			reply_err(fd, 405, "method");
		} else if ((page = readfile(pagefile, 262144)) == NULL) {
			reply_err(fd, 404, "page");
		} else {
			reply(fd, 200, "text/html; charset=utf-8", page,
			    strlen(page));
			free(page);
		}
		return;
	}
	if (strncmp(r.path, "/api/", 5) != 0) {
		reply_err(fd, 404, "path");
		return;
	}
	if (!get && !post) {
		reply_err(fd, 405, "method");
		return;
	}
	if (post && (r.xrw == NULL || *r.xrw == '\0')) {
		reply_err(fd, 403, "xrw");
		return;
	}

	key = key_load();
	if (key == NULL) {
		/* first start: only status (setup) and setting the key */
		if (get && strcmp(r.path, "/api/status") == 0)
			api_status(fd, true);
		else if (post && strcmp(r.path, "/api/key") == 0) {
			kv_form(&form, r.body);
			api_key(fd, &form);
			cfg_changed = true;
		} else
			reply_err(fd, 403, "setup");
		kv_free(&form);
		return;
	}
	if (get && strcmp(r.path, "/api/screen") == 0) {
		free(key);
		cur_method = cur_path = NULL;	/* polled, not logged */
		api_screen(fd);
		return;
	}
	if (r.key == NULL || !key_eq(r.key, key)) {
		free(key);
		sleep(1);	/* slow down guessing */
		reply_err(fd, 401, "key");
		return;
	}
	free(key);

	if (get && strcmp(r.path, "/api/status") == 0) {
		api_status(fd, false);
		return;
	}
	if (get && strcmp(r.path, "/api/tool") == 0) {
		cur_method = cur_path = NULL;	/* polled, keep the log short */
		api_tool_get(fd);
		return;
	}
	if (get && strcmp(r.path, "/api/watch") == 0) {
		char *w = readfile("/tmp/watch.json", 65536);	/* spwatch */

		reply_json(fd, 200, w != NULL && *w != '\0' ? w : "{}");
		free(w);
		return;
	}
	if (get && strcmp(r.path, "/api/backup") == 0) {
		api_backup(fd);
		return;
	}
	if (get && strcmp(r.path, "/api/capture.pcap") == 0) {
		api_pcap(fd);
		return;
	}
	if (get && strcmp(r.path, "/api/update") == 0) {
		cur_method = cur_path = NULL;	/* polled */
		api_update_get(fd);
		return;
	}
	if (!post) {
		reply_err(fd, 404, "path");
		return;
	}
	if (strncmp(r.path, "/api/update/", 12) == 0 ||
	    strcmp(r.path, "/api/factory") == 0 ||
	    strcmp(r.path, "/api/reboot") == 0) {
		if (update_running()) {
			reply_err(fd, 400, "updating");
			return;
		}
	}
	if (strncmp(r.path, "/api/update/data/", 17) == 0) {
		if (strcmp(r.path + 17, "0") != 0)
			cur_method = cur_path = NULL;	/* one log line */
		api_update_data(fd, &r, r.path + 17);
		return;
	}
	if (strcmp(r.path, "/api/update/check") == 0) {
		api_update_check(fd);
		return;
	}
	if (strcmp(r.path, "/api/update/back") == 0) {
		if (update_running() || system(SPUPDATE " back") != 0)
			reply_err(fd, 400, "noprev");
		else
			reply_json(fd, 200, "{\"saved\":true}");
		return;
	}
	if (strcmp(r.path, "/api/update/write") == 0) {
		api_update_write(fd);
		return;
	}
	/* everything but the tools and the block list (kept in RAM) */
	if (strcmp(r.path, "/api/tool") != 0 &&
	    strcmp(r.path, "/api/adlist") != 0 &&
	    strcmp(r.path, "/api/label") != 0 &&
	    strcmp(r.path, "/api/factory") != 0 &&
	    strcmp(r.path, "/api/reboot") != 0)
		cfg_changed = true;
	if (strcmp(r.path, "/api/restore") == 0) {
		api_restore(fd, r.body);
		return;
	}
	kv_form(&form, r.body);
	if (strcmp(r.path, "/api/key") == 0)
		api_key(fd, &form);
	else if (strcmp(r.path, "/api/dhcp") == 0)
		api_dhcp(fd, &form);
	else if (strcmp(r.path, "/api/wanport") == 0)
		api_wanport(fd, &form);
	else if (strcmp(r.path, "/api/lan1") == 0)
		api_lan1(fd, &form);
	else if (strcmp(r.path, "/api/passports") == 0)
		api_passports(fd, &form);
	else if (strcmp(r.path, "/api/mirror") == 0)
		api_mirror(fd, &form);
	else if (strcmp(r.path, "/api/wifi") == 0)
		api_wifi(fd, &form);
	else if (strcmp(r.path, "/api/wifinet") == 0)
		api_wifinet(fd, &form);
	else if (strcmp(r.path, "/api/mqtt") == 0)
		api_mqtt(fd, &form);
	else if (strcmp(r.path, "/api/block") == 0)
		api_block(fd, &form);
	else if (strcmp(r.path, "/api/tool") == 0)
		api_tool(fd, &form);
	else if (strcmp(r.path, "/api/adlist") == 0)
		api_adlist(fd, &form);
	else if (strcmp(r.path, "/api/devblock") == 0)
		api_devblock(fd, &form);
	else if (strcmp(r.path, "/api/forward") == 0)
		api_forward(fd, &form);
	else if (strcmp(r.path, "/api/static") == 0)
		api_static(fd, &form);
	else if (strcmp(r.path, "/api/dnsup") == 0)
		api_dnsup(fd, &form);
	else if (strcmp(r.path, "/api/hostname") == 0)
		api_hostname(fd, &form);
	else if (strcmp(r.path, "/api/lanip") == 0)
		api_lanip(fd, &form);
	else if (strcmp(r.path, "/api/screen") == 0)
		api_screenon(fd, &form);
	else if (strcmp(r.path, "/api/leds") == 0)
		api_leds(fd, &form);
	else if (strcmp(r.path, "/api/vpn") == 0)
		api_vpn(fd, &form);
	else if (strcmp(r.path, "/api/devtag") == 0)
		api_devtag(fd, &form);
	else if (strcmp(r.path, "/api/limit") == 0)
		api_limit(fd, &form);
	else if (strcmp(r.path, "/api/isolate") == 0)
		api_isolate(fd, &form);
	else if (strcmp(r.path, "/api/label") == 0)
		api_label(fd, &form);
	else if (strcmp(r.path, "/api/setup") == 0)
		api_setup(fd);
	else if (strcmp(r.path, "/api/factory") == 0) {
		const char *bad = flash_forget();

		if (bad != NULL) {
			reply_err(fd, 500, bad);
			kv_free(&form);
			return;
		}
		reply_json(fd, 200, "{\"rebooting\":true}");
		shutdown(fd, SHUT_WR);
		close(fd);
		syslog(LOG_NOTICE, "factory settings from the dashboard");
		sleep(1);
		reboot(RB_AUTOBOOT, NULL);
	} else if (strcmp(r.path, "/api/reboot") == 0) {
		reply_json(fd, 200, "{\"rebooting\":true}");
		shutdown(fd, SHUT_WR);
		close(fd);
		syslog(LOG_NOTICE, "reboot from the dashboard");
		sync();
		sleep(1);
		reboot(RB_AUTOBOOT, NULL);
	} else
		reply_err(fd, 404, "path");
	kv_free(&form);
}

static void
usage(void)
{
	fprintf(stderr, "usage: spwebd [-f] [-a addr] [-c router.conf] "
	    "[-k keyfile] [-p page]\n");
	exit(1);
}

int
main(int argc, char **argv)
{
	struct sockaddr_in sin;
	struct timeval tv = { 5, 0 };
	int ch, s, c, on = 1, fg = 0, cli = 0;

	while ((ch = getopt(argc, argv, "a:c:Ffk:Lp:RSWX")) != -1) {
		switch (ch) {
		case 'a':
			listen_addr = optarg;
			break;
		case 'c':
			conffile = optarg;
			break;
		case 'f':
			fg = 1;
			break;
		case 'k':
			keyfile = optarg;
			break;
		case 'p':
			pagefile = optarg;
			break;
		case 'L':
			cli = 2;
			break;
		case 'S':
			cli = 1;
			break;
		case 'W':
			cli = 3;
			break;
		case 'R':
			cli = 4;
			break;
		case 'F':
			cli = 5;
			break;
		case 'X':
			cli = 6;
			break;
		default:
			usage();
		}
	}
	if (argc != optind)
		usage();
	if (cli >= 3) {
		const char *bad = cli == 3 ? flash_save() :
		    cli == 4 ? flash_load() :
		    cli == 5 ? fact_apply() : flash_forget();

		if (bad != NULL)
			errx(1, "flash: %s", bad);
		if (cli == 6)
			reboot(RB_AUTOBOOT, NULL);
		return 0;
	}
	if (cli != 0)
		return cfg_cli(cli == 2);

	gethostname(myname, sizeof(myname));
	for (char *p = myname; *p; p++)
		*p = (char)tolower((u_char)*p);

	memset(&sin, 0, sizeof(sin));
	sin.sin_len = sizeof(sin);
	sin.sin_family = AF_INET;
	sin.sin_port = htons(80);
	if (inet_pton(AF_INET, listen_addr, &sin.sin_addr) != 1)
		errx(1, "bad address %s", listen_addr);
	if ((s = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0)) < 0)
		err(1, "socket");
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
	if (bind(s, (struct sockaddr *)&sin, sizeof(sin)) < 0)
		err(1, "bind %s:80", listen_addr);
	if (listen(s, 8) < 0)
		err(1, "listen");
	listen_fd = s;

	signal(SIGPIPE, SIG_IGN);
	signal(SIGCHLD, SIG_DFL);
	openlog("spwebd", LOG_PID, LOG_DAEMON);
	if (!fg && daemon(0, 0) < 0)
		err(1, "daemon");
	syslog(LOG_INFO, "listening on %s:80", listen_addr);

	for (;;) {
		c = accept4(s, NULL, NULL, SOCK_CLOEXEC);
		if (c < 0) {
			if (errno != EINTR)
				sleep(1);
			continue;
		}
		setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
		setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
		cfg_changed = false;
		handle(c);
		close(c);
		if (cfg_changed)
			(void)flash_save();
	}
}
