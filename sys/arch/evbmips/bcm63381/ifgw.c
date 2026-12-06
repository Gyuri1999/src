/*	$NetBSD$	*/

/*
 * ifgw: IPv4 packets that come in on one interface and are not for the
 * router itself leave through a chosen interface and gateway, whatever
 * the routing table says.  This gives the second LAN of the BCM63381
 * router its own Internet connection (NetBSD has one routing table and
 * npf no "route-to").
 *
 *	hw.ifgw.in	interface the packets come in on (lan1)
 *	hw.ifgw.out	interface they leave through (bnw0, wan0)
 *	hw.ifgw.gateway	next hop on that interface; 0.0.0.0 switches it off
 *
 * The hook runs before the packet filter on input, and runs the output
 * filters of the chosen interface itself, so NAT applies as usual.  The
 * answers come back through the normal path.  Packets larger than the
 * MTU of the outgoing interface are dropped.
 *
 * The same hooks count IPv4 bytes per device on the LAN side (bcmeth0
 * and lan1), by address: hw.ifgw.acct is a table of struct ifacct_ent,
 * read by the dashboard.  When the table is full the entry that was
 * quiet the longest is reused.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/mbuf.h>
#include <sys/socket.h>
#include <sys/sysctl.h>

#include <net/if.h>
#include <net/pfil.h>

#include <netinet/in.h>
#include <netinet/in_systm.h>
#include <netinet/in_var.h>
#include <netinet/ip.h>
#include <netinet/ip_var.h>

extern pfil_head_t	*inet_pfil_hook;	/* netinet/ip_input.c */

static char		ifgw_in[IFNAMSIZ];
static char		ifgw_out[IFNAMSIZ];
static struct in_addr	ifgw_gw;		/* 0: off */
static bool		ifgw_hooked;
static uint64_t		ifgw_npkts, ifgw_ndrops;

#define	IFACCT_N	64
struct ifacct_ent {
	uint32_t	addr;		/* network order; 0: free */
	uint32_t	last;		/* time_uptime of the last packet */
	uint64_t	rx;		/* bytes to the device */
	uint64_t	tx;		/* bytes from the device */
};
static struct ifacct_ent ifacct_tab[IFACCT_N];
static u_int		ifacct_hint;

static void
ifacct_count(struct mbuf *m, struct ifnet *ifp, int dir)
{
	struct ifacct_ent *e, *old;
	struct sockaddr_in sin;
	struct ip *ip;
	uint32_t a;
	u_int i;

	if ((strcmp(ifp->if_xname, "bcmeth0") != 0 &&
	    strcmp(ifp->if_xname, "lan1") != 0) ||
	    m->m_len < (int)sizeof(*ip))
		return;
	ip = mtod(m, struct ip *);
	a = dir == PFIL_IN ? ip->ip_src.s_addr : ip->ip_dst.s_addr;
	if (a == 0 || a == INADDR_BROADCAST || IN_MULTICAST(a))
		return;
	e = &ifacct_tab[ifacct_hint];
	if (e->addr != a) {
		old = NULL;
		for (i = 0, e = ifacct_tab; i < IFACCT_N; i++, e++) {
			if (e->addr == a)
				break;
			if (old == NULL || (old->addr != 0 &&
			    (e->addr == 0 || e->last < old->last)))
				old = e;
		}
		if (i == IFACCT_N) {
			/*
			 * New entries only for devices that sent something
			 * themselves: not the router's own addresses, not
			 * what a scan from here sends to empty addresses.
			 */
			struct in_addr ia = { .s_addr = a };

			if (dir != PFIL_IN)
				return;

			sockaddr_in_init(&sin, &ia, 0);
			if (in_broadcast(ia, ifp) ||
			    ifa_ifwithaddr(sintosa(&sin)) != NULL)
				return;
			e = old;
			e->addr = a;
			e->rx = e->tx = 0;
		}
		ifacct_hint = e - ifacct_tab;
	}
	e->last = (uint32_t)time_uptime;
	if (dir == PFIL_IN)
		e->tx += m->m_pkthdr.len;
	else
		e->rx += m->m_pkthdr.len;
}

static int
ifacct_out_hook(void *arg, struct mbuf **mp, struct ifnet *ifp, int dir)
{
	if (*mp != NULL)
		ifacct_count(*mp, ifp, PFIL_OUT);
	return 0;
}

static int
ifgw_hook(void *arg, struct mbuf **mp, struct ifnet *ifp, int dir)
{
	struct mbuf *m = *mp;
	struct sockaddr_in sin;
	struct ifnet *ofp;
	struct ip *ip;

	ifacct_count(m, ifp, PFIL_IN);
	if (ifgw_gw.s_addr == 0 || strcmp(ifp->if_xname, ifgw_in) != 0 ||
	    m->m_len < (int)sizeof(*ip))
		return 0;
	ip = mtod(m, struct ip *);
	/* for the router itself, or not to be forwarded at all */
	if (IN_MULTICAST(ip->ip_dst.s_addr) ||
	    ip->ip_dst.s_addr == INADDR_BROADCAST ||
	    in_broadcast(ip->ip_dst, ifp))
		return 0;
	sockaddr_in_init(&sin, &ip->ip_dst, 0);
	if (ifa_ifwithaddr(sintosa(&sin)) != NULL)
		return 0;
	/* ip_forward() answers a packet at the end of its life */
	if (ip->ip_ttl <= IPTTLDEC)
		return 0;

	if ((ofp = ifunit(ifgw_out)) == NULL ||
	    (ofp->if_flags & (IFF_UP | IFF_RUNNING)) != (IFF_UP | IFF_RUNNING) ||
	    (u_int)m->m_pkthdr.len > ofp->if_mtu) {
		/* never fall back to the other connection */
		ifgw_ndrops++;
		m_freem(m);
		*mp = NULL;
		return 0;
	}

	ip->ip_ttl -= IPTTLDEC;
	if (ip->ip_sum >= (uint16_t)~htons(IPTTLDEC << 8))
		ip->ip_sum -= (uint16_t)~htons(IPTTLDEC << 8);
	else
		ip->ip_sum += htons(IPTTLDEC << 8);
	m->m_pkthdr.csum_flags = 0;

	/* the output filters of that interface: NAT */
	*mp = NULL;
	if (pfil_run_hooks(inet_pfil_hook, &m, ofp, PFIL_OUT) != 0 ||
	    m == NULL) {
		ifgw_ndrops++;
		return 0;
	}
	sockaddr_in_init(&sin, &ifgw_gw, 0);
	ifgw_npkts++;
	(void)ip_if_output(ofp, m, sintosa(&sin), NULL);
	return 0;
}

/* the pfil head does not exist yet when the sysctl tree is set up */
static int
ifgw_attach(void)
{
	int error;

	if (ifgw_hooked)
		return 0;
	error = pfil_add_hook(ifgw_hook, NULL, PFIL_IN, inet_pfil_hook);
	if (error)
		return error;
	error = pfil_add_hook(ifacct_out_hook, NULL, PFIL_OUT, inet_pfil_hook);
	if (error) {
		pfil_remove_hook(ifgw_hook, NULL, PFIL_IN, inet_pfil_hook);
		return error;
	}
	ifgw_hooked = true;
	return 0;
}

static int
ifgw_sysctl_acct(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	int error;

	if ((error = ifgw_attach()) != 0)
		return error;
	node.sysctl_data = ifacct_tab;
	node.sysctl_size = sizeof(ifacct_tab);
	return sysctl_lookup(SYSCTLFN_CALL(&node));
}

static int
ifgw_sysctl_gw(SYSCTLFN_ARGS)
{
	struct sysctlnode node = *rnode;
	struct in_addr a;
	char buf[16];
	int error;

	snprintf(buf, sizeof(buf), "%u.%u.%u.%u",
	    (ntohl(ifgw_gw.s_addr) >> 24) & 0xff,
	    (ntohl(ifgw_gw.s_addr) >> 16) & 0xff,
	    (ntohl(ifgw_gw.s_addr) >> 8) & 0xff, ntohl(ifgw_gw.s_addr) & 0xff);
	node.sysctl_data = buf;
	node.sysctl_size = sizeof(buf);
	error = sysctl_lookup(SYSCTLFN_CALL(&node));
	if (error || newp == NULL)
		return error;
	buf[sizeof(buf) - 1] = '\0';
	if (inet_aton(buf, &a) != 1)
		return EINVAL;
	if ((error = ifgw_attach()) != 0)
		return error;
	ifgw_gw = a;
	return 0;
}

SYSCTL_SETUP(sysctl_ifgw_setup, "sysctl hw.ifgw subtree setup")
{
	const struct sysctlnode *node;

	if (sysctl_createv(clog, 0, NULL, &node, 0, CTLTYPE_NODE, "ifgw",
	    SYSCTL_DESCR("gateway by incoming interface"), NULL, 0, NULL, 0,
	    CTL_HW, CTL_CREATE, CTL_EOL) != 0)
		return;
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_STRING, "in", SYSCTL_DESCR("incoming interface"),
	    NULL, 0, ifgw_in, sizeof(ifgw_in), CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_STRING, "out", SYSCTL_DESCR("outgoing interface"),
	    NULL, 0, ifgw_out, sizeof(ifgw_out), CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READWRITE,
	    CTLTYPE_STRING, "gateway",
	    SYSCTL_DESCR("next hop (0.0.0.0: off)"),
	    ifgw_sysctl_gw, 0, NULL, 16, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READONLY,
	    CTLTYPE_QUAD, "packets", SYSCTL_DESCR("packets sent on"),
	    NULL, 0, &ifgw_npkts, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READONLY,
	    CTLTYPE_QUAD, "drops", SYSCTL_DESCR("packets dropped"),
	    NULL, 0, &ifgw_ndrops, 0, CTL_CREATE, CTL_EOL);
	sysctl_createv(clog, 0, &node, NULL, CTLFLAG_READONLY,
	    CTLTYPE_STRUCT, "acct", SYSCTL_DESCR("bytes per LAN device"),
	    ifgw_sysctl_acct, 0, NULL, sizeof(ifacct_tab),
	    CTL_CREATE, CTL_EOL);
}
