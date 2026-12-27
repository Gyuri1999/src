/*	$NetBSD$	*/

/*
 * 802.11n: reception of A-MPDUs, and the action frames for both directions.
 *
 * A station that wants to send A-MPDUs asks for a Block Ack agreement for one
 * traffic class (TID).  The hardware acknowledges the frames of an A-MPDU one
 * by one, and the station repeats only the lost ones, so they arrive out of
 * order.  This file puts them back in order, as the "receive reordering
 * buffer" of the standard says.
 *
 * Everything here runs at splnet().
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/callout.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/mbuf.h>
#include <sys/socket.h>

#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>

#include <net80211/ieee80211_var.h>

#define	BA_SEQ(x)		((x) & 0xfff)
/* a is before b, on the circle of 4096 sequence numbers */
#define	BA_BEFORE(a, b)		(BA_SEQ((a) - (b)) >= 0x800)

/* do not wait longer than this for a missing frame */
#define	BA_GAP_TICKS		MAX(hz / 10, 1)
/* so many old frames in a row: the station started numbering anew */
#define	BA_MAX_OLD		(2 * IEEE80211_BA_MAXWIN)

struct ieee80211_rx_ba {
	u_int16_t	ba_start;	/* next frame to pass up */
	u_int16_t	ba_size;	/* window, a power of two */
	u_int16_t	ba_count;	/* frames waiting */
	u_int16_t	ba_old;		/* frames before the window, in a row */
	int		ba_stamp;	/* when the wait for ba_start began */
	struct ieee80211_rx_ba_slot {
		struct mbuf	*bs_m;
		int		bs_rssi;
		u_int32_t	bs_rstamp;
	}		ba_slot[IEEE80211_BA_MAXWIN];
};

/*
 * May this frame belong to an agreement?  Frames of unknown senders come with
 * ic_bss as their node.  For an access point that is never a station; for a
 * station it is the access point, if the sender's address says so too.
 */
static bool
ba_peer(const struct ieee80211com *ic, const struct ieee80211_node *ni,
    const u_int8_t *sender)
{
	if (ic->ic_opmode == IEEE80211_M_STA)
		return ni == ic->ic_bss &&
		    IEEE80211_ADDR_EQ(sender, ni->ni_macaddr);
	return ni != ic->ic_bss;
}

/*
 * Pass up the frame for ba_start, if it is there, and move on.  The input path
 * can end the association, so callers must get the agreement again.
 */
static void
ba_step(struct ieee80211com *ic, struct ieee80211_node *ni,
    struct ieee80211_rx_ba *ba)
{
	struct ieee80211_rx_ba_slot *bs = &ba->ba_slot[ba->ba_start %
	    ba->ba_size];
	struct mbuf *m = bs->bs_m;

	bs->bs_m = NULL;
	ba->ba_start = BA_SEQ(ba->ba_start + 1);
	ba->ba_stamp = getticks();
	if (m != NULL) {
		ba->ba_count--;
		(void)ieee80211_input_frame(ic, m, ni, bs->bs_rssi,
		    bs->bs_rstamp, true);
	}
}

/*
 * Move the start of the window to "start" and then past every frame that
 * follows without a gap.
 */
static void
ba_advance(struct ieee80211com *ic, struct ieee80211_node *ni, int tid,
    int start)
{
	struct ieee80211_rx_ba *ba;

	while ((ba = ni->ni_rxba[tid]) != NULL && ba->ba_start != start) {
		if (ba->ba_count == 0) {
			ba->ba_start = start;
			ba->ba_stamp = getticks();
			break;
		}
		ba_step(ic, ni, ba);
	}
	while ((ba = ni->ni_rxba[tid]) != NULL &&
	    ba->ba_slot[ba->ba_start % ba->ba_size].bs_m != NULL)
		ba_step(ic, ni, ba);
	if (ba != NULL && ba->ba_count != 0 &&
	    !callout_pending(&ic->ic_ba_ch))
		callout_schedule(&ic->ic_ba_ch, MAX(hz / 20, 1));
}

/*
 * A frame that belongs to an agreement: keep it or pass it up.  Returns
 * false if there is no agreement for it.
 */
bool
ieee80211_ba_input(struct ieee80211com *ic, struct mbuf *m,
    struct ieee80211_node *ni, int rssi, u_int32_t rstamp)
{
	const struct ieee80211_qosframe *wh;
	struct ieee80211_rx_ba *ba;
	struct ieee80211_rx_ba_slot *bs;
	int tid, seq;

	if ((ni->ni_flags & IEEE80211_NODE_HT) == 0 ||
	    m->m_len < (int)sizeof(*wh))
		return false;
	wh = mtod(m, const struct ieee80211_qosframe *);
	if (!ba_peer(ic, ni, wh->i_addr2))
		return false;
	/* QoS data to this station, not a Null frame and not a fragment */
	if ((wh->i_fc[0] & (IEEE80211_FC0_VERSION_MASK |
	    IEEE80211_FC0_TYPE_MASK | IEEE80211_FC0_SUBTYPE_QOS |
	    IEEE80211_FC0_SUBTYPE_NODATA)) != (IEEE80211_FC0_VERSION_0 |
	    IEEE80211_FC0_TYPE_DATA | IEEE80211_FC0_SUBTYPE_QOS) ||
	    IEEE80211_IS_DSTODS(wh) ||
	    (wh->i_fc[1] & IEEE80211_FC1_MORE_FRAG) != 0 ||
	    (wh->i_seq[0] & IEEE80211_SEQ_FRAG_MASK) != 0 ||
	    !IEEE80211_ADDR_EQ(wh->i_addr1, ic->ic_myaddr))
		return false;
	tid = wh->i_qos[0] & IEEE80211_QOS_TID;
	if (tid >= IEEE80211_BA_NTID || (ba = ni->ni_rxba[tid]) == NULL)
		return false;
	seq = (wh->i_seq[0] | wh->i_seq[1] << 8) >> IEEE80211_SEQ_SEQ_SHIFT;

	/*
	 * The power save bit counts now, not when the frame is passed up:
	 * by then the station may have fallen asleep.
	 */
	ieee80211_input_pwrsave(ic, ni, wh->i_fc[1]);
	ba = ni->ni_rxba[tid];
	if (ba == NULL) {
		m_freem(m);
		return true;
	}

	if (BA_BEFORE(seq, ba->ba_start)) {
		if (++ba->ba_old <= BA_MAX_OLD) {
			ic->ic_ba_stats.bs_old++;
			m_freem(m);
			return true;
		}
		/* empty the window and begin again from this frame */
		ic->ic_ba_stats.bs_restart++;
		ba_advance(ic, ni, tid, BA_SEQ(ba->ba_start + ba->ba_size));
		if ((ba = ni->ni_rxba[tid]) == NULL) {
			m_freem(m);
			return true;
		}
		ba->ba_start = seq;
	}
	ba->ba_old = 0;

	/* beyond the window: the station gave up on the oldest frames */
	if (BA_SEQ(seq - ba->ba_start) >= ba->ba_size) {
		ic->ic_ba_stats.bs_beyond++;
		ba_advance(ic, ni, tid, BA_SEQ(seq - ba->ba_size + 1));
		if ((ba = ni->ni_rxba[tid]) == NULL) {
			m_freem(m);
			return true;
		}
	}

	bs = &ba->ba_slot[seq % ba->ba_size];
	if (bs->bs_m != NULL) {
		ic->ic_ba_stats.bs_dup++;
		m_freem(m);
		return true;
	}
	if (seq != ba->ba_start) {
		ic->ic_ba_stats.bs_held++;
		if (ba->ba_count == 0)
			ba->ba_stamp = getticks();
	} else
		ic->ic_ba_stats.bs_inorder++;
	bs->bs_m = m;
	bs->bs_rssi = rssi;
	bs->bs_rstamp = rstamp;
	ba->ba_count++;
	ba_advance(ic, ni, tid, ba->ba_start);
	return true;
}

/*
 * Block Ack Request: the station will not send frames before this number
 * again.
 */
void
ieee80211_ba_recv_bar(struct ieee80211com *ic, const struct mbuf *m,
    struct ieee80211_node *ni)
{
	const struct ieee80211_frame_bar *bar;
	struct ieee80211_rx_ba *ba;
	int tid, start;

	if (m->m_len < (int)sizeof(*bar))
		return;
	bar = mtod(m, const struct ieee80211_frame_bar *);
	if (!ba_peer(ic, ni, bar->i_ta) ||
	    !IEEE80211_ADDR_EQ(bar->i_ra, ic->ic_myaddr) ||
	    (bar->i_ctl[0] & IEEE80211_BAR_MULTITID) != 0)
		return;
	tid = bar->i_ctl[1] >> 4;
	start = (bar->i_seq[0] | bar->i_seq[1] << 8) >> IEEE80211_SEQ_SEQ_SHIFT;
	if (tid >= IEEE80211_BA_NTID || (ba = ni->ni_rxba[tid]) == NULL)
		return;
	ic->ic_ba_stats.bs_bar++;
	if (!BA_BEFORE(start, ba->ba_start))
		ba_advance(ic, ni, tid, start);
}

/* End an agreement; the frames that wait are lost. */
static void
ba_stop(struct ieee80211_node *ni, int tid)
{
	struct ieee80211_rx_ba *ba = ni->ni_rxba[tid];
	int i;

	if (ba == NULL)
		return;
	ni->ni_rxba[tid] = NULL;
	for (i = 0; i < ba->ba_size; i++)
		m_freem(ba->ba_slot[i].bs_m);
	free(ba, M_80211_NODE);
}

void
ieee80211_ba_stop_all(struct ieee80211_node *ni)
{
	int tid;

	for (tid = 0; tid < IEEE80211_BA_NTID; tid++)
		ba_stop(ni, tid);
	if (ni->ni_ic->ic_ba_tx_stop != NULL)
		ni->ni_ic->ic_ba_tx_stop(ni, -1);
}

/*
 * The station gets a new key.  Waiting frames belong to the old one; their
 * packet numbers would spoil the replay check of the new key.
 */
void
ieee80211_ba_newkey(struct ieee80211_node *ni)
{
	struct ieee80211_rx_ba *ba;
	int i, tid;

	for (tid = 0; tid < IEEE80211_BA_NTID; tid++) {
		if ((ba = ni->ni_rxba[tid]) == NULL)
			continue;
		for (i = 0; i < ba->ba_size; i++) {
			m_freem(ba->ba_slot[i].bs_m);
			ba->ba_slot[i].bs_m = NULL;
		}
		ba->ba_count = 0;
	}
	if (ni->ni_ic->ic_ba_tx_newkey != NULL)
		ni->ni_ic->ic_ba_tx_newkey(ni);
}

static void
ba_addba_req(struct ieee80211com *ic, struct ieee80211_node *ni,
    const struct ieee80211_action_addba_req *req)
{
	struct ieee80211_rx_ba *ba;
	int params, tid, size, win;

	params = req->ba_params[0] | req->ba_params[1] << 8;
	tid = (params & IEEE80211_BA_PARAM_TID) >> IEEE80211_BA_PARAM_TID_S;
	size = params >> IEEE80211_BA_PARAM_SIZE_S;

	if (ic->ic_ba_rxwin == 0 || tid >= IEEE80211_BA_NTID ||
	    (params & IEEE80211_BA_PARAM_IMMEDIATE) == 0)
		goto decline;
	/* the largest power of two within all limits; 0 leaves it to us */
	if (size == 0 || size > ic->ic_ba_rxwin)
		size = ic->ic_ba_rxwin;
	for (win = IEEE80211_BA_MAXWIN; win > size; win /= 2)
		continue;

	/* a new request replaces the agreement: pass up what waits */
	if ((ba = ni->ni_rxba[tid]) != NULL) {
		ba_advance(ic, ni, tid, BA_SEQ(ba->ba_start + ba->ba_size));
		ba_stop(ni, tid);
	}
	if (ni->ni_associd == 0)
		return;
	ba = malloc(sizeof(*ba), M_80211_NODE, M_NOWAIT | M_ZERO);
	if (ba == NULL)
		goto decline;
	ba->ba_size = win;
	ba->ba_start = (req->ba_ssn[0] | req->ba_ssn[1] << 8) >>
	    IEEE80211_SEQ_SEQ_SHIFT;
	ba->ba_stamp = getticks();
	ni->ni_rxba[tid] = ba;
	ic->ic_ba_stats.bs_agreed++;
	/* no A-MSDU inside an A-MPDU, no timeout */
	(void)ieee80211_send_addba_resp(ic, ni, req->ba_dialog,
	    IEEE80211_STATUS_SUCCESS, IEEE80211_BA_PARAM_IMMEDIATE |
	    tid << IEEE80211_BA_PARAM_TID_S | win << IEEE80211_BA_PARAM_SIZE_S,
	    0);
	return;

decline:
	ic->ic_ba_stats.bs_declined++;
	(void)ieee80211_send_addba_resp(ic, ni, req->ba_dialog,
	    IEEE80211_STATUS_DECLINED, params,
	    req->ba_timeout[0] | req->ba_timeout[1] << 8);
}

/*
 * Block Ack action frames.  Returns false if the frame is something else.
 */
bool
ieee80211_ba_recv_action(struct ieee80211com *ic, const struct mbuf *m,
    struct ieee80211_node *ni)
{
	const struct ieee80211_frame *wh = mtod(m, const struct ieee80211_frame *);
	const u_int8_t *frm = (const u_int8_t *)(wh + 1);
	struct ieee80211_rx_ba *ba;
	int len = m->m_len - (int)sizeof(*wh), params, tid;

	if (len < 2 || !ba_peer(ic, ni, wh->i_addr2) || ni->ni_associd == 0 ||
	    (ni->ni_flags & IEEE80211_NODE_HT) == 0 ||
	    !IEEE80211_ADDR_EQ(wh->i_addr1, ic->ic_myaddr) ||
	    frm[0] != IEEE80211_ACTION_CAT_BA)
		return false;
	switch (frm[1]) {
	case IEEE80211_ACTION_ADDBA_REQ:
		if (len < (int)sizeof(struct ieee80211_action_addba_req))
			return false;
		ba_addba_req(ic, ni,
		    (const struct ieee80211_action_addba_req *)frm);
		return true;
	case IEEE80211_ACTION_ADDBA_RESP: {
		const struct ieee80211_action_addba_resp *resp =
		    (const struct ieee80211_action_addba_resp *)frm;

		if (len < (int)sizeof(*resp))
			return false;
		params = resp->ba_params[0] | resp->ba_params[1] << 8;
		if (ic->ic_ba_tx_resp != NULL)
			ic->ic_ba_tx_resp(ni, (params & IEEE80211_BA_PARAM_TID)
			    >> IEEE80211_BA_PARAM_TID_S, resp->ba_dialog,
			    (resp->ba_status[0] | resp->ba_status[1] << 8) != 0
			    || !(params & IEEE80211_BA_PARAM_IMMEDIATE),
			    params >> IEEE80211_BA_PARAM_SIZE_S);
		return true;
	}
	case IEEE80211_ACTION_DELBA:
		if (len < (int)sizeof(struct ieee80211_action_delba))
			return false;
		params = frm[2] | frm[3] << 8;
		tid = params >> IEEE80211_DELBA_TID_S;
		if ((params & IEEE80211_DELBA_INITIATOR) == 0 &&
		    ic->ic_ba_tx_stop != NULL)
			ic->ic_ba_tx_stop(ni, tid);
		/* only the sender of the data ends this kind of agreement */
		if ((params & IEEE80211_DELBA_INITIATOR) == 0 ||
		    tid >= IEEE80211_BA_NTID ||
		    (ba = ni->ni_rxba[tid]) == NULL)
			return true;
		ba_advance(ic, ni, tid, BA_SEQ(ba->ba_start + ba->ba_size));
		ba_stop(ni, tid);
		return true;
	}
	return false;
}

/* Give up on frames that are missing for too long. */
static void
ba_age_node(void *arg, struct ieee80211_node *ni)
{
	struct ieee80211com *ic = arg;
	struct ieee80211_rx_ba *ba;
	int i, tid;

	for (tid = 0; tid < IEEE80211_BA_NTID; tid++) {
		ba = ni->ni_rxba[tid];
		if (ba == NULL || ba->ba_count == 0)
			continue;
		if (getticks() - ba->ba_stamp >= BA_GAP_TICKS) {
			ic->ic_ba_stats.bs_gap++;
			for (i = 0; ba->ba_slot[(ba->ba_start + i) %
			    ba->ba_size].bs_m == NULL; i++)
				continue;
			ba_advance(ic, ni, tid, BA_SEQ(ba->ba_start + i));
		} else if (!callout_pending(&ic->ic_ba_ch))
			callout_schedule(&ic->ic_ba_ch, MAX(hz / 20, 1));
	}
}

static void
ba_age(void *arg)
{
	struct ieee80211com *ic = arg;
	int s = splnet();

	if (ic->ic_opmode == IEEE80211_M_STA) {
		struct ieee80211_node *ni = ieee80211_ref_node(ic->ic_bss);

		ba_age_node(ic, ni);
		ieee80211_free_node(ni);
	} else
		ieee80211_iterate_nodes(&ic->ic_sta, ba_age_node, ic);
	splx(s);
}

void
ieee80211_ht_attach(struct ieee80211com *ic)
{
	callout_init(&ic->ic_ba_ch, 0);
	callout_setfunc(&ic->ic_ba_ch, ba_age, ic);
}

void
ieee80211_ht_detach(struct ieee80211com *ic)
{
	callout_halt(&ic->ic_ba_ch, NULL);
	callout_destroy(&ic->ic_ba_ch);
}
