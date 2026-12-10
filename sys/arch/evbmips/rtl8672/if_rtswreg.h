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
 * CPU interface ("swNic") of the switch core in the Realtek RTL8672/RTL8676
 * family, as used by the RTL865x/RTL8196 SoCs.  Offsets and bits follow
 * the vendor's rtl8676_asicregs.h.
 */

#ifndef _EVBMIPS_RTL8672_IF_RTSWREG_H_
#define _EVBMIPS_RTL8672_IF_RTSWREG_H_

#define	RTSW_REGSIZE		0x40

#define	RTSW_CPUICR		0x00	/* interface control */
#define	 CPUICR_TXCMD		 (1U << 31)	/* enable transmit */
#define	 CPUICR_RXCMD		 (1U << 30)	/* enable receive */
#define	 CPUICR_BURST32		 (0U << 28)	/* bus burst: 32 words */
#define	 CPUICR_MBUF2048	 (4U << 24)	/* receive cluster size */
#define	 CPUICR_TXFD		 (1U << 23)	/* fetch transmit descriptors */
#define	 CPUICR_SOFTRST		 (1U << 22)
#define	 CPUICR_STOPTX		 (1U << 21)
#define	RTSW_CPURPDCR(n)	(0x04 + 4 * (n)) /* rx pkthdr ring n, 0..5 */
#define	RTSW_NRXRING		6
#define	RTSW_CPURMDCR0		0x1c	/* rx mbuf ring */
#define	RTSW_CPUTPDCR(n)	(0x20 + 4 * (n)) /* tx pkthdr ring n, 0..1 */
#define	RTSW_NTXRING		2
#define	RTSW_CPUIIMR		0x28	/* interrupt mask */
#define	RTSW_CPUIISR		0x2c	/* interrupt status, write 1 to clear */
#define	RTSW_CPUQDM(n)		(0x30 + 2 * (n)) /* queue -> rx ring, 16 bit */

/*
 * Descriptor rings are arrays of 32-bit words: the address of a pkthdr
 * (or, in the rx mbuf ring, of an mbuf header) with two flags in the low
 * bits.  The vendor hands the switch KSEG1 addresses.
 */
#define	RTSW_DESC_SWCORE	(1U << 0)	/* owned by the switch */
#define	RTSW_DESC_WRAP		(1U << 1)	/* last descriptor of the ring */
#define	RTSW_DESC_ADDR		0xfffffffcU

/* Packet header: 20 bytes for the switch, the rest for software. */
struct rtsw_pkthdr {
	volatile uint32_t	ph_mbuf;	/* first mbuf header */
	volatile uint16_t	ph_len;		/* frame length incl. CRC */
	volatile uint16_t	ph_info1;	/* queue, ext ports, ... */
	volatile uint16_t	ph_info2;	/* type, tag status, ... */
	volatile uint16_t	ph_reason;	/* why the CPU got it */
	volatile uint16_t	ph_flags;
	volatile uint8_t	ph_orgtos;
	volatile uint8_t	ph_portlist;	/* rx: source port, tx: mask */
	volatile uint16_t	ph_vlan;	/* priority and VLAN id */
	volatile uint16_t	ph_flags2;
	uint32_t		ph_sw[3];
};

#define	PH_FLAGS_USED		0x8000
#define	PH_FLAGS_INCOMING	0x1000
#define	PH_FLAGS_OUTGOING	0x0800

/* Mbuf header: describes one cluster. */
struct rtsw_mbuf {
	volatile uint32_t	mb_next;
	volatile uint32_t	mb_pkthdr;
	volatile uint16_t	mb_len;
	volatile uint16_t	mb_flags;
	volatile uint32_t	mb_data;		/* where the data starts */
	volatile uint32_t	mb_extbuf;	/* start of the cluster */
	volatile uint16_t	mb_extsize;
	uint16_t		mb_reserved;
	uint32_t		mb_sw[2];
};

#define	M_FLAGS_USED		0x80
#define	M_FLAGS_EXT		0x10
#define	M_FLAGS_PKTHDR		0x08
#define	M_FLAGS_EOR		0x04

/* Destination port mask for transmitted frames: every switch port. */
#define	RTSW_ALL_PORTS		0x3f

#endif /* _EVBMIPS_RTL8672_IF_RTSWREG_H_ */
