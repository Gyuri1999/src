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
 * Registers of the Realtek RTL8672 on-chip Fast Ethernet MAC.
 *
 * No documentation was available.  Offsets, bits and the bring-up order
 * were read from the vendor's boot loader for this SoC; the names here
 * are our own.
 */

#ifndef _EVBMIPS_RTL8672_IF_RTLEREG_H_
#define _EVBMIPS_RTL8672_IF_RTLEREG_H_

#define	RTLE_REGSIZE	0x1440

#define	RTLE_IDR0	0x0000	/* MAC address bytes 0..3 (byte 0 in 31:24) */
#define	RTLE_IDR1	0x0004	/* MAC address bytes 4..5 (in 31:16) */
#define	RTLE_CR		0x003b	/* 8 bit: command */
#define	RTLE_IMR	0x003c	/* 16 bit: interrupt mask */
#define	RTLE_ISR	0x003e	/* 16 bit: interrupt status, write 1 to clear */
#define	RTLE_TCR	0x0040	/* transmit configuration */
#define	RTLE_RCR	0x0044	/* receive configuration */
#define	RTLE_MSR	0x0058	/* 8 bit: media status */
#define	RTLE_MIIAR	0x005c	/* PHY access, used for an erratum fix */
#define	RTLE_LEDCR	0x0070	/* LED control */
#define	RTLE_TXFDP	0x1300	/* transmit ring base */
#define	RTLE_TXCDO	0x1304	/* 16 bit: transmit current descriptor */
#define	RTLE_RXFDP	0x13f0	/* receive ring base */
#define	RTLE_RXCDO	0x13f4	/* 16 bit: receive current descriptor */
#define	RTLE_RXRINGSZ	0x13f6	/* 8 bit: receive ring size, 0 = 16 */
#define	RTLE_RXCPUDESC	0x1430	/* 8 bit: last receive descriptor returned */
#define	RTLE_RXPSETHR	0x1432	/* 8 bit: flow control threshold */
#define	RTLE_IOCMD	0x1434	/* DMA command */

/* RTLE_CR */
#define	CR_RESET	0x01
#define	CR_RXCHKSUM	0x04	/* written after reset by the vendor loader */

/* RTLE_RCR */
#define	RCR_AAP		0x01	/* all physical (promiscuous) */
#define	RCR_APM		0x02	/* our own address */
#define	RCR_AM		0x04	/* multicast */
#define	RCR_AB		0x08	/* broadcast */
#define	RCR_AR		0x10	/* runt frames */
#define	RCR_AER		0x20	/* frames with errors */

/* RTLE_TCR */
#define	TCR_IFG_SHIFT	10
#define	TCR_IFG_DEFAULT	3
#define	TCR_MODE_SHIFT	8
#define	TCR_MODE_NORMAL	0

/* RTLE_MSR */
#define	MSR_RXPF	0x01
#define	MSR_TXPF	0x02
#define	MSR_LINK	0x04
#define	MSR_SP100	0x08
#define	MSR_FORCETX	0x20
#define	MSR_RXFCE	0x40
#define	MSR_TXFCE	0x80

/*
 * RTLE_IOCMD.  Bit 0 starts the transmitter.  The rest is the value the
 * vendor loader writes to start the DMA engine: receiver and transmitter
 * enabled, its mitigation and FIFO settings, and bit 30, which keeps the
 * hardware packet processor out of the data path.
 */
#define	IOCMD_TXPOLL	0x00000001
#define	IOCMD_TE	0x00000010
#define	IOCMD_RE	0x00000020
#define	IOCMD_CONFIG	(IOCMD_RE | IOCMD_TE |				\
			 (3 << 8) |	/* receive mitigation */	\
			 (2 << 11) |	/* receive FIFO */		\
			 (1 << 13) |	/* receive timer */		\
			 (7 << 16) |	/* transmit mitigation */	\
			 (1 << 19) |	/* transmit FIFO */		\
			 (1 << 30))	/* bypass the packet processor */

/* Descriptor: 16 bytes, owned by the NIC while DESC_OWN is set. */
struct rtle_desc {
	volatile uint32_t	d_stslen;
	volatile uint32_t	d_dataptr;
	volatile uint32_t	d_vlan;
	volatile uint32_t	d_reserved;
};

#define	DESC_OWN	0x80000000
#define	DESC_EOR	0x40000000	/* last descriptor of the ring */
#define	DESC_FS		0x20000000	/* first segment of a frame */
#define	DESC_LS		0x10000000	/* last segment of a frame */
#define	DESC_TXCMD	0x00800000	/* set on every transmit by the vendor */
#define	DESC_LENMASK	0x00000fff

#endif /* _EVBMIPS_RTL8672_IF_RTLEREG_H_ */
