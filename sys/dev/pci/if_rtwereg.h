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
 * Realtek RTL8192EE: what differs from the RTL8192C/8188E register set
 * in <dev/ic/rtwnreg.h>.
 *
 * The PCIe interface of the 8192E does not walk a ring of descriptors
 * with OWN bits like the 8192CE.  Each queue has a ring of "buffer
 * descriptors" (BD) that point at the data, and a pair of ring indices
 * in a register: the host index (low half, written by the driver) and
 * the hardware index (high half).  A transmit BD has four segments of
 * 16 bytes: segment 0 points at the 40-byte Tx descriptor, segment 1 at
 * the frame.  A receive BD points at a buffer into which the chip
 * writes a 24-byte Rx descriptor, the PHY status and the frame.
 */

#ifndef _DEV_PCI_IF_RTWEREG_H_
#define _DEV_PCI_IF_RTWEREG_H_

/* Registers. */
#define R92E_SYS_SWR_CTRL1	0x010
#define R92E_SYS_SWR_CTRL2	0x014
#define R92E_AFE_CTRL2		0x028
#define R92E_AFE_CTRL4		0x078
#define R92E_LDO_SWR_CTRL	0x07c
#define R92E_HIMR		0x0b0
#define R92E_HISR		0x0b4
#define R92E_HIMRE		0x0b8
#define R92E_HISRE		0x0bc
#define R92E_PMC_DBG_CTRL2	0x0cc
#define R92E_SYS_CFG1		0x0f0
#define R92E_RQPN		0x200
#define R92E_DWBCN0_CTRL	0x208
#define R92E_AUTO_LLT		0x224
#define R92E_DWBCN1_CTRL	0x228
#define R92E_RXDMA_CONTROL	0x286
#define R92E_PCIE_CTRL		0x300
#define R92E_INT_MIG		0x304
#define R92E_BCNQ_DESA		0x308
#define R92E_MGQ_DESA		0x310
#define R92E_VOQ_DESA		0x318
#define R92E_VIQ_DESA		0x320
#define R92E_BEQ_DESA		0x328
#define R92E_BKQ_DESA		0x330
#define R92E_RX_DESA		0x338
#define R92E_HQ0_DESA		0x340
#define R92E_MGQ_TXBD_NUM	0x380
#define R92E_RX_RXBD_NUM	0x382
#define R92E_VOQ_TXBD_NUM	0x384
#define R92E_VIQ_TXBD_NUM	0x386
#define R92E_BEQ_TXBD_NUM	0x388
#define R92E_BKQ_TXBD_NUM	0x38a
#define R92E_HI0Q_TXBD_NUM	0x38c	/* HI1Q..HI7Q follow, 2 apart */
#define R92E_TSFTIMER_HCI	0x39c
#define R92E_VOQ_TXBD_IDX	0x3a0
#define R92E_VIQ_TXBD_IDX	0x3a4
#define R92E_BEQ_TXBD_IDX	0x3a8
#define R92E_BKQ_TXBD_IDX	0x3ac
#define R92E_MGQ_TXBD_IDX	0x3b0
#define R92E_RXQ_RXBD_IDX	0x3b4
#define R92E_HI0Q_TXBD_IDX	0x3b8
#define R92E_DBI_DATA		0x3f0
#define R92E_BCNQ_BDNY		0x424
#define R92E_MGQ_BDNY		0x425
#define R92E_BCNQ1_BDNY		0x457
#define R92E_QUEUE_CTRL		0x4c6
#define R92E_DATA_SC		0x483
#define R92E_ATIMWND		0x55a
#define R92E_BCN_CTRL_1		0x551
#define R92E_RX_PKT_LIMIT	0x60c
#define R92E_NAV_UPPER		0x652
#define R92E_WMAC_TRXPTCL_CTL	0x668
#define R92E_FPGA0_POWER_SAVE	0x818
#define R92E_OFDM0_TXPSEUDONOISEWGT	0xce4

/* Bits in R92E_SYS_CFG1. */
#define R92E_SYS_CFG1_SPSLDO_SEL	0x01000000

/* Ring index registers: host index in 11:0, hardware index in 27:16. */
#define R92E_TXBD_IDX_HOST_M	0x00000fff
#define R92E_TXBD_IDX_HW_S	16
#define R92E_RXBD_IDX_HOST_M	0x000007ff
#define R92E_RXBD_IDX_HW_S	16
#define R92E_RXBD_IDX_HW_M	0x07ff0000

/* Ring sizes: entry count | segment mode. */
#define R92E_TXBD_NUM_SEG4	0x1000	/* four segments, 64-byte BDs */
#define R92E_RXBD_NUM_MODE	0xa000

/* Bits in HIMR/HISR. */
#define R92E_IMR_ROK		0x00000001
#define R92E_IMR_RDU		0x00000002
#define R92E_IMR_VODOK		0x00000004
#define R92E_IMR_VIDOK		0x00000008
#define R92E_IMR_BEDOK		0x00000010
#define R92E_IMR_BKDOK		0x00000020
#define R92E_IMR_MGNTDOK	0x00000040
#define R92E_IMR_HIGHDOK	0x00000080
#define R92E_IMR_BCNDOK0	0x00010000	/* beacon sent */
#define R92E_IMR_BCNDMAINT0	0x00100000	/* beacon about to be fetched */
#define R92E_IMR_C2HCMD		0x00000400
#define R92E_IMR_PSTIMEOUT	0x20000000
/* Bits in HIMRE/HISRE. */
#define R92E_IMRE_RXFOVW	0x00000100

/* Rx descriptor filter (RCR) bits not in rtwnreg.h. */
#define R92E_RCR_APPFCS		0x80000000

/*
 * Transmit buffer descriptor: four segments of four 32-bit words.
 * Segment 0 word 0: length of the Tx descriptor in 13:0, the frame's size
 * in 128-byte pages (Tx descriptor included) in 30:16.  Segment n word 0:
 * length in 15:0.  Word 1: bus address.  Words 2, 3: unused (32-bit DMA).
 */
struct r92e_tx_bd {
	struct {
		uint32_t	len;
		uint32_t	addr;
		uint32_t	addr_hi;
		uint32_t	rsvd;
	} seg[4];
} __packed __aligned(4);

#define R92E_TXBD_LEN0_M	0x00003fff
#define R92E_TXBD_PSB_S		16
#define R92E_TXBD_PSB_M		0x7fff0000
#define R92E_TXBD_PAGE		128
#define R92E_TXBD_OWN		0x80000000	/* seg 0 word 0, beacon BD */

/* Receive buffer descriptor. */
struct r92e_rx_bd {
	uint32_t	len;	/* buffer length in 13:0; status above */
	uint32_t	addr;
	uint32_t	addr_hi;
	uint32_t	rsvd;
} __packed __aligned(4);

#define R92E_RXBD_BUFLEN_M	0x00003fff
#define R92E_RXBD_LS		0x00008000
#define R92E_RXBD_FS		0x00004000
#define R92E_RXBD_TOTLEN_M	0x7fff0000
#define R92E_RXBD_DONE		(R92E_RXBD_LS | R92E_RXBD_FS | \
				 R92E_RXBD_TOTLEN_M)

/*
 * Transmit descriptor (40 bytes, little endian), same layout as the
 * RTL8812A one.
 */
struct r92e_tx_desc {
	uint32_t	txdw0;
	uint32_t	txdw1;
	uint32_t	txdw2;
	uint32_t	txdw3;
	uint32_t	txdw4;
	uint32_t	txdw5;
	uint32_t	txdw6;
	uint32_t	txdw7;
	uint32_t	txdw8;
	uint32_t	txdw9;
} __packed __aligned(4);

#define R92E_TXDW0_PKTLEN_M	0x0000ffff
#define R92E_TXDW0_PKTLEN_S	0
#define R92E_TXDW0_OFFSET_M	0x00ff0000
#define R92E_TXDW0_OFFSET_S	16
#define R92E_TXDW0_BMCAST	0x01000000
#define R92E_TXDW0_LSG		0x04000000
#define R92E_TXDW0_FSG		0x08000000

#define R92E_TXDW1_MACID_M	0x0000007f
#define R92E_TXDW1_MACID_S	0
#define R92E_TXDW1_QSEL_M	0x00001f00
#define R92E_TXDW1_QSEL_S	8
#define R92E_TXDW1_QSEL_BE	0x00
#define R92E_TXDW1_QSEL_BEACON	0x10
#define R92E_TXDW1_QSEL_MGNT	0x12
#define R92E_TXDW1_RATEID_M	0x001f0000
#define R92E_TXDW1_RATEID_S	16
#define R92E_TXDW1_RATEID_BCN	7
#define R92E_TXDW1_CIPHER_M	0x00c00000
#define R92E_TXDW1_CIPHER_S	22
#define R92E_TXDW1_CIPHER_AES	3

#define R92E_TXDW3_USERATE	0x00000100
#define R92E_TXDW3_DISDATAFB	0x00000400
#define R92E_TXDW3_CTS2SELF	0x00000800
#define R92E_TXDW3_RTSEN	0x00001000
#define R92E_TXDW3_HWRTSEN	0x00002000

#define R92E_TXDW4_DATARATE_M	0x0000007f
#define R92E_TXDW4_DATARATE_S	0
#define R92E_TXDW4_DRATEFB_M	0x00001f00
#define R92E_TXDW4_DRATEFB_S	8
#define R92E_TXDW4_RTSRATEFB_M	0x0001e000
#define R92E_TXDW4_RTSRATEFB_S	13
#define R92E_TXDW4_RTSRATE_M	0x1f000000
#define R92E_TXDW4_RTSRATE_S	24

#define R92E_TXDW7_BUFSIZE_M	0x0000ffff
#define R92E_TXDW7_BUFSIZE_S	0

#define R92E_TXDW8_HWSEQ_EN	0x00008000

#define R92E_TXDW9_SEQ_M	0x00fff000
#define R92E_TXDW9_SEQ_S	12

/* Receive descriptor: struct r92c_rx_desc_usb in rtwnreg.h (24 bytes). */
#define R92E_RXDW2_RPT_C2H	0x10000000

#define R92E_EFUSE_MAP_LEN	512
#define R92E_EFUSE_MAX_LEN	512

/* Offsets in the logical efuse map (PCIe layout). */
#define R92E_ROM_TXPWR		0x10	/* per path, 42 bytes each */
#define R92E_ROM_TXPWR_LEN	42
#define R92E_ROM_CHANPLAN	0xb8
#define R92E_ROM_XTAL		0xb9
#define R92E_ROM_THERMAL	0xba
#define R92E_ROM_RF_BOARD	0xc1
#define R92E_ROM_MACADDR	0xd0

#define R92E_DEF_TX_PWR		0x2d
#define R92E_XTAL_DEF		0x20

#define R92E_FW_PAGE_SIZE	4096

#endif /* _DEV_PCI_IF_RTWEREG_H_ */
