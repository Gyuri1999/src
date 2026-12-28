/*	$NetBSD$	*/

/*
 * Broadcom BCM63381 register definitions, as far as they are needed for
 * a serial-console kernel on the ZTE / OTE Speedport Entry 2i.
 *
 * Sources: the running vendor kernel (Linux 3.4.11-rt19) and its
 * /proc data, register read-back on the board, the mainline Linux
 * bcm63xx UART header, and the BCM63381 headers in the TP-Link TD-W9970
 * GPL archive (63381_map_part.h, 63381_intr.h).
 */

#ifndef _EVBMIPS_BCM63381_BCM63381REG_H_
#define _EVBMIPS_BCM63381_BCM63381REG_H_

/* Memory: 128 MiB; the tail is reserved for the DSL PHY by the vendor. */
#define	BCM63381_RAM_SIZE	(128U << 20)
#define	BCM63381_RAM_USABLE	0x07ece000	/* Linux: memory 07ece000 @ 0 */

#define	BCM63381_CPU_FREQ	600000000	/* CFE: MIPS 600MHz */

/*
 * The spkboot loader parks hardware thread 1 in this page, spinning on
 * the word at +0x100; storing an entry address there releases it.
 */
#define	BCM63381_TP1_PARK_PA	0x07ecd000
#define	BCM63381_TP1_MAILBOX	0x100

/* On-chip peripherals (physical). */
#define	BCM63381_IO_BASE	0x10000000
#define	BCM63381_IO_SIZE	0x00100000

/* PCIe root complex (one lane); see bcmpcie.c */
#define	BCM63381_PCIE_BASE	0x10020000
#define	BCM63381_PCIE_MEM_BASE	0xa0000000
#define	BCM63381_PCIE_MEM_SIZE	0x20000000
#define	BCM63381_IRQ_PCIE	28	/* Linux IRQ 36: the Wi-Fi chip */

#define	BCM63381_REG(off)						\
	(*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(BCM63381_IO_BASE + (off)))

/*
 * Chip control ("PERF") block at 0x10000000.  The interrupt status and
 * masks are 64 bits wide; on this big-endian chip the high word is at
 * the lower address.  Bit n is Linux IRQ n + 8.
 */
#define	BCM63381_PERF_REVID	0x00000000
#define	BCM63381_IRQ_STAT_HI	0x00000010
#define	BCM63381_IRQ_STAT_LO	0x00000014
#define	BCM63381_EXTIRQ_STAT_HI	0x00000018
#define	BCM63381_EXTIRQ_STAT_LO	0x0000001c
/* per hardware thread: TP0 at 0x20, TP1 at 0x40 */
#define	BCM63381_IRQ_MASK_HI(tp)	(0x00000020 + (tp) * 0x20)
#define	BCM63381_IRQ_MASK_LO(tp)	(0x00000024 + (tp) * 0x20)
#define	BCM63381_EXTIRQ_MASK_HI(tp)	(0x00000028 + (tp) * 0x20)
#define	BCM63381_EXTIRQ_MASK_LO(tp)	(0x0000002c + (tp) * 0x20)

/* Timer block at 0x100000c0 (Broadcom "Timer" struct). */
#define	BCM63381_WDT_DEFCOUNT	0x000000e8
#define	BCM63381_WDT_CTL	0x000000ec
#define	 BCM63381_WDT_STOP1	0x0000ee00	/* write both to stop */
#define	 BCM63381_WDT_STOP2	0x000000ee
#define	 BCM63381_WDT_START1	0x0000ff00	/* and to start it again */
#define	 BCM63381_WDT_START2	0x000000ff
/*
 * 80 s at 50 MHz, the count the first stage (spboot1) sets when it starts
 * a new system for the first times; see hw.bcm63381.watchdog.
 */
#define	BCM63381_WDT_WATCH	4000000000U
#define	BCM63381_SOFTRST	0x000000f4
#define	 BCM63381_SOFTRST_RESET	0x00000001

/* GPIO block at 0x10000180: five direction words (1 = output), five data */
#define	BCM63381_GPIO_DIR(n)	(0x00000180 + ((n) >> 5) * 4)
#define	BCM63381_GPIO_DATA(n)	(0x00000194 + ((n) >> 5) * 4)

#define	BCM63381_NIRQ		64
#define	BCM63381_IRQ_UART0	0	/* Linux IRQ 8 */
#define	BCM63381_IRQ_UART1	1	/* Linux IRQ 9 */

/* Peripheral interrupts of TP0 arrive on CPU line IP2, the timer on IP7. */

/*
 * UARTs (BCM63xx layout, not 16550).
 */
#define	BCM63381_UART0_BASE	0x10000280
#define	BCM63381_UART1_BASE	0x100002a0

#define	UART_CTL		0x00
#define	 UART_CTL_RXTMOUT_MASK	0x0000001f
#define	 UART_CTL_STOPBITS_1	(7U << 8)
#define	 UART_CTL_DATALEN_8	(3U << 12)
#define	 UART_CTL_RXEN		(1U << 21)
#define	 UART_CTL_TXEN		(1U << 22)
#define	 UART_CTL_BRGEN		(1U << 23)
#define	UART_BAUD		0x04
/* txf_levl, rxf_levl, fifocfg (TX thresh << 4 | RX thresh), prog_out */
#define	UART_MCTL		0x08
#define	 UART_MCTL_RXFIFOFILL(v)	(((v) >> 16) & 0x1f)
#define	 UART_MCTL_TXFIFOFILL(v)	(((v) >> 24) & 0x1f)
#define	 UART_MCTL_FIFOCFG_MASK		0x0000ff00
#define	UART_EXTINP		0x0c
/*
 * Interrupt mask in bits 31..16, status in 15..0, same bit layout
 * (Broadcom UartChannel intMask/intStatus).  On the running board Linux
 * leaves IR = 0x0800xxxx, i.e. only RXFIFONE enabled.
 */
#define	UART_IR			0x10
#define	 UART_IR_STAT(b)	(b)
#define	 UART_IR_MASK(b)	((b) << 16)
#define	 UART_INT_DELTAIP	0x0001
#define	 UART_INT_TXUNDERR	0x0002
#define	 UART_INT_TXOVFERR	0x0004
#define	 UART_INT_TXFIFOTHOLD	0x0008
#define	 UART_INT_TXREADLATCH	0x0010
#define	 UART_INT_TXFIFOEMT	0x0020
#define	 UART_INT_RXUNDERR	0x0040
#define	 UART_INT_RXOVFERR	0x0080
#define	 UART_INT_RXTIMEOUT	0x0100
#define	 UART_INT_RXFIFOFULL	0x0200
#define	 UART_INT_RXFIFOTHOLD	0x0400
#define	 UART_INT_RXFIFONE	0x0800
#define	 UART_INT_RXFRAMERR	0x1000
#define	 UART_INT_RXPARERR	0x2000
#define	 UART_INT_RXBRK		0x4000
/* Data is the low half of this word: write = TX, read = RX. */
#define	UART_FIFO		0x14
#define	 UART_FIFO_DATA(v)	((v) & 0xff)
#define	 UART_FIFO_ANYERR	0x0700	/* framing, parity, break */

#define	BCM63381_UART_FIFO_SIZE	16
#define	BCM63381_UART_BAUD	115200	/* left programmed by CFE/Linux */

#endif /* _EVBMIPS_BCM63381_BCM63381REG_H_ */
