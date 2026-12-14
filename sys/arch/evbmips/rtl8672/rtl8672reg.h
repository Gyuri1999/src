/*	$NetBSD$	*/

/*
 * Realtek RTL8672 on-chip peripherals.
 *
 * No documentation was available; every address and value here was read
 * out of the vendor boot loader and Linux kernel of a ZTE ZXHN H108N and
 * the ones marked (verified) were confirmed on the hardware.
 */

#ifndef _EVBMIPS_RTL8672_RTL8672REG_H_
#define _EVBMIPS_RTL8672_RTL8672REG_H_

#define	RTL8672_RAM_SIZE	(32 * 1024 * 1024)

/* Peripheral window (physical addresses) */
#define	RTL8672_IO_BASE		0x18000000
#define	RTL8672_IO_SIZE		0x08000000

/* 16550 UART, registers 4 bytes apart (verified) */
#define	RTL8672_UART0_BASE	0x18002100
#define	RTL8672_UART_REGSHIFT	2
#define	RTL8672_UART_BAUD	115200

/*
 * Fast Ethernet MAC for the internal PHY (address from the vendor boot
 * loader).  Not clocked on the H108N: its registers read 0 and ignore
 * writes even while the stock firmware's network is up.
 */
#define	RTL8672_NIC_BASE	0x18018000

/*
 * CPU interface ("swNic") of the integrated switch core: the H108N's
 * LAN ports.  Same block as in the Realtek RTL865x/RTL8196 family.
 */
#define	RTL8672_SWNIC_BASE	0x18010000

/* SPI flash controller (control, status, data registers) */
#define	RTL8672_SPIFLASH_BASE	0x18001200

/* Interrupt controller */
#define	RTL8672_GIMR		0x18003000	/* global interrupt mask */
#define	RTL8672_GISR		0x18003004	/* global interrupt status */
#define	RTL8672_IRR0		0x18003008	/* routing, 4 bits/source */
#define	RTL8672_IRR1		0x1800300c
#define	RTL8672_IRR2		0x18003010
#define	RTL8672_IRR3		0x18003014

/* Routing values written by the vendor kernel */
#define	RTL8672_IRR0_DEFAULT	0x22222202
#define	RTL8672_IRR1_DEFAULT	0x65232227
#define	RTL8672_IRR2_DEFAULT	0x22222222
#define	RTL8672_IRR3_DEFAULT	0x22222222

/* Interrupt sources (bit numbers in GIMR/GISR) */
#define	RTL8672_IRQ_TIMER	8
#define	RTL8672_IRQ_USB		10
#define	RTL8672_IRQ_UART	13
#define	RTL8672_IRQ_ETH		15
#define	RTL8672_NIRQ		32

/* Timers */
#define	RTL8672_TC0DATA		0x18003100	/* reload value << 8 */
#define	RTL8672_TC1DATA		0x18003104
#define	RTL8672_TC0CNT		0x18003108
#define	RTL8672_TC1CNT		0x1800310c
#define	RTL8672_TCCNR		0x18003110	/* timer control */
#define	RTL8672_TCIR		0x18003114	/* timer interrupts */
#define	RTL8672_CDBR		0x18003118	/* clock divisor << 16 */
#define	RTL8672_WDTCNR		0x1800311c	/* watchdog control */

#define	RTL8672_TCCNR_TC0EN	0x80000000
#define	RTL8672_TCCNR_TC0MODE	0x40000000	/* auto-reload */
#define	RTL8672_TCIR_TC0IE	0x80000000
#define	RTL8672_TCIR_TC0IP	0x20000000	/* write 1 to acknowledge */

#define	RTL8672_WDT_STOP	0xa5000000	/* (verified) */
#define	RTL8672_WDT_RESET	0x00000000	/* immediate reset */

/* Peripheral bus clock: vendor kernel prints Div=1000, Data=2000 at HZ=100 */
#define	RTL8672_BUS_FREQ	200000000
#define	RTL8672_TIMER_DIV	1000

/* Nominal core clock; only used for display and the pre-calibration delay */
#define	RTL8672_CPU_FREQ	400000000

#define	RTL8672_REG(pa)							\
	(*(volatile uint32_t *)MIPS_PHYS_TO_KSEG1(pa))

#endif /* _EVBMIPS_RTL8672_RTL8672REG_H_ */
