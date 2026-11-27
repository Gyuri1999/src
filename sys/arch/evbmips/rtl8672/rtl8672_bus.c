/*	$NetBSD$	*/

/*
 * Memory-mapped bus space for the RTL8672 on-chip peripherals.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>

#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>

#define	CHIP		rtl8672
#define	CHIP_MEM	/* defined */

#define	CHIP_EX_MALLOC_SAFE(v)	(((struct rtl8672_config *)(v))->rc_mallocsafe)
#define	CHIP_EXTENT(v)		(((struct rtl8672_config *)(v))->rc_mem_ex)

/* bus addresses are physical addresses */
#define	CHIP_W1_BUS_START(v)	RTL8672_IO_BASE
#define	CHIP_W1_BUS_END(v)	(RTL8672_IO_BASE + RTL8672_IO_SIZE - 1)
#define	CHIP_W1_SYS_START(v)	CHIP_W1_BUS_START(v)
#define	CHIP_W1_SYS_END(v)	CHIP_W1_BUS_END(v)

#include <mips/mips/bus_space_alignstride_chipdep.c>
