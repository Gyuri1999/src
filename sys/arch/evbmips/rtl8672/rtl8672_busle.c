/*	$NetBSD$	*/

/*
 * Little-endian bus space for the RTL8672 on-chip USB host controllers.
 * The CPU is big-endian; EHCI/OHCI registers are little-endian and the
 * bus does not swap, so accesses go through a byte-swapping tag.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/endian.h>

#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>

#if _BYTE_ORDER == _BIG_ENDIAN
#define	CHIP			rtl8672le
#define	CHIP_MEM		/* defined */
#define	CHIP_LITTLE_ENDIAN	/* defined */
#define	CHIP_W1_BUS_START(v)	RTL8672_IO_BASE
#define	CHIP_W1_BUS_END(v)	(RTL8672_IO_BASE + RTL8672_IO_SIZE - 1)
#define	CHIP_W1_SYS_START(v)	CHIP_W1_BUS_START(v)
#define	CHIP_W1_SYS_END(v)	CHIP_W1_BUS_END(v)

#include <mips/mips/bus_space_alignstride_chipdep.c>
#endif
