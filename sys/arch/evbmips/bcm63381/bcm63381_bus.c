/*	$NetBSD$	*/

/*
 * Memory-mapped bus space for the BCM63381 on-chip peripherals.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

#define	CHIP		bcm63381
#define	CHIP_MEM	/* defined */

#define	CHIP_EX_MALLOC_SAFE(v)	(((struct bcm63381_config *)(v))->bc_mallocsafe)
#define	CHIP_EXTENT(v)		(((struct bcm63381_config *)(v))->bc_mem_ex)

/* bus addresses are physical addresses */
#define	CHIP_W1_BUS_START(v)	BCM63381_IO_BASE
#define	CHIP_W1_BUS_END(v)	(BCM63381_IO_BASE + BCM63381_IO_SIZE - 1)
#define	CHIP_W1_SYS_START(v)	CHIP_W1_BUS_START(v)
#define	CHIP_W1_SYS_END(v)	CHIP_W1_BUS_END(v)

#include <mips/mips/bus_space_alignstride_chipdep.c>
