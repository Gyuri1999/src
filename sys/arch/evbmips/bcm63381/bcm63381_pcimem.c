/*	$NetBSD$	*/

/*
 * Bus space for the BCM63381 PCIe memory window (0xa0000000-0xbfffffff).
 * PCI bus addresses equal CPU physical addresses; the window lies above
 * KSEG1, so mappings go through the TLB (uncached).  The bridge already
 * swaps byte lanes: a 32-bit read returns the register value as is.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

#define	CHIP		bcm63381_pcie
#define	CHIP_MEM	/* defined */

#define	CHIP_EX_MALLOC_SAFE(v)	(((struct bcm63381_config *)(v))->bc_mallocsafe)
#define	CHIP_EXTENT(v)		(((struct bcm63381_config *)(v))->bc_pcimem_ex)

#define	CHIP_W1_BUS_START(v)	BCM63381_PCIE_MEM_BASE
#define	CHIP_W1_BUS_END(v)	(BCM63381_PCIE_MEM_BASE + BCM63381_PCIE_MEM_SIZE - 1)
#define	CHIP_W1_SYS_START(v)	CHIP_W1_BUS_START(v)
#define	CHIP_W1_SYS_END(v)	CHIP_W1_BUS_END(v)

#include <mips/mips/bus_space_alignstride_chipdep.c>
