/*	$NetBSD$	*/

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/device.h>

#define	_MIPS_BUS_DMA_PRIVATE
#include <sys/bus.h>

#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>

void
rtl8672_dma_init(struct rtl8672_config *rcp)
{
	bus_dma_tag_t t;

	t = &rcp->rc_dmat;
	t->_cookie = rcp;
	t->_wbase = 0;
	t->_bounce_alloc_lo = 0;
	t->_bounce_alloc_hi = RTL8672_RAM_SIZE;
	t->_bounce_thresh = t->_bounce_alloc_hi;
	t->_dmamap_ops = mips_bus_dmamap_ops;
	t->_dmamem_ops = mips_bus_dmamem_ops;
	t->_dmatag_ops = mips_bus_dmatag_ops;
}
