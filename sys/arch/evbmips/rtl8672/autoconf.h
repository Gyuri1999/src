/*	$NetBSD$	*/

#ifndef _EVBMIPS_RTL8672_AUTOCONF_H_
#define _EVBMIPS_RTL8672_AUTOCONF_H_

#include <sys/bus.h>

struct mainbus_attach_args {
	const char	*ma_name;
	unsigned long	ma_addr;
	int		ma_irq;
	bus_space_tag_t	ma_iot;
	bus_dma_tag_t	ma_dmat;
};

#endif /* _EVBMIPS_RTL8672_AUTOCONF_H_ */
