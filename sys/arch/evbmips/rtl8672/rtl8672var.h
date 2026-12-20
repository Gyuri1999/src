/*	$NetBSD$	*/

#ifndef _EVBMIPS_RTL8672_RTL8672VAR_H_
#define _EVBMIPS_RTL8672_RTL8672VAR_H_

#include <sys/bus.h>
#include <sys/extent.h>

struct rtl8672_config {
	struct mips_bus_space	rc_memt;
	struct mips_bus_dma_tag	rc_dmat;
	struct extent		*rc_mem_ex;
	int			rc_mallocsafe;
	u_int			rc_uart_freq;	/* UART reference clock */
};

extern struct rtl8672_config rtl8672_configuration;

void	rtl8672_bus_mem_init(bus_space_tag_t, void *);
void	rtl8672le_bus_mem_init(bus_space_tag_t, void *);
void	rtl8672_dma_init(struct rtl8672_config *);
void	rtl8672_delay_calibrate(void);

#endif /* _EVBMIPS_RTL8672_RTL8672VAR_H_ */
