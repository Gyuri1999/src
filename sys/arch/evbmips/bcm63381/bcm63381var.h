/*	$NetBSD$	*/

#ifndef _EVBMIPS_BCM63381_BCM63381VAR_H_
#define _EVBMIPS_BCM63381_BCM63381VAR_H_

#include <sys/bus.h>
#include <sys/extent.h>

struct bcm63381_config {
	struct mips_bus_space	bc_memt;
	struct mips_bus_dma_tag	bc_dmat;
	struct extent		*bc_mem_ex;
	struct mips_bus_space	bc_pcimemt;
	struct extent		*bc_pcimem_ex;
	int			bc_mallocsafe;
};

extern struct bcm63381_config bcm63381_configuration;

struct mainbus_attach_args {
	const char	*ma_name;
	paddr_t		ma_addr;
	int		ma_irq;
	bus_space_tag_t	ma_iot;
	bus_dma_tag_t	ma_dmat;
};

void	bcm63381_bus_mem_init(bus_space_tag_t, void *);
void	bcm63381_pcie_bus_mem_init(bus_space_tag_t, void *);
void	bcm63381_dma_init(struct bcm63381_config *);

/* bcmuart.c */
void	bcmuart_cnattach(paddr_t);
void	bcmuart_early_putc(int);

#endif /* _EVBMIPS_BCM63381_BCM63381VAR_H_ */
