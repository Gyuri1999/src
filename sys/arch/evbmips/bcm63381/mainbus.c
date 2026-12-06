/*	$NetBSD$	*/

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/bus.h>

#include <evbmips/bcm63381/bcm63381reg.h>
#include <evbmips/bcm63381/bcm63381var.h>

static int	mainbus_match(device_t, cfdata_t, void *);
static void	mainbus_attach(device_t, device_t, void *);
static int	mainbus_print(void *, const char *);
static int	mainbus_submatch(device_t, cfdata_t, const int *, void *);

CFATTACH_DECL_NEW(mainbus, 0, mainbus_match, mainbus_attach, NULL, NULL);

static int	mainbus_found;

static const struct mainbusdev {
	const char *md_name;
	paddr_t md_addr;
	int md_irq;
} mainbusdevs[] = {
	{ "cpu",	0,			-1			},
	{ "bcmuart",	BCM63381_UART0_BASE,	BCM63381_IRQ_UART0	},
	{ "bcmeth",	0x10088000,		15			},
	{ "bcmnand",	0x10001000,		-1			},
	{ "bcmpcie",	BCM63381_PCIE_BASE,	BCM63381_IRQ_PCIE	},
	{ NULL,		0,			-1			}
};

static int
mainbus_match(device_t parent, cfdata_t match, void *aux)
{

	return mainbus_found ? 0 : 1;
}

static void
mainbus_attach(device_t parent, device_t self, void *aux)
{
	struct bcm63381_config *bcp = &bcm63381_configuration;
	struct mainbus_attach_args maa;
	const struct mainbusdev *md;

	mainbus_found = 1;
	aprint_normal("\n");

	for (md = mainbusdevs; md->md_name != NULL; md++) {
		maa.ma_name = md->md_name;
		maa.ma_addr = md->md_addr;
		maa.ma_irq = md->md_irq;
		maa.ma_iot = &bcp->bc_memt;
		maa.ma_dmat = &bcp->bc_dmat;
		config_found(self, &maa, mainbus_print,
		    CFARGS(.submatch = mainbus_submatch));
	}
}

/*
 * Each table entry is for the driver of that name only (the generic
 * evbmips cpu_match() accepts anything).
 */
static int
mainbus_submatch(device_t parent, cfdata_t cf, const int *ldesc, void *aux)
{
	struct mainbus_attach_args * const maa = aux;

	if (strcmp(maa->ma_name, cf->cf_name) != 0)
		return 0;
	return config_match(parent, cf, aux);
}

static int
mainbus_print(void *aux, const char *pnp)
{
	struct mainbus_attach_args *maa = aux;

	if (pnp != NULL)
		aprint_normal("%s at %s", maa->ma_name, pnp);
	if (maa->ma_addr != 0)
		aprint_normal(" addr 0x%" PRIxPADDR, maa->ma_addr);
	if (maa->ma_irq >= 0)
		aprint_normal(" irq %d", maa->ma_irq + 8);
	return UNCONF;
}
