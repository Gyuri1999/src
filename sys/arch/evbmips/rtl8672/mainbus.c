/*	$NetBSD$	*/

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/bus.h>

#include <mips/locore.h>

#include <evbmips/rtl8672/autoconf.h>
#include <evbmips/rtl8672/rtl8672reg.h>
#include <evbmips/rtl8672/rtl8672var.h>

static int	mainbus_match(device_t, cfdata_t, void *);
static void	mainbus_attach(device_t, device_t, void *);
static int	mainbus_print(void *, const char *);

CFATTACH_DECL_NEW(mainbus, 0,
    mainbus_match, mainbus_attach, NULL, NULL);

/* There can be only one. */
static int	mainbus_found;

struct mainbusdev {
	const char *md_name;
	paddr_t md_addr;
	int md_irq;
};

static const struct mainbusdev mainbusdevs[] = {
	{ "cpu",	0,			-1			},
	{ "com",	RTL8672_UART0_BASE,	RTL8672_IRQ_UART	},
	{ "rtsw",	RTL8672_SWNIC_BASE,	RTL8672_IRQ_ETH		},
	{ "rtflash",	RTL8672_SPIFLASH_BASE,	-1			},
	{ "rtlpcie",	0x18b00000,		-1			},
	{ "ehci",	0x18021000,		RTL8672_IRQ_USB		},
	{ "ohci",	0x18020000,		RTL8672_IRQ_USB		},
	{ NULL,		0,			-1			}
};

static int
mainbus_match(device_t parent, cfdata_t match, void *aux)
{

	if (mainbus_found)
		return (0);

	return (1);
}

static void
mainbus_attach(device_t parent, device_t self, void *aux)
{
	struct mainbus_attach_args maa;
	struct rtl8672_config *rcp = &rtl8672_configuration;
	const struct mainbusdev *md;

	mainbus_found = 1;
	printf("\n");

	for (md = mainbusdevs; md->md_name != NULL; md++) {
		maa.ma_name = md->md_name;
		maa.ma_addr = md->md_addr;
		maa.ma_irq = md->md_irq;
		maa.ma_iot = &rcp->rc_memt;
		maa.ma_dmat = &rcp->rc_dmat;
		config_found(self, &maa, mainbus_print, CFARGS_NONE);
	}
}

static int
mainbus_print(void *aux, const char *pnp)
{

	return (QUIET);
}
