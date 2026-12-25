#!/bin/sh
#
# Import the parts of the Linux b43 driver that bnw(4) uses (N-PHY and
# 2057 radio code, GPL-2.0).  Files are copied unchanged into dist/; a few
# headers are cut out of larger Linux files into dist/gen-*.h.
#
# dist/phy_n.c has local corrections since then, listed at the top of
# b43_phy_n.c: put them back after a new import.
#
# usage: b43-import.sh /path/to/linux
#
set -e
L=${1:?usage: b43-import.sh linux-source-dir}
D=$(dirname "$0")/dist
B=$L/drivers/net/wireless/broadcom/b43
mkdir -p "$D"

for f in phy_n.c phy_n.h tables_nphy.c tables_nphy.h radio_2057.c \
    radio_2057.h radio_2055.h radio_2056.h phy_common.c phy_common.h \
    ppr.c ppr.h; do
	cp "$B/$f" "$D/$f"
done
cp "$L/lib/math/cordic.c" "$D/cordic.c"
cp "$L/include/linux/cordic.h" "$D/cordic.h"
cp "$L/include/linux/bcma/bcma_regs.h" "$D/bcma_regs.h"
cp "$L/include/linux/ssb/ssb_regs.h" "$D/ssb_regs.h"

hdr() {
	echo "/* SPDX-License-Identifier: GPL-2.0 */"
	echo "/* Cut from Linux $1 by b43-import.sh; do not edit. */"
}

# b43.h: register and flag definitions (everything before the structs)
{
	hdr drivers/net/wireless/broadcom/b43/b43.h
	awk '/^\/\* MMIO offsets \*\//{p=1} /^struct b43_dmaring;/{p=0} p' \
	    "$B/b43.h"
	awk '/^\/\* The firmware file header \*\//{p=1} \
	    /^\/\* Data structures for DMA transmission/{p=0} p' "$B/b43.h"
	awk '/^enum b43_band \{/{p=1} p; p&&/^};/{exit}' "$B/b43.h"
} > "$D/gen-b43_defs.h"

# main.h: prototypes and flags after the verbosity enum
{
	hdr drivers/net/wireless/broadcom/b43/main.h
	awk '/^static inline int b43_is_cck_rate/{p=1} \
	    /^struct b43_request_fw_context;/{p=0} p' "$B/main.h"
} > "$D/gen-main_defs.h"

# main.c: the MAC helpers the PHY code calls
{
	hdr drivers/net/wireless/broadcom/b43/main.c
	for fn in b43_shm_control_word b43_shm_read32 b43_shm_read16 \
	    b43_shm_write32 b43_shm_write16 b43_hf_read b43_hf_write \
	    b43_power_saving_ctl_bits b43_wireless_core_phy_pll_reset \
	    b43_mac_enable b43_mac_suspend b43_mac_phy_clock_set \
	    b43_mac_switch_freq b43_write_initvals b43_gpio_init \
	    b43_phy_versioning; do
		awk -v fn="$fn" '
		    /^[a-z]/ && !/^\}/ { start = NR; held = $0; next_is = 1 }
		    { line[NR] = $0 }
		    $0 ~ "^[a-z].*[ *]" fn "\\(" { p = 1; s = NR }
		    p && /^}/ { for (i = s; i <= NR; i++) print line[i];
			print ""; exit }' "$B/main.c"
	done
} > "$D/gen-main_subset.c"

# bcma: chip ids, ChipCommon register definitions, PMU helpers
{
	hdr include/linux/bcma/bcma.h
	grep -E '^#define[ 	]+BCMA_(CHIP_ID|PKG_ID|BOARD_TYPE)_' "$L/include/linux/bcma/bcma.h"
	hdr include/linux/bcma/bcma_driver_chipcommon.h
	awk '/^\/\*\* ChipCommon core registers. \*\*\//{p=1} \
	    /^struct bcma_chipcommon_pmu \{/{p=0} p' \
	    "$L/include/linux/bcma/bcma_driver_chipcommon.h"
	awk '/^\/\* Register access \*\//{p=1} /^extern u32 bcma_chipco_watchdog/{p=0} p' \
	    "$L/include/linux/bcma/bcma_driver_chipcommon.h"
} > "$D/gen-bcma_defs.h"
{
	hdr drivers/bcma/driver_chipcommon_pmu.c
	awk '/^u32 bcma_chipco_pll_read/{p=1} /^void bcma_chipco_chipctl_maskset/{p=0} \
	    p && !/^EXPORT_SYMBOL/' "$L/drivers/bcma/driver_chipcommon_pmu.c"
	awk '/^static void bcma_pmu_spuravoid_pll_write/{p=1} \
	    p && !/^EXPORT_SYMBOL/' "$L/drivers/bcma/driver_chipcommon_pmu.c"
} > "$D/gen-bcma_pmu.c"

# SPROM: structure and the revision 8 parser
{
	hdr include/linux/ssb/ssb.h
	awk '/^struct ssb_sprom_core_pwr_info \{/{p=1} p; \
	    p&&/^struct ssb_sprom \{/{q=1} q&&/^};/{exit}' \
	    "$L/include/linux/ssb/ssb.h"
	grep '^#define SSB_BOARD' "$L/include/linux/ssb/ssb.h"
} > "$D/gen-ssb_sprom.h"
{
	hdr drivers/bcma/sprom.c
	awk '/^#define SPOFF/{p=1} p; \
	    /^static void bcma_sprom_extract_r8/{q=1} q&&/^}/{exit}' \
	    "$L/drivers/bcma/sprom.c"
} > "$D/gen-bcma_sprom.c"

git -C "$L" log -1 --format='Linux %H (%ad)' > "$D/IMPORT-VERSION" \
    2>/dev/null || true
