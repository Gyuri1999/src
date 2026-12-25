/*	$NetBSD$	*/

/*
 * Linux kernel API shims for the imported b43 PHY code (bnw(4)).
 * Only what phy_n.c, tables_nphy.c, radio_2057.c, phy_common.c, ppr.c and
 * cordic.c use.
 */

#ifndef _B43_COMPAT_H_
#define _B43_COMPAT_H_

#include <sys/param.h>
#include <sys/cpu.h>
#include <sys/intr.h>
#include <sys/types.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/endian.h>
#include <sys/malloc.h>
#include <sys/kernel.h>
#include <sys/bitops.h>
#include <sys/atomic.h>
#include <sys/proc.h>

typedef uint8_t		u8;
typedef uint16_t	u16;
typedef uint32_t	u32;
typedef uint64_t	u64;
typedef int8_t		s8;
typedef int16_t		s16;
typedef int32_t		s32;
typedef int64_t		s64;
typedef uint16_t	__be16;
typedef uint32_t	__be32;
typedef uint16_t	__le16;
typedef uint32_t	__le32;

#define	__packed	__attribute__((__packed__))
#define	__maybe_unused	__unused
#define	__iomem
#define	__printf(a, b)	__printflike(a, b)
#define	EXPORT_SYMBOL(x)
#define	EXPORT_SYMBOL_GPL(x)
#define	MODULE_DESCRIPTION(x)
#define	MODULE_AUTHOR(x)
#define	MODULE_LICENSE(x)

#define	likely(x)	__predict_true(x)
#define	unlikely(x)	__predict_false(x)

#define	BIT(n)		(1UL << (n))
#define	ARRAY_SIZE(a)	__arraycount(a)
#define	BUILD_BUG_ON(x)	CTASSERT(!(x))
#define	WARN_ON(x)	b43_compat_warn_on(!!(x), __FILE__, __LINE__)
#define	WARN_ON_ONCE(x)	WARN_ON(x)
#define	might_sleep()	do { } while (0)

bool	b43_compat_warn_on(bool, const char *, int);
void	b43_compat_msleep(unsigned int);

/* Linux min()/max() are type-generic macros; libkern's are u_int functions */
#define	min(a, b)	b43_min(a, b)
#define	max(a, b)	b43_max(a, b)
#define	b43_min(a, b)	({ __typeof__(a) _a = (a); __typeof__(b) _b = (b); \
			   _a < _b ? _a : _b; })
#define	b43_max(a, b)	({ __typeof__(a) _a = (a); __typeof__(b) _b = (b); \
			   _a > _b ? _a : _b; })
#define	min_t(t, a, b)	({ t _a = (a); t _b = (b); _a < _b ? _a : _b; })
#define	max_t(t, a, b)	({ t _a = (a); t _b = (b); _a > _b ? _a : _b; })
#define	clamp_t(t, v, lo, hi)	min_t(t, max_t(t, v, lo), hi)
#define	clamp_val(v, lo, hi)	clamp_t(__typeof__(v), v, lo, hi)
#define	clamp(v, lo, hi)	clamp_val(v, lo, hi)
#undef abs
#define	abs(x)		({ __typeof__(x) _x = (x); _x < 0 ? -_x : _x; })
#define	swap(a, b)	do { __typeof__(a) _t = (a); (a) = (b); (b) = _t; } \
			while (0)

/* functions, because the Linux code has variables named "delay" */
static inline void
b43_compat_udelay(unsigned int us)
{
	DELAY(us);
}
#define	udelay(us)		b43_compat_udelay(us)
#define	mdelay(ms)		b43_compat_udelay((ms) * 1000)
#define	msleep(ms)		b43_compat_msleep(ms)
#define	usleep_range(lo, hi)	b43_compat_udelay(lo)
#define	fallthrough		__attribute__((__fallthrough__))
#define	dump_stack()		do { } while (0)

#define	GFP_KERNEL	0
/* the b43 PHY operations have a member called "free" */
#undef malloc
#undef free
/* also called from a callout, where it must not wait; callers check NULL */
#define	BNW_MWAIT		(cpu_intr_p() || cpu_softintr_p() ? \
				    M_NOWAIT : M_WAITOK)
#define	kzalloc(sz, gfp)	kern_malloc((sz), BNW_MWAIT | M_ZERO)
#define	kmalloc(sz, gfp)	kern_malloc((sz), M_WAITOK)
#define	kcalloc(n, sz, gfp)	kern_malloc((n) * (sz), BNW_MWAIT | M_ZERO)
#define	kmalloc_array(n, sz, gfp) kern_malloc((n) * (sz), M_WAITOK)
#define	kfree(p)	do { void *_p = __UNCONST(p); \
			    if (_p != NULL) kern_free(_p); } while (0)

#define	cpu_to_be16(x)	htobe16(x)
#define	cpu_to_be32(x)	htobe32(x)
#define	be16_to_cpu(x)	be16toh(x)
#define	be32_to_cpu(x)	be32toh(x)
#define	cpu_to_le16(x)	htole16(x)
#define	le16_to_cpu(x)	le16toh(x)
#define	get_unaligned_be32(p)	be32dec(p)

#define	kzalloc_obj(x)		kzalloc(sizeof(x), GFP_KERNEL)
#define	kzalloc_objs(x, n)	kcalloc((n), sizeof(x), GFP_KERNEL)
#define	BUG_ON(x)		KASSERT(!(x))
#define	fls(x)			fls32(x)
#define	PCI_VENDOR_ID_BROADCOM	0x14e4
#define	PCI_VENDOR_ID_APPLE	0x106b

#define	hweight32(x)	popcount32(x)
#define	hweight16(x)	popcount32((uint16_t)(x))
#define	hweight8(x)	popcount32((uint8_t)(x))

#define	jiffies		((unsigned long)getticks())
#define	HZ		hz
#define	round_jiffies(j)	(j)
#define	time_before(a, b)	((long)((a) - (b)) < 0)
#define	time_after(a, b)	time_before(b, a)

#ifndef EPROTO
#define	EPROTO		EIO
#endif
#ifndef ERFKILL
#define	ERFKILL		ENETDOWN
#endif

typedef struct {
	int counter;
} atomic_t;
#define	atomic_set(a, v)	((a)->counter = (v))
#define	atomic_read(a)		((a)->counter)

unsigned long	int_sqrt(unsigned long);

#endif /* _B43_COMPAT_H_ */
