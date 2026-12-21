/*	$NetBSD$	*/

/*
 * Minimal Linux-kernel compatibility layer for the chip-level parts of the
 * Linux rtw88 driver (RTL8822B family) on NetBSD.
 *
 * Only what the kept rtw88 files (mac.c fw.c phy.c efuse.c sec.c util.c
 * rtw8822b.c rtw8822b_table.c coex_wifionly.c) actually use is provided.
 * Everything here is written for a 32-bit big-endian MIPS kernel but is
 * endian-neutral: all little-endian helpers go through NetBSD's
 * le*toh/htole* and le*dec/le*enc byte-wise accessors.
 *
 * Conventions kept from Linux:
 *  - functions return 0 or a NEGATIVE errno (-ETIMEDOUT, -EINVAL ...).
 *  - "unsigned long" bitmaps (32 bit here).
 */

#ifndef _RTW88_COMPAT_H_
#define _RTW88_COMPAT_H_

#include <sys/param.h>
#include <sys/types.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/proc.h>
#include <sys/device.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/condvar.h>
#include <sys/atomic.h>
#include <sys/bitops.h>
#include <sys/endian.h>
#include <sys/errno.h>
#include <lib/libkern/libkern.h>

/*
 * The upstream headers select bit-field layouts with "#ifdef __LITTLE_ENDIAN".
 * Linux only defines that macro on little-endian builds; make sure nothing
 * in the NetBSD headers leaked a definition on a big-endian build.
 */
#if BYTE_ORDER == BIG_ENDIAN
#ifdef __LITTLE_ENDIAN
#undef __LITTLE_ENDIAN
#endif
#ifndef __BIG_ENDIAN
#define __BIG_ENDIAN	4321
#endif
#else
#ifndef __LITTLE_ENDIAN
#define __LITTLE_ENDIAN	1234
#endif
#endif

/* ------------------------------------------------------------------ */
/* integer types / attributes                                          */
/* ------------------------------------------------------------------ */

typedef uint8_t		u8;
typedef uint16_t	u16;
typedef uint32_t	u32;
typedef uint64_t	u64;
typedef int8_t		s8;
typedef int16_t		s16;
typedef int32_t		s32;
typedef int64_t		s64;
typedef uint16_t	__le16;
typedef uint32_t	__le32;
typedef uint64_t	__le64;
typedef uint16_t	__be16;
typedef uint32_t	__be32;
typedef unsigned int	gfp_t;

#ifndef __nonstring
#define __nonstring
#endif
#ifndef __printf
#define __printf(a, b)		__printflike(a, b)
#endif
#ifndef __must_check
#define __must_check
#endif
#ifndef __always_inline
#define __always_inline		inline __attribute__((__always_inline__))
#endif
#ifndef fallthrough
#define fallthrough		__attribute__((__fallthrough__))
#endif
#define likely(x)		__predict_true(x)
#define unlikely(x)		__predict_false(x)
#define READ_ONCE(x)		(*(const volatile __typeof__(x) *)&(x))
#define WRITE_ONCE(x, v)	(*(volatile __typeof__(x) *)&(x) = (v))

#define EXPORT_SYMBOL(x)
#define EXPORT_SYMBOL_GPL(x)
#define MODULE_FIRMWARE(x)
#define MODULE_AUTHOR(x)
#define MODULE_DESCRIPTION(x)
#define MODULE_LICENSE(x)

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a)		__arraycount(a)
#endif
/* NetBSD's <sys/container_of.h> type-checks PTR; upstream passes void * */
#undef container_of
#define container_of(ptr, type, member)					\
	((type *)(void *)((char *)(ptr) - offsetof(type, member)))
#define offsetofend(TYPE, MEMBER)					\
	(offsetof(TYPE, MEMBER) + sizeof(((TYPE *)0)->MEMBER))
#define typeof			__typeof__

/* ------------------------------------------------------------------ */
/* errno: NetBSD has no ENOTSUPP                                       */
/* ------------------------------------------------------------------ */
#ifndef ENOTSUPP
#define ENOTSUPP		EOPNOTSUPP
#endif

/* ------------------------------------------------------------------ */
/* min/max/clamp (libkern has min()/max() functions: shadow them)      */
/* ------------------------------------------------------------------ */
#undef min
#undef max
#define min(a, b)	({ __typeof__(a) _a = (a); __typeof__(b) _b = (b); \
			   _a < _b ? _a : _b; })
#define max(a, b)	({ __typeof__(a) _a = (a); __typeof__(b) _b = (b); \
			   _a > _b ? _a : _b; })
#define min_t(t, a, b)	({ t _a = (a); t _b = (b); _a < _b ? _a : _b; })
#define max_t(t, a, b)	({ t _a = (a); t _b = (b); _a > _b ? _a : _b; })
#define min3(a, b, c)		min(min(a, b), c)
#define max3(a, b, c)		max(max(a, b), c)
#define U8_MAX			((u8)~0U)
#define S8_MAX			((s8)(U8_MAX >> 1))
#define S8_MIN			((s8)(-S8_MAX - 1))
#define U16_MAX			((u16)~0U)
#define S16_MAX			((s16)(U16_MAX >> 1))
#define S16_MIN			((s16)(-S16_MAX - 1))
#define U32_MAX			((u32)~0U)
#define S32_MAX			((s32)(U32_MAX >> 1))
#define S32_MIN			((s32)(-S32_MAX - 1))
#define clamp(v, lo, hi)	min(max(v, lo), hi)
#define clamp_t(t, v, lo, hi)	min_t(t, max_t(t, v, lo), hi)
#define clamp_val(v, lo, hi)	clamp_t(__typeof__(v), v, lo, hi)
#define DIV_ROUND_UP(n, d)	(((n) + (d) - 1) / (d))
#define round_up(x, y)		((((x) - 1) | ((__typeof__(x))(y) - 1)) + 1)
#define IS_ALIGNED(x, a)	(((x) & ((__typeof__(x))(a) - 1)) == 0)

/* ------------------------------------------------------------------ */
/* bits / masks                                                        */
/* ------------------------------------------------------------------ */
#ifndef BIT
#define BIT(n)			(1UL << (n))
#endif
#define BIT_ULL(n)		(1ULL << (n))
#define BITS_PER_LONG		(sizeof(long) * NBBY)
#define BITS_PER_BYTE		NBBY
#define GENMASK(h, l)							\
	(((~0UL) << (l)) & (~0UL >> (BITS_PER_LONG - 1 - (h))))
#define GENMASK_ULL(h, l)						\
	(((~0ULL) << (l)) & (~0ULL >> (64 - 1 - (h))))

#define __bf_shf(x)		(__builtin_ffsll(x) - 1)
#define FIELD_PREP(mask, val)						\
	((__typeof__(mask))(((__typeof__(mask))(val) << __bf_shf(mask)) & (mask)))
#define FIELD_GET(mask, reg)						\
	((__typeof__(mask))(((reg) & (mask)) >> __bf_shf(mask)))
#define FIELD_MAX(mask)		((mask) >> __bf_shf(mask))
#define FIELD_FIT(mask, val)	(!(((u64)(val) << __bf_shf(mask)) & ~(u64)(mask)))

/* __ffs(): index of the least significant set bit, undefined for 0 */
#define __ffs(x)		((unsigned long)(__builtin_ctzl(x)))
#define hweight8(x)		popcount32((uint8_t)(x))
#define hweight16(x)		popcount32((uint16_t)(x))
#define hweight32(x)		popcount32((uint32_t)(x))
#define hweight_long(x)		popcount32((uint32_t)(x))

/* u32_get_bits() & friends (linux/bitfield.h) */
#define __RTW_BITS_HELPERS(type)					\
static inline type type##_get_bits(type v, type field)			\
{ return (type)((v & field) >> __bf_shf(field)); }			\
static inline type type##_encode_bits(type v, type field)		\
{ return (type)((v << __bf_shf(field)) & field); }			\
static inline type type##_replace_bits(type old, type v, type field)	\
{ return (type)((old & ~field) | type##_encode_bits(v, field)); }	\
static inline void type##p_replace_bits(type *p, type v, type field)	\
{ *p = type##_replace_bits(*p, v, field); }
__RTW_BITS_HELPERS(u8)
__RTW_BITS_HELPERS(u16)
__RTW_BITS_HELPERS(u32)
#undef __RTW_BITS_HELPERS

/* ------------------------------------------------------------------ */
/* endianness                                                          */
/* ------------------------------------------------------------------ */
#define cpu_to_le16(x)		((__le16)htole16((uint16_t)(x)))
#define cpu_to_le32(x)		((__le32)htole32((uint32_t)(x)))
#define cpu_to_le64(x)		((__le64)htole64((uint64_t)(x)))
#define le16_to_cpu(x)		((u16)le16toh((uint16_t)(x)))
#define le32_to_cpu(x)		((u32)le32toh((uint32_t)(x)))
#define le64_to_cpu(x)		((u64)le64toh((uint64_t)(x)))
#define cpu_to_be16(x)		((__be16)htobe16((uint16_t)(x)))
#define cpu_to_be32(x)		((__be32)htobe32((uint32_t)(x)))
#define be16_to_cpu(x)		((u16)be16toh((uint16_t)(x)))
#define be32_to_cpu(x)		((u32)be32toh((uint32_t)(x)))
#define __le16_to_cpu(x)	le16_to_cpu(x)
#define __le32_to_cpu(x)	le32_to_cpu(x)
#define __cpu_to_le16(x)	cpu_to_le16(x)
#define __cpu_to_le32(x)	cpu_to_le32(x)
#define le16_to_cpus(p)		(*(p) = le16_to_cpu(*(p)))
#define le32_to_cpus(p)		(*(p) = le32_to_cpu(*(p)))
#define cpu_to_le32s(p)		(*(p) = cpu_to_le32(*(p)))

/*
 * Byte-wise (alignment-safe) little-endian accessors.  MIPS traps on
 * unaligned word access, so everything that takes a pointer goes through
 * le*dec/le*enc instead of dereferencing a __le32 *.
 */
#define get_unaligned_le16(p)	le16dec(p)
#define get_unaligned_le32(p)	le32dec(p)
#define put_unaligned_le16(v, p) le16enc((p), (v))
#define put_unaligned_le32(v, p) le32enc((p), (v))

static inline __le32
le32_encode_bits(u32 v, u32 field)
{
	return cpu_to_le32(u32_encode_bits(v, field));
}

static inline u32
le32_get_bits(__le32 v, u32 field)
{
	return u32_get_bits(le32_to_cpu(v), field);
}

static inline void
le32p_replace_bits(__le32 *p, u32 v, u32 field)
{
	/* p may point into an unaligned u8 buffer (H2C packets) */
	u32 old = le32dec(p);

	le32enc(p, u32_replace_bits(old, v, field));
}

static inline __le16
le16_encode_bits(u16 v, u16 field)
{
	return cpu_to_le16(u16_encode_bits(v, field));
}

static inline u16
le16_get_bits(__le16 v, u16 field)
{
	return u16_get_bits(le16_to_cpu(v), field);
}

static inline void
le16p_replace_bits(__le16 *p, u16 v, u16 field)
{
	u16 old = le16dec(p);

	le16enc(p, u16_replace_bits(old, v, field));
}

/* ------------------------------------------------------------------ */
/* time / delays                                                       */
/* ------------------------------------------------------------------ */
#define HZ			hz
#define jiffies			((unsigned long)getticks())
#define msecs_to_jiffies(ms)	((unsigned long)mstohz(ms))
#define usecs_to_jiffies(us)	((unsigned long)mstohz(((us) + 999) / 1000))
#define jiffies_to_msecs(j)	((unsigned int)hztoms(j))
#define time_after(a, b)	((long)((b) - (a)) < 0)
#define time_before(a, b)	time_after(b, a)
#define time_after_eq(a, b)	((long)((a) - (b)) >= 0)
#define time_before_eq(a, b)	time_after_eq(b, a)
#define round_jiffies_relative(j) (j)

#define udelay(us)		delay(us)
#define ndelay(ns)		delay(((ns) + 999) / 1000)
#define mdelay(ms)		delay((ms) * 1000)

/*
 * Sleeping delays.  All callers in the kept code run in thread context
 * (attach / USB task / ioctl), but fall back to busy-waiting while cold
 * or when the sleep is shorter than one tick.
 */
static inline void
rtw_compat_sleep_us(unsigned long us)
{
	int nticks;

	if (cold || us < 1000000UL / hz) {
		delay(us);
		return;
	}
	nticks = mstohz((us + 999) / 1000);
	(void)kpause("rtw88", false, MAX(nticks, 1), NULL);
}
#define msleep(ms)			rtw_compat_sleep_us((unsigned long)(ms) * 1000)
#define usleep_range(lo, hi)		rtw_compat_sleep_us(lo)
#define fsleep(us)			rtw_compat_sleep_us(us)

/*
 * linux/iopoll.h.  The timeout is tracked by summing the requested sleep
 * time (the bus access time is not counted, so the real timeout is
 * somewhat longer over USB; that only makes the code more patient).
 * Evaluates to 0 or -ETIMEDOUT and leaves the last read value in val.
 */
#define __rtw_read_poll_timeout(op, val, cond, sleep_us, timeout_us,	\
				sleep_before_read, delay_fn, ...)		\
({									\
	unsigned long __left = (timeout_us);				\
	unsigned long __step = (sleep_us) ? (sleep_us) : 1;		\
	int __ret = 0;							\
	if (sleep_before_read && (sleep_us))				\
		delay_fn(sleep_us);					\
	for (;;) {							\
		(val) = op(__VA_ARGS__);				\
		if (cond)						\
			break;						\
		if ((timeout_us) && __left == 0) {			\
			(val) = op(__VA_ARGS__);			\
			__ret = (cond) ? 0 : -ETIMEDOUT;		\
			break;						\
		}							\
		delay_fn(__step);					\
		__left = (__left > __step) ? __left - __step : 0;	\
	}								\
	__ret;								\
})
#define read_poll_timeout(op, val, cond, sleep_us, timeout_us,		\
			  sleep_before_read, ...)				\
	__rtw_read_poll_timeout(op, val, cond, sleep_us, timeout_us,	\
				sleep_before_read, rtw_compat_sleep_us,		\
				__VA_ARGS__)
#define read_poll_timeout_atomic(op, val, cond, delay_us, timeout_us,	\
				 delay_before_read, ...)			\
	__rtw_read_poll_timeout(op, val, cond, delay_us, timeout_us,	\
				delay_before_read, delay, __VA_ARGS__)

/* ------------------------------------------------------------------ */
/* memory                                                              */
/* ------------------------------------------------------------------ */
#define GFP_KERNEL		0x01
#define GFP_ATOMIC		0x02
#define GFP_NOWAIT		GFP_ATOMIC
#define __GFP_ZERO		0x100

static inline void *
kmalloc(size_t sz, gfp_t gfp)
{
	int flags = (gfp & GFP_KERNEL) ? M_WAITOK : M_NOWAIT;

	if (gfp & __GFP_ZERO)
		flags |= M_ZERO;
	return malloc(sz, M_DEVBUF, flags);
}
#define kzalloc(sz, gfp)	kmalloc((sz), (gfp) | __GFP_ZERO)
#define kcalloc(n, sz, gfp)	kzalloc((size_t)(n) * (sz), (gfp))
#define kmalloc_array(n, sz, gfp) kmalloc((size_t)(n) * (sz), (gfp))
#define kmalloc_obj(obj, gfp)	kmalloc(sizeof(obj), (gfp))
#define kzalloc_obj(obj, gfp)	kzalloc(sizeof(obj), (gfp))
#define vmalloc(sz)		kmalloc((sz), GFP_KERNEL)
#define vzalloc(sz)		kzalloc((sz), GFP_KERNEL)

static inline void
kfree(const void *p)
{
	if (p != NULL)
		free(__UNCONST(p), M_DEVBUF);
}
#define vfree(p)		kfree(p)

static inline void *
kmemdup(const void *src, size_t len, gfp_t gfp)
{
	void *p = kmalloc(len, gfp);

	if (p != NULL)
		memcpy(p, src, len);
	return p;
}

/* ------------------------------------------------------------------ */
/* locking                                                             */
/* ------------------------------------------------------------------ */
struct mutex {
	kmutex_t	m;
};
#define rtw_mutex_init(x)	mutex_init(&(x)->m, MUTEX_DEFAULT, IPL_NONE)
#define rtw_mutex_destroy(x)	mutex_destroy(&(x)->m)
#define mutex_lock(x)		mutex_enter(&(x)->m)
#define mutex_unlock(x)		mutex_exit(&(x)->m)
#define mutex_is_locked(x)	mutex_owned(&(x)->m)
#define lockdep_assert_held(x)	do { (void)(x); } while (0)

typedef struct {
	kmutex_t	m;
} spinlock_t;
#define spin_lock_init(x)	mutex_init(&(x)->m, MUTEX_DEFAULT, IPL_NET)
#define spin_lock(x)		mutex_enter(&(x)->m)
#define spin_unlock(x)		mutex_exit(&(x)->m)
#define spin_lock_bh(x)		mutex_enter(&(x)->m)
#define spin_unlock_bh(x)	mutex_exit(&(x)->m)
#define spin_lock_irqsave(x, f)	do { (void)(f); mutex_enter(&(x)->m); } while (0)
#define spin_unlock_irqrestore(x, f) do { (void)(f); mutex_exit(&(x)->m); } while (0)

struct completion {
	kmutex_t	lock;
	kcondvar_t	cv;
	unsigned int	done;
};

static inline void
init_completion(struct completion *c)
{
	mutex_init(&c->lock, MUTEX_DEFAULT, IPL_NET);
	cv_init(&c->cv, "rtwcmpl");
	c->done = 0;
}

static inline void
destroy_completion(struct completion *c)
{
	cv_destroy(&c->cv);
	mutex_destroy(&c->lock);
}

static inline void
reinit_completion(struct completion *c)
{
	mutex_enter(&c->lock);
	c->done = 0;
	mutex_exit(&c->lock);
}

static inline void
complete(struct completion *c)
{
	mutex_enter(&c->lock);
	c->done++;
	cv_broadcast(&c->cv);
	mutex_exit(&c->lock);
}

static inline void
complete_all(struct completion *c)
{
	mutex_enter(&c->lock);
	c->done = UINT_MAX / 2;
	cv_broadcast(&c->cv);
	mutex_exit(&c->lock);
}

/* returns remaining ticks (>0) on success, 0 on timeout (Linux semantics) */
static inline unsigned long
wait_for_completion_timeout(struct completion *c, unsigned long timo)
{
	int start = getticks(), left = (int)timo;

	mutex_enter(&c->lock);
	while (c->done == 0) {
		if (left <= 0 ||
		    cv_timedwait(&c->cv, &c->lock, left) == EWOULDBLOCK) {
			if (c->done == 0) {
				mutex_exit(&c->lock);
				return 0;
			}
			break;
		}
		left = (int)timo - (getticks() - start);
	}
	c->done--;
	mutex_exit(&c->lock);
	left = (int)timo - (getticks() - start);
	return left > 0 ? (unsigned long)left : 1;
}

static inline bool
completion_done(struct completion *c)
{
	return c->done != 0;
}

/* ------------------------------------------------------------------ */
/* atomics and bit operations                                          */
/* ------------------------------------------------------------------ */
typedef struct {
	volatile unsigned int counter;
} atomic_t;
#define atomic_read(a)		((int)READ_ONCE((a)->counter))
#define atomic_set(a, v)	((a)->counter = (unsigned int)(v))
#define atomic_inc(a)		atomic_inc_uint(&(a)->counter)
#define atomic_dec(a)		atomic_dec_uint(&(a)->counter)
#define atomic_inc_return(a)	((int)atomic_inc_uint_nv(&(a)->counter))
#define atomic_dec_return(a)	((int)atomic_dec_uint_nv(&(a)->counter))
#define atomic_add(v, a)	atomic_add_int(&(a)->counter, (v))
#define atomic_sub(v, a)	atomic_add_int(&(a)->counter, -(v))

#define BITS_TO_LONGS(n)	howmany((n), BITS_PER_LONG)
#define DECLARE_BITMAP(name, bits) unsigned long name[BITS_TO_LONGS(bits)]
#define BIT_WORD(nr)		((nr) / BITS_PER_LONG)
#define BIT_MASK(nr)		(1UL << ((nr) % BITS_PER_LONG))

static inline void
set_bit(unsigned int nr, volatile unsigned long *addr)
{
	atomic_or_ulong(&addr[BIT_WORD(nr)], BIT_MASK(nr));
}

static inline void
clear_bit(unsigned int nr, volatile unsigned long *addr)
{
	atomic_and_ulong(&addr[BIT_WORD(nr)], ~BIT_MASK(nr));
}

static inline void
__set_bit(unsigned int nr, volatile unsigned long *addr)
{
	addr[BIT_WORD(nr)] |= BIT_MASK(nr);
}

static inline void
__clear_bit(unsigned int nr, volatile unsigned long *addr)
{
	addr[BIT_WORD(nr)] &= ~BIT_MASK(nr);
}

static inline bool
test_bit(unsigned int nr, const volatile unsigned long *addr)
{
	return (addr[BIT_WORD(nr)] & BIT_MASK(nr)) != 0;
}

static inline bool
test_and_set_bit(unsigned int nr, volatile unsigned long *addr)
{
	unsigned long old;

	do {
		old = addr[BIT_WORD(nr)];
	} while (atomic_cas_ulong(&addr[BIT_WORD(nr)], old,
	    old | BIT_MASK(nr)) != old);
	return (old & BIT_MASK(nr)) != 0;
}

static inline bool
test_and_clear_bit(unsigned int nr, volatile unsigned long *addr)
{
	unsigned long old;

	do {
		old = addr[BIT_WORD(nr)];
	} while (atomic_cas_ulong(&addr[BIT_WORD(nr)], old,
	    old & ~BIT_MASK(nr)) != old);
	return (old & BIT_MASK(nr)) != 0;
}

static inline unsigned long
find_next_bit(const unsigned long *addr, unsigned long size,
    unsigned long off)
{
	for (; off < size; off++)
		if (addr[BIT_WORD(off)] & BIT_MASK(off))
			return off;
	return size;
}

static inline unsigned long
find_next_zero_bit(const unsigned long *addr, unsigned long size,
    unsigned long off)
{
	for (; off < size; off++)
		if (!(addr[BIT_WORD(off)] & BIT_MASK(off)))
			return off;
	return size;
}
#define find_first_bit(a, s)		find_next_bit((a), (s), 0)
#define find_first_zero_bit(a, s)	find_next_zero_bit((a), (s), 0)
#define for_each_set_bit(bit, addr, size)				\
	for ((bit) = find_first_bit((addr), (size));			\
	     (bit) < (size);						\
	     (bit) = find_next_bit((addr), (size), (bit) + 1))

static inline void
bitmap_zero(unsigned long *dst, unsigned int nbits)
{
	memset(dst, 0, BITS_TO_LONGS(nbits) * sizeof(unsigned long));
}

static inline bool
bitmap_empty(const unsigned long *src, unsigned int nbits)
{
	return find_first_bit(src, nbits) == nbits;
}

/* ------------------------------------------------------------------ */
/* WARN / BUG                                                          */
/* ------------------------------------------------------------------ */
#define WARN(cond, ...)							\
({									\
	int __w = !!(cond);						\
	if (__predict_false(__w))					\
		printf("rtw88: WARNING: " __VA_ARGS__);			\
	__w;								\
})
#define WARN_ONCE(cond, ...)	WARN(cond, __VA_ARGS__)
#define WARN_ON(cond)							\
({									\
	int __w = !!(cond);						\
	if (__predict_false(__w))					\
		printf("rtw88: WARNING at %s:%d: %s\n",			\
		    __func__, __LINE__, #cond);				\
	__w;								\
})
#define WARN_ON_ONCE(cond)	WARN_ON(cond)
#define BUILD_BUG_ON(cond)	__CTASSERT(!(cond))
#define static_assert(expr, ...) _Static_assert(expr, #expr)

/* ------------------------------------------------------------------ */
/* printing (rtwdev->dev is a NetBSD device_t)                         */
/* ------------------------------------------------------------------ */
#define dev_err(dev, ...)	device_printf((dev), __VA_ARGS__)
#define dev_warn(dev, ...)	device_printf((dev), __VA_ARGS__)
#define dev_info(dev, ...)	device_printf((dev), __VA_ARGS__)
#define dev_dbg(dev, ...)	do { } while (0)
#define pr_err(...)		printf(__VA_ARGS__)
#define pr_warn(...)		printf(__VA_ARGS__)
#define pr_info(...)		printf(__VA_ARGS__)
#define pr_debug(...)		do { } while (0)

/* ------------------------------------------------------------------ */
/* linked lists (subset of linux/list.h)                               */
/* ------------------------------------------------------------------ */
struct list_head {
	struct list_head *next, *prev;
};

static inline void
INIT_LIST_HEAD(struct list_head *l)
{
	l->next = l->prev = l;
}

static inline void
__list_add(struct list_head *n, struct list_head *prev,
    struct list_head *next)
{
	next->prev = n;
	n->next = next;
	n->prev = prev;
	prev->next = n;
}
#define list_add(n, h)		__list_add((n), (h), (h)->next)
#define list_add_tail(n, h)	__list_add((n), (h)->prev, (h))

static inline void
list_del(struct list_head *e)
{
	e->next->prev = e->prev;
	e->prev->next = e->next;
	e->next = e->prev = NULL;
}

static inline void
list_del_init(struct list_head *e)
{
	e->next->prev = e->prev;
	e->prev->next = e->next;
	INIT_LIST_HEAD(e);
}
#define list_empty(h)		((h)->next == (h))
#define list_entry(p, t, m)	container_of(p, t, m)
#define list_first_entry(h, t, m) list_entry((h)->next, t, m)
#define list_for_each_entry(pos, head, member)				\
	for (pos = list_entry((head)->next, __typeof__(*pos), member);	\
	     &pos->member != (head);					\
	     pos = list_entry(pos->member.next, __typeof__(*pos), member))
#define list_for_each_entry_safe(pos, n, head, member)			\
	for (pos = list_entry((head)->next, __typeof__(*pos), member),	\
	     n = list_entry(pos->member.next, __typeof__(*pos), member);	\
	     &pos->member != (head);					\
	     pos = n, n = list_entry(n->member.next, __typeof__(*n), member))

/* ------------------------------------------------------------------ */
/* Placeholders for deferred-work / timer / wait-queue members of the  */
/* upstream structures.  None of them is used by the kept code; they   */
/* only keep struct rtw_dev & co. layout-compatible with upstream.     */
/* ------------------------------------------------------------------ */
struct work_struct {
	void		*rtw_compat_unused;
};
struct delayed_work {
	struct work_struct work;
};
struct timer_list {
	void		*rtw_compat_unused;
};
typedef struct {
	void		*rtw_compat_unused;
} wait_queue_head_t;
struct workqueue_struct;
struct seq_file;
struct firmware {
	size_t		size;
	const u8	*data;
};

/*
 * Minimal sk_buff: only data/len/cb are used by the kept code (C2H
 * dispatch in fw.c).  The NetBSD glue wraps its receive buffer in one of
 * these (it can live on the stack) before calling rtw_fw_c2h_cmd_handle().
 * cb[] is 8-byte aligned because fw.c stores a u32 in it.
 */
struct sk_buff {
	u8		*data;
	unsigned int	len;
	char		cb[48] __aligned(8);
};
struct sk_buff_head {
	struct sk_buff	*rtw_compat_unused;
};

/* struct led_classdev is embedded in rtw_dev */
enum led_brightness {
	LED_OFF		= 0,
	LED_ON		= 1,
	LED_HALF	= 127,
	LED_FULL	= 255,
};
struct led_classdev {
	enum led_brightness brightness;
};

/* ------------------------------------------------------------------ */
/* linux/average.h  DECLARE_EWMA (verbatim logic)                      */
/* ------------------------------------------------------------------ */
#define DECLARE_EWMA(name, _precision, _weight_rcp)			\
	struct ewma_##name {						\
		unsigned long internal;					\
	};								\
	static inline void ewma_##name##_init(struct ewma_##name *e)	\
	{								\
		e->internal = 0;					\
	}								\
	static inline unsigned long					\
	ewma_##name##_read(struct ewma_##name *e)			\
	{								\
		return e->internal >> (_precision);			\
	}								\
	static inline void ewma_##name##_add(struct ewma_##name *e,	\
					     unsigned long val)		\
	{								\
		unsigned long internal = READ_ONCE(e->internal);	\
		unsigned long weight_rcp = ilog2(_weight_rcp);		\
		unsigned long precision = _precision;			\
									\
		WRITE_ONCE(e->internal, internal ?			\
			(((internal << weight_rcp) - internal) +	\
				(val << precision)) >> weight_rcp :	\
			(val << precision));				\
	}

#ifndef ilog2
#define ilog2(n)		((n) ? (int)(31 - __builtin_clz(n)) : -1)
#endif

/* ------------------------------------------------------------------ */
/* Ethernet address helpers                                            */
/* ------------------------------------------------------------------ */
#ifndef ETH_ALEN
#define ETH_ALEN		6
#endif

static inline void
ether_addr_copy(u8 *dst, const u8 *src)
{
	memcpy(dst, src, ETH_ALEN);
}

static inline bool
ether_addr_equal(const u8 *a, const u8 *b)
{
	return memcmp(a, b, ETH_ALEN) == 0;
}

static inline bool
is_zero_ether_addr(const u8 *a)
{
	return (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0;
}

static inline bool
is_broadcast_ether_addr(const u8 *a)
{
	return (a[0] & a[1] & a[2] & a[3] & a[4] & a[5]) == 0xff;
}

static inline bool
is_valid_ether_addr(const u8 *a)
{
	return !(a[0] & 0x01) && !is_zero_ether_addr(a);
}

static inline void
eth_broadcast_addr(u8 *a)
{
	memset(a, 0xff, ETH_ALEN);
}

static inline void
eth_zero_addr(u8 *a)
{
	memset(a, 0, ETH_ALEN);
}

/* linux/bcd.h */
/* linux/bcd.h: note the argument is truncated to u8, as in Linux */
#define bcd2bin(x)	((unsigned int)((((u8)(x)) >> 4) * 10 + (((u8)(x)) & 0x0f)))
#define bin2bcd(x)	((u8)((((x) / 10) << 4) | ((x) % 10)))

/* ------------------------------------------------------------------ */
/* The handful of mac80211/cfg80211 types the kept code touches.       */
/* ------------------------------------------------------------------ */
#include "mac80211_compat.h"

/* rtw88_compat.c: ready-made values for rtwdev->regd.regulatory */
struct rtw_regulatory;
extern const struct rtw_regulatory rtw_netbsd_regd_ww;	/* "00", RTW_REGD_WW */
extern const struct rtw_regulatory rtw_netbsd_regd_etsi; /* "EU", RTW_REGD_ETSI */

#endif /* _RTW88_COMPAT_H_ */
