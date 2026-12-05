#	$NetBSD$
#
# Small root file system for BCM63381 boards (ZTE / OTE Speedport Entry 2i): init, a
# shell and a handful of tools in one crunched binary, meant to be put
# into the kernel's memory disk with mdsetimage.

.include <bsd.own.mk>
.include "${NETBSDSRCDIR}/distrib/common/Makefile.distrib"

IMAGE=		ramdisk.fs
IMAGESIZE=	6144k
MAKEFS_FLAGS+=	-f 15
IMAGEENDIAN=	be

WARNS=		1
DBG=		-Os

CRUNCHBIN=	ramdiskbin
LISTS=		${.CURDIR}/list
MTREECONF=	${DISTRIBDIR}/common/mtree.common
IMAGEDEPENDS=	${CRUNCHBIN} \
		dot.profile rc.router npf.conf dhcpcd.conf dhcpcd-hook \
		router.conf spwebd.html \
		${NETBSDSRCDIR}/etc/group ${NETBSDSRCDIR}/etc/master.passwd

MAKEDEVTARGETS=	std md0 ipty bpf npf

HACKSRC=	${DISTRIBDIR}/utils/libhack

.include	"${HACKSRC}/Makefile.inc"
${CRUNCHBIN}:	libhack.o

.include "${DISTRIBDIR}/common/Makefile.crunch"
.include "${DISTRIBDIR}/common/Makefile.makedev"
.include "${DISTRIBDIR}/common/Makefile.image"

release:

.include <bsd.prog.mk>
