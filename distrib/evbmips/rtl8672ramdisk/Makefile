#	$NetBSD$
#
# Small root file system for RTL8672 boards (ZTE ZXHN H108N): init, a
# shell and a handful of tools in one crunched binary, meant to be put
# into the kernel's memory disk with mdsetimage.

.include <bsd.own.mk>
.include "${NETBSDSRCDIR}/distrib/common/Makefile.distrib"

IMAGE=		ramdisk.fs
IMAGESIZE=	9216k
MAKEFS_FLAGS+=	-f 15
IMAGEENDIAN=	be

WARNS=		1
DBG=		-Os

CRUNCHBIN=	ramdiskbin
LISTS=		${.CURDIR}/list
MTREECONF=	${.CURDIR}/mtree.conf
IMAGEDEPENDS=	${CRUNCHBIN} mtree.conf root.profile \
		dot.profile sshd_config saveconf hostapd.conf webui/ui webui/style.css \
		${NETBSDSRCDIR}/etc/group ${NETBSDSRCDIR}/etc/master.passwd

MAKEDEVTARGETS=	std md0 ipty flash0 flash1 flash2 flash3 flash4 flash5 bpf

HACKSRC=	${DISTRIBDIR}/utils/libhack

# OpenSSH, built crunched (CRUNCHEDPROG) without PAM and friends
USE_PAM := no
USE_YP := no
USE_SKEY := no
USE_KERBEROS := no
USE_LDAP := no
.export USE_PAM
.export USE_YP
.export USE_SKEY
.export USE_KERBEROS
.export USE_LDAP

# libssh is private: libssh.a is not installed, take it from its objdir
.if !defined(LIBDO.ssh)
LIBDO.ssh!=	cd ${NETBSDSRCDIR}/crypto/external/bsd/openssh/lib && \
		${PRINTOBJDIR}
.MAKEOVERRIDES+=LIBDO.ssh
.endif

.include	"${HACKSRC}/Makefile.inc"
${CRUNCHBIN}:	libhack.o

.include "${DISTRIBDIR}/common/Makefile.crunch"
# After Makefile.crunch: it sets its defaults (-V LDSTATIC=-static,
# -V NOPIE=, ...) with ?=, so adding to CRUNCHGEN_FLAGS earlier drops
# them and links a dynamic PIE that the memory disk cannot run.
CRUNCHGEN_FLAGS+=-L ${LIBDO.ssh}
.include "${DISTRIBDIR}/common/Makefile.makedev"
.include "${DISTRIBDIR}/common/Makefile.image"

release:

.include <bsd.prog.mk>
