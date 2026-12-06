#	$NetBSD$
#
# A small wpa_supplicant for the BCM63381 ramdisk: WPA2-PSK only,
# net80211 ("bsd") driver, its own SHA1/MD5/AES instead of OpenSSL, no
# EAP methods, no control interface.

NOMAN=		# defined
WARNS=		0

.include <bsd.own.mk>

PROG=		wpa_supplicant

WPA_DISTDIR=	${NETBSDSRCDIR}/external/bsd/wpa/dist
WPAS_DISTDIR=	${WPA_DISTDIR}/wpa_supplicant

.PATH.c: ${WPAS_DISTDIR} \
	${WPA_DISTDIR}/src/common \
	${WPA_DISTDIR}/src/crypto \
	${WPA_DISTDIR}/src/drivers \
	${WPA_DISTDIR}/src/eapol_supp \
	${WPA_DISTDIR}/src/l2_packet \
	${WPA_DISTDIR}/src/rsn_supp \
	${WPA_DISTDIR}/src/utils

CPPFLAGS+=	-I${WPAS_DISTDIR} -I${WPA_DISTDIR}/src \
		-I${WPA_DISTDIR}/src/utils -I${WPA_DISTDIR}/src/drivers \
		-I${WPA_DISTDIR}/src/rsn_supp
CPPFLAGS+=	-DCONFIG_BACKEND_FILE -DCONFIG_DRIVER_BSD -DCONFIG_ELOOP_KQUEUE
CPPFLAGS+=	-DCONFIG_NO_CONFIG_WRITE -DCONFIG_NO_CONFIG_BLOBS
CPPFLAGS+=	-DCONFIG_NO_RANDOM_POOL -DCONFIG_NO_RC4
CPPFLAGS+=	-DCONFIG_NO_WMM_AC
CPPFLAGS+=	-DCONFIG_CRYPTO_INTERNAL -DCONFIG_SHA256
CPPFLAGS+=	-Diphdr=ip

# wpa_supplicant
SRCS=	main.c config.c config_file.c notify.c bss.c bssid_ignore.c \
	events.c scan.c wpa_supplicant.c wpas_glue.c op_classes.c \
	eap_register.c robust_av.c rrm.c wmm_ac.c
# common
SRCS+=	ieee802_11_common.c wpa_common.c hw_features_common.c ptksa_cache.c
# drivers
SRCS+=	driver_common.c drivers.c driver_bsd.c
# l2_packet
SRCS+=	l2_packet_freebsd.c
# rsn_supp
SRCS+=	wpa.c wpa_ie.c pmksa_cache.c preauth.c
# utils
SRCS+=	eloop.c common.c wpa_debug.c wpabuf.c os_unix.c base64.c \
	bitfield.c config_line.c
# crypto
SRCS+=	sha1.c sha1-internal.c sha1-pbkdf2.c sha1-prf.c md5.c \
	md5-internal.c aes-internal.c aes-internal-enc.c aes-internal-dec.c \
	aes-omac1.c aes-unwrap.c tls_none.c crypto_internal.c \
	sha256.c sha256-internal.c sha256-prf.c

CLEANFILES+=	config_line.c

config_line.c: ${WPA_DISTDIR}/src/utils/config.c
	${_MKTARGET_CREATE}
	cp ${.ALLSRC} ${.TARGET}

DPADD+=	${LIBPCAP}
LDADD+=	-lpcap

.include <bsd.prog.mk>
