#	$NetBSD$
#
# A small hostapd for the BCM63381 ramdisk: WPA2-PSK only, net80211
# ("bsd") driver, hostapd's own SHA1/MD5/AES instead of OpenSSL, no
# RADIUS, no EAP methods, no control interface.

NOMAN=		# defined
WARNS=		0

.include <bsd.own.mk>

PROG=		hostapd

WPA_DISTDIR=	${NETBSDSRCDIR}/external/bsd/wpa/dist
HOSTAPD_DISTDIR= ${WPA_DISTDIR}/hostapd

.PATH.c: ${HOSTAPD_DISTDIR} \
	${WPA_DISTDIR}/src/ap \
	${WPA_DISTDIR}/src/common \
	${WPA_DISTDIR}/src/crypto \
	${WPA_DISTDIR}/src/drivers \
	${WPA_DISTDIR}/src/eap_common \
	${WPA_DISTDIR}/src/eap_server \
	${WPA_DISTDIR}/src/eapol_auth \
	${WPA_DISTDIR}/src/l2_packet \
	${WPA_DISTDIR}/src/utils

CPPFLAGS+=	-I${HOSTAPD_DISTDIR} -I${WPA_DISTDIR}/src \
		-I${WPA_DISTDIR}/src/utils
CPPFLAGS+=	-DHOSTAPD -DCONFIG_DRIVER_BSD -DCONFIG_ELOOP_KQUEUE
CPPFLAGS+=	-DCONFIG_NO_RADIUS -DCONFIG_NO_ACCOUNTING -DCONFIG_NO_VLAN
CPPFLAGS+=	-DCONFIG_NO_DUMP_STATE -DCONFIG_NO_CTRL_IFACE
CPPFLAGS+=	-DCONFIG_NO_RANDOM_POOL -DCONFIG_NO_RC4
CPPFLAGS+=	-DCONFIG_CRYPTO_INTERNAL -DCONFIG_INTERNAL_LIBTOMMATH
CPPFLAGS+=	-Diphdr=ip

# hostapd
SRCS=	main.c config_file.c eap_register.c
# ap
SRCS+=	hostapd.c wpa_auth_glue.c drv_callbacks.c ap_drv_ops.c utils.c \
	authsrv.c ieee802_1x.c ap_config.c eap_user_db.c ieee802_11_auth.c \
	sta_info.c wpa_auth.c tkip_countermeasures.c ap_mlme.c \
	wpa_auth_ie.c preauth_auth.c pmksa_cache_auth.c \
	ieee802_11_shared.c beacon.c bss_load.c neighbor_db.c rrm.c \
	ieee802_11_ht.c
# common
SRCS+=	ieee802_11_common.c wpa_common.c hw_features_common.c ptksa_cache.c
# drivers
SRCS+=	driver_common.c drivers.c driver_bsd.c
# l2_packet
SRCS+=	l2_packet_freebsd.c
# eapol_auth, eap_server
SRCS+=	eapol_auth_sm.c eap_server.c eap_server_methods.c eap_common.c
# utils
SRCS+=	eloop.c common.c wpa_debug.c wpabuf.c os_unix.c ip_addr.c crc32.c
# crypto
SRCS+=	sha1.c sha1-internal.c sha1-pbkdf2.c sha1-prf.c md5.c \
	md5-internal.c aes-internal.c aes-internal-enc.c aes-internal-dec.c \
	aes-wrap.c aes-omac1.c aes-unwrap.c tls_none.c \
	crypto_internal.c sha256.c sha256-internal.c sha256-prf.c

DPADD+=	${LIBPCAP}
LDADD+=	-lpcap

.include <bsd.prog.mk>
