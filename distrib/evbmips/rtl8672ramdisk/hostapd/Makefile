#	$NetBSD$
#
# hostapd for the ramdisk: WPA2-PSK access point on a net80211 driver
# (driver_bsd) and nothing else -- no RADIUS, no EAP methods besides the
# Identity stub hostapd needs, no TLS, no DPP/MBO/VLAN.  Crypto comes
# from libcrypto, which the ramdisk links anyway for OpenSSH.  The file
# list is what the upstream hostapd Makefile picks for that
# configuration.

WPA_DISTDIR=	${NETBSDSRCDIR}/external/bsd/wpa/dist
.include "${NETBSDSRCDIR}/external/bsd/wpa/bin/Makefile.inc"

PROG=	hostapd
MAN=

SRCS=	main.c config_file.c ctrl_iface.c eap_register.c

# src/ap
SRCS+=	ap_config.c ap_drv_ops.c ap_mlme.c authsrv.c beacon.c bss_load.c \
	ctrl_iface_ap.c drv_callbacks.c eap_user_db.c hostapd.c \
	ieee802_11_auth.c ieee802_11_ht.c ieee802_11_shared.c ieee802_1x.c \
	neighbor_db.c pmksa_cache_auth.c preauth_auth.c rrm.c sta_info.c \
	tkip_countermeasures.c utils.c wpa_auth.c wpa_auth_glue.c \
	wpa_auth_ie.c

# src/common
SRCS+=	ctrl_iface_common.c hw_features_common.c ieee802_11_common.c \
	ptksa_cache.c wpa_common.c

# src/crypto
SRCS+=	crypto_openssl.c random.c sha1-prf.c sha256-prf.c sha256-tlsprf.c \
	tls_none.c

# drivers, l2_packet, EAP/EAPOL glue, utils
SRCS+=	driver_bsd.c driver_common.c drivers.c l2_packet_freebsd.c
SRCS+=	eap_common.c eap_server.c eap_server_identity.c \
	eap_server_methods.c eapol_auth_sm.c
SRCS+=	common.c crc32.c eloop.c ip_addr.c os_unix.c wpa_debug.c wpabuf.c

.PATH.c: \
	${HOSTAPD_DISTDIR} \
	${WPA_DISTDIR}/src/drivers \
	${WPA_DISTDIR}/src/eap_server \
	${WPA_DISTDIR}/src/eapol_auth \
	${COMMON_PATH}

CPPFLAGS+=	-I${HOSTAPD_DISTDIR} -Diphdr=ip
CPPFLAGS+=	-DHOSTAPD -DCONFIG_DRIVER_BSD -DCONFIG_SHA256 \
		-DCONFIG_NO_RADIUS -DCONFIG_NO_ACCOUNTING -DCONFIG_NO_VLAN \
		-DEAP_SERVER_IDENTITY -DCRYPTO_RSA_OAEP_SHA256 \
		-DCONFIG_DEBUG_SYSLOG

LDADD+=	-lpcap -lcrypto
DPADD+=	${LIBPCAP} ${LIBCRYPTO}

CWARNFLAGS.gcc+=	${CC_WNO_ADDRESS_OF_PACKED_MEMBER}
COPTS.crypto_openssl.c+= -Wno-error=deprecated-declarations
NOGCCERROR=	yes

.include <bsd.prog.mk>
