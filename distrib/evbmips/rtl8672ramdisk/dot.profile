# $NetBSD$
#
# Shell startup for the RTL8672 memory disk root.

PATH=/sbin:/bin:/usr/bin:/usr/sbin:/
export PATH
TERM=vt100
export TERM
HOME=/
export HOME

umask 022

if [ "X${DONEPROFILE}" = "X" ]; then
	DONEPROFILE=YES
	export DONEPROFILE

	stty newcrt werase ^W intr ^C kill ^U erase ^?

	# make the memory disk writable and show kernel state under /kern
	mount -u /dev/md0a /
	mount -t kernfs /kern /kern

	# Settings kept in the flash scratch partition by /sbin/saveconf:
	# the SSH host key, root's authorized_keys, /etc/h108n.conf (network)
	# and the web password.  A blank partition simply has no archive.
	SAVE=
	if (cd / && pax -r -pe -f /dev/rflash5 2>/dev/null); then
		echo 'settings restored from flash'
	fi

	# LAN: the switch's CPU port.  /etc/h108n.conf is written by the
	# web interface; only plain values are accepted there.
	IPADDR=192.168.1.250
	NETMASK=255.255.255.0
	GATEWAY=
	HOSTNAME=h108n
	# A second, fixed address on a network of its own: a computer that
	# also sits on 192.168.1.0/24 through Wi-Fi reaches this one
	# without routing tricks (give it 192.168.2.2/24 on the cable).
	IPADDR2=192.168.2.250
	[ -f /etc/h108n.conf ] && . /etc/h108n.conf
	sysctl -qw kern.hostname=${HOSTNAME:-h108n}
	ifconfig rtsw0 inet ${IPADDR} netmask ${NETMASK} up
	[ -n "${IPADDR2}" ] &&
	    ifconfig rtsw0 inet ${IPADDR2} netmask 255.255.255.0 alias
	[ -n "${GATEWAY}" ] && route -q add default ${GATEWAY}

	# SSH, public keys only.  The host key is made here, on the device,
	# so it is never part of a published build.  root's authorized_keys
	# may also come from the tftp server that served the loader.
	KEYHOST=192.168.1.2
	KEYPORT=6969
	if [ ! -f /etc/ssh/ssh_host_ed25519_key ]; then
		echo 'making the SSH host key...'
		ssh-keygen -q -t ed25519 -N '' -f /etc/ssh/ssh_host_ed25519_key
		SAVE=yes
	fi
	rm -f /tmp/authorized_keys
	printf 'binary\nget authorized_keys /tmp/authorized_keys\nquit\n' |
	    tftp ${KEYHOST} ${KEYPORT} >/dev/null 2>&1
	if [ -s /tmp/authorized_keys ] && { [ ! -f /root/.ssh/authorized_keys ] ||
	    [ "$(cat /tmp/authorized_keys)" != "$(cat /root/.ssh/authorized_keys)" ]; }; then
		mv /tmp/authorized_keys /root/.ssh/authorized_keys
		SAVE=yes
	fi
	rm -f /tmp/authorized_keys
	[ -n "$SAVE" ] && saveconf
	if [ -s /root/.ssh/authorized_keys ]; then
		chmod 600 /root/.ssh/authorized_keys
		/usr/sbin/sshd && echo "sshd: ssh root@${IPADDR}"
	else
		echo "sshd not started: no authorized_keys (flash or ${KEYHOST}:${KEYPORT})"
	fi

	# Web interface on port 80; it asks for a password on first use.
	webui && echo "web: http://${IPADDR}/ and http://${IPADDR2}/"

	echo ''
	echo 'NetBSD on the ZTE ZXHN H108N (Realtek RTL8672, Lexra RLX5281)'
	echo ''
fi
