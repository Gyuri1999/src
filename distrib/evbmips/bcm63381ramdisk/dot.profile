# $NetBSD$
#
# Shell startup for the BCM63381 memory disk root.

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
	mount -t tmpfs tmpfs /tmp
	# LAN address, forwarding, npf, DHCP and DNS (same LAN address as
	# the stock firmware: 192.168.1.1)
	sh /etc/rc.router

	echo ''
	echo 'NetBSD on the ZTE / OTE Speedport Entry 2i (Broadcom BCM63381, BMIPS4350)'
	echo ''
fi
