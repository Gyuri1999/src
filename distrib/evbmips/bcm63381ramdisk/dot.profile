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
	hostname speedport
	# LAN: same address as the stock firmware
	ifconfig bcmeth0 inet 192.168.1.1 netmask 255.255.255.0 up

	echo ''
	echo 'NetBSD on the ZTE / OTE Speedport Entry 2i (Broadcom BCM63381, BMIPS4350)'
	echo ''
fi
