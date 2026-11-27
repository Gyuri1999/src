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

	echo ''
	echo 'NetBSD on the ZTE ZXHN H108N (Realtek RTL8672, Lexra RLX5281)'
	echo ''
fi
