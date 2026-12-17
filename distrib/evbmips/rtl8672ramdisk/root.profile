# $NetBSD$
#
# Login shell for root over ssh (home /root).  The console's /.profile
# also sets up the system, so only the environment is repeated here.

PATH=/sbin:/bin:/usr/bin:/usr/sbin
export PATH
TERM=${TERM:-vt100}
export TERM
umask 022
