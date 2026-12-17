/*	$NetBSD$	*/

/*
 * webui -- the small web interface of the RTL8672 memory disk.
 *
 *   webui [-p port]     serve http on the LAN (default port 80)
 *   webui -e            copy stdin to stdout, HTML-escaped (for scripts)
 *
 * One process per connection, HTTP/1.0, no keep-alive.  Every page is
 * produced by the shell script /var/www/ui, run like a CGI program with
 * these variables: REQUEST_METHOD, PAGE (the path without its leading
 * slash, [a-z0-9_-] only), REMOTE_ADDR, and for a POST with a form body
 * one FORM_<name> variable per field, URL-decoded.  The script writes a
 * complete response body; webui adds the status line and headers.
 *
 * Login: HTTP basic auth, user "admin", checked with crypt(3) against
 * the hash in /etc/webui.passwd.  While that file does not exist the
 * only page served is the one that sets the password (page "setpass"),
 * which webui handles itself.  POSTs must carry an Origin or Referer of
 * the same host, so another web site cannot submit forms through the
 * user's browser.
 */

#include <sys/types.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>

#include <netinet/in.h>
#include <arpa/inet.h>

#include <ctype.h>
#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <pwd.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define	PASSWD_FILE	"/etc/webui.passwd"
#define	UI_SCRIPT	"/var/www/ui"
#define	USER		"admin"
#define	MAXHDR		8192
#define	MAXBODY		16384
#define	MAXFIELDS	32
#define	TIMEOUT		30

static char	reqbuf[MAXHDR + 1];
static char	body[MAXBODY + 1];
static char	*hdr_end;		/* end of the header block */
static const char *peer = "?";

static void
send_status(int code, const char *msg, const char *extra, const char *text)
{
	printf("HTTP/1.0 %d %s\r\n"
	    "Content-Type: text/html; charset=utf-8\r\n"
	    "Cache-Control: no-store\r\n"
	    "X-Frame-Options: DENY\r\n"
	    "%s"
	    "Connection: close\r\n\r\n", code, msg, extra ? extra : "");
	if (text != NULL)
		printf("<!DOCTYPE html><title>%d %s</title><h1>%s</h1><p>%s\n",
		    code, msg, msg, text);
	fflush(stdout);
}

static int
hexval(int c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	c = tolower(c);
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

/* URL-decode s in place; returns -1 on a bad escape or a NUL byte. */
static int
urldecode(char *s)
{
	char *d = s;

	for (; *s != '\0'; s++) {
		if (*s == '+')
			*d++ = ' ';
		else if (*s == '%') {
			int h = hexval(s[1]), l = h < 0 ? -1 : hexval(s[2]);
			if (h < 0 || l < 0 || (h == 0 && l == 0))
				return -1;
			*d++ = (char)(h << 4 | l);
			s += 2;
		} else
			*d++ = *s;
	}
	*d = '\0';
	return 0;
}

static int
b64val(int c)
{
	if (c >= 'A' && c <= 'Z') return c - 'A';
	if (c >= 'a' && c <= 'z') return c - 'a' + 26;
	if (c >= '0' && c <= '9') return c - '0' + 52;
	if (c == '+') return 62;
	if (c == '/') return 63;
	return -1;
}

static int
b64decode(const char *in, char *out, size_t outlen)
{
	size_t n = 0;
	unsigned int acc = 0;
	int bits = 0, v;

	for (; *in != '\0' && *in != '='; in++) {
		if ((v = b64val((unsigned char)*in)) < 0)
			return -1;
		acc = acc << 6 | (unsigned int)v;
		bits += 6;
		if (bits >= 8) {
			bits -= 8;
			if (n + 1 >= outlen)
				return -1;
			out[n++] = (char)(acc >> bits & 0xff);
		}
	}
	out[n] = '\0';
	return (int)n;
}

/* Compare without stopping at the first difference. */
static int
same(const char *a, const char *b)
{
	size_t la = strlen(a), lb = strlen(b), i;
	unsigned char d = la != lb;

	for (i = 0; i < la && i < lb; i++)
		d |= (unsigned char)(a[i] ^ b[i]);
	return d == 0;
}

static char *
read_hash(void)
{
	static char hash[256];
	FILE *f;

	if ((f = fopen(PASSWD_FILE, "r")) == NULL)
		return NULL;
	if (fgets(hash, sizeof(hash), f) == NULL) {
		fclose(f);
		return NULL;
	}
	fclose(f);
	hash[strcspn(hash, "\r\n")] = '\0';
	return hash[0] != '\0' ? hash : NULL;
}

static int
auth_ok(const char *authz, const char *hash)
{
	char cred[256], *pw, *c;

	if (authz == NULL || strncasecmp(authz, "Basic ", 6) != 0)
		return 0;
	if (b64decode(authz + 6, cred, sizeof(cred)) < 0)
		return 0;
	if ((pw = strchr(cred, ':')) == NULL)
		return 0;
	*pw++ = '\0';
	if (strcmp(cred, USER) != 0)
		return 0;
	if ((c = crypt(pw, hash)) == NULL)
		return 0;
	explicit_memset(cred, 0, sizeof(cred));
	return same(c, hash);
}

/* An Origin or Referer naming the same host the request went to. */
static int
same_origin(const char *origin, const char *referer, const char *host)
{
	const char *u = origin != NULL ? origin : referer;
	size_t hl;

	if (u == NULL || host == NULL)
		return 0;
	if (strncmp(u, "http://", 7) != 0)
		return 0;
	u += 7;
	hl = strlen(host);
	return strncmp(u, host, hl) == 0 && (u[hl] == '\0' || u[hl] == '/');
}

static void
setpass_page(const char *msg)
{
	send_status(200, "OK", NULL, NULL);
	printf("<!DOCTYPE html><html><head><meta charset=utf-8>"
	    "<meta name=viewport content='width=device-width'>"
	    "<title>H108N: set the password</title>"
	    "<link rel=stylesheet href=/style.css></head><body>"
	    "<header><b>H108N</b> NetBSD</header><main>"
	    "<h1>Set the admin password</h1>"
	    "<p>No password is set yet. Choose one for the user "
	    "<code>admin</code> (at least 8 characters). It is kept in "
	    "flash with the other settings.</p>%s"
	    "<form method=post action=/setpass>"
	    "<label>Password <input type=password name=pw1 "
	    "autocomplete=new-password required minlength=8></label>"
	    "<label>Again <input type=password name=pw2 "
	    "autocomplete=new-password required minlength=8></label>"
	    "<button>Set password</button></form></main></body></html>\n",
	    msg);
	fflush(stdout);
}

static int
set_password(const char *pw)
{
	char salt[64], *h;
	FILE *f;
	int fd;

	if (pw_gensalt(salt, sizeof(salt), "blowfish", "7") == -1)
		return -1;
	if ((h = crypt(pw, salt)) == NULL || h[0] != '$')
		return -1;
	fd = open(PASSWD_FILE ".tmp", O_WRONLY | O_CREAT | O_TRUNC, 0600);
	if (fd == -1 || (f = fdopen(fd, "w")) == NULL)
		return -1;
	fprintf(f, "%s\n", h);
	if (fclose(f) != 0)
		return -1;
	return rename(PASSWD_FILE ".tmp", PASSWD_FILE);
}

/* Split a form body into FORM_<name> variables. */
static int
export_form(char *b, char **pw1, char **pw2)
{
	char *field, *val, name[64];
	int n = 0;
	const char *p;

	while ((field = strsep(&b, "&")) != NULL) {
		if (*field == '\0')
			continue;
		if (++n > MAXFIELDS)
			return -1;
		if ((val = strchr(field, '=')) == NULL)
			val = field + strlen(field);
		else
			*val++ = '\0';
		for (p = field; *p != '\0'; p++)
			if (!(islower((unsigned char)*p) ||
			    isdigit((unsigned char)*p) || *p == '_'))
				return -1;
		if (p - field > 32 || urldecode(val) == -1)
			return -1;
		if (pw1 != NULL && strcmp(field, "pw1") == 0)
			*pw1 = val;
		else if (pw2 != NULL && strcmp(field, "pw2") == 0)
			*pw2 = val;
		snprintf(name, sizeof(name), "FORM_%s", field);
		if (setenv(name, val, 1) == -1)
			return -1;
	}
	return 0;
}

static void
run_ui(const char *method, const char *page)
{
	char *argv[] = { __UNCONST(UI_SCRIPT), NULL };
	pid_t pid;
	int status;

	setenv("REQUEST_METHOD", method, 1);
	setenv("PAGE", page, 1);
	setenv("REMOTE_ADDR", peer, 1);
	setenv("PATH", "/sbin:/bin:/usr/bin:/usr/sbin", 1);

	send_status(200, "OK", NULL, NULL);
	switch (pid = fork()) {
	case -1:
		printf("<p>fork failed\n");
		return;
	case 0:
		dup2(STDOUT_FILENO, STDERR_FILENO);
		execv(UI_SCRIPT, argv);
		printf("<p>cannot run %s\n", UI_SCRIPT);
		_exit(127);
	}
	while (waitpid(pid, &status, 0) == -1 && errno == EINTR)
		continue;
	fflush(stdout);
}

static const char *
header(char *hdrs, const char *name)
{
	size_t nl = strlen(name);
	char *l = hdrs;

	while (l != NULL && l < hdr_end) {
		if (strncasecmp(l, name, nl) == 0 && l[nl] == ':') {
			const char *v = l + nl + 1;
			while (*v == ' ' || *v == '\t')
				v++;
			return v;
		}
		l = strchr(l, '\0');
		while (l < hdr_end && *l == '\0')
			l++;
	}
	return NULL;
}

static void
serve_file(const char *path, const char *type)
{
	char buf[4096];
	ssize_t n;
	int fd;

	if ((fd = open(path, O_RDONLY)) == -1) {
		send_status(404, "Not Found", NULL, "No such page.");
		return;
	}
	printf("HTTP/1.0 200 OK\r\nContent-Type: %s\r\n"
	    "Cache-Control: max-age=3600\r\nConnection: close\r\n\r\n", type);
	fflush(stdout);
	while ((n = read(fd, buf, sizeof(buf))) > 0)
		if (write(STDOUT_FILENO, buf, (size_t)n) != n)
			break;
	close(fd);
}

static void
handle(void)
{
	char *method, *path, *proto, *hdrs, *e, *line, *q;
	const char *cl, *hash, *p;
	char *pw1 = NULL, *pw2 = NULL;
	size_t got = 0, blen = 0;
	ssize_t n;
	long len;

	alarm(TIMEOUT);
	/* Request line and headers, up to the blank line. */
	for (;;) {
		if (got == MAXHDR) {
			send_status(431, "Request Header Fields Too Large",
			    NULL, "Too much.");
			return;
		}
		n = read(STDIN_FILENO, reqbuf + got, MAXHDR - got);
		if (n <= 0)
			return;
		got += (size_t)n;
		reqbuf[got] = '\0';
		if ((e = strstr(reqbuf, "\r\n\r\n")) != NULL)
			break;
	}
	*e = '\0';
	hdr_end = e;
	blen = got - (size_t)(e + 4 - reqbuf);
	if (blen > MAXBODY)
		blen = MAXBODY;
	memcpy(body, e + 4, blen);

	/* Headers as NUL-separated "Name: value" strings. */
	line = reqbuf;
	hdrs = strstr(reqbuf, "\r\n");
	if (hdrs != NULL) {
		*hdrs = '\0';
		hdrs += 2;
		for (q = hdrs; (q = strstr(q, "\r\n")) != NULL; q += 2)
			q[0] = q[1] = '\0';
	}
	method = strsep(&line, " ");
	path = strsep(&line, " ");
	proto = line;
	if (method == NULL || path == NULL || proto == NULL ||
	    strncmp(proto, "HTTP/1.", 7) != 0) {
		send_status(400, "Bad Request", NULL, "Bad request.");
		return;
	}
	if ((q = strchr(path, '?')) != NULL)
		*q = '\0';
	if (path[0] != '/') {
		send_status(400, "Bad Request", NULL, "Bad path.");
		return;
	}
	for (p = path + 1; *p != '\0'; p++)
		if (!(islower((unsigned char)*p) || isdigit((unsigned char)*p) ||
		    *p == '_' || *p == '-' || *p == '.'))
			break;
	if (*p != '\0' || strstr(path, "..") != NULL) {
		send_status(404, "Not Found", NULL, "No such page.");
		return;
	}

	if (strcmp(path, "/style.css") == 0) {
		serve_file("/var/www/style.css", "text/css");
		return;
	}

	if (strcmp(method, "POST") == 0) {
		if (!same_origin(header(hdrs, "Origin"),
		    header(hdrs, "Referer"), header(hdrs, "Host"))) {
			send_status(403, "Forbidden", NULL,
			    "Forms must be sent from this router's own pages.");
			return;
		}
		cl = header(hdrs, "Content-Length");
		len = cl != NULL ? strtol(cl, NULL, 10) : 0;
		if (len < 0 || len > MAXBODY) {
			send_status(413, "Payload Too Large", NULL, "Too much.");
			return;
		}
		while (blen < (size_t)len) {
			n = read(STDIN_FILENO, body + blen, (size_t)len - blen);
			if (n <= 0)
				return;
			blen += (size_t)n;
		}
		body[len] = '\0';
	} else if (strcmp(method, "GET") != 0) {
		send_status(405, "Method Not Allowed", "Allow: GET, POST\r\n",
		    "GET or POST only.");
		return;
	} else
		body[0] = '\0';

	hash = read_hash();
	if (hash == NULL) {
		/* First use: only the password page. */
		if (strcmp(method, "POST") == 0 &&
		    strcmp(path, "/setpass") == 0) {
			if (export_form(body, &pw1, &pw2) == -1 ||
			    pw1 == NULL || pw2 == NULL) {
				setpass_page("<p class=err>Bad form.</p>");
			} else if (strcmp(pw1, pw2) != 0) {
				setpass_page("<p class=err>The two passwords "
				    "differ.</p>");
			} else if (strlen(pw1) < 8 || strlen(pw1) > 72) {
				setpass_page("<p class=err>Use 8 to 72 "
				    "characters.</p>");
			} else if (set_password(pw1) == -1) {
				setpass_page("<p class=err>Could not save the "
				    "password.</p>");
			} else {
				explicit_memset(body, 0, sizeof(body));
				unsetenv("FORM_pw1");
				unsetenv("FORM_pw2");
				(void)system("/sbin/saveconf >/dev/null 2>&1");
				send_status(303, "See Other",
				    "Location: /\r\n", "Password set.");
			}
			return;
		}
		setpass_page("");
		return;
	}
	if (!auth_ok(header(hdrs, "Authorization"), hash)) {
		sleep(1);
		send_status(401, "Unauthorized",
		    "WWW-Authenticate: Basic realm=\"H108N\"\r\n",
		    "Log in as admin.");
		return;
	}
	if (strcmp(method, "POST") == 0 &&
	    export_form(body, NULL, NULL) == -1) {
		send_status(400, "Bad Request", NULL, "Bad form.");
		return;
	}
	run_ui(method, path[1] != '\0' ? path + 1 : "status");
}

static void
escape(void)
{
	int c;

	while ((c = getchar()) != EOF) {
		switch (c) {
		case '<': fputs("&lt;", stdout); break;
		case '>': fputs("&gt;", stdout); break;
		case '&': fputs("&amp;", stdout); break;
		case '"': fputs("&quot;", stdout); break;
		case '\'': fputs("&#39;", stdout); break;
		default: putchar(c);
		}
	}
}

static void
reap(int sig)
{
	int save = errno;

	(void)sig;
	while (waitpid(-1, NULL, WNOHANG) > 0)
		continue;
	errno = save;
}

int
main(int argc, char **argv)
{
	struct sockaddr_in sin;
	socklen_t sl;
	int s, c, ch, on = 1, port = 80;

	while ((ch = getopt(argc, argv, "ep:")) != -1) {
		switch (ch) {
		case 'e':
			escape();
			return 0;
		case 'p':
			port = atoi(optarg);
			break;
		default:
			fprintf(stderr, "usage: webui [-e] [-p port]\n");
			return 1;
		}
	}

	if ((s = socket(AF_INET, SOCK_STREAM, 0)) == -1)
		err(1, "socket");
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
	memset(&sin, 0, sizeof(sin));
	sin.sin_len = sizeof(sin);
	sin.sin_family = AF_INET;
	sin.sin_port = htons(port);
	if (bind(s, (struct sockaddr *)&sin, sizeof(sin)) == -1)
		err(1, "bind");
	if (listen(s, 8) == -1)
		err(1, "listen");
	if (daemon(0, 0) == -1)
		err(1, "daemon");
	signal(SIGCHLD, reap);
	signal(SIGPIPE, SIG_IGN);

	for (;;) {
		sl = sizeof(sin);
		if ((c = accept(s, (struct sockaddr *)&sin, &sl)) == -1)
			continue;
		switch (fork()) {
		case 0:
			close(s);
			signal(SIGCHLD, SIG_DFL);
			signal(SIGPIPE, SIG_DFL);
			peer = inet_ntoa(sin.sin_addr);
			dup2(c, STDIN_FILENO);
			dup2(c, STDOUT_FILENO);
			close(c);
			handle();
			fflush(stdout);
			shutdown(STDOUT_FILENO, SHUT_WR);
			_exit(0);
		default:
			close(c);
		}
	}
}
