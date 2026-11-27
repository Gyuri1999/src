/* FP emulation isolation test for the Lexra RLX5281 (software FP).
 * Prints the raw IEEE-754 bits of each result, so a bad cvt/div/mul shows
 * up as a wrong bit pattern (nan = 7ff8..., -0 = 80000000...). Integer
 * printf only, so a broken float formatter can't hide the result. */
#include <stdio.h>
#include <string.h>

static void showd(const char *label, double d)
{
	unsigned char b[8];
	unsigned int hi, lo;
	memcpy(b, &d, 8);			/* big-endian: b[0] = MSB */
	hi = ((unsigned)b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
	lo = ((unsigned)b[4] << 24) | (b[5] << 16) | (b[6] << 8) | b[7];
	printf("%-8s bits=%08x%08x (int)=%d\n", label, hi, lo, (int)d);
}

int main(void)
{
	volatile int n = 7, m = 2, three = 3, fscale = 2048;
	showd("cvt7",  (double)n);			/* int->double 7  -> 401c... */
	showd("cvt3",  (double)three);			/* 3              -> 4008... */
	showd("cvt1",  (double)1);			/* 1              -> 3ff0... */
	showd("div3.5",(double)n / (double)m);		/* 3.5            -> 400c... */
	showd("mul14", (double)n * (double)m);		/* 14             -> 402c... */
	showd("add8",  (double)n + 1.0);		/* 8              -> 4020... */
	showd("load",  (double)three / (double)fscale);	/* 3/2048 = 0.00146 */
	return 0;
}
