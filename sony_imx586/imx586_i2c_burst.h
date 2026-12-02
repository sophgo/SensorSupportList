#ifndef __IMX586_I2C_BURST_H_
#define __IMX586_I2C_BURST_H_

#define IMX586_BURST_MAX 32

typedef int (*imx586_burst_emit_fn)(void *ctx, int addr, const unsigned char *data, unsigned int len);

typedef struct {
	int start;
	unsigned int len;
	unsigned char buf[IMX586_BURST_MAX];
} imx586_burst_s;

static inline int imx586_burst_is_special(int addr)
{
	return addr == 0x0100 || addr == 0x0103 || addr == 0x0104;
}

static inline void imx586_burst_reset(imx586_burst_s *b)
{
	b->start = 0;
	b->len = 0;
}

/* send what is queued; returns the result of emit() or 0 when nothing was queued */
static inline int imx586_burst_flush(imx586_burst_s *b, imx586_burst_emit_fn emit, void *ctx)
{
	int ret = 0;

	if (b->len) {
		unsigned int len = b->len;

		b->len = 0;
		ret = emit(ctx, b->start, b->buf, len);
	}
	return ret;
}

/* queue one register write; returns 0, or the error of the transfer that had to be sent for it */
static inline int imx586_burst_add(imx586_burst_s *b, int addr, int data,
				   imx586_burst_emit_fn emit, void *ctx)
{
	unsigned char byte = (unsigned char)data;
	int ret;

	if (imx586_burst_is_special(addr)) {
		ret = imx586_burst_flush(b, emit, ctx);
		if (ret < 0)
			return ret;
		return emit(ctx, addr, &byte, 1);
	}

	if (b->len && addr == b->start + (int)b->len && b->len < IMX586_BURST_MAX) {
		b->buf[b->len++] = byte;
		return 0;
	}

	ret = imx586_burst_flush(b, emit, ctx);
	b->start = addr;
	b->buf[0] = byte;
	b->len = 1;
	return ret;
}

#endif /* __IMX586_I2C_BURST_H_ */
