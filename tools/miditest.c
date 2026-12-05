/* miditest: the MIDI wire parser of rk3_midi.c. No hardware. make test runs it. */
#include "../rk3_midi.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Parse `in`, write the messages back to back, each prefixed by its length. */
static int run(const uint8_t *in, int n, uint8_t *out)
{
	struct rk3_midi_parser p = { 0 };
	int o = 0;
	for (int i = 0; i < n; i++) {
		uint8_t m[3];
		int len = rk3_midi_parse(&p, in[i], m);
		if (len) { out[o++] = (uint8_t)len; memcpy(out + o, m, len); o += len; }
	}
	return o;
}

#define CHECK(in, want) do { \
	uint8_t i_[] = in, w_[] = want, o_[64]; \
	int n_ = run(i_, sizeof i_, o_); \
	assert(n_ == sizeof w_ && !memcmp(o_, w_, n_)); } while (0)
#define B(...) { __VA_ARGS__ }

int main(void)
{
	/* note on, then running status */
	CHECK(B(0x90, 60, 100, 62, 101), B(3, 0x90, 60, 100, 3, 0x90, 62, 101));
	/* a clock byte in the middle of a message */
	CHECK(B(0xB0, 7, 0xF8, 99), B(1, 0xF8, 3, 0xB0, 7, 99));
	/* program change has one data byte */
	CHECK(B(0xC1, 5, 6), B(2, 0xC1, 5, 2, 0xC1, 6));
	/* data before any status is dropped */
	CHECK(B(1, 2, 0x80, 1, 2), B(3, 0x80, 1, 2));
	/* SysEx passes byte by byte and ends running status */
	CHECK(B(0x90, 1, 2, 0xF0, 0x7E, 0xF7, 3, 4), B(3, 0x90, 1, 2, 1, 0xF0, 1, 0x7E, 1, 0xF7));
	/* song position: system common, two data bytes, no running status */
	CHECK(B(0xF2, 1, 2, 3, 4), B(3, 0xF2, 1, 2));
	puts("miditest: ok");
	return 0;
}
