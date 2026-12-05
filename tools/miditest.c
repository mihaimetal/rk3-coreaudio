/* miditest: the MIDI wire parser and the control mapping of rk3_midi.c. No
 * hardware and no CoreMIDI. make test runs it. */
#include "../rk3_midi.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>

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

/* ---- the mapping: feed device reports, collect what it sends ---- */

static uint8_t sent[256];
static int nsent;
static void sink(const uint8_t *msg, int n) { memcpy(sent + nsent, msg, n); nsent += n; }

/* firmware bit of the switch with printed label 1..9 */
static const int bit_of[10] = { 0, 4, 5, 6, 7, 0, 1, 2, 3, 8 };
static unsigned switches;
static void press(struct rk3_midi *m, int label, int down)
{
	switches = down ? switches | 1u << bit_of[label] : switches & ~(1u << bit_of[label]);
	uint8_t r[3] = { 0x04, (uint8_t)switches, (uint8_t)(switches >> 8) };   /* EP1 READ_IO */
	rk3_midi_dispatch(m, r, 3, 0);
}
static void pedals(struct rk3_midi *m, int exp1, int exp2, int treadle)
{
	uint8_t r[7] = { 0x03, exp1 >> 8, exp1, exp2 >> 8, exp2, treadle >> 8, treadle };   /* READ_ANALOG */
	rk3_midi_dispatch(m, r, 7, 0);
}
#define SENT(...) do { uint8_t w_[] = { __VA_ARGS__ }; \
	assert(nsent == sizeof w_ && !memcmp(sent, w_, nsent)); nsent = 0; } while (0)
#define NOTHING() assert(nsent == 0)

static void mapping_tests(void)
{
	char path[] = "/tmp/rk3miditest.XXXXXX";
	int fd = mkstemp(path);
	const char *conf =
		"channel = 2\n"
		"button 1 = cc 20\n"                                   /* gate, as before */
		"button 2 = toggle note 60 ch 5 value 100 rest 0\n"
		"button 3 = trigger program value 7\n"
		"button 4 = inc cc 30 min 2 max 4 step 1 wrap\n"
		"button 5 = trigger start\n"
		"button 6 = toggle cc 40 up\n"
		"button 7 = cc 41 led in\n"
		"button 8 = off\n"
		"button 9 = inc pitchbend min 0 max 16383 step 127\n"
		"pedal treadle = cc 11 min 127 max 0 dead 0 calibMin 100 calibMax 200\n"
		"pedal exp1 = pitchbend dead 10 calibMin 0 calibMax 1000\n"
		"pedal exp2 = off\n";
	assert(write(fd, conf, strlen(conf)) == (ssize_t)strlen(conf));
	close(fd);

	rk3_midi_test_sink = sink;
	struct rk3_midi *m = rk3_midi_open(NULL);
	assert(m && rk3_midi_load_config(m, path) == 0);
	uint8_t f[RK3_FRAME_LEN];

	press(m, 1, 0); NOTHING();                               /* the first report only seeds the state */

	press(m, 1, 1); SENT(0xB1, 20, 127);                     /* gate on the global channel */
	rk3_midi_led_frame(m, f); assert(f[4] == 1 << 4 && f[5] == 0);   /* its LED is lit while held */
	press(m, 1, 0); SENT(0xB1, 20, 0);

	press(m, 2, 1); SENT(0x94, 60, 100);                     /* toggle note on its own channel */
	press(m, 2, 0); NOTHING();
	rk3_midi_led_frame(m, f); assert(f[4] == 1 << 5);        /* latched */
	press(m, 2, 1); SENT(0x94, 60, 0);
	press(m, 2, 0);

	press(m, 3, 1); SENT(0xC1, 7);                           /* trigger: one message, none on release */
	press(m, 3, 0); NOTHING();

	press(m, 4, 1); SENT(0xB1, 30, 3); press(m, 4, 0);       /* inc from min 2 */
	press(m, 4, 1); SENT(0xB1, 30, 4); press(m, 4, 0);
	press(m, 4, 1); SENT(0xB1, 30, 2); press(m, 4, 0);       /* wraps */

	press(m, 5, 1); SENT(0xFA); press(m, 5, 0); NOTHING();   /* start */

	press(m, 6, 1); NOTHING();                               /* acts on release */
	press(m, 6, 0); SENT(0xB1, 40, 127);

	press(m, 8, 1); press(m, 8, 0); NOTHING();               /* off */

	press(m, 9, 1); SENT(0xE1, 127, 0); press(m, 9, 0);      /* 14 bit: lsb, msb */

	/* feedback: the host sets the toggle and lights an `led in` LED */
	press(m, 7, 1); SENT(0xB1, 41, 127);
	rk3_midi_led_frame(m, f); assert(!(f[4] & 1 << 2));      /* held, but the LED waits for the host */
	press(m, 7, 0); SENT(0xB1, 41, 0);
	rk3_midi_feedback(m, (uint8_t[]){ 0xB1, 41, 1, 0xB1, 40, 0 }, 6);
	rk3_midi_led_frame(m, f); assert((f[4] & 1 << 2) && !(f[4] & 1 << 1));   /* 7 lit, 6's latch cleared */
	press(m, 6, 1); press(m, 6, 0); SENT(0xB1, 40, 127);     /* so the next action turns it on again */
	rk3_midi_feedback(m, (uint8_t[]){ 0xB3, 41, 0 }, 3);     /* another channel: ignored */
	rk3_midi_led_frame(m, f); assert(f[4] & 1 << 2);
	rk3_midi_feedback(m, (uint8_t[]){ 0xF8 }, 1);            /* beat clock: the dot after "Con" */
	rk3_midi_led_frame(m, f); assert(f[0] == 0x39 && f[2] == (0x54 | 0x80));

	/* pedals: inverted 7-bit treadle, 14-bit jack with a dead zone, one off */
	pedals(m, 0, 500, 100);    SENT(0xE1, 0, 0, 0xB1, 11, 127);
	pedals(m, 0, 900, 150);    SENT(0xB1, 11, 63);           /* 127 - round(0.5 * 127), exp2 says nothing */
	pedals(m, 0, 0, 250);      SENT(0xB1, 11, 0);            /* clamps past calibMax */
	pedals(m, 50, 0, 250);     NOTHING();                    /* inside the 10 % dead zone */
	pedals(m, 950, 0, 250);    SENT(0xE1, 0x7f, 0x7f);       /* and full scale before the stop */
	pedals(m, 500, 0, 250);    SENT(0xE1, 0x00, 0x40);       /* centre: 8192 */

	/* calibration rewrites only the two numbers, and adds them where missing */
	FILE *w = fopen(path, "w");
	fputs("pedal treadle = pitchbend calibMin 40 calibMax 270 switch 9   # mine\npedal exp1 = cc 12  # bare\n", w);
	fclose(w);
	setenv("RK3_MIDI_CONFIG", path, 1);
	rk3_midi_calib_begin(m, 2);
	pedals(m, 0, 0, 120); pedals(m, 0, 0, 180);
	assert(rk3_midi_calib_finish(m, 2, NULL, NULL) == 0);
	rk3_midi_calib_begin(m, 0);
	pedals(m, 5, 0, 0); pedals(m, 900, 0, 0);
	assert(rk3_midi_calib_finish(m, 0, NULL, NULL) == 0);
	char got[256] = { 0 };
	FILE *r = fopen(path, "r");
	assert(fread(got, 1, sizeof got - 1, r) > 0);
	fclose(r);
	assert(!strcmp(got, "pedal treadle = pitchbend calibMin 120 calibMax 180 switch 9   # mine\n"
			    "pedal exp1 = cc 12 calibMin 5 calibMax 900  # bare\n"));
	nsent = 0;

	/* a footswitch in a jack, the numeric display, and state kept across a restart */
	w = fopen(path, "w");
	fputs("display = program\n"
	      "button 1 = toggle cc 20\n"
	      "button 2 = trigger program value 42\n"
	      "pedal treadle = off\npedal exp1 = off\n"
	      "jack exp2 = toggle cc 50 calibMin 0 calibMax 1000\n", w);
	fclose(w);
	rk3_midi_close(m);
	m = rk3_midi_open(NULL);
	assert(rk3_midi_load_config(m, NULL) == 0);
	switches = 0;
	press(m, 1, 0);                                          /* seed */
	rk3_midi_led_frame(m, f); assert(f[0] == 0x39 && f[1] == 0x5C && f[2] == 0x54);   /* "Con" until a program is sent */
	pedals(m, 0, 1023, 0);  NOTHING();                       /* normally closed: the first reading is "released" */
	pedals(m, 0, 20, 0);    SENT(0xB0, 50, 127);             /* pressed */
	pedals(m, 0, 1000, 0);  NOTHING();                       /* a toggle ignores the release */
	pedals(m, 0, 500, 0);   NOTHING();                       /* inside the hysteresis band */
	pedals(m, 0, 0, 0);     SENT(0xB0, 50, 0);
	press(m, 2, 1); SENT(0xC0, 42); press(m, 2, 0);
	rk3_midi_led_frame(m, f); assert(f[0] == 0 && f[1] == 0 && f[2] == 0x66 && f[3] == 0x5B);   /* " 42" */
	rk3_midi_feedback(m, (uint8_t[]){ 0xC0, 7 }, 2);         /* the host changes the program */
	rk3_midi_led_frame(m, f); assert(f[2] == 0 && f[3] == 0x07);
	press(m, 1, 1); SENT(0xB0, 20, 127); press(m, 1, 0);     /* toggle on, then "restart" */
	rk3_midi_tick(m, 0);
	rk3_midi_close(m);
	m = rk3_midi_open(NULL);
	assert(rk3_midi_load_config(m, NULL) == 0);
	switches = 0;
	press(m, 1, 0);
	rk3_midi_led_frame(m, f); assert(f[4] & 1 << 4);         /* still lit */
	press(m, 1, 1); SENT(0xB0, 20, 0);                       /* and the next press turns it off */

	rk3_midi_close(m);
	rk3_midi_test_sink = NULL;
	unlink(path);
	char st[64];
	snprintf(st, sizeof st, "%s.state", path);
	unlink(st);
}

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
	mapping_tests();
	puts("miditest: ok");
	return 0;
}
