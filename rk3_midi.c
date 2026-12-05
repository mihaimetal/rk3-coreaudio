/* rk3_midi.c — see rk3_midi.h */

#include "rk3_midi.h"
#include "caiaq_protocol.h"   /* EP1_CMD_READ_IO / EP1_CMD_READ_ANALOG */

#include <CoreMIDI/CoreMIDI.h>
#include <CoreFoundation/CoreFoundation.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>          /* strcasecmp */
#include <unistd.h>
#include <time.h>             /* clock_gettime (hold timers) */
#include <limits.h>           /* INT_MAX/INT_MIN (calibration) */
#include <math.h>
#include <pthread.h>
#include <sys/stat.h>         /* mkdir (config dir) */
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

/* ---- configurable mapping ------------------------------------------- */
/*
 * The defaults below reproduce the old hardcoded mapping. They can be
 * overridden at startup by ~/.config/rk3/midi.conf (rk3_midi_load_config);
 * a missing file just keeps these. See cfg_defaults() / rk3_midi_load_config().
 */

#define RK3_N_BUTTONS  9             /* keycode_rk3 has 9 (input.c:33) */
#define RK3_N_ANALOG   3             /* ABS_X/Y/Z (input.c:226) */
/* A rear jack can carry a footswitch instead of a pedal (`jack exp1 = ...`). It
 * then behaves as one more button, after the nine real ones: exp1, then exp2. */
#define RK3_N_BTN_ALL  (RK3_N_BUTTONS + 2)
#define RK3_CC_OFF     (-1)          /* sentinel: control disabled (CC 0 is valid) */
#define RK3_HOLD_MS    350           /* default long-press threshold (ms) */
#define RK3_FRAME_REPEAT_MS 250       /* the LED frame is sent again this often */

/* Message a control sends (config keyword in parentheses). */
enum rk3_type {
	RK3_T_OFF = 0,     /* (off)        control disabled */
	RK3_T_CC,          /* (cc N)       Bn N v */
	RK3_T_NOTE,        /* (note N)     9n N v; "off" is velocity 0 */
	RK3_T_POLYAT,      /* (polyat N)   An N v */
	RK3_T_CHANAT,      /* (chanat)     Dn v */
	RK3_T_PROGRAM,     /* (program)    Cn v */
	RK3_T_PITCHBEND,   /* (pitchbend)  En lsb msb, 14 bit */
	RK3_T_SONGPOS,     /* (songpos)    F2 lsb msb, 14 bit */
	RK3_T_START,       /* (start)      FA */
	RK3_T_CONTINUE,    /* (continue)   FB */
	RK3_T_STOP,        /* (stop)       FC */
};
#define RK3_HAS_NUMBER(t) ((t) == RK3_T_CC || (t) == RK3_T_NOTE || (t) == RK3_T_POLYAT)
#define RK3_HAS_VALUE(t)  ((t) >= RK3_T_CC && (t) <= RK3_T_SONGPOS)
#define RK3_IS_14BIT(t)   ((t) == RK3_T_PITCHBEND || (t) == RK3_T_SONGPOS)

/* Button behaviour (config keyword in parentheses). `value` and `rest` are the
 * two values a button sends, 127 and 0 unless set.
 *   GATE     (momentary, gate)  press -> value, release -> rest       [default]
 *   TOGGLE   (toggle)   each action flips a latch and sends value or rest
 *   TRIGGER  (trigger)  each action sends value; nothing on the other edge
 *   INC      (inc)      each action adds `step` to the last value sent, within
 *                       min..max; with `wrap` it wraps round, else it stops
 *   HOLD     (hold)     gate on the main number; held past `time` ms it ALSO
 *                       sends value on the `long` number, rest on release
 *   TAP      (tap)      released before `time` ms: pulse the main number; held
 *                       past it: pulse the `long` number. A pulse is value, rest.
 * The "action" of toggle, trigger and inc is the press, or the release with `up`. */
enum rk3_btn_mode { RK3_MOMENTARY = 0, RK3_TOGGLE, RK3_HOLD, RK3_TAP, RK3_TRIGGER, RK3_INC };

struct rk3_btn {
	int mode;        /* enum rk3_btn_mode */
	int type;
	int cc;          /* CC or note number */
	int cc2;         /* HOLD/TAP long-press number; RK3_CC_OFF = none */
	int hold_ms;     /* HOLD/TAP threshold in ms */
	int ch;          /* 0..15, or -1 for the global channel */
	int on, off;     /* `value` and `rest` */
	int lo, hi, step, wrap;   /* INC */
	int on_up;
	int led_in;      /* LED follows MIDI from the host, not the switch */
};

struct rk3_axis {
	int type;        /* enum rk3_type; RK3_T_OFF = no continuous output */
	int cc;          /* CC or note number */
	int ch;          /* 0..15, or -1 for the global channel */
	int out_min, out_max;   /* output at rest and at full; min > max inverts. -1 = full scale */
	int dead;        /* percent of the calibrated range ignored at each end */
	int min, max;    /* raw ADC values at rest and at full */
	int sw_cc;       /* derived on/off switch CC; RK3_CC_OFF = none */
	int sw_on;       /* switch -> ON  when position >= sw_on  (0..127) */
	int sw_off;      /* switch -> OFF when position <  sw_off (hysteresis gap) */
};

/* What the four digits show (config keyword in parentheses). */
enum rk3_display {
	RK3_DISP_CON = 0,   /* (con)      "Con" */
	RK3_DISP_PROGRAM,   /* (program)  the last Program Change sent or received */
	RK3_DISP_VALUE,     /* (value)    the value a control just sent, for a second */
};

struct rk3_cfg {
	int channel;                          /* 0..15 (MIDI channel 1..16 minus 1) */
	int to_usb, to_jack;                  /* where the messages go: the CoreMIDI source, the MIDI OUT jack */
	int display;
	struct rk3_btn  btn[RK3_N_BTN_ALL];   /* indexed by firmware bit, then the two jacks */
	int jack_sw[RK3_N_ANALOG];            /* this axis is a footswitch, button RK3_N_BUTTONS + axis */
	struct rk3_axis axis[RK3_N_ANALOG];   /* indexed by axis */
};

/* Physical silkscreen label P1..P9 -> firmware IO bit (0-based). The RK3 reports
 * its switches scrambled vs the labels (hardware-confirmed): physical P1..P9 fire
 * bits 4,5,6,7,0,1,2,3,8. Config addresses buttons by their printed label; this
 * maps label N (1..9) to the bit index the decoder works in (and the inverse). */
static const int kLabelToBit[RK3_N_BUTTONS] = { 4, 5, 6, 7, 0, 1, 2, 3, 8 };
static const int kBitToLabel[RK3_N_BUTTONS] = { 5, 6, 7, 8, 1, 2, 3, 4, 9 };

/* Axis index <-> config pedal name. axis0/1 = rear EXP jacks, axis2 = treadle. */
static const char *kAxisName[RK3_N_ANALOG] = { "exp1", "exp2", "treadle" };

/* Built-in defaults: physical Pn -> CC(19+n), gate, 127 / 0; treadle -> CC11,
 * raw 40..270 (measured; it does not swing the full 0..1023); rear jacks ->
 * CC12 / CC13, full 0..1023 (calibrate per pedal). No derived switch. */
static void cfg_defaults(struct rk3_cfg *c)
{
	static const int dflt_bit_cc[RK3_N_BUTTONS] =
		{ 24, 25, 26, 27, 20, 21, 22, 23, 28 };
	static const int acc[RK3_N_ANALOG]  = { 12, 13, 11 };
	static const int amin[RK3_N_ANALOG] = {  0,  0, 40 };
	static const int amax[RK3_N_ANALOG] = { 1023, 1023, 270 };

	memset(c, 0, sizeof(*c));
	c->to_usb = 1;
	for (int i = 0; i < RK3_N_BTN_ALL; i++) {
		struct rk3_btn *b = &c->btn[i];
		b->mode = RK3_MOMENTARY;
		b->type = i < RK3_N_BUTTONS ? RK3_T_CC : RK3_T_OFF;
		b->cc = i < RK3_N_BUTTONS ? dflt_bit_cc[i] : 64;
		b->cc2 = RK3_CC_OFF;
		b->hold_ms = RK3_HOLD_MS;
		b->ch = -1;
		b->on = 127;
		b->hi = 127;
		b->step = 1;
	}
	for (int a = 0; a < RK3_N_ANALOG; a++) {
		struct rk3_axis *ax = &c->axis[a];
		ax->type = RK3_T_CC;
		ax->cc = acc[a];
		ax->ch = -1;
		ax->out_min = 0;
		ax->out_max = -1;
		ax->dead = 2;
		ax->min = amin[a];
		ax->max = amax[a];
		ax->sw_cc = RK3_CC_OFF;
		ax->sw_on = 5;
		ax->sw_off = 3;
	}
}

/* ---- state ---------------------------------------------------------- */

struct rk3_midi {
	MIDIClientRef   client;
	MIDIEndpointRef source;
	pthread_mutex_t lock;                  /* the receive loop and CoreMIDI's thread share all of this */
	int verbose;

	struct rk3_cfg cfg;                    /* mapping (defaults + config file) */

	int      have_buttons;
	uint8_t  button_state[RK3_N_BTN_ALL];  /* last raw bit 0/1 */
	uint8_t  toggle_on[RK3_N_BTN_ALL];     /* TOGGLE latch state */
	uint8_t  hold_pending[RK3_N_BTN_ALL];  /* HOLD/TAP: down, timer running */
	uint8_t  hold_fired[RK3_N_BTN_ALL];    /* HOLD/TAP: long action already sent */
	uint64_t press_ms[RK3_N_BTN_ALL];      /* HOLD/TAP: press timestamp (ms) */
	int      inc_val[RK3_N_BTN_ALL];       /* INC: last value sent */
	int      fb_val[RK3_N_BTN_ALL];        /* last value the host sent for this control */
	int      state_loaded, state_dirty;    /* toggle and inc state kept in a file next to the config */
	int8_t   jack_rest[RK3_N_ANALOG];      /* jack as switch: which end is "released"; -1 = not seen yet */
	int      disp_prog;                    /* last Program Change, -1 = none yet */
	int      disp_val;                     /* value to show until disp_until */
	uint64_t disp_until;

	int     have_analog;
	int     analog_val[RK3_N_ANALOG];      /* last value sent */
	int     analog_sent_raw[RK3_N_ANALOG]; /* raw reading at that send (hysteresis) */
	int     analog_raw[RK3_N_ANALOG];      /* last raw, for -v on-change print */
	uint8_t analog_sw[RK3_N_ANALOG];       /* derived switch state 0/1 */

	/* live calibration capture (rk3_midi_calib_begin/finish) */
	int     calib_axis;                    /* axis under capture, -1 = none */
	int     calib_lo, calib_hi, calib_n;

	/* display and LEDs: a frame to the engine's LED port (rk3_midi_enable_clock_sync) */
	MIDIEndpointRef dest;                  /* virtual destination: beat clock and feedback from the host */
	int      led_fd;                       /* connected UDP -> engine LED port; -1 */
	unsigned clk;                          /* 0xF8 pulses since last downbeat reset */
	int      dot;                          /* beat flash: decimal point after "Con" */
	uint8_t  frame[RK3_FRAME_LEN];
	uint64_t frame_ms;

	/* the DIN jacks (rk3_midi_enable_jacks) */
	MIDIEndpointRef jack_in, jack_out;     /* source fed by MIDI IN, destination for MIDI OUT */
	int      jack_fd;                      /* connected UDP -> engine MIDI out port; -1 */
	struct rk3_midi_parser jack_parser;
};

static int cfg_path(char *buf, size_t n);
static void state_save(struct rk3_midi *m);

/* ---- sending --------------------------------------------------------- */

void (*rk3_midi_test_sink)(const uint8_t *msg, int n);

static uint64_t now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

static void send_msg(struct rk3_midi *m, int type, int ch, int num, int val)
{
	Byte msg[3];
	int n = 3;
	int v7 = val < 0 ? 0 : val > 127 ? 127 : val, v14 = val < 0 ? 0 : val > 16383 ? 16383 : val;
	ch &= 0x0f;
	switch (type) {
	case RK3_T_CC:        msg[0] = 0xB0 | ch; msg[1] = num & 0x7f; msg[2] = v7; break;
	case RK3_T_NOTE:      msg[0] = 0x90 | ch; msg[1] = num & 0x7f; msg[2] = v7; break;
	case RK3_T_POLYAT:    msg[0] = 0xA0 | ch; msg[1] = num & 0x7f; msg[2] = v7; break;
	case RK3_T_CHANAT:    msg[0] = 0xD0 | ch; msg[1] = v7; n = 2; break;
	case RK3_T_PROGRAM:   msg[0] = 0xC0 | ch; msg[1] = v7; n = 2; break;
	case RK3_T_PITCHBEND: msg[0] = 0xE0 | ch; msg[1] = v14 & 0x7f; msg[2] = v14 >> 7; break;
	case RK3_T_SONGPOS:   msg[0] = 0xF2; msg[1] = v14 & 0x7f; msg[2] = v14 >> 7; break;
	case RK3_T_START:     msg[0] = 0xFA; n = 1; break;
	case RK3_T_CONTINUE:  msg[0] = 0xFB; n = 1; break;
	case RK3_T_STOP:      msg[0] = 0xFC; n = 1; break;
	default: return;
	}
	if (RK3_HAS_VALUE(type)) {
		m->disp_val = RK3_IS_14BIT(type) ? v14 : v7;
		m->disp_until = now_ms() + 1000;
		if (type == RK3_T_PROGRAM)
			m->disp_prog = v7;
	}
	if (m->verbose)
		printf("    -> %02X %02X %02X (%d bytes)\n", msg[0], n > 1 ? msg[1] : 0, n > 2 ? msg[2] : 0, n);
	if (rk3_midi_test_sink) {
		rk3_midi_test_sink(msg, n);
		return;
	}
	if (m->cfg.to_usb && m->source) {
		Byte storage[64];
		MIDIPacketList *list = (MIDIPacketList *)storage;
		MIDIPacket *pkt = MIDIPacketListInit(list);
		if (MIDIPacketListAdd(list, sizeof(storage), pkt, 0, n, msg))
			MIDIReceived(m->source, list);
	}
	if (m->cfg.to_jack && m->jack_fd >= 0)
		(void)send(m->jack_fd, msg, n, 0);
}

/* ---- display and LEDs -------------------------------------------------- */

/* Whether a switch's LED is lit. A toggle shows its latch. Inc shows "above
 * its minimum". The rest show the switch being held, or with `led in` whatever
 * the host last sent for the control. */
static int btn_led(const struct rk3_midi *m, int i)
{
	const struct rk3_btn *b = &m->cfg.btn[i];
	if (b->type == RK3_T_OFF)
		return 0;
	if (b->mode == RK3_TOGGLE)
		return m->toggle_on[i];
	if (b->mode == RK3_INC)
		return !b->led_in && m->inc_val[i] > b->lo;
	return b->led_in ? m->fb_val[i] != 0 : m->button_state[i];
}

/* The frame the engine sends as WRITE_IO: four display digits (segments a..g in
 * bits 0..6, decimal point bit 7), then the switch LEDs. LED n sits at the
 * firmware bit of switch n: byte 4 holds bits 0..7, byte 5 bit 0 the ninth.
 * Sent on change and again every RK3_FRAME_REPEAT_MS, since a datagram can be
 * lost and the device forgets it all when it is replugged. */
static void leds_update(struct rk3_midi *m)
{
	static const uint8_t seg[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };
	uint8_t f[RK3_FRAME_LEN] = { 0x39, 0x5C, 0x54, 0, 0, 0 };   /* C o n */
	uint64_t t = now_ms();
	int num = m->cfg.display == RK3_DISP_VALUE && t < m->disp_until ? m->disp_val
		: m->cfg.display == RK3_DISP_PROGRAM ? m->disp_prog : -1;
	if (num >= 0) {
		memset(f, 0, 4);
		for (int d = 3; d >= 0; d--, num /= 10) {
			f[d] = seg[num % 10];
			if (num < 10) break;
		}
	}
	if (m->dot)
		f[2] |= 0x80;                            /* beat flash: the decimal point of the third digit */
	for (int i = 0; i < RK3_N_BUTTONS; i++)
		if (btn_led(m, i))
			f[4 + i / 8] |= (uint8_t)(1 << (i % 8));
	if (!memcmp(f, m->frame, sizeof f) && t - m->frame_ms < RK3_FRAME_REPEAT_MS)
		return;
	memcpy(m->frame, f, sizeof f);
	m->frame_ms = t;
	if (m->led_fd >= 0)
		(void)send(m->led_fd, f, sizeof f, 0);
}

void rk3_midi_led_frame(struct rk3_midi *m, uint8_t out[RK3_FRAME_LEN])
{
	leds_update(m);
	memcpy(out, m->frame, RK3_FRAME_LEN);
}

/* ---- decoders (ported from Linux input.c) --------------------------- */

static void btn_send(struct rk3_midi *m, int i, int num, int val)
{
	const struct rk3_btn *b = &m->cfg.btn[i];
	send_msg(m, b->type, b->ch >= 0 ? b->ch : m->cfg.channel, num, val);
}

static void btn_action(struct rk3_midi *m, int i)
{
	struct rk3_btn *b = &m->cfg.btn[i];
	if (b->mode == RK3_TOGGLE) {
		m->toggle_on[i] ^= 1;
		btn_send(m, i, b->cc, m->toggle_on[i] ? b->on : b->off);
	} else if (b->mode == RK3_TRIGGER) {
		btn_send(m, i, b->cc, b->on);
	} else {
		int span = b->hi - b->lo + 1, v = m->inc_val[i] + b->step;
		if (b->wrap) {
			while (v > b->hi) v -= span;
			while (v < b->lo) v += span;
		} else {
			v = v > b->hi ? b->hi : v < b->lo ? b->lo : v;
		}
		m->inc_val[i] = v;
		btn_send(m, i, b->cc, v);
	}
	m->state_dirty = 1;
}

/* One button edge through its configured mode. pressed=1 press, 0 release. */
static void btn_edge(struct rk3_midi *m, int i, int pressed)
{
	struct rk3_btn *b = &m->cfg.btn[i];

	if (m->verbose)
		printf("  button %d %s\n", i < RK3_N_BUTTONS ? kBitToLabel[i] : i + 1, pressed ? "down" : "up");
	if (b->type == RK3_T_OFF)
		return;

	switch (b->mode) {
	case RK3_TOGGLE:
	case RK3_TRIGGER:
	case RK3_INC:
		if (pressed == !b->on_up)
			btn_action(m, i);
		break;

	case RK3_HOLD:                                   /* gate + extra on hold */
		if (pressed) {
			btn_send(m, i, b->cc, b->on);
			m->press_ms[i]     = now_ms();
			m->hold_pending[i] = 1;
			m->hold_fired[i]   = 0;
		} else {
			btn_send(m, i, b->cc, b->off);
			if (m->hold_fired[i] && b->cc2 != RK3_CC_OFF)
				btn_send(m, i, b->cc2, b->off);
			m->hold_pending[i] = 0;
			m->hold_fired[i]   = 0;
		}
		break;

	case RK3_TAP:                                    /* tap vs hold, release-fired tap */
		if (pressed) {
			m->press_ms[i]     = now_ms();
			m->hold_pending[i] = 1;
			m->hold_fired[i]   = 0;
		} else {
			if (m->hold_pending[i] && !m->hold_fired[i]) {
				btn_send(m, i, b->cc, b->on);
				btn_send(m, i, b->cc, b->off);
			}
			m->hold_pending[i] = 0;
			m->hold_fired[i]   = 0;
		}
		break;

	case RK3_MOMENTARY:
	default:
		if (pressed || RK3_HAS_VALUE(b->type))   /* start, stop and continue have no release form */
			btn_send(m, i, b->cc, pressed ? b->on : b->off);
		break;
	}
}

/* payload = EP1 buffer without the leading command byte. */
static void handle_io(struct rk3_midi *m, const uint8_t *p, int len)
{
	for (int i = 0; i < RK3_N_BUTTONS; i++) {
		int byte = i / 8;
		if (byte >= len)
			break;
		uint8_t bit = (p[byte] >> (i % 8)) & 1;   /* input.c:317 */

		if (!m->have_buttons) {           /* first report: seed, fire nothing */
			m->button_state[i] = bit;
			continue;
		}
		if (bit == m->button_state[i])
			continue;                 /* no edge */
		m->button_state[i] = bit;
		btn_edge(m, i, bit);
	}
	m->have_buttons = 1;
}

/* Fire HOLD/TAP long actions once a held button crosses its threshold, and
 * keep the LED frame fresh. The caller must invoke this regularly (the device
 * only reports on change, so a held button generates no packets to drive the
 * timer otherwise). */
void rk3_midi_tick(struct rk3_midi *m, int verbose)
{
	if (!m)
		return;
	pthread_mutex_lock(&m->lock);
	m->verbose = verbose;
	uint64_t t = now_ms();
	for (int i = 0; i < RK3_N_BTN_ALL; i++) {
		struct rk3_btn *b = &m->cfg.btn[i];
		if (!m->hold_pending[i] || m->hold_fired[i])
			continue;
		if (b->mode != RK3_HOLD && b->mode != RK3_TAP)
			continue;
		if (t - m->press_ms[i] < (uint64_t)b->hold_ms)
			continue;

		m->hold_fired[i] = 1;             /* threshold crossed, still held */
		if (b->cc2 == RK3_CC_OFF)
			continue;
		btn_send(m, i, b->cc2, b->on);
		if (b->mode == RK3_TAP)
			btn_send(m, i, b->cc2, b->off);
	}
	leds_update(m);
	if (m->state_dirty)
		state_save(m);
	pthread_mutex_unlock(&m->lock);
}

static void handle_analog(struct rk3_midi *m, const uint8_t *p, int len)
{
	for (int a = 0; a < RK3_N_ANALOG; a++) {
		int off = a * 2;                          /* input.c:208 */
		if (off + 1 >= len)
			break;
		int raw = (p[off] << 8) | p[off + 1];     /* big-endian */
		struct rk3_axis *ax = &m->cfg.axis[a];

		if (m->calib_axis == a) {                 /* live calibration capture */
			if (raw < m->calib_lo) m->calib_lo = raw;
			if (raw > m->calib_hi) m->calib_hi = raw;
			m->calib_n++;
		}

		if (m->cfg.jack_sw[a]) {
			/* A footswitch in the jack: the reading sits at one end and jumps to the
			 * other. The end it shows first is "released", so both normally open
			 * and normally closed switches work. */
			double pos = ax->max > ax->min ? (double)(raw - ax->min) / (ax->max - ax->min) : 0;
			if (m->jack_rest[a] < 0)
				m->jack_rest[a] = pos > 0.5;
			if (m->jack_rest[a])
				pos = 1 - pos;
			int i = RK3_N_BUTTONS + a, down = m->button_state[i] ? pos > 0.4 : pos > 0.6;
			if (down != m->button_state[i]) {
				m->button_state[i] = (uint8_t)down;
				btn_edge(m, i, down);
			}
			continue;
		}

		int mapped = (ax->type != RK3_T_OFF || ax->sw_cc != RK3_CC_OFF);

		/* Print every axis on raw change (even unmapped ones) so the pedal
		 * jacks can be probed/calibrated with -v. Threshold drops ADC jitter. */
		if (m->verbose && (!m->have_analog ||
				   abs(raw - m->analog_raw[a]) > 3)) {
			printf("  analog%d raw=%4d%s\n", a, raw,
			       mapped ? "" : "  (axis disabled)");
			m->analog_raw[a] = raw;
		}

		if (!mapped)
			continue;

		/* Position 0..1 across the calibrated range, with a dead zone at each
		 * end so both end values are reached before the pedal hits its stops. */
		double range = ax->max - ax->min, d = ax->dead / 100.0;
		double f = range > 0 ? ((raw - ax->min) / range - d) / (1 - 2 * d) : 0;
		f = f < 0 ? 0 : f > 1 ? 1 : f;

		if (ax->type != RK3_T_OFF) {
			int full = RK3_IS_14BIT(ax->type) ? 16383 : 127;
			int lo = ax->out_min, hi = ax->out_max < 0 ? full : ax->out_max;
			int val = lo + (int)lround(f * (hi - lo));
			/* Hysteresis: a one-step change needs the pedal to have moved by
			 * half a percent of its range, or ADC noise would flicker it. */
			int moved = abs(raw - m->analog_sent_raw[a]) * 200 >= (int)range;
			if (!m->have_analog || (val != m->analog_val[a] &&
			    (moved || abs(val - m->analog_val[a]) > 1 || f == 0 || f == 1))) {
				m->analog_val[a] = val;
				m->analog_sent_raw[a] = raw;
				send_msg(m, ax->type, ax->ch >= 0 ? ax->ch : m->cfg.channel, ax->cc, val);
			}
		}

		/* derived on/off switch (hysteresis: ON at >=sw_on, OFF at <sw_off) */
		if (ax->sw_cc != RK3_CC_OFF) {
			int pos = (int)lround(f * 127);
			uint8_t sw = m->analog_sw[a];
			if (!sw && pos >= ax->sw_on)       sw = 1;
			else if (sw && pos <  ax->sw_off)  sw = 0;
			if (!m->have_analog || sw != m->analog_sw[a]) {
				m->analog_sw[a] = sw;
				send_msg(m, RK3_T_CC, m->cfg.channel, ax->sw_cc, sw ? 127 : 0);
			}
		}
	}
	m->have_analog = 1;
}

/* ---- remembered state --------------------------------------------------- */

/* Toggle latches and inc values survive a restart of the helper, in a file next
 * to the config: one line per button, "<index> <latch> <inc value>". */
static int state_path(char *buf, size_t n)
{
	char cfg[1000];
	if (cfg_path(cfg, sizeof cfg))
		return -1;
	snprintf(buf, n, "%s.state", cfg);
	return 0;
}

static void state_save(struct rk3_midi *m)
{
	char path[1024];
	m->state_dirty = 0;
	if (rk3_midi_test_sink && !getenv("RK3_MIDI_CONFIG"))
		return;                              /* tests do not touch the user's files */
	if (state_path(path, sizeof path))
		return;
	FILE *f = fopen(path, "w");
	if (!f)
		return;
	for (int i = 0; i < RK3_N_BTN_ALL; i++)
		fprintf(f, "%d %d %d\n", i, m->toggle_on[i], m->inc_val[i]);
	fclose(f);
}

static void state_load(struct rk3_midi *m)
{
	char path[1024];
	if ((rk3_midi_test_sink && !getenv("RK3_MIDI_CONFIG")) || state_path(path, sizeof path))
		return;
	FILE *f = fopen(path, "r");
	if (!f)
		return;
	int i, on, v;
	while (fscanf(f, "%d %d %d", &i, &on, &v) == 3)
		if (i >= 0 && i < RK3_N_BTN_ALL) {
			m->toggle_on[i] = on != 0;
			m->inc_val[i] = v;
		}
	fclose(f);
}

/* ---- feedback from the host -------------------------------------------- */

/* One channel message the host sent to our destination. A control with the same
 * type, channel and number takes it as its new state: a toggle sets its latch
 * (on from the midpoint between rest and value), the others keep the value for
 * `led in`. This is how the LEDs follow an amp simulator that is switched from
 * its own window. */
static void feedback_msg(struct rk3_midi *m, int type, int ch, int num, int val)
{
	if (type == RK3_T_PROGRAM)
		m->disp_prog = val;
	for (int i = 0; i < RK3_N_BTN_ALL; i++) {
		struct rk3_btn *b = &m->cfg.btn[i];
		if (b->type != type || (b->ch >= 0 ? b->ch : m->cfg.channel) != ch)
			continue;
		if (RK3_HAS_NUMBER(type) && b->cc != num)
			continue;
		m->state_dirty = 1;
		if (type == RK3_T_PROGRAM) {             /* a program is "on" when it is this button's */
			m->toggle_on[i] = val == b->on;
			m->fb_val[i] = val == b->on;
			continue;
		}
		m->fb_val[i] = val;
		if (b->mode == RK3_TOGGLE)
			m->toggle_on[i] = b->on >= b->off ? 2 * val >= b->on + b->off + 1
							  : 2 * val <= b->on + b->off;
		else if (b->mode == RK3_INC && val >= b->lo && val <= b->hi)
			m->inc_val[i] = val;
	}
}

void rk3_midi_feedback(struct rk3_midi *m, const uint8_t *d, int n)
{
	pthread_mutex_lock(&m->lock);
	for (int j = 0; j < n; ) {
		uint8_t st = d[j];
		int hi = st & 0xf0, ch = st & 0x0f;
		int len = st < 0x80 ? 1 : st >= 0xf0 ? 1 : (hi == 0xC0 || hi == 0xD0) ? 2 : 3;
		if (st == 0xF0) {
			while (j < n && d[j] != 0xF7) j++;
			j++;
			continue;
		}
		if (st == 0xF2) len = 3;
		if (st == 0xF1 || st == 0xF3) len = 2;
		if (j + len > n)
			break;
		switch (hi) {
		case 0x80: feedback_msg(m, RK3_T_NOTE, ch, d[j + 1], 0); break;
		case 0x90: feedback_msg(m, RK3_T_NOTE, ch, d[j + 1], d[j + 2]); break;
		case 0xA0: feedback_msg(m, RK3_T_POLYAT, ch, d[j + 1], d[j + 2]); break;
		case 0xB0: feedback_msg(m, RK3_T_CC, ch, d[j + 1], d[j + 2]); break;
		case 0xC0: feedback_msg(m, RK3_T_PROGRAM, ch, 0, d[j + 1]); break;
		case 0xD0: feedback_msg(m, RK3_T_CHANAT, ch, 0, d[j + 1]); break;
		case 0xE0: feedback_msg(m, RK3_T_PITCHBEND, ch, 0, d[j + 1] | d[j + 2] << 7); break;
		default: break;
		}
		if (st == 0xF8) {                                /* timing clock: 24 a beat */
			unsigned phase = m->clk++ % 24;
			if (phase == 0) m->dot = 1;                  /* a brief flash on the beat */
			else if (phase == 2) m->dot = 0;
		} else if (st == 0xFA || st == 0xFB) {           /* start, continue: align the downbeat */
			m->clk = 0;
		} else if (st == 0xFC) {                         /* stop: leave a clean "Con" */
			m->clk = 0;
			m->dot = 0;
		}
		j += len;
	}
	leds_update(m);
	pthread_mutex_unlock(&m->lock);
}

/* ---- the DIN jacks ---------------------------------------------------- */

int rk3_midi_parse(struct rk3_midi_parser *p, uint8_t b, uint8_t out[3])
{
	if (b >= 0xF8) {                         /* real time: anywhere, changes nothing */
		out[0] = b;
		return 1;
	}
	if (b & 0x80) {
		p->status = b;
		p->n = 0;
		p->need = b >= 0xF0 ? (b == 0xF1 || b == 0xF3 ? 1 : b == 0xF2 ? 2 : 0)
				    : ((b & 0xE0) == 0xC0 ? 1 : 2);
		if (p->need)
			return 0;
		out[0] = b;                      /* SysEx start or end, tune request */
		if (b != 0xF0)
			p->status = 0;
		return 1;
	}
	if (p->status == 0xF0) {                 /* SysEx body */
		out[0] = b;
		return 1;
	}
	if (!p->status)
		return 0;                        /* data with no status to belong to */
	p->data[p->n++] = b;
	if (p->n < p->need)
		return 0;
	out[0] = p->status;
	out[1] = p->data[0];
	out[2] = p->data[1];
	p->n = 0;
	if (p->status >= 0xF0)
		p->status = 0;                   /* system common has no running status */
	return 1 + p->need;
}

static void handle_jack_in(struct rk3_midi *m, const uint8_t *p, int len)
{
	if (!m->jack_in)
		return;
	for (int i = 0; i < len; i++) {
		uint8_t msg[3];
		int n = rk3_midi_parse(&m->jack_parser, p[i], msg);
		if (!n)
			continue;
		Byte storage[64];
		MIDIPacketList *list = (MIDIPacketList *)storage;
		MIDIPacket *pkt = MIDIPacketListInit(list);
		if (MIDIPacketListAdd(list, sizeof(storage), pkt, 0, n, msg))
			MIDIReceived(m->jack_in, list);
	}
}

/* CoreMIDI thread. The engine takes up to 61 bytes per datagram. */
static void jack_out_read(const MIDIPacketList *pl, void *refCon, void *srcRef)
{
	(void)srcRef;
	struct rk3_midi *m = refCon;
	const MIDIPacket *p = &pl->packet[0];
	for (unsigned i = 0; i < pl->numPackets; i++) {
		for (int off = 0; off < p->length; off += 61)
			(void)send(m->jack_fd, p->data + off,
				   p->length - off > 61 ? 61 : p->length - off, 0);
		p = MIDIPacketNext(p);
	}
}

int rk3_midi_enable_jacks(struct rk3_midi *m, const char *in_name, const char *out_name)
{
	if (!m)
		return -1;
	m->jack_fd = socket(AF_INET, SOCK_DGRAM, 0);
	struct sockaddr_in a;
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons(RK3_MIDI_OUT_UDP_PORT);
	a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	if (m->jack_fd < 0 || connect(m->jack_fd, (struct sockaddr *)&a, sizeof(a)) != 0)
		return -1;

	CFStringRef in = CFStringCreateWithCString(NULL, in_name, kCFStringEncodingUTF8);
	CFStringRef out = CFStringCreateWithCString(NULL, out_name, kCFStringEncodingUTF8);
	OSStatus st = MIDISourceCreate(m->client, in, &m->jack_in);
	if (st == noErr)
		st = MIDIDestinationCreate(m->client, out, jack_out_read, m, &m->jack_out);
	CFRelease(in);
	CFRelease(out);
	if (st != noErr) {
		fprintf(stderr, "rk3_midi_enable_jacks: CoreMIDI refused (%d)\n", (int)st);
		return -1;
	}
	return 0;
}

/* ---- public --------------------------------------------------------- */

void rk3_midi_dispatch(struct rk3_midi *m, const uint8_t *buf, int len,
		       int verbose)
{
	if (!m || len < 1)
		return;

	pthread_mutex_lock(&m->lock);
	m->verbose = verbose;
	switch (buf[0]) {
	case EP1_CMD_READ_IO:
		handle_io(m, buf + 1, len - 1);
		break;
	case EP1_CMD_READ_ANALOG:
		handle_analog(m, buf + 1, len - 1);
		break;
	case EP1_CMD_MIDI_READ:                  /* port, length, bytes from the MIDI IN jack */
		if (len >= 3 && buf[2] <= len - 3)
			handle_jack_in(m, buf + 3, buf[2]);
		break;
	default:
		break;   /* device-info / audio replies: not ours */
	}
	leds_update(m);
	pthread_mutex_unlock(&m->lock);
}

/* ---- config file ---------------------------------------------------- */

/* Resolve the config path: $RK3_MIDI_CONFIG, else ~/.config/rk3/midi.conf.
 * Returns 0 and fills buf, or -1 if neither is available. */
static int cfg_path(char *buf, size_t n)
{
	const char *env = getenv("RK3_MIDI_CONFIG");
	if (env && *env) {
		snprintf(buf, n, "%s", env);
		return 0;
	}
	const char *home = getenv("HOME");
	if (!home || !*home)
		return -1;
	snprintf(buf, n, "%s/.config/rk3/midi.conf", home);
	return 0;
}

/* Parse a base-10 int from `s` (whole token, no trailing junk). 0 ok, -1 bad. */
static int parse_int(const char *s, int *out)
{
	char *end;
	long v = strtol(s, &end, 10);
	if (end == s || *end != '\0')
		return -1;
	*out = (int)v;
	return 0;
}

/* Consume "<kw> <int>" at tok[*i]; advances *i past the value. Returns the int
 * via *out (validated to [lo,hi]) or -1 on a missing/out-of-range value. */
static int take_val(char **tok, int n, int *i, int lo, int hi, int *out)
{
	if (*i + 1 >= n || parse_int(tok[++(*i)], out) || *out < lo || *out > hi)
		return -1;
	return 0;
}

/* axis name (treadle/exp1/exp2) -> axis index, or -1. */
static int axis_from_name(const char *name)
{
	for (int a = 0; a < RK3_N_ANALOG; a++)
		if (strcasecmp(name, kAxisName[a]) == 0)
			return a;
	return -1;
}

/* "cc N", "note N", "chanat" and so on at tok[*i]: sets *type and, for the
 * types that have one, *num. `mcu N` is a Mackie Control button: a note on
 * channel 1. Returns 1 if it took the token, 0 if it is not a type, -1 if the
 * number is bad. */
static int take_type(char **tok, int n, int *i, int *type, int *num, int *ch)
{
	static const struct { const char *kw; int type; } k[] = {
		{ "cc", RK3_T_CC }, { "note", RK3_T_NOTE }, { "polyat", RK3_T_POLYAT },
		{ "chanat", RK3_T_CHANAT }, { "program", RK3_T_PROGRAM },
		{ "pitchbend", RK3_T_PITCHBEND }, { "songpos", RK3_T_SONGPOS },
		{ "start", RK3_T_START }, { "continue", RK3_T_CONTINUE },
		{ "stop", RK3_T_STOP }, { "off", RK3_T_OFF }, { "mcu", RK3_T_NOTE },
	};
	for (size_t t = 0; t < sizeof k / sizeof k[0]; t++) {
		if (strcasecmp(tok[*i], k[t].kw))
			continue;
		if (RK3_HAS_NUMBER(k[t].type) && take_val(tok, n, i, 0, 127, num))
			return -1;
		*type = k[t].type;
		if (!strcasecmp(k[t].kw, "mcu"))
			*ch = 0;
		return 1;
	}
	return 0;
}

static int load_config_locked(struct rk3_midi *m, const char *path);

int rk3_midi_load_config(struct rk3_midi *m, const char *path)
{
	if (!m)
		return -1;

	/* Reset to defaults first so a reload drops settings removed from the
	 * file (and a re-specified line fully redefines that control). */
	pthread_mutex_lock(&m->lock);
	int rc = load_config_locked(m, path);
	pthread_mutex_unlock(&m->lock);
	return rc;
}

static int load_config_locked(struct rk3_midi *m, const char *path)
{
	cfg_defaults(&m->cfg);

	char pathbuf[1024];
	if (!path) {
		if (cfg_path(pathbuf, sizeof(pathbuf)))
			return 0;                  /* no $HOME/override: keep defaults */
		path = pathbuf;
	}

	FILE *f = fopen(path, "r");
	if (!f)
		return 0;                          /* missing file: keep defaults */

	fprintf(stderr, "rk3_midi: loading config %s\n", path);

	char line[512];
	int lineno = 0, errors = 0;
	while (fgets(line, sizeof(line), f)) {
		lineno++;

		char *hash = strchr(line, '#');    /* strip comment */
		if (hash)
			*hash = '\0';

		char *tok[32];                     /* tokenize on whitespace and '=' */
		int n = 0;
		for (char *p = strtok(line, " \t\r\n=");
		     p && n < 32; p = strtok(NULL, " \t\r\n="))
			tok[n++] = p;
		if (n == 0)
			continue;

		if (strcasecmp(tok[0], "channel") == 0) {
			int ch, i = 0;
			if (take_val(tok, n, &i, 1, 16, &ch)) {
				fprintf(stderr, "  line %d: bad channel "
					"(want 1..16)\n", lineno);
				errors++;
				continue;
			}
			m->cfg.channel = ch - 1;

		} else if (strcasecmp(tok[0], "output") == 0 && n >= 2) {
			m->cfg.to_usb = strcasecmp(tok[1], "jack") != 0;
			m->cfg.to_jack = strcasecmp(tok[1], "usb") != 0;

		} else if (strcasecmp(tok[0], "display") == 0 && n >= 2) {
			m->cfg.display = !strcasecmp(tok[1], "program") ? RK3_DISP_PROGRAM
				       : !strcasecmp(tok[1], "value") ? RK3_DISP_VALUE : RK3_DISP_CON;

		} else if (strcasecmp(tok[0], "button") == 0 || strcasecmp(tok[0], "jack") == 0) {
			/* `jack exp1 = ...` takes the same words as a button */
			int label, jack = strcasecmp(tok[0], "jack") == 0 && n >= 2 ? axis_from_name(tok[1]) : -1;
			if (jack == 0 || jack == 1) {
				label = RK3_N_BUTTONS + 1 + jack;
				m->cfg.jack_sw[jack] = 1;
			} else if (n < 2 || parse_int(tok[1], &label) ||
			    label < 1 || label > RK3_N_BUTTONS) {
				fprintf(stderr, "  line %d: bad button label (want 1..9) "
					"or jack name (want exp1|exp2)\n", lineno);
				errors++;
				continue;
			}
			struct rk3_btn *b = &m->cfg.btn[label <= RK3_N_BUTTONS ? kLabelToBit[label - 1] : label - 1];
			if (label > RK3_N_BUTTONS)
				b->type = RK3_T_CC;
			int ok = 1, v, t;
			for (int i = 2; i < n && ok; i++) {
				static const char *modes[] = { "momentary", "toggle", "hold", "tap", "trigger", "inc" };
				int mode = -1;
				for (int k = 0; k < 6; k++)
					if (strcasecmp(tok[i], modes[k]) == 0)
						mode = k;
				if (mode >= 0)
					b->mode = mode;
				else if (strcasecmp(tok[i], "gate") == 0)
					b->mode = RK3_MOMENTARY;
				else if ((t = take_type(tok, n, &i, &b->type, &b->cc, &b->ch)) != 0)
					ok = t > 0;
				else if (strcasecmp(tok[i], "long") == 0 &&
					 !take_val(tok, n, &i, 0, 127, &v))
					b->cc2 = v;
				else if (strcasecmp(tok[i], "time") == 0 &&
					 !take_val(tok, n, &i, 1, 10000, &v))
					b->hold_ms = v;
				else if (strcasecmp(tok[i], "ch") == 0 &&
					 !take_val(tok, n, &i, 1, 16, &v))
					b->ch = v - 1;
				else if (strcasecmp(tok[i], "value") == 0 &&
					 !take_val(tok, n, &i, 0, 16383, &v))
					b->on = v;
				else if (strcasecmp(tok[i], "rest") == 0 &&
					 !take_val(tok, n, &i, 0, 16383, &v))
					b->off = v;
				else if (strcasecmp(tok[i], "min") == 0 &&
					 !take_val(tok, n, &i, 0, 16383, &v))
					b->lo = v;
				else if (strcasecmp(tok[i], "max") == 0 &&
					 !take_val(tok, n, &i, 0, 16383, &v))
					b->hi = v;
				else if (strcasecmp(tok[i], "step") == 0 &&
					 !take_val(tok, n, &i, -127, 127, &v))
					b->step = v;
				else if (strcasecmp(tok[i], "wrap") == 0)
					b->wrap = 1;
				else if (strcasecmp(tok[i], "up") == 0)
					b->on_up = 1;
				else if (jack >= 0 && strcasecmp(tok[i], "calibmin") == 0 &&
					 !take_val(tok, n, &i, 0, 65535, &v))
					m->cfg.axis[jack].min = v;       /* the two readings of the switch */
				else if (jack >= 0 && strcasecmp(tok[i], "calibmax") == 0 &&
					 !take_val(tok, n, &i, 0, 65535, &v))
					m->cfg.axis[jack].max = v;
				else if (strcasecmp(tok[i], "led") == 0 && i + 1 < n &&
					 (!strcasecmp(tok[i + 1], "in") || !strcasecmp(tok[i + 1], "out")))
					b->led_in = !strcasecmp(tok[++i], "in");
				else
					ok = 0;
				if (!ok)
					fprintf(stderr, "  line %d: button %d: bad "
						"token near '%s'\n", lineno, label,
						tok[i < n ? i : n - 1]);
			}
			if (!ok)
				errors++;

		} else if (strcasecmp(tok[0], "pedal") == 0) {
			int axis = (n >= 2) ? axis_from_name(tok[1]) : -1;
			if (axis < 0) {
				fprintf(stderr, "  line %d: bad pedal name "
					"(want treadle|exp1|exp2)\n", lineno);
				errors++;
				continue;
			}
			struct rk3_axis *ax = &m->cfg.axis[axis];
			int ok = 1, v, t;
			for (int i = 2; i < n && ok; i++) {
				if ((t = take_type(tok, n, &i, &ax->type, &ax->cc, &ax->ch)) != 0)
					ok = t > 0;
				else if (strcasecmp(tok[i], "ch") == 0 &&
					 !take_val(tok, n, &i, 1, 16, &v))
					ax->ch = v - 1;
				else if (strcasecmp(tok[i], "min") == 0 &&
					 !take_val(tok, n, &i, 0, 16383, &v))
					ax->out_min = v;
				else if (strcasecmp(tok[i], "max") == 0 &&
					 !take_val(tok, n, &i, 0, 16383, &v))
					ax->out_max = v;
				else if (strcasecmp(tok[i], "dead") == 0 &&
					 !take_val(tok, n, &i, 0, 40, &v))
					ax->dead = v;
				else if (strcasecmp(tok[i], "calibmin") == 0 &&
					 !take_val(tok, n, &i, 0, 65535, &v))
					ax->min = v;
				else if (strcasecmp(tok[i], "calibmax") == 0 &&
					 !take_val(tok, n, &i, 0, 65535, &v))
					ax->max = v;
				else if (strcasecmp(tok[i], "switch") == 0 &&
					 !take_val(tok, n, &i, 0, 127, &v))
					ax->sw_cc = v;
				else if (strcasecmp(tok[i], "son") == 0 &&
					 !take_val(tok, n, &i, 0, 127, &v))
					ax->sw_on = v;
				else if (strcasecmp(tok[i], "soff") == 0 &&
					 !take_val(tok, n, &i, 0, 127, &v))
					ax->sw_off = v;
				else
					ok = 0;
				if (!ok)
					fprintf(stderr, "  line %d: pedal %s: bad "
						"token near '%s'\n", lineno,
						tok[1], tok[i < n ? i : n - 1]);
			}
			if (!ok)
				errors++;

		} else {
			fprintf(stderr, "  line %d: unknown directive '%s'\n",
				lineno, tok[0]);
			errors++;
		}
	}
	fclose(f);

	/* Per-axis sanity: a calibration range with min >= max would clamp every
	 * value to 0; revert that axis. And keep switch hysteresis sane (off<=on). */
	struct rk3_cfg d;
	cfg_defaults(&d);
	for (int a = 0; a < RK3_N_ANALOG; a++) {
		struct rk3_axis *ax = &m->cfg.axis[a];
		if (ax->min >= ax->max) {
			fprintf(stderr, "  %s: calibMin >= calibMax (%d >= %d); "
				"reverting to default %d..%d\n", kAxisName[a],
				ax->min, ax->max, d.axis[a].min, d.axis[a].max);
			ax->min = d.axis[a].min;
			ax->max = d.axis[a].max;
			errors++;
		}
		if (ax->sw_off > ax->sw_on) {
			fprintf(stderr, "  %s: soff > son (%d > %d); clamping "
				"soff to son\n", kAxisName[a], ax->sw_off, ax->sw_on);
			ax->sw_off = ax->sw_on;
			errors++;
		}
	}

	/* Buttons: start, stop and continue carry no value, so they can only be
	 * triggered. Inc needs min <= max and starts from its minimum. */
	if (!m->state_loaded) {
		m->state_loaded = 1;
		state_load(m);
	}
	for (int i = 0; i < RK3_N_BTN_ALL; i++) {
		struct rk3_btn *b = &m->cfg.btn[i];
		if (b->type != RK3_T_OFF && !RK3_HAS_VALUE(b->type) && b->mode != RK3_TRIGGER)
			b->mode = RK3_TRIGGER;
		if (b->lo > b->hi) {
			int t = b->lo; b->lo = b->hi; b->hi = t;
		}
		if (m->inc_val[i] < b->lo || m->inc_val[i] > b->hi)
			m->inc_val[i] = b->lo;
	}
	m->have_analog = 0;                        /* send every pedal's value afresh */

	return errors ? 1 : 0;
}

/* ---- live calibration ------------------------------------------------ */

/* Start capturing raw min/max for `axis`; handle_analog records while active. */
void rk3_midi_calib_begin(struct rk3_midi *m, int axis)
{
	if (!m || axis < 0 || axis >= RK3_N_ANALOG)
		return;
	m->calib_lo   = INT_MAX;
	m->calib_hi   = INT_MIN;
	m->calib_n    = 0;
	m->calib_axis = axis;            /* set last: handle_analog reads it live */
}

/* Replace the number after keyword `kw` in a config line, or add "kw value"
 * before the comment or line end if the keyword is absent. Everything else on
 * the line stays as the user wrote it. */
static void set_line_value(char *line, size_t cap, const char *kw, int value)
{
	char out[512], num[32];
	snprintf(num, sizeof num, "%d", value);
	char *p = strcasestr(line, kw);
	if (p) {
		char *v = p + strlen(kw);
		while (*v == ' ' || *v == '\t' || *v == '=') v++;
		char *e = v;
		while (*e >= '0' && *e <= '9') e++;
		snprintf(out, sizeof out, "%.*s%s%s", (int)(v - line), line, num, e);
	} else {
		size_t end = strcspn(line, "#\r\n");
		while (end > 0 && (line[end - 1] == ' ' || line[end - 1] == '\t')) end--;
		snprintf(out, sizeof out, "%.*s %s %s%s", (int)end, line, kw, num, line + end);
		if (!strchr(out, '\n'))
			strlcat(out, "\n", sizeof out);
	}
	snprintf(line, cap, "%s", out);
}

/* Rewrite (or create) the config file, replacing just `axis`'s pedal line with
 * its calibMin and calibMax set to the current values. The rest of that line,
 * other lines and comments are preserved verbatim. */
static void cfg_save_pedal(struct rk3_midi *m, int axis)
{
	const char *name = kAxisName[axis];
	char path[1024];
	if (cfg_path(path, sizeof(path))) {
		fprintf(stderr, "rk3_midi: no config path; not saving\n");
		return;
	}

	/* the line to add when the file has none for this pedal: a default mapping */
	char newline[256];
	struct rk3_cfg d;
	cfg_defaults(&d);
	snprintf(newline, sizeof newline, "pedal %s = cc %d\n", name, d.axis[axis].cc);
	set_line_value(newline, sizeof newline, "calibMin", m->cfg.axis[axis].min);
	set_line_value(newline, sizeof newline, "calibMax", m->cfg.axis[axis].max);

	char *lines[512];
	int nlines = 0, replaced = 0, had_file = 0;
	FILE *f = fopen(path, "r");
	if (f) {
		had_file = 1;
		char buf[512];
		while (nlines < 512 && fgets(buf, sizeof(buf), f)) {
			char tmp[512];
			snprintf(tmp, sizeof(tmp), "%s", buf);
			char *hash = strchr(tmp, '#');
			if (hash)
				*hash = '\0';
			char *t0 = strtok(tmp, " \t\r\n=");
			char *t1 = t0 ? strtok(NULL, " \t\r\n=") : NULL;
			if (!replaced && t0 && t1 &&
			    strcasecmp(t0, "pedal") == 0 &&
			    strcasecmp(t1, name) == 0) {
				set_line_value(buf, sizeof buf, "calibMin", m->cfg.axis[axis].min);
				set_line_value(buf, sizeof buf, "calibMax", m->cfg.axis[axis].max);
				lines[nlines++] = strdup(buf);
				replaced = 1;
			} else {
				lines[nlines++] = strdup(buf);
			}
		}
		fclose(f);
	} else {
		/* first write: make sure ~/.config/rk3 exists (default path only) */
		const char *home = getenv("HOME");
		if (home && !getenv("RK3_MIDI_CONFIG")) {
			char d[1024];
			snprintf(d, sizeof(d), "%s/.config", home);
			mkdir(d, 0755);
			snprintf(d, sizeof(d), "%s/.config/rk3", home);
			mkdir(d, 0755);
		}
	}

	FILE *w = fopen(path, "w");
	if (!w) {
		fprintf(stderr, "rk3_midi: cannot write %s\n", path);
		for (int i = 0; i < nlines; i++)
			free(lines[i]);
		return;
	}
	if (!had_file)
		fputs("# RigKontrol 3 MIDI config "
		      "(auto-updated by rk3-calibrate)\n", w);
	for (int i = 0; i < nlines; i++) {
		fputs(lines[i], w);
		free(lines[i]);
	}
	if (!replaced)
		fputs(newline, w);
	fclose(w);
	fprintf(stderr, "rk3_midi: saved %s calibration to %s\n", name, path);
}

/* Stop capturing for `axis`, apply the captured range live AND persist it to
 * the config file. Returns 0 (filling out_lo and out_hi if non-NULL) or -1 if
 * the pedal wasn't swept enough (too few samples / no movement). */
int rk3_midi_calib_finish(struct rk3_midi *m, int axis, int *out_lo, int *out_hi)
{
	if (!m || axis < 0 || axis >= RK3_N_ANALOG)
		return -1;
	int n = m->calib_n, lo = m->calib_lo, hi = m->calib_hi;
	m->calib_axis = -1;                      /* stop capturing */
	if (n < 2 || lo >= hi) {
		fprintf(stderr, "rk3_midi: %s calibration: not enough movement "
			"(samples=%d)\n", kAxisName[axis], n);
		return -1;
	}
	m->cfg.axis[axis].min = lo;              /* apply live */
	m->cfg.axis[axis].max = hi;
	if (out_lo) *out_lo = lo;
	if (out_hi) *out_hi = hi;
	fprintf(stderr, "rk3_midi: %s calibrated: calibMin %d calibMax %d\n",
		kAxisName[axis], lo, hi);
	cfg_save_pedal(m, axis);                 /* persist */
	return 0;
}

/* ---- destination: beat clock and feedback from the host ---------------- */

static void dest_read(const MIDIPacketList *pl, void *refCon, void *srcRef)
{
	(void)srcRef;
	struct rk3_midi *m = refCon;
	const MIDIPacket *p = &pl->packet[0];
	for (unsigned i = 0; i < pl->numPackets; i++) {
		rk3_midi_feedback(m, p->data, p->length);
		p = MIDIPacketNext(p);
	}
}

int rk3_midi_enable_clock_sync(struct rk3_midi *m, const char *dest_name)
{
	if (!m)
		return -1;

	m->led_fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (m->led_fd >= 0) {
		struct sockaddr_in a;
		memset(&a, 0, sizeof(a));
		a.sin_family = AF_INET;
		a.sin_port = htons(RK3_LED_UDP_PORT);
		a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
		if (connect(m->led_fd, (struct sockaddr *)&a, sizeof(a)) != 0) {
			close(m->led_fd);
			m->led_fd = -1;
		}
	}

	CFStringRef cn = CFStringCreateWithCString(NULL, dest_name,
						   kCFStringEncodingUTF8);
	OSStatus st = MIDIDestinationCreate(m->client, cn, dest_read, m, &m->dest);
	if (cn)
		CFRelease(cn);
	if (st != noErr) {
		fprintf(stderr, "rk3_midi_enable_clock_sync: "
			"MIDIDestinationCreate failed (%d)\n", (int)st);
		return -1;
	}
	return 0;
}

struct rk3_midi *rk3_midi_open(const char *name)
{
	struct rk3_midi *m = calloc(1, sizeof(*m));
	if (!m)
		return NULL;
	m->led_fd = -1;                  /* calloc leaves 0 (= stdin); mark unset */
	m->jack_fd = -1;
	m->disp_prog = -1;
	memset(m->jack_rest, -1, sizeof m->jack_rest);
	pthread_mutex_init(&m->lock, NULL);
	if (!name)                       /* no CoreMIDI: the mapping alone, for tests */
		return m;
	m->calib_axis = -1;              /* not calibrating */
	cfg_defaults(&m->cfg);           /* override later via rk3_midi_load_config */

	CFStringRef cfname = CFStringCreateWithCString(
		NULL, name, kCFStringEncodingUTF8);

	OSStatus st = MIDIClientCreate(cfname, NULL, NULL, &m->client);
	if (st != noErr) {
		fprintf(stderr, "rk3_midi_open: MIDIClientCreate failed (%d)\n",
			(int)st);
		goto fail;
	}

	st = MIDISourceCreate(m->client, cfname, &m->source);
	if (st != noErr) {
		fprintf(stderr, "rk3_midi_open: MIDISourceCreate failed (%d)\n",
			(int)st);
		goto fail;
	}

	CFRelease(cfname);
	return m;

fail:
	if (cfname)
		CFRelease(cfname);
	rk3_midi_close(m);
	return NULL;
}

void rk3_midi_close(struct rk3_midi *m)
{
	if (!m)
		return;
	if (m->led_fd >= 0)
		close(m->led_fd);
	if (m->jack_fd >= 0)
		close(m->jack_fd);
	if (m->jack_in)
		MIDIEndpointDispose(m->jack_in);
	if (m->jack_out)
		MIDIEndpointDispose(m->jack_out);
	if (m->dest)
		MIDIEndpointDispose(m->dest);
	if (m->source)
		MIDIEndpointDispose(m->source);
	if (m->client)
		MIDIClientDispose(m->client);
	free(m);
}
