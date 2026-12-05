/*
 * rk3_host.h: RigKontrol 3 engine on the IOUSBHost framework.
 *
 * Replaces rk3_engine.c (IOUSBLib on a CFRunLoop). The differences that matter:
 *
 *   - Isochronous requests are 1 ms (RK3H_NP microframes) on a serial dispatch
 *     queue, where the old engine needed 2-4 ms requests.
 *   - The rings are indexed by sample time, not used as FIFOs. Core Audio
 *     reads and writes at the sample times of its IO cycle, the USB side reads
 *     and writes at its own frame counters, and nothing has a standing fill to
 *     regulate. Latency is the safety offsets plus the converters, the same on
 *     every start.
 *   - The clock is a delay-locked loop over the USB completion timestamps of
 *     the capture stream, so the device is the clock master and Core Audio's
 *     zero timestamps follow it. There is no fill servo.
 *
 * One device, one engine: the state is global. All USB work and completions
 * run on one queue; the IO-thread calls (clock, read, write) take no queue.
 */

#ifndef RK3_HOST_H
#define RK3_HOST_H

#include <stdbool.h>
#include <stdint.h>

/* Ring length in frames, a power of two. Also the zero-timestamp period. */
#define RK3H_RING 16384

/*
 * The linear clock model: sample s happens at host time
 *     anchor_host + (s - anchor_sample) * ticks_per_frame      (mach ticks)
 */
typedef struct {
	double anchor_host;
	double anchor_sample;
	double ticks_per_frame;
} rk3h_clock_t;

struct rk3h_stats {
	uint32_t usb_errors;     /* failed requests and transactions since open */
	uint32_t check_errors;   /* capture packets with a wrong check byte */
	uint32_t late_frames;    /* output frames Core Audio wrote after USB transmitted that slot */
	uint32_t early_frames;   /* input frames Core Audio read before USB captured them */
	uint32_t realigned_frames; /* output frames dropped or held to realign playback with capture */
	uint32_t restarts;       /* stream restarts after a USB fault */
	uint32_t underruns;      /* times the device flagged misaligned playback */
	int32_t  min_in_margin;  /* fewest captured frames beyond the end of an input read */
	int32_t  min_out_margin; /* fewest frames between the estimated wire position and an output write */
	double   depth_ms;       /* playback audio queued ahead of the wire, averaged */
	int64_t  lead;           /* output frames sent minus input frames captured */
	double   ticks_per_frame;
	uint64_t max_delivery_ticks; /* longest wait between a capture packet and its completion running */
	uint64_t max_ts_gap_ticks;   /* longest gap between the USB timestamps of consecutive requests */
};

/*
 * Tuning, read at rk3h_audio_start: microframes per request, capture requests
 * in flight, playback requests in flight. Defaults 8 / 8 / 4. nt_out must cover
 * the longest stall of the queue; it adds no latency, because
 * rk3h_write_output rewrites requests that are already queued.
 */
void rk3h_tune(int np, int nt_in, int nt_out);

/*
 * Claim the device, run the handshake and start the control channel: foot
 * control reports are forwarded to the MIDI helper on loopback UDP, display and
 * LED frames are accepted on loopback UDP. Returns false if the device is
 * absent or held by another process.
 */
bool rk3h_open(int rate);
void rk3h_close(void);

/* True once the device was unplugged or its control channel failed for good.
 * The owner should rk3h_close() and open again when the device is back. */
bool rk3h_dead(void);

/* Change the sample rate. Stops a stream that is still lingering. */
bool rk3h_set_rate(int rate);

/*
 * Start and stop audio. After the last stop the engine keeps streaming silence
 * for a few seconds, because applications stop IO on every pause and a restart
 * of the device is audible; a start inside that window is immediate.
 */
bool rk3h_audio_start(void);
void rk3h_audio_stop(void);

/* IO thread: the clock, and the rings at the IO cycle's sample times.
 * Stereo interleaved Float32. */
rk3h_clock_t rk3h_clock(void);
void rk3h_read_input(double sample_time, float *dst, int nframes);
void rk3h_write_output(double sample_time, const float *src, int nframes);

/* Counters for logging and tests. reset_minima restarts the two margin minima. */
void rk3h_get_stats(struct rk3h_stats *out, bool reset_minima);

#endif /* RK3_HOST_H */
