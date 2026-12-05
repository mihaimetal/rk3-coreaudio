/* rk3_host.m: see rk3_host.h. Structure follows the IOUSBHost pattern: one
 * serial queue (q) owns every USB object and runs every completion. */
#import <Foundation/Foundation.h>
#import <IOUSBHost/IOUSBHost.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/IOMessage.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <mach/mach_time.h>
#include <math.h>
#include <netinet/in.h>
#include <os/lock.h>
#include <os/log.h>
#include <stdatomic.h>
#include <sys/socket.h>
#include <unistd.h>
#include "rk3_host.h"
#include "codec_mode2.h"
#include "rk3_midi.h"          /* the loopback UDP port numbers */

#define VID 0x17cc
#define PID 0x1940
#define MAX_NT 32
#define MAX_NP 32
#define BPF 6                              /* ring bytes per frame: stereo S24_3BE */
#define RING_BYTES (RK3H_RING * BPF)
/* Byte offsets of the two streams within a frame, from the Linux driver's
 * snd_usb_caiaq_pcm_prepare for data_alignment 2: playback starts at
 * BYTES_PER_SAMPLE + 1, capture at BYTES_PER_SAMPLE. The first sample the device
 * sends is therefore the right channel of frame 0. */
#define OUT_PHASE 4
#define IN_PHASE 3
#define CTL_READS 4                        /* reads kept pending on EP 0x81 */
#define LINGER_SEC 3
/* The vendor driver throws away the first 64 ms a stream delivers and plays
 * silence meanwhile; the converters are still settling. */
#define SETTLE_MS 64
/* Late fill: how far ahead of the estimated wire position a write must land to
 * count as in time. Covers the packet the controller is fetching right now and
 * the 125 us resolution of the completion timestamps. */
#define WIRE_GUARD_US 250

/* EP1 commands (caiaq_protocol.h) */
#define CMD_GET_DEVICE_INFO 0x01
#define CMD_WRITE_IO        0x05
#define CMD_MIDI_WRITE      0x07
#define CMD_AUDIO_PARAMS    0x09
#define CMD_AUTO_MSG        0x0b

static os_log_t host_log(void)
{
	static os_log_t l;
	static dispatch_once_t once;
	dispatch_once(&once, ^{ l = os_log_create("com.mihai.rk3", "engine"); });
	return l;
}
#define LOG(fmt, ...) os_log(host_log(), "[rk3] " fmt, ##__VA_ARGS__)

typedef struct {
	NSMutableData *data;
	IOUSBHostIsochronousTransaction tx[MAX_NP];
	/* playback only, under out_lock: the ring bytes this request carries */
	uint64_t ob;
	int audio;
	uint16_t lens[MAX_NP];
} req_t;

static dispatch_queue_t q;
static IOUSBHostInterface *iface;
static IOUSBHostPipe *cmd_in, *cmd_out, *iso_in, *iso_out;
static req_t in_req[MAX_NT], out_req[MAX_NT];
static int NP = 8, NT_IN = 8, NT_OUT = 4;      /* rk3h_tune */
static int np, nt_in, nt_out;                  /* values the running stream uses */
static uint32_t in_pkt, out_pkt;
static int rate = 48000, data_alignment, n_streams = 1;
static uint32_t bpp;

static bool wanted, streaming;                 /* wanted: the owner asked for audio */
static _Atomic bool dead;
static uint32_t stream_gen, stop_gen;

static uint8_t in_ring[RING_BYTES] __attribute__((aligned(16)));
static uint8_t out_ring[RING_BYTES] __attribute__((aligned(16)));
static _Atomic uint64_t in_bytes, out_bytes;   /* ring bytes captured / sent since sample 0 */
static struct caiaq_codec codec;

static os_unfair_lock clock_lock = OS_UNFAIR_LOCK_INIT;
static rk3h_clock_t clk;
static bool clock_valid;

static _Atomic uint32_t usb_errors, check_errors, late_frames, early_frames, realigned_frames, restarts, underruns;
static _Atomic int32_t min_in_margin = INT32_MAX, min_out_margin = INT32_MAX;
static _Atomic uint64_t max_delivery, max_ts_gap;
static uint64_t last_ts;
static uint32_t stat_ticks, errors_seen, late_seen, early_seen, realigned_seen;

static void restart_later(void);

/* ---- clock ------------------------------------------------------------ */

static double nominal_tpf(void)
{
	mach_timebase_info_data_t tb;
	mach_timebase_info(&tb);
	return 1e9 / rate * tb.denom / tb.numer;
}

rk3h_clock_t rk3h_clock(void)
{
	os_unfair_lock_lock(&clock_lock);
	rk3h_clock_t c = clk;
	os_unfair_lock_unlock(&clock_lock);
	return c;
}

/* Delay-locked loop: turns jittery completion times into a steady sample clock.
 * s = frames captured so far, t = host time of the last captured packet.
 * The RK3 delivers 11-frame packets in bursts, so s alone jitters by a packet. */
#define DLL_BW 1.0   /* Hz; raise it if the clock locks too slowly after a start */
static void clock_update(double s, double t)
{
	double updates_per_sec = 8000.0 / np;
	const double w = 2 * M_PI * DLL_BW / updates_per_sec, b = M_SQRT2 * w, c = w * w;
	os_unfair_lock_lock(&clock_lock);
	double pred = clk.anchor_host + (s - clk.anchor_sample) * clk.ticks_per_frame;
	double e = t - pred;
	clk.anchor_host = pred + b * e;
	clk.anchor_sample = s;
	clk.ticks_per_frame += c * e / (rate / updates_per_sec);
	os_unfair_lock_unlock(&clock_lock);
}

/* ---- isochronous streaming (on q) ------------------------------------- */

/*
 * Pacing follows the Linux snd-usb-caiaq driver (sound/usb/caiaq/audio.c,
 * read_completed): every capture request that completes is answered with one
 * playback request of the same packet layout. The device clocks both streams,
 * so playback takes exactly as many ring bytes as capture delivered, and the
 * playback position stays a fixed distance ahead of the capture position by
 * construction. A request is encoded from the ring when it is queued and again
 * by rk3h_write_output (late fill, below).
 *
 * Linux answers from interrupt context, so it needs no queue. Here the handler
 * can run late, so nt_out requests are kept in flight: nt_out - 1 are sent
 * ahead when capture starts. After a stall longer than that, a burst of capture
 * completions would queue a burst of playback requests and every later frame
 * would go out that much late, for good; requests beyond the nominal depth are
 * dropped instead (their audio belongs to slots the device already played as a
 * gap). A depth that stays off nominal by the wire estimate is trimmed slowly.
 */

/*
 * Late fill, after the vendor's kernel driver, which queued playback requests
 * that pointed into the output ring and let Core Audio write the samples
 * afterwards. A request's buffer is the memory the USB controller transmits
 * from, so it can be rewritten until its packets go out. Requests are queued
 * nt_out deep, and rk3h_write_output re-encodes the queued packets its frames
 * fall into. Queue depth then covers stalls of this queue without adding
 * latency: the output safety offset only has to cover the IO thread.
 *
 * Checked on the device, which sets bit 7 of its capture check bytes while
 * playback check bytes are wrong: requests queued with wrong check bytes drew
 * that flag on every request, and none once the late write corrected them. The
 * flag appeared when writes landed about 13 frames (48 kHz) behind the wire
 * estimate below, which is the WIRE_GUARD_US allowance.
 */
static void submit_in(req_t *r);
static os_unfair_lock out_lock = OS_UNFAIR_LOCK_INIT;   /* out_ring, out_bytes, the playback requests, the wire anchor */
static bool out_busy[MAX_NT];
static int out_fifo[MAX_NT], fifo_head, fifo_n;         /* playback slots in the order sent */
static uint64_t wire_ob, wire_host;                     /* ring bytes through the last completed request, and when */
static int out_inflight, check_run;
static bool primed;
static int settle, settle_total;                        /* clean capture requests still to discard; requests seen while settling */
static _Atomic bool settling;
#define DEPTH_TRIM_RUN 256     /* capture completions the queue depth is averaged over */

static void zero_out(int start, int len)
{
	if (start + len <= RING_BYTES) {
		memset(out_ring + start, 0, len);
	} else {
		memset(out_ring + start, 0, RING_BYTES - start);
		memset(out_ring, 0, start + len - RING_BYTES);
	}
}

/* Ring bytes a playback packet of `len` wire bytes carries: 3 of every 4. */
static int audio_bytes(int len) { return len - (len + 1) / 4; }

/* Build a playback request's wire packets from the ring (or silence): those
 * that carry ring bytes in [lo, hi), in the units of out_bytes. Returns the ring
 * bytes the whole request carries. Under out_lock. */
static int encode_req(req_t *r, bool silent, int64_t lo, int64_t hi)
{
	uint8_t *buf = r->data.mutableBytes;
	int audio = 0;
	for (int i = 0; i < np; i++) {
		int len = r->lens[i], n = audio_bytes(len);
		int64_t at = (int64_t)r->ob + audio;
		if (len && silent) {
			caiaq_playback_mode2(&codec, buf, len, NULL, NULL, 0);
		} else if (len && at < hi && lo < at + n) {
			int pos = (int)((at + OUT_PHASE) % RING_BYTES);
			caiaq_playback_mode2(&codec, buf, len, out_ring, &pos, RING_BYTES);
		}
		if (!silent) audio += n;
		buf += len;
	}
	return audio;
}

static void on_out(int slot, IOReturn st, uint64_t ts, uint32_t gen)
{
	if (!streaming || gen != stream_gen) return;   /* our own aborts end here */
	req_t *r = &out_req[slot];
	os_unfair_lock_lock(&out_lock);
	if (fifo_n) { fifo_head = (fifo_head + 1) % MAX_NT; fifo_n--; }   /* a pipe completes in order */
	if (r->audio) {
		/* a slot Core Audio does not refill plays silence the next time round */
		zero_out((int)((r->ob + OUT_PHASE) % RING_BYTES), r->audio);
		wire_ob = r->ob + r->audio;
		wire_host = ts ? ts : mach_absolute_time();
	}
	out_busy[slot] = false;
	out_inflight--;
	os_unfair_lock_unlock(&out_lock);
	if (st == kIOReturnAborted) { restart_later(); return; }
	if (st != kIOReturnSuccess) usb_errors++;
}

/* Send one playback request with the given per-microframe packet sizes. With
 * `silent` it carries silence and takes nothing from the ring. */
static void send_out(const uint16_t *lens, bool silent)
{
	int slot = 0;
	while (slot < nt_out + 4 && out_busy[slot]) slot++;
	if (slot == nt_out + 4) { usb_errors++; return; }     /* cannot happen while the depth rule holds */
	req_t *r = &out_req[slot];
	uint32_t off = 0;
	for (int i = 0; i < np; i++) {
		uint32_t len = lens[i] > out_pkt ? out_pkt : lens[i];
		r->lens[i] = (uint16_t)len;
		r->tx[i] = (IOUSBHostIsochronousTransaction){ .requestCount = len, .offset = off };
		off += len;
	}
	os_unfair_lock_lock(&out_lock);
	r->ob = out_bytes;
	r->audio = 0;
	int audio = encode_req(r, silent, INT64_MIN, INT64_MAX);
	if (!silent) {
		r->audio = audio;
		out_bytes = r->ob + audio;
	}
	out_fifo[(fifo_head + fifo_n++) % MAX_NT] = slot;
	out_busy[slot] = true;
	out_inflight++;
	os_unfair_lock_unlock(&out_lock);

	uint32_t gen = stream_gen;
	int last = np - 1;
	NSError *err;
	if (![iso_out enqueueIORequestWithData:r->data transactionList:r->tx transactionListCount:np
			      firstFrameNumber:0 options:IOUSBHostIsochronousTransferOptionsNone error:&err
			     completionHandler:^(IOReturn st, IOUSBHostIsochronousTransaction *l) {
				     on_out(slot, st, l[last].timeStamp, gen); }]) {
		usb_errors++;
		LOG("playback enqueue failed: %{public}s", err.description.UTF8String);
		restart_later();                          /* the restart clears the request table */
	}
}

/* Queued playback audio in milliseconds by the wire estimate, averaged over
 * DEPTH_TRIM_RUN capture completions, measured right after a send. It should
 * be nt_out - 1 requests. Unlike the count of requests in flight it does not
 * depend on the order in which completions happen to run, so the slow trim
 * goes by it: a count that sat one off for a while used to cost a request of
 * audio although the queue was as long as it should be. */
static double depth_sum, depth_ms;
static int depth_n, depth_skip, depth_trim;   /* depth_trim: +1 drop a request, -1 add a silent one */
static void note_depth(void)
{
	if (depth_skip) { depth_skip--; return; }     /* a start or a trim is still working through the queue */
	double tpf = rk3h_clock().ticks_per_frame;
	os_unfair_lock_lock(&out_lock);
	if (wire_host) {
		double w = wire_ob + (double)(int64_t)(mach_absolute_time() - wire_host) / tpf * BPF;
		depth_sum += ((double)out_bytes - w) / BPF * 1000.0 / rate;
		depth_n++;
	}
	os_unfair_lock_unlock(&out_lock);
	if (depth_n < DEPTH_TRIM_RUN) return;
	double req_ms = np / 8.0, off = (depth_ms = depth_sum / depth_n) - (nt_out - 1) * req_ms;
	depth_sum = 0;
	depth_n = 0;
	depth_trim = off > 0.75 * req_ms ? 1 : off < -0.75 * req_ms ? -1 : 0;
	if (depth_trim) depth_skip = DEPTH_TRIM_RUN;
	if (depth_trim)
		LOG("playback queue is %.2f ms deep by the wire estimate, %d requests in flight, playback %lld frames ahead of capture: trimming",
		    depth_ms, out_inflight, (long long)(out_bytes / BPF) - (long long)(in_bytes / BPF));
}

/* Answer one completed capture request (packet sizes in lens). */
static void pace_playback(const uint16_t *lens)
{
	if (!primed) {
		primed = true;
		for (int k = out_inflight; k < nt_out - 1; k++) send_out(lens, false);
	}
	int trim = depth_trim;
	depth_trim = 0;
	if (out_inflight >= nt_out + 2 || trim > 0) {          /* a burst after a stall, or too deep on average */
		int audio = 0;
		for (int i = 0; i < np; i++) audio += audio_bytes(lens[i] > out_pkt ? (int)out_pkt : lens[i]);
		os_unfair_lock_lock(&out_lock);
		zero_out((int)((out_bytes + OUT_PHASE) % RING_BYTES), audio);
		out_bytes += audio;
		os_unfair_lock_unlock(&out_lock);
		realigned_frames += audio / BPF;
		return;
	}
	send_out(lens, false);
	note_depth();
	if (trim < 0) {                                        /* too shallow on average */
		send_out(lens, true);
		realigned_frames += rate * np / 8000;
	}
}

/* Health line: only when something audible went wrong in the last two seconds. */
static void health_tick(void)
{
	if (++stat_ticks < 16000u / np)
		return;
	stat_ticks = 0;
	uint32_t e = usb_errors, l = late_frames, y = early_frames, k = realigned_frames;
	if (e != errors_seen || l != late_seen || y != early_seen || k != realigned_seen)
		LOG("audio glitch: %u USB errors, %u output frames written late, %u input frames read early, "
		    "%u output frames dropped or held to keep the playback queue at its depth",
		    e - errors_seen, l - late_seen, y - early_seen, k - realigned_seen);
	errors_seen = e; late_seen = l; early_seen = y; realigned_seen = k;
}

/* Sample time is continuous across starts: the stream picks up at the sample
 * the clock has reached at `host`. Playback runs `lead` frames ahead of capture,
 * the audio of the requests queued in front of the next one. */
static void anchor_stream(double host, int lead)
{
	os_unfair_lock_lock(&clock_lock);
	if (!clock_valid) clk = (rk3h_clock_t){ host, 0, nominal_tpf() };
	double s0 = clk.anchor_sample + (host - clk.anchor_host) / clk.ticks_per_frame;
	if (s0 < clk.anchor_sample) s0 = clk.anchor_sample;
	clk.anchor_host = host;
	clk.anchor_sample = s0 = floor(s0);
	clock_valid = true;
	os_unfair_lock_unlock(&clock_lock);
	os_unfair_lock_lock(&out_lock);
	in_bytes = (uint64_t)s0 * BPF;
	out_bytes = ((uint64_t)s0 + lead) * BPF;
	wire_host = 0;
	os_unfair_lock_unlock(&out_lock);
}

static void on_in(req_t *r, IOReturn st, uint32_t gen)
{
	if (!streaming || gen != stream_gen) return;   /* our own aborts end here */
	if (st == kIOReturnAborted) { restart_later(); return; }
	uint64_t ts = r->tx[np - 1].timeStamp;
	uint16_t lens[MAX_NP];
	bool data = false, bad_check = false, underrun = false;
	if (settle) {
		/* Settling: every packet is answered with silence at the full queue depth
		 * and nothing reaches the ring. Requests queued before the device accepted
		 * the audio parameters come back empty and do not count. The check bytes
		 * are still read: after a rate change the stream can come up misaligned,
		 * and only a restart cures that, so it happens here, before any of it is
		 * heard. The window ends after SETTLE_MS of clean packets. */
		for (int i = 0; i < np; i++) {
			IOUSBHostIsochronousTransaction *t = &r->tx[i];
			bool ok = t->status == kIOReturnSuccess || t->status == kIOReturnUnderrun;
			lens[i] = ok ? (uint16_t)t->completeCount : 0;
			if (!lens[i]) continue;
			data = true;
			caiaq_capture_mode2(&codec, (const uint8_t *)r->data.bytes + t->offset, lens[i], NULL, NULL, 0);
			if (codec.input_panic) { bad_check = true; codec.input_panic = 0; }
			if (codec.output_panic) { underrun = true; codec.output_panic = 0; }
		}
		if (bad_check || underrun) settle = SETTLE_MS * 8 / np;
		/* 16 misaligned requests in a row, or a second without a clean window */
		check_run = bad_check ? check_run + 1 : data ? 0 : check_run;
		if (check_run >= 16 || ++settle_total > 8000 / np) { check_run = 0; restart_later(); return; }
		if (data) {
			primed = true;
			while (out_inflight < nt_out) send_out(lens, true);   /* silence costs nothing: keep the depth exact */
			if (!bad_check && !underrun && --settle == 0) {
				anchor_stream((double)(ts ? ts : mach_absolute_time()), (nt_out - 1) * rate * np / 8000);
				caiaq_codec_reset(&codec);
				settling = false;
			}
		}
		submit_in(r);
		return;
	}
	if (st != kIOReturnSuccess && st != kIOReturnUnderrun) usb_errors++;
	const uint8_t *buf = r->data.bytes;
	uint64_t ib = in_bytes;
	for (int i = 0; i < np; i++) {
		IOUSBHostIsochronousTransaction *t = &r->tx[i];
		bool ok = t->status == kIOReturnSuccess || t->status == kIOReturnUnderrun;  /* short packets are normal */
		uint32_t len = ok ? t->completeCount : 0;
		if (!ok) usb_errors++;
		if (len) {
			data = true;
			int start = (int)((ib + IN_PHASE) % RING_BYTES), pos = start;
			caiaq_capture_mode2(&codec, buf + t->offset, (int)len, in_ring, &pos, RING_BYTES);
			ib += (pos - start + RING_BYTES) % RING_BYTES;
			if (codec.input_panic) { check_errors++; bad_check = true; codec.input_panic = 0; }
			if (codec.output_panic) { underrun = true; codec.output_panic = 0; }
		}
		lens[i] = (uint16_t)len;
	}
	in_bytes = ib;
	if (ts) {                                  /* how long the completion took to reach us */
		uint64_t d = mach_absolute_time() - ts;
		if (d > max_delivery) max_delivery = d;
		if (last_ts && ts - last_ts > max_ts_gap) max_ts_gap = ts - last_ts;
		last_ts = ts;
	}
	clock_update((double)(ib / BPF), (double)(ts ? ts : mach_absolute_time()));
	health_tick();

	/* Check bytes that stay wrong mean the byte stream lost its alignment. Linux
	 * reports an xrun and ALSA restarts the stream; do the same. */
	check_run = bad_check ? check_run + 1 : 0;
	if (check_run >= 50) { check_run = 0; LOG("capture check bytes keep failing"); restart_later(); return; }

	/* Bit 7 of a capture check byte: the device found playback check bytes out
	 * of place, so the playback stream lost its alignment. The vendor driver
	 * restarts the stream on it. */
	if (underrun) {
		underruns++;
		LOG("the device reported misaligned playback");
		restart_later();
		return;
	}

	if (data) pace_playback(lens);
	submit_in(r);
}

static void submit_in(req_t *r)
{
	uint32_t gen = stream_gen;
	for (int i = 0; i < np; i++)
		r->tx[i] = (IOUSBHostIsochronousTransaction){ .requestCount = in_pkt, .offset = i * in_pkt };
	NSError *err;
	if (![iso_in enqueueIORequestWithData:r->data transactionList:r->tx transactionListCount:np
			     firstFrameNumber:0 options:IOUSBHostIsochronousTransferOptionsNone error:&err
			    completionHandler:^(IOReturn st, IOUSBHostIsochronousTransaction *l) {
				    (void)l; on_in(r, st, gen); }]) {
		usb_errors++;
		LOG("capture enqueue failed: %{public}s", err.description.UTF8String);
		restart_later();
	}
}

static void stop_streaming(void)
{
	if (!streaming) return;
	streaming = false;
	[iso_in abortWithOption:IOUSBHostAbortOptionSynchronous error:nil];
	[iso_out abortWithOption:IOUSBHostAbortOptionSynchronous error:nil];
	os_unfair_lock_lock(&out_lock);
	fifo_n = 0;                               /* the IO thread must not touch these requests again */
	os_unfair_lock_unlock(&out_lock);
	LOG("streaming stopped");
}

static bool start_streaming(void)
{
	if (streaming) return true;
	if (!iface || dead) return false;
	stream_gen++;
	np = NP; nt_in = NT_IN; nt_out = NT_OUT;

	settle = SETTLE_MS * 8 / np;
	settle_total = 0;
	settling = settle > 0;
	os_unfair_lock_lock(&out_lock);
	memset(out_ring, 0, sizeof out_ring);     /* nothing written for the old position may play at the new one */
	memset(out_busy, 0, sizeof out_busy);
	fifo_head = fifo_n = out_inflight = 0;
	os_unfair_lock_unlock(&out_lock);
	anchor_stream((double)mach_absolute_time(), 0);   /* a clock for Core Audio while the stream settles */

	stat_ticks = 0; last_ts = 0;
	primed = false; check_run = 0;
	depth_sum = 0; depth_n = depth_trim = 0; depth_skip = DEPTH_TRIM_RUN;
	errors_seen = usb_errors; late_seen = late_frames; early_seen = early_frames; realigned_seen = realigned_frames;
	caiaq_codec_reset(&codec);

	streaming = true;
	for (int i = 0; i < nt_in; i++) {
		in_req[i].data = [iface ioDataWithCapacity:np * in_pkt error:nil];   /* buffers belong to this interface handle */
		if (!in_req[i].data) { LOG("cannot allocate USB buffers"); stop_streaming(); return false; }
		submit_in(&in_req[i]);
	}
	/* Playback starts when the first capture data arrives (pace_playback). */
	for (int i = 0; i < nt_out + 4; i++) {
		out_req[i].data = [iface ioDataWithCapacity:np * out_pkt error:nil];
		if (!out_req[i].data) { LOG("cannot allocate USB buffers"); stop_streaming(); return false; }
	}
	LOG("streaming started at sample %llu (rate %d, %u bytes per packet, %.2f ms requests, %d in + %d out in flight)",
	    in_bytes / BPF, rate, bpp, np / 8.0, nt_in, nt_out);
	return true;
}

/* ---- control channel: EP 0x01 out / EP 0x81 in (on q) ------------------ */

static uint32_t ctl_gen;                 /* bumped on close, so old completions stop */
static bool ctl_up;
static int ctl_failures;
static int midi_fd = -1;
static dispatch_source_t led_src, midi_out_src;
static bool led_busy;
static dispatch_semaphore_t params_sem;
static _Atomic int params_answer;

static void ctl_recover(void);

/* One command or display frame to EP 0x01. `done` may be nil. */
static void ctl_write(const uint8_t *bytes, size_t len, void (^done)(IOReturn))
{
	NSMutableData *d = [iface ioDataWithCapacity:len error:nil];   /* fixed length: exactly the message */
	if (!d) { if (done) done(kIOReturnNoMemory); return; }
	memcpy(d.mutableBytes, bytes, len);
	if (![cmd_out enqueueIORequestWithData:d completionTimeout:1.0 error:nil
			     completionHandler:^(IOReturn st, NSUInteger n) { (void)n; if (done) done(st); }])
		if (done) done(kIOReturnError);
}

static void ctl_read(NSMutableData *buf)
{
	if (!buf || !ctl_up) return;
	uint32_t gen = ctl_gen;
	if (![cmd_in enqueueIORequestWithData:buf completionTimeout:0 error:nil
			    completionHandler:^(IOReturn st, NSUInteger n) {
		if (gen != ctl_gen || !ctl_up) return;      /* closed or reopened meanwhile */
		if (st == kIOReturnSuccess && n > 0) {
			const uint8_t *b = buf.bytes;
			ctl_failures = 0;
			if (b[0] == CMD_AUDIO_PARAMS) {
				params_answer = n >= 2 ? b[1] : 0;
				dispatch_semaphore_signal(params_sem);
			}
			/* Foot switch and pedal reports go to the MIDI helper as they are. */
			if (midi_fd >= 0) send(midi_fd, b, n, 0);
		}
		if (st == kIOReturnSuccess || st == kIOReturnTimeout || st == kIOReturnUnderrun)
			ctl_read(buf);
		else if (st != kIOReturnAborted)
			ctl_recover();
	}])
		ctl_recover();
}

/* A bulk error other than a timeout halts the endpoint. Clearing the stall also
 * aborts the reads still queued, so a fresh set follows. Each try waits 100 ms
 * longer; after five tries without a good read the device is declared dead and
 * the owner reopens it. */
static void ctl_recover(void)
{
	static bool scheduled;
	if (scheduled || !ctl_up) return;
	scheduled = true;
	uint32_t gen = ctl_gen;
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, ++ctl_failures * (int64_t)NSEC_PER_SEC / 10), q, ^{
		scheduled = false;
		if (gen != ctl_gen || !ctl_up) return;
		NSError *err;
		if (ctl_failures > 5 || ![cmd_in clearStallWithError:&err]) {
			LOG("control reads keep failing; giving the device up: %{public}s", err.description.UTF8String);
			dead = true;
			stop_streaming();
			return;
		}
		for (int i = 0; i < CTL_READS; i++) ctl_read([iface ioDataWithCapacity:64 error:nil]);
	});
}

/* The display is four 7-segment digits: control_state bytes 0..3, segments a..g
 * in bits 0..6. The firmware ignores short frames, so always send 64 bytes. */
static void display(uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3)
{
	uint8_t f[64] = { CMD_WRITE_IO, d0, d1, d2, d3 };
	ctl_write(f, sizeof f, nil);
}

static void show_boot_sequence(void)
{
	static const uint8_t seg[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };
	uint8_t d[4] = { 0 };
	int khz = rate / 1000, n = 0, digs[4];
	for (; khz > 0 && n < 4; khz /= 10) digs[n++] = khz % 10;
	for (int i = 0; i < n; i++) d[i] = seg[digs[n - 1 - i]];
	uint8_t r0 = d[0], r1 = d[1], r2 = d[2], r3 = d[3];
	uint32_t gen = ctl_gen;
	/* The rate flashes twice, then "Con" stays. */
	for (int step = 0; step < 4; step++)
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, step * 90 * (int64_t)NSEC_PER_MSEC), q, ^{
			if (gen != ctl_gen || !ctl_up) return;
			if (step == 0 || step == 2) display(r0, r1, r2, r3);
			else if (step == 1) display(0, 0, 0, 0);
			else display(0x39, 0x5C, 0x54, 0);      /* C o n */
		});
}

static int udp_socket(int port, bool listen_side)
{
	int fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (fd < 0) return -1;
	struct sockaddr_in a = { .sin_len = sizeof a, .sin_family = AF_INET, .sin_port = htons(port),
				 .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };   /* 127.0.0.1 only */
	int yes = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
	int rc = listen_side ? bind(fd, (struct sockaddr *)&a, sizeof a)
			     : connect(fd, (struct sockaddr *)&a, sizeof a);
	if (rc != 0) { close(fd); return -1; }
	return fd;
}

/* Call `on` on q for every datagram that arrives on a loopback port. */
static dispatch_source_t udp_listen(int port, void (^on)(const uint8_t *, size_t))
{
	int fd = udp_socket(port, true);
	if (fd < 0) return nil;
	dispatch_source_t src = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, fd, 0, q);
	dispatch_source_set_event_handler(src, ^{
		uint8_t buf[64];
		ssize_t n = recv(fd, buf, sizeof buf, 0);
		if (n > 0 && ctl_up) on(buf, (size_t)n);
	});
	dispatch_source_set_cancel_handler(src, ^{ close(fd); });
	dispatch_resume(src);
	return src;
}

static void control_start(void)
{
	ctl_up = true;
	ctl_failures = 0;
	midi_fd = udp_socket(RK3_MIDI_UDP_PORT, false);
	if (midi_fd < 0) LOG("cannot reach the MIDI helper port; foot controls are off this session");
	for (int i = 0; i < CTL_READS; i++) ctl_read([iface ioDataWithCapacity:64 error:nil]);

	/* Auto-report switches and pedals (Linux snd_usb_caiaq_set_auto_msg: digital 1, analog 10, erp 0). */
	ctl_write((uint8_t[]){ CMD_AUTO_MSG, 1, 10, 0 }, 4, ^(IOReturn st) {
		if (st != kIOReturnSuccess) LOG("AUTO_MSG failed 0x%08x; foot controls will not report", st);
	});
	show_boot_sequence();

	/* Display and LED frames from the MIDI helper and tools/rk3led. A datagram is a
	 * control_state buffer; it goes out as one WRITE_IO. Dropped while one is in flight. */
	led_src = udp_listen(RK3_LED_UDP_PORT, ^(const uint8_t *buf, size_t n) {
		uint8_t f[64] = { CMD_WRITE_IO };
		if (led_busy) return;
		memcpy(f + 1, buf, n > 63 ? 63 : n);
		led_busy = true;
		ctl_write(f, sizeof f, ^(IOReturn st) { (void)st; led_busy = false; });
	});
	if (!led_src) LOG("cannot bind the LED port; display control is off this session");

	/* Bytes for the MIDI OUT jack, from the MIDI helper. A datagram is raw MIDI;
	 * it goes out as one MIDI_WRITE: command, port, length, data. The pipe keeps
	 * them in order.
	 * ponytail: no flow control. The jack drains 3125 bytes a second, so a long
	 * SysEx dump can overrun the device. Pace on the MIDI_WRITE replies if that matters. */
	midi_out_src = udp_listen(RK3_MIDI_OUT_UDP_PORT, ^(const uint8_t *buf, size_t n) {
		uint8_t f[64] = { CMD_MIDI_WRITE, 0, (uint8_t)(n > 61 ? 61 : n) };
		memcpy(f + 3, buf, f[2]);
		ctl_write(f, 3 + f[2], nil);
	});
	if (!midi_out_src) LOG("cannot bind the MIDI out port; the MIDI OUT jack is off this session");
}

/* ---- device open / close ---------------------------------------------- */

static void ensure_queue(void)
{
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		/*
		 * Completions must run within a fraction of a millisecond of their packet:
		 * every millisecond they are late is a millisecond of safety offset. On an
		 * ordinary user-interactive queue they ran 2 to 20 ms late several times a
		 * minute; on a workloop with a fixed scheduler priority the worst case
		 * measured was 0.27 ms. dispatch_workloop_set_scheduler_priority is
		 * libdispatch SPI, so look it up at run time and fall back to the plain
		 * queue if it is gone.
		 */
		void (*set_pri)(dispatch_workloop_t, int, uint64_t) =
			dlsym(RTLD_DEFAULT, "dispatch_workloop_set_scheduler_priority");
		if (set_pri) {
			dispatch_workloop_t wl = dispatch_workloop_create_inactive("rk3.usb.workloop");
			set_pri(wl, 63, 1 /* DISPATCH_WORKLOOP_FIXED_PRIORITY */);
			dispatch_activate(wl);
			q = dispatch_queue_create_with_target("rk3.usb", DISPATCH_QUEUE_SERIAL, wl);   /* a workloop takes no dispatch_sync itself */
		} else {
			LOG("no fixed-priority workloop on this system; expect late completions");
			q = dispatch_queue_create("rk3.usb", dispatch_queue_attr_make_with_qos_class(
					DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, -1));
		}
		params_sem = dispatch_semaphore_create(0);
	});
}

static io_service_t find_interface(void)
{
	CFMutableDictionaryRef m = [IOUSBHostInterface
		createMatchingDictionaryWithVendorID:@VID productID:@PID bcdDevice:nil interfaceNumber:@0
		configurationValue:@1 interfaceClass:nil interfaceSubclass:nil interfaceProtocol:nil
		speed:nil productIDArray:nil];
	return IOServiceGetMatchingService(kIOMainPortDefault, m);   /* consumes m */
}

/* With no owner the RK3 sits unconfigured and interface 0 does not exist yet. */
static io_service_t interface_service(void)
{
	io_service_t s = find_interface();
	if (s) return s;
	CFMutableDictionaryRef m = [IOUSBHostDevice
		createMatchingDictionaryWithVendorID:@VID productID:@PID bcdDevice:nil deviceClass:nil
		deviceSubclass:nil deviceProtocol:nil speed:nil productIDArray:nil];
	io_service_t d = IOServiceGetMatchingService(kIOMainPortDefault, m);
	if (!d) return 0;
	NSError *err;
	IOUSBHostDevice *dev = [[IOUSBHostDevice alloc] initWithIOService:d options:IOUSBHostObjectInitOptionsNone
								    queue:q error:&err interestHandler:nil];
	IOObjectRelease(d);
	if (!dev) return 0;                     /* held by another process */
	if (![dev configureWithValue:1 matchInterfaces:YES error:&err])
		LOG("set configuration: %{public}s", err.description.UTF8String);
	[dev destroy];
	for (int i = 0; i < 100 && !(s = find_interface()); i++) usleep(10000);
	return s;
}

/* Synchronous, before the async reads start. If the previous owner exited with
 * a read pending on EP 0x81 the data toggle is stale and the first reply is
 * lost, so resync the pipe and retry. */
static bool device_info(void)
{
	for (int attempt = 0; attempt < 3; attempt++) {
		[cmd_in clearStallWithError:nil];
		NSMutableData *w = [NSMutableData dataWithBytes:(uint8_t[]){ CMD_GET_DEVICE_INFO } length:1];
		if (![cmd_out sendIORequestWithData:w bytesTransferred:NULL completionTimeout:0.5 error:nil])
			continue;
		for (int i = 0; i < 16; i++) {
			NSMutableData *r = [NSMutableData dataWithLength:64];
			NSUInteger n = 0;
			if (![cmd_in sendIORequestWithData:r bytesTransferred:&n completionTimeout:0.5 error:nil])
				break;
			const uint8_t *b = r.bytes;
			if (n >= 15 && b[0] == CMD_GET_DEVICE_INFO) {
				n_streams = b[9] / 2 ? b[9] / 2 : 1;   /* num_analog_audio_in */
				data_alignment = b[14];
				return true;
			}
		}
	}
	return false;
}

static void set_bpp(void)
{
	/* caiaq_compute_bpp: (frames per microframe + drift tolerance) * wire bytes per sample * channels */
	/* The vendor's drivers use 11 where Linux uses 5. Values from 1 to 11 measured the same. */
	bpp = (rate / 8000 + 5) * (3 + (data_alignment >= 2)) * 2 * n_streams;
	if (bpp > 512) bpp = 512;
}

static bool rate_ok(int r)
{
	return r == 44100 || r == 48000 || r == 88200 || r == 96000 || r == 192000;
}

static void close_locked(void)
{
	wanted = false;
	stop_gen++;
	stop_streaming();
	ctl_up = false;
	ctl_gen++;
	if (led_src) { dispatch_source_cancel(led_src); led_src = nil; }
	if (midi_out_src) { dispatch_source_cancel(midi_out_src); midi_out_src = nil; }
	if (midi_fd >= 0) { close(midi_fd); midi_fd = -1; }
	led_busy = false;
	if (iface) {
		[cmd_in abortWithOption:IOUSBHostAbortOptionSynchronous error:nil];
		[cmd_out abortWithOption:IOUSBHostAbortOptionSynchronous error:nil];
		[iface selectAlternateSetting:0 error:nil];
		[iface destroy];
	}
	iface = nil; cmd_in = cmd_out = iso_in = iso_out = nil;
	for (int i = 0; i < MAX_NT; i++) in_req[i].data = out_req[i].data = nil;
	/* The clock stays as it is: if the device comes back while Core Audio is
	 * still running IO, the next start continues at the sample time the clock
	 * has reached. A stop past the linger and a rate change reset it. */
}

bool rk3h_open(int r)
{
	ensure_queue();
	if (!rate_ok(r)) return false;
	__block bool ok = false;
	dispatch_sync(q, ^{ ok = iface != nil; });
	if (ok) return true;

	io_service_t s = interface_service();
	if (!s) return false;
	NSError *err;
	IOUSBHostInterface *i = [[IOUSBHostInterface alloc] initWithIOService:s options:IOUSBHostObjectInitOptionsNone
			queue:q error:&err interestHandler:^(IOUSBHostObject *o, uint32_t type, void *arg) {
		(void)o; (void)arg;
		if (type == kIOMessageServiceIsTerminated) {       /* unplugged */
			LOG("device removed");
			dead = true;
			stop_streaming();
		}
	}];
	IOObjectRelease(s);
	if (!i) return false;                                      /* held by another process */

	dispatch_sync(q, ^{
		iface = i;
		dead = false;
		rate = r;
		NSError *e;
		ok = [iface selectAlternateSetting:1 error:&e] &&
		     (cmd_out = [iface copyPipeWithAddress:0x01 error:&e]) &&
		     (cmd_in = [iface copyPipeWithAddress:0x81 error:&e]) &&
		     (iso_in = [iface copyPipeWithAddress:0x82 error:&e]) &&
		     (iso_out = [iface copyPipeWithAddress:0x06 error:&e]);
		if (!ok) { LOG("set up the interface: %{public}s", e.description.UTF8String); return; }
		in_pkt = iso_in.originalDescriptors->descriptor.wMaxPacketSize & 0x7ff;
		out_pkt = iso_out.originalDescriptors->descriptor.wMaxPacketSize & 0x7ff;
	});
	if (ok) ok = device_info();                                /* synchronous I/O stays off q */
	dispatch_sync(q, ^{
		if (!ok) { LOG("handshake failed"); close_locked(); return; }
		set_bpp();
		control_start();
		LOG("device open (rate %d, alignment %d, %u bytes per packet)", rate, data_alignment, bpp);
	});
	return ok;
}

void rk3h_close(void)
{
	ensure_queue();
	dispatch_sync(q, ^{ close_locked(); });
}

bool rk3h_dead(void) { return dead; }

void rk3h_tune(int p, int in, int out)
{
	if (p >= 1 && p <= MAX_NP) NP = p;
	if (in >= 1 && in <= MAX_NT) NT_IN = in;
	if (out >= 1 && out <= MAX_NT - 4) NT_OUT = out;
}

/* ---- audio start / stop ------------------------------------------------ */

/* Send AUDIO_PARAMS and wait for the device's answer, which arrives on the
 * control reads. With `stop` it is the form that halts streaming (rate and depth
 * 0xff); the answer to that one does not matter. Call off q. */
static bool send_params(bool stop)
{
	uint8_t code = stop ? 0xff : rate == 44100 ? 0 : rate == 48000 ? 1 : rate == 96000 ? 2 : rate == 192000 ? 3 : 4;
	uint8_t depth = stop ? 0xff : 2;   /* 24 bit */
	for (int attempt = 0; attempt < (stop ? 1 : 4); attempt++) {
		__block bool sent = false;
		dispatch_sync(q, ^{
			if (!iface || dead) return;
			while (dispatch_semaphore_wait(params_sem, DISPATCH_TIME_NOW) == 0) { }   /* drain stale answers */
			params_answer = -1;
			ctl_write((uint8_t[]){ CMD_AUDIO_PARAMS, code, depth, bpp & 0xff, bpp >> 8, 1 }, 6, nil);
			sent = true;
		});
		if (!sent) return false;
		if (dispatch_semaphore_wait(params_sem, dispatch_time(DISPATCH_TIME_NOW, (stop ? 300 : 700) * NSEC_PER_MSEC)) == 0 &&
		    params_answer == 1)
			return true;
	}
	if (!stop) LOG("the device did not accept the audio parameters (answer %d)", (int)params_answer);
	return false;
}

/* The vendor driver's start order: tell the device to stop, queue the capture
 * requests, then send the real parameters. Call off q. */
static bool bring_up(void)
{
	__block bool ok = false;
	send_params(true);
	dispatch_sync(q, ^{ ok = wanted && start_streaming(); });
	if (!ok) return false;
	if (send_params(false)) return true;
	dispatch_sync(q, ^{ stop_streaming(); });
	return false;
}

bool rk3h_audio_start(void)
{
	ensure_queue();
	__block bool running = false, can = false;
	dispatch_sync(q, ^{
		wanted = true;
		stop_gen++;                       /* cancels a pending linger stop */
		running = streaming;
		can = iface && !dead;
		if (!streaming && can)            /* fresh start: do not replay audio from the last session */
			memset(in_ring, 0, sizeof in_ring);
	});
	if (running) return true;
	return can && bring_up();
}

void rk3h_audio_stop(void)
{
	ensure_queue();
	dispatch_sync(q, ^{
		wanted = false;
		uint32_t gen = ++stop_gen;
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, LINGER_SEC * NSEC_PER_SEC), q, ^{
			if (wanted || gen != stop_gen) return;
			stop_streaming();
			os_unfair_lock_lock(&clock_lock);
			clock_valid = false;
			os_unfair_lock_unlock(&clock_lock);
		});
	});
}

bool rk3h_set_rate(int r)
{
	ensure_queue();
	if (!rate_ok(r)) return false;
	dispatch_sync(q, ^{
		stop_streaming();                 /* a lingering stream runs at the old rate */
		rate = r;
		set_bpp();
		os_unfair_lock_lock(&clock_lock);
		clock_valid = false;
		os_unfair_lock_unlock(&clock_lock);
	});
	return true;
}

/* USB stopped streaming under us: a request was aborted that we did not abort (a
 * bus reset, for example) or a pipe refused a request. Restart once per stream,
 * waiting longer after each restart that did not last. Runs on q. */
static void restart_later(void)
{
	static uint32_t scheduled_gen, tries;
	static uint64_t last;
	if (!streaming || scheduled_gen == stream_gen) return;
	uint32_t gen = scheduled_gen = stream_gen;
	uint64_t now = mach_absolute_time();
	if (last && (now - last) / nominal_tpf() > 10.0 * rate) tries = 0;   /* the last one held for 10 s */
	last = now;
	uint32_t wait_ms = 200 * tries;        /* the first one is immediate */
	if (tries < 10) tries++;
	restarts++;
	LOG("USB stopped streaming, restarting in %u ms", wait_ms);
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, wait_ms * NSEC_PER_MSEC), q, ^{
		if (gen != stream_gen || !streaming) return;      /* stopped or restarted meanwhile */
		stop_streaming();
		if (!wanted || dead) return;
		dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{ bring_up(); });
	});
}

/* ---- IO thread: rings at sample times ----------------------------------- */

static void note_min(_Atomic int32_t *min, int64_t v)
{
	int32_t c = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v;
	if (c < *min) *min = c;
}

void rk3h_read_input(double sample_time, float *dst, int nframes)
{
	bool quiet = sample_time < 0 || settling;      /* nothing captured yet, and nothing to count */
	if (quiet) { memset(dst, 0, (size_t)nframes * 2 * sizeof(float)); return; }
	uint64_t s = (uint64_t)sample_time, captured = (in_bytes + IN_PHASE) / BPF;
	note_min(&min_in_margin, (int64_t)captured - (int64_t)(s + nframes));
	for (int i = 0; i < nframes; i++, s++) {
		if (s >= captured) {                  /* not captured yet: silence, never stale ring data */
			dst[i * 2] = dst[i * 2 + 1] = 0;
			early_frames++;
			continue;
		}
		const uint8_t *p = &in_ring[(s & (RK3H_RING - 1)) * BPF];
		int32_t l = (int32_t)((uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8) >> 8;
		int32_t r = (int32_t)((uint32_t)p[3] << 24 | p[4] << 16 | p[5] << 8) >> 8;
		dst[i * 2] = l / 8388608.0f;
		dst[i * 2 + 1] = r / 8388608.0f;
	}
}

void rk3h_write_output(double sample_time, const float *src, int nframes)
{
	if (sample_time < 0) return;
	uint64_t s = (uint64_t)sample_time;
	double tpf = rk3h_clock().ticks_per_frame;
	os_unfair_lock_lock(&out_lock);
	if (settling) { os_unfair_lock_unlock(&out_lock); return; }   /* the playback position is not set yet */
	/* Ring bytes that are out of reach: on the wire by the estimate from the last
	 * playback completion. Before the first completion, everything queued. */
	uint64_t gone = out_bytes;
	if (wire_host) {
		double w = wire_ob + ((double)(int64_t)(mach_absolute_time() - wire_host) / tpf + WIRE_GUARD_US * 1e-6 * rate) * BPF;
		if (w < gone) gone = (uint64_t)w;
	}
	uint64_t first = (gone + OUT_PHASE + BPF - 1) / BPF;      /* frames below this have a byte out of reach */
	if (wire_host) note_min(&min_out_margin, (int64_t)s - (int64_t)first);
	uint64_t end = s + nframes;
	for (int i = 0; i < nframes; i++, s++) {
		if (s < first) { late_frames += wire_host != 0; continue; }   /* no wire estimate yet: not counted */
		if (s >= first + RK3H_RING - 64 - MAX_NT * rate / 1000)
			continue;                                 /* a full ring ahead: would overwrite unsent audio */
		uint8_t *p = &out_ring[(s & (RK3H_RING - 1)) * BPF];
		for (int c = 0; c < 2; c++) {
			float f = src[i * 2 + c];
			f = f > 1.0f ? 1.0f : f < -1.0f ? -1.0f : f;
			int32_t v = (int32_t)(f * 8388607.0f);
			p[c * 3] = (uint8_t)(v >> 16); p[c * 3 + 1] = (uint8_t)(v >> 8); p[c * 3 + 2] = (uint8_t)v;
		}
	}
	if (end > first) {
		/* the frames just written, as ring bytes in the units of out_bytes */
		int64_t lo = (int64_t)(first > end - nframes ? first : end - nframes) * BPF - OUT_PHASE;
		int64_t hi = (int64_t)end * BPF - OUT_PHASE;
		for (int k = 0; k < fifo_n; k++) {
			req_t *r = &out_req[out_fifo[(fifo_head + k) % MAX_NT]];
			if (r->audio && (int64_t)r->ob < hi && lo < (int64_t)(r->ob + r->audio))
				encode_req(r, false, lo, hi);
		}
	}
	os_unfair_lock_unlock(&out_lock);
}

void rk3h_get_stats(struct rk3h_stats *o, bool reset_minima)
{
	o->usb_errors = usb_errors; o->check_errors = check_errors;
	o->late_frames = late_frames; o->early_frames = early_frames; o->restarts = restarts;
	o->realigned_frames = realigned_frames; o->underruns = underruns; o->depth_ms = depth_ms;
	o->min_in_margin = min_in_margin; o->min_out_margin = min_out_margin;
	o->lead = (int64_t)(out_bytes / BPF) - (int64_t)(in_bytes / BPF);
	o->ticks_per_frame = rk3h_clock().ticks_per_frame;
	o->max_delivery_ticks = max_delivery; o->max_ts_gap_ticks = max_ts_gap;
	if (reset_minima) { min_in_margin = INT32_MAX; min_out_margin = INT32_MAX; max_delivery = 0; max_ts_gap = 0; }
}
