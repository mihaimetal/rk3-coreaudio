/*
 * hosttest: drive rk3_host.m the way the Core Audio plug-in will, without
 * coreaudiod: a thread wakes once per IO buffer, reads input at
 * (now - safety_in - buffer) and writes output at (now + safety_out), where
 * "now" comes from the engine's clock. Prints, once per second, the margins
 * those safety offsets left, so they can be set from measurement.
 *
 *   ./build/hosttest [seconds] [--monitor | --tone] [--buf N] [--safety-in N]
 *                    [--safety-out N] [--np N] [--in N] [--out N] [--rate HZ]
 *                    [--restart]
 *
 *     --monitor      copy input to output (play a guitar through it)
 *     --tone         play a 440 Hz tone
 *     --restart      stop and start audio every 5 seconds (linger and restart paths)
 *
 * With --tone and a cable from an output to an input, "tone" is the level of
 * 440 Hz in the input.
 *
 * The installed driver owns the device: sudo make uninstall-driver first.
 * Monitoring path = buffer + safety_in + safety_out + the converters.
 */
#import <Foundation/Foundation.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <mach/mach_init.h>
#include <mach/thread_act.h>
#include <math.h>
#include <pthread.h>
#include "../rk3_host.h"

static int buf_frames = 64, safety_in = 312, safety_out = 72, mode;   /* mode: 0 silence, 1 monitor, 2 tone */
static _Atomic bool run_io = true;
static float in_peak;
static double tone_re, tone_im, tone_n;       /* 440 Hz correlation of input 1 */
static double rate_hz = 48000;

static void *io_thread(void *arg)
{
	(void)arg;
	mach_timebase_info_data_t tb;
	mach_timebase_info(&tb);
	double ticks_per_ms = 1e6 * tb.denom / tb.numer;
	thread_time_constraint_policy_data_t pol = { 0, (uint32_t)(0.3 * ticks_per_ms), (uint32_t)(1.0 * ticks_per_ms), 1 };
	thread_policy_set(mach_thread_self(), THREAD_TIME_CONSTRAINT_POLICY, (thread_policy_t)&pol,
			  THREAD_TIME_CONSTRAINT_POLICY_COUNT);

	float in[4096 * 2], out[4096 * 2];
	rk3h_clock_t c = rk3h_clock();
	/* IO cycles sit on a grid of buffer-sized steps in sample time, like the HAL's. */
	double cycle = ceil((c.anchor_sample + (mach_absolute_time() - c.anchor_host) / c.ticks_per_frame) / buf_frames) + 1;
	double phase = 0;
	while (run_io) {
		c = rk3h_clock();
		double wake_sample = cycle * buf_frames;
		double now_sample = c.anchor_sample + (mach_absolute_time() - c.anchor_host) / c.ticks_per_frame;
		if (fabs(wake_sample - now_sample) > 4800) {   /* the clock restarted (a stop past the linger) */
			cycle = ceil(now_sample / buf_frames) + 1;
			continue;
		}
		uint64_t wake_host = (uint64_t)(c.anchor_host + (wake_sample - c.anchor_sample) * c.ticks_per_frame);
		mach_wait_until(wake_host);

		rk3h_read_input(wake_sample - safety_in - buf_frames, in, buf_frames);
		for (int i = 0; i < buf_frames * 2; i++) if (fabsf(in[i]) > in_peak) in_peak = fabsf(in[i]);
		for (int i = 0; i < buf_frames; i++) {
			double a = 2 * M_PI * 440 * (cycle * buf_frames + i) / rate_hz;
			float v = fabsf(in[i * 2]) > fabsf(in[i * 2 + 1]) ? in[i * 2] : in[i * 2 + 1];
			tone_re += v * cos(a); tone_im += v * sin(a); tone_n++;
		}
		for (int i = 0; i < buf_frames; i++) {
			float t = 0.25f * sinf((float)phase);
			phase += 2 * M_PI * 440 / rate_hz;
			out[i * 2] = mode == 1 ? in[i * 2] : mode == 2 ? t : 0;
			out[i * 2 + 1] = mode == 1 ? in[i * 2 + 1] : mode == 2 ? t : 0;
		}
		rk3h_write_output(wake_sample + safety_out, out, buf_frames);
		cycle += 1;
	}
	return NULL;
}

int main(int argc, char **argv)
{
	@autoreleasepool {
		double seconds = 10;
		int np = 8, nin = 16, nout = 16, restart = 0, rate = 48000;
		for (int i = 1; i < argc; i++) {
			#define OPT(name, var) (!strcmp(argv[i], name) && i + 1 < argc) var = atoi(argv[++i])
			if (!strcmp(argv[i], "--monitor")) mode = 1;
			else if (!strcmp(argv[i], "--tone")) mode = 2;
			else if (!strcmp(argv[i], "--restart")) restart = 1;
			else if OPT("--buf", buf_frames);
			else if OPT("--safety-in", safety_in);
			else if OPT("--safety-out", safety_out);
			else if OPT("--rate", rate);
			else if OPT("--np", np);
			else if OPT("--in", nin);
			else if OPT("--out", nout);
			else seconds = atof(argv[i]);
		}
		if (buf_frames < 16 || buf_frames > 4096) { fprintf(stderr, "buf must be 16..4096\n"); return 1; }
		rate_hz = rate;
		rk3h_tune(np, nin, nout);
		if (!rk3h_open(rate)) { fprintf(stderr, "cannot open the RigKontrol 3 (driver still installed?)\n"); return 1; }
		if (!rk3h_audio_start()) { fprintf(stderr, "audio start failed\n"); rk3h_close(); return 1; }
		printf("buffer %d, safety in %d, safety out %d: monitoring path %d frames = %.2f ms plus converters\n",
		       buf_frames, safety_in, safety_out, buf_frames + safety_in + safety_out,
		       (buf_frames + safety_in + safety_out) * 1000.0 / rate);

		pthread_t th;
		pthread_create(&th, NULL, io_thread, NULL);
		mach_timebase_info_data_t tb;
		mach_timebase_info(&tb);
		struct rk3h_stats s, prev = { 0 };
		int worst_in = INT32_MAX, worst_out = INT32_MAX;
		double worst_dl = 0;
		for (int sec = 1; sec <= (int)seconds && !rk3h_dead(); sec++) {
			sleep(1);
			rk3h_get_stats(&s, true);
			printf("%3ds  rate %.2f Hz  depth %.2f ms  lead %lld  margin in %d out %d  late %u early %u realigned %u  usb-err %u chk-err %u underruns %u restarts %u  peak %.4f tone %.5f\n",
			       sec, 1e9 * tb.denom / tb.numer / s.ticks_per_frame, s.depth_ms, (long long)s.lead,
			       s.min_in_margin, s.min_out_margin, s.late_frames - prev.late_frames,
			       s.early_frames - prev.early_frames, s.realigned_frames - prev.realigned_frames, s.usb_errors - prev.usb_errors,
			       s.check_errors - prev.check_errors, s.underruns - prev.underruns, s.restarts, in_peak,
			       tone_n ? 2 * hypot(tone_re, tone_im) / tone_n : 0);
			tone_re = tone_im = tone_n = 0;
			double dl = (double)s.max_delivery_ticks * tb.numer / tb.denom / 1e6, tg = (double)s.max_ts_gap_ticks * tb.numer / tb.denom / 1e6;
			if (dl > 1.0 || tg > 1.5) printf("     stall: completion ran %.2f ms after its packet; longest gap between request timestamps %.2f ms\n", dl, tg);
			if (sec > 2 && dl > worst_dl) worst_dl = dl;
			if (sec > 2) {
				if (s.min_in_margin < worst_in) worst_in = s.min_in_margin;
				if (s.min_out_margin < worst_out) worst_out = s.min_out_margin;
			}
			prev = s; in_peak = 0;
			if (restart && sec % 5 == 0) {
				/* odd rounds restart inside the linger window, even rounds after it */
				rk3h_audio_stop();
				int wait = (sec / 5) % 2 ? 1 : 4;
				printf("     audio stopped; starting again in %d s\n", wait);
				sleep(wait);
				if (!rk3h_audio_start()) { fprintf(stderr, "restart failed\n"); break; }
			}
		}
		printf("worst margin after the first 2 s: in %d, out %d frames; totals: early %u late %u realigned %u usb-err %u; slowest completion %.2f ms\n",
		       worst_in, worst_out, s.early_frames, s.late_frames, s.realigned_frames, s.usb_errors, worst_dl);
		run_io = false;
		pthread_join(th, NULL);
		rk3h_close();
	}
	return 0;
}
