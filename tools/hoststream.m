/*
 * hoststream, a transport experiment: stream the RigKontrol 3 through the
 * IOUSBHost framework on a serial dispatch queue instead of IOUSBLib on a
 * CFRunLoop (what rk3_engine.c uses). The question it answers is whether
 * small isochronous requests (1 ms and below, 2000+ completions per second)
 * run cleanly on this device, because the IOUSBLib engine is limited to
 * 2-4 ms requests.
 *
 *   ./build/hoststream [seconds] [--np N] [--in N] [--out N] [--tone]
 *
 *     --np N    microframes per request (8 = 1 ms, the default; try 4, 2)
 *     --in N    capture requests kept in flight (default 8)
 *     --out N   playback requests kept in flight (default 4)
 *     --tone    play a 440 Hz tone instead of silence
 *
 * The installed driver owns the device, so uninstall it first
 * (sudo make uninstall-driver). Prints one line per second:
 *   completions in/out, USB errors, frames captured, device underrun flags
 *   (the RK3 sets bit 7 of its capture check bytes when its playback FIFO
 *   ran dry), capture check-byte errors and the capture peak level.
 */
#import <Foundation/Foundation.h>
#import <IOUSBHost/IOUSBHost.h>
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <math.h>
#include "../codec_mode2.h"

#define VID 0x17cc
#define PID 0x1940
#define RATE 48000
#define MAX_NT 64
#define MAX_NP 32
#define PCM_BYTES (6 * 48000)      /* one second of stereo S24_3BE */
#define OUT_PHASE 4                /* rk3_engine.h RK3_OUT_PHASE */

typedef struct {
	NSMutableData *data;
	IOUSBHostIsochronousTransaction tx[MAX_NP];
} req_t;

static dispatch_queue_t q;
static IOUSBHostInterface *iface;
static IOUSBHostPipe *cmd_in, *cmd_out, *iso_in, *iso_out;
static req_t in_req[MAX_NT], out_req[MAX_NT];
static int NP = 8, NT_IN = 8, NT_OUT = 4, tone;
static uint32_t in_pkt, out_pkt, bpp;
static bool streaming;

static struct caiaq_codec codec;
static uint8_t cap_pcm[PCM_BYTES], tone_pcm[PCM_BYTES];
static int cap_pos, tone_pos = OUT_PHASE;

/* capture packet sizes feed playback packet sizes, one microframe at a time */
static uint16_t cad[4096];
static uint32_t cad_w, cad_r;
static int synth_acc;

/* per-second counters */
static uint32_t n_in, n_out, n_err, n_frames, n_underrun, n_chk, n_enq_fail;
static float peak;
static IOReturn last_err;
static uint64_t t_last_in, max_gap;   /* longest gap between capture completions */

static void die(NSString *what, NSError *err)
{
	fprintf(stderr, "%s: %s\n", what.UTF8String, err ? err.description.UTF8String : "failed");
	exit(1);
}

/* ---- EP1 command channel (synchronous) ------------------------------- */

static void cmd_write(const uint8_t *bytes, size_t len)
{
	NSError *err;
	NSMutableData *d = [NSMutableData dataWithBytes:bytes length:len];
	if (![cmd_out sendIORequestWithData:d bytesTransferred:NULL completionTimeout:0.5 error:&err])
		die(@"command write", err);
}

/* Read EP 0x81 until a reply starting with `want` arrives. Returns its length, 0 on timeout. */
static size_t cmd_read(uint8_t want, uint8_t *out, size_t cap)
{
	for (int i = 0; i < 16; i++) {
		NSMutableData *d = [NSMutableData dataWithLength:64];
		NSUInteger n = 0;
		if (![cmd_in sendIORequestWithData:d bytesTransferred:&n completionTimeout:0.5 error:nil])
			return 0;
		if (n >= 1 && ((const uint8_t *)d.bytes)[0] == want) {
			memcpy(out, d.bytes, n < cap ? n : cap);
			return n;
		}
	}
	return 0;
}

static void handshake(void)
{
	uint8_t buf[64];
	size_t n = 0;
	/* The endpoint's data toggle can be stale after another owner; resync and retry. */
	for (int attempt = 0; attempt < 3 && n == 0; attempt++) {
		[cmd_in clearStallWithError:nil];
		cmd_write((uint8_t[]){ 0x01 }, 1);                 /* GET_DEVICE_INFO */
		n = cmd_read(0x01, buf, sizeof buf);
	}
	if (n < 15) die(@"device info: no reply", nil);
	unsigned fw = buf[1] | buf[2] << 8;
	int n_streams = buf[9] / 2 ? buf[9] / 2 : 1;           /* num_analog_audio_in */
	int align = buf[14];                                   /* data_alignment */
	bpp = (RATE / 8000 + 5) * (3 + (align >= 2)) * 2 * n_streams;
	if (bpp > 512) bpp = 512;

	cmd_write((uint8_t[]){ 0x09, 1 /* 48 kHz */, 2 /* 24 bit */, bpp & 0xff, bpp >> 8, 1 }, 6);
	n = cmd_read(0x09, buf, sizeof buf);
	if (n < 2 || buf[1] != 1) die(@"audio params rejected", nil);
	printf("device: fw %u, alignment %d, %u bytes per packet\n", fw, align, bpp);
}

/* ---- isochronous streaming (all on q) -------------------------------- */

static void submit_in(req_t *r);
static void submit_out(req_t *r);

static void fill_out(req_t *r)
{
	uint8_t *buf = r->data.mutableBytes;
	uint32_t off = 0;
	for (int i = 0; i < NP; i++) {
		uint32_t len;
		if (cad_r != cad_w) {
			len = cad[cad_r++ % 4096];
		} else {                          /* nothing captured yet: nominal 88/0 cadence */
			synth_acc += RATE;
			len = synth_acc >= (int)(bpp / 8) * 8000 ? bpp : 0;
			if (len) synth_acc -= (bpp / 8) * 8000;
		}
		if (len > out_pkt) len = out_pkt;
		if (len)
			caiaq_playback_mode2(&codec, buf + off, (int)len, tone ? tone_pcm : NULL,
					     &tone_pos, PCM_BYTES);
		r->tx[i] = (IOUSBHostIsochronousTransaction){ .requestCount = len, .offset = off };
		off += len;
	}
}

static void on_in(req_t *r, IOReturn st)
{
	if (!streaming) return;
	uint64_t now = mach_absolute_time();
	if (t_last_in && now - t_last_in > max_gap) max_gap = now - t_last_in;
	t_last_in = now;
	n_in++;
	if (st != kIOReturnSuccess && st != kIOReturnUnderrun) { n_err++; last_err = st; }
	const uint8_t *buf = r->data.bytes;
	for (int i = 0; i < NP; i++) {
		IOUSBHostIsochronousTransaction *t = &r->tx[i];
		bool ok = t->status == kIOReturnSuccess || t->status == kIOReturnUnderrun;
		uint32_t len = ok ? t->completeCount : 0;
		if (!ok) { n_err++; last_err = t->status; }
		if (len) {
			int before = cap_pos;
			caiaq_capture_mode2(&codec, buf + t->offset, (int)len, cap_pcm, &cap_pos, PCM_BYTES);
			int got = (cap_pos - before + PCM_BYTES) % PCM_BYTES;
			n_frames += got / 6;
			for (int b = 0; b + 2 < got; b += 3) {
				const uint8_t *p = &cap_pcm[(before + b) % PCM_BYTES];
				int32_t v = (int32_t)((uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8) >> 8;
				float f = fabsf(v / 8388608.0f);
				if (f > peak) peak = f;
			}
			if (codec.output_panic) { n_underrun++; codec.output_panic = 0; }
			if (codec.input_panic) { n_chk++; codec.input_panic = 0; }
		}
		if (cad_w - cad_r < 4096) cad[cad_w++ % 4096] = (uint16_t)len;
	}
	submit_in(r);
}

static void on_out(req_t *r, IOReturn st)
{
	if (!streaming) return;
	n_out++;
	if (st != kIOReturnSuccess) { n_err++; last_err = st; }
	fill_out(r);
	submit_out(r);
}

static void submit_in(req_t *r)
{
	for (int i = 0; i < NP; i++)
		r->tx[i] = (IOUSBHostIsochronousTransaction){ .requestCount = in_pkt, .offset = i * in_pkt };
	if (![iso_in enqueueIORequestWithData:r->data transactionList:r->tx transactionListCount:NP
			     firstFrameNumber:0 options:IOUSBHostIsochronousTransferOptionsNone error:nil
			    completionHandler:^(IOReturn st, IOUSBHostIsochronousTransaction *l) { (void)l; on_in(r, st); }])
		n_enq_fail++;      /* not resubmitted: a failing pipe must not spin */
}

static void submit_out(req_t *r)
{
	if (![iso_out enqueueIORequestWithData:r->data transactionList:r->tx transactionListCount:NP
			      firstFrameNumber:0 options:IOUSBHostIsochronousTransferOptionsNone error:nil
			     completionHandler:^(IOReturn st, IOUSBHostIsochronousTransaction *l) { (void)l; on_out(r, st); }])
		n_enq_fail++;
}

static io_service_t find_interface(void)
{
	CFMutableDictionaryRef m = [IOUSBHostInterface
		createMatchingDictionaryWithVendorID:@VID productID:@PID bcdDevice:nil interfaceNumber:@0
		configurationValue:@1 interfaceClass:nil interfaceSubclass:nil interfaceProtocol:nil
		speed:nil productIDArray:nil];
	return IOServiceGetMatchingService(kIOMainPortDefault, m);   /* consumes m */
}

static void open_device(void)
{
	NSError *err;
	io_service_t s = find_interface();
	if (!s) {
		/* With no owner the RK3 sits unconfigured, so interface 0 does not exist yet. */
		CFMutableDictionaryRef m = [IOUSBHostDevice
			createMatchingDictionaryWithVendorID:@VID productID:@PID bcdDevice:nil deviceClass:nil
			deviceSubclass:nil deviceProtocol:nil speed:nil productIDArray:nil];
		io_service_t d = IOServiceGetMatchingService(kIOMainPortDefault, m);
		if (!d) die(@"RigKontrol 3 not found (plugged in?)", nil);
		IOUSBHostDevice *dev = [[IOUSBHostDevice alloc] initWithIOService:d
			options:IOUSBHostObjectInitOptionsNone queue:q error:&err interestHandler:nil];
		IOObjectRelease(d);
		if (!dev) die(@"open device", err);
		if (![dev configureWithValue:1 matchInterfaces:YES error:&err]) die(@"set configuration 1", err);
		[dev destroy];
		for (int i = 0; i < 100 && !(s = find_interface()); i++) usleep(10000);
		if (!s) die(@"interface 0 did not appear after configuring", nil);
	}
	iface = [[IOUSBHostInterface alloc] initWithIOService:s options:IOUSBHostObjectInitOptionsNone
							queue:q error:&err interestHandler:nil];
	IOObjectRelease(s);
	if (!iface) die(@"open interface (is the driver still installed?)", err);
	if (![iface selectAlternateSetting:1 error:&err]) die(@"alternate setting 1", err);
	if (!(cmd_out = [iface copyPipeWithAddress:0x01 error:&err]) ||
	    !(cmd_in = [iface copyPipeWithAddress:0x81 error:&err]) ||
	    !(iso_in = [iface copyPipeWithAddress:0x82 error:&err]) ||
	    !(iso_out = [iface copyPipeWithAddress:0x06 error:&err]))
		die(@"pipes", err);
	in_pkt = iso_in.originalDescriptors->descriptor.wMaxPacketSize & 0x7ff;
	out_pkt = iso_out.originalDescriptors->descriptor.wMaxPacketSize & 0x7ff;
}

int main(int argc, char **argv)
{
	@autoreleasepool {
		double seconds = 10;
		for (int i = 1; i < argc; i++) {
			if (!strcmp(argv[i], "--tone")) tone = 1;
			else if (!strcmp(argv[i], "--np") && i + 1 < argc) NP = atoi(argv[++i]);
			else if (!strcmp(argv[i], "--in") && i + 1 < argc) NT_IN = atoi(argv[++i]);
			else if (!strcmp(argv[i], "--out") && i + 1 < argc) NT_OUT = atoi(argv[++i]);
			else seconds = atof(argv[i]);
		}
		if (NP < 1 || NP > MAX_NP || NT_IN < 1 || NT_IN > MAX_NT || NT_OUT < 1 || NT_OUT > MAX_NT) {
			fprintf(stderr, "need 1 <= np <= %d and 1 <= in, out <= %d\n", MAX_NP, MAX_NT);
			return 1;
		}
		for (int f = 0; f < 48000; f++) {      /* 440 Hz at -12 dBFS, both channels */
			int32_t v = (int32_t)(sin(2 * M_PI * 440 * f / RATE) * 0.25 * 8388607);
			for (int c = 0; c < 2; c++) {
				uint8_t *p = &tone_pcm[f * 6 + c * 3];
				p[0] = v >> 16; p[1] = v >> 8; p[2] = v;
			}
		}
		q = dispatch_queue_create("rk3.hoststream", dispatch_queue_attr_make_with_qos_class(
				DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, -1));

		/* Synchronous command I/O stays off the completion queue. */
		open_device();
		handshake();
		dispatch_sync(q, ^{
			caiaq_codec_reset(&codec);
			printf("isoc packets: in %u, out %u bytes; %d microframes per request "
			       "(%.2f ms), %d in + %d out in flight\n", in_pkt, out_pkt, NP, NP / 8.0, NT_IN, NT_OUT);
			streaming = true;
			for (int i = 0; i < NT_IN; i++) {
				in_req[i].data = [iface ioDataWithCapacity:NP * in_pkt error:nil];
				if (!in_req[i].data) die(@"buffer", nil);
				submit_in(&in_req[i]);
			}
			for (int i = 0; i < NT_OUT; i++) {
				out_req[i].data = [iface ioDataWithCapacity:NP * out_pkt error:nil];
				if (!out_req[i].data) die(@"buffer", nil);
				fill_out(&out_req[i]);
				submit_out(&out_req[i]);
			}
		});

		mach_timebase_info_data_t tb;
		mach_timebase_info(&tb);
		for (int sec = 1; sec <= (int)seconds; sec++) {
			sleep(1);
			dispatch_sync(q, ^{
				printf("%3ds  in %4u out %4u /s  errors %u (last 0x%08x) enqueue-fail %u  "
				       "frames %u  dev-underrun %u  check-err %u  max-gap %.2f ms  peak %.4f\n",
				       sec, n_in, n_out, n_err, last_err, n_enq_fail, n_frames, n_underrun,
				       n_chk, (double)max_gap * tb.numer / tb.denom / 1e6, peak);
				n_in = n_out = n_err = n_frames = n_underrun = n_chk = 0;
				max_gap = 0; peak = 0;
			});
		}

		dispatch_sync(q, ^{
			streaming = false;
			[iso_in abortWithOption:IOUSBHostAbortOptionSynchronous error:nil];
			[iso_out abortWithOption:IOUSBHostAbortOptionSynchronous error:nil];
			[iface selectAlternateSetting:0 error:nil];
			[iface destroy];
		});
	}
	return 0;
}
