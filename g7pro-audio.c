/*
 * g7pro-audio -- userspace PipeWire full-duplex headset bridge for the
 * GameSir G7 Pro (3537:109c) over the 2.4G Xbox Wireless (GIP) adapter.
 *
 * Exposes a PipeWire virtual sink "GameSir G7 Pro Headset"
 * (node g7pro-headset, 48 kHz stereo S16LE) and virtual source
 * "GameSir G7 Pro Mic" (node g7pro-mic, 24 kHz mono S16LE) over the
 * isochronous audio interface (interface 1, alternate setting 1).
 *
 * No kernel driver is required beyond the in-tree xpad (which keeps
 * owning interface 0 / gamepad input). Interface 0 is claimed only
 * briefly, with libusb auto-detach, to run the headset power/format
 * handshake, then released immediately so xpad reattaches.
 *
 * Device access relies on the udev uaccess rule giving the seat user
 * RW on /dev/bus/usb/... -- no root, no sudo, no xone-dkms.
 */
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <libusb-1.0/libusb.h>

#include <pipewire/pipewire.h>
#include <pipewire/stream.h>
#include <pipewire/thread-loop.h>
#include <spa/param/audio/format.h>
#include <spa/param/audio/raw-utils.h>
#include <spa/param/param.h>
#include <spa/pod/builder.h>

/* ------------------------------------------------------------------ */
/* Constants (verified against real hardware, see README.md)          */
/* ------------------------------------------------------------------ */

#define G7PRO_VID		0x3537
#define G7PRO_PID		0x109c

#define IF_CONTROL		0	/* xpad gamepad interface, EP2 */
#define IF_AUDIO		1	/* headset audio, no kernel driver */
#define ALT_AUDIO		1	/* alt 1 = EP3 iso in/out present */

#define EP_CONTROL_OUT		0x02	/* interrupt, 64 B */
#define EP_CONTROL_IN		0x82	/* interrupt, 64 B */
#define EP_AUDIO_OUT		0x03	/* isochronous, 228 B max packet */
#define EP_AUDIO_IN		0x83	/* isochronous, 228 B max packet */
#define ISO_IN_PKTS		8
#define ISO_IN_MAX_PKT		228
#define ISO_IN_BUF_BYTES	(ISO_IN_PKTS * ISO_IN_MAX_PKT)

#define SAMPLE_RATE		48000U
#define CHANNELS		2U
#define FRAME_BYTES		4U	/* S16LE x 2 channels */

/* GIP headset format pair advertised by client=1 (Windows.Xbox.Input.Headset) */
#define GIP_FMT_IN_MONO_24K	0x09
#define GIP_FMT_OUT_STEREO_48K	0x10

/* Isochronous framing on EP3 OUT: 2 packets/transfer (2 ms = 96 frames), 6 in flight (12 ms USB latency, 10 ms slack). */
#define ISO_PACKETS_PER_TRANSFER	2
#define ISO_FRAMES_PER_PACKET	48	/* 48 kHz * 1 ms */
#define ISO_PCM_BYTES_PER_PACKET	(ISO_FRAMES_PER_PACKET * FRAME_BYTES)	/* 192 */
#define ISO_HDR_BYTES		6
#define ISO_PACKET_BYTES	(ISO_HDR_BYTES + ISO_PCM_BYTES_PER_PACKET)	/* 198 <= 228 */
#define ISO_TRANSFER_BYTES	(ISO_PACKET_BYTES * ISO_PACKETS_PER_TRANSFER)
#define ISO_NUM_TRANSFERS	6

/* SPSC ring: 4096 stereo frames (~85 ms cap). Keep ring tight (~8-16 ms) without driver mode. */
#define RING_FRAMES		4096U
#define RING_MASK		(RING_FRAMES - 1U)
#define RING_TRIM_HIGH		768U	/* 16.0 ms */
#define RING_TRIM_TARGET	384U	/* 8.0 ms */

#define TONE_FRAMES		120000U	/* 2.5 s at 48 kHz */
#define SINE_FRAMES		240000U	/* 5.0 s at 48 kHz */
#define DEFAULT_VOLUME		80
#define RECONNECT_DELAY_MS	2000

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ */
/* Globals / logging                                                  */
/* ------------------------------------------------------------------ */

static volatile sig_atomic_t g_stop;
static int g_debug;

#define log_info(...)  do { fprintf(stderr, "g7pro-audio: " __VA_ARGS__); fputc('\n', stderr); } while (0)
#define log_warn(...)  do { fprintf(stderr, "g7pro-audio: warning: " __VA_ARGS__); fputc('\n', stderr); } while (0)
#define log_debug(...) do { if (g_debug) { fprintf(stderr, "g7pro-audio: debug: " __VA_ARGS__); fputc('\n', stderr); } } while (0)

static void on_signal(int signo)
{
	(void)signo;
	g_stop = 1;
}

static int64_t now_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static int64_t now_us(void)
{
	return now_ns() / 1000LL;
}

static int64_t now_ms(void)
{
	return now_us() / 1000LL;
}

/* Sleep up to ms, returning 1 if the full delay elapsed, 0 if stopped. */
static int sleep_ms_interruptible(int ms)
{
	int64_t deadline = now_ms() + ms;

	while (!g_stop) {
		int64_t remain = deadline - now_ms();
		struct timespec req, rem;

		if (remain <= 0)
			break;
		if (remain > 50)
			remain = 50;
		req.tv_sec = remain / 1000;
		req.tv_nsec = (remain % 1000) * 1000000L;
		if (nanosleep(&req, &rem) != 0 && errno != EINTR)
			break;
	}
	return !g_stop;
}

static uint8_t seq_next_value(uint8_t cur)
{
	uint8_t next = (uint8_t)(cur + 1);

	return next == 0 ? 1 : next;	/* sequence numbers run 1..255, never 0 */
}

static size_t min_size_t(size_t a, size_t b)
{
	return a < b ? a : b;
}

/* ------------------------------------------------------------------ */
/* Lock-free SPSC ring buffer (PipeWire producer -> USB consumer)     */
/* head = monotonic write index, tail = monotonic read index.         */
/* ------------------------------------------------------------------ */

struct ring {
	int16_t *buf;			/* RING_FRAMES stereo frames */
	_Atomic size_t head;		/* producer (PipeWire process cb) */
	_Atomic size_t tail;		/* consumer (libusb refill) */
	_Atomic uint64_t dropped_frames;
	_Atomic uint64_t underrun_events;
	_Atomic uint64_t underrun_frames;
};

static int ring_init(struct ring *r)
{
	memset(r, 0, sizeof(*r));
	r->buf = calloc(RING_FRAMES * CHANNELS, sizeof(int16_t));
	if (!r->buf)
		return -ENOMEM;
	atomic_init(&r->head, 0);
	atomic_init(&r->tail, 0);
	atomic_init(&r->dropped_frames, 0);
	atomic_init(&r->underrun_events, 0);
	atomic_init(&r->underrun_frames, 0);
	return 0;
}

static void ring_free(struct ring *r)
{
	free(r->buf);
	r->buf = NULL;
}

static size_t ring_available(const struct ring *r)
{
	size_t head = atomic_load_explicit(&r->head, memory_order_acquire);
	size_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);

	return head - tail;
}

/* Producer side only. Returns frames copied; excess is dropped+counted. */
static size_t ring_push(struct ring *r, const int16_t *src, size_t nframes)
{
	size_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
	size_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);
	size_t space = RING_FRAMES - (head - tail);
	size_t to_copy = min_size_t(nframes, space);
	size_t idx, first;

	if (to_copy < nframes)
		atomic_fetch_add_explicit(&r->dropped_frames,
			(uint64_t)(nframes - to_copy), memory_order_relaxed);
	if (to_copy == 0)
		return 0;

	idx = head & RING_MASK;
	first = min_size_t(to_copy, RING_FRAMES - idx);
	memcpy(r->buf + idx * CHANNELS, src, first * FRAME_BYTES);
	if (to_copy > first)
		memcpy(r->buf, src + first * CHANNELS,
			(to_copy - first) * FRAME_BYTES);

	atomic_store_explicit(&r->head, head + to_copy, memory_order_release);
	return to_copy;
}

/* Consumer side only. Returns frames copied (may be < nframes). */
static size_t ring_pop(struct ring *r, int16_t *dst, size_t nframes)
{
	size_t head = atomic_load_explicit(&r->head, memory_order_acquire);
	size_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
	size_t avail = head - tail;
	size_t to_copy;
	size_t idx, first;

	/* Hard cap latency if the PipeWire clock runs ahead of USB. */
	if (avail > RING_TRIM_HIGH) {
		size_t skip = avail - RING_TRIM_TARGET;
		tail += skip;
		avail = RING_TRIM_TARGET;
		atomic_fetch_add_explicit(&r->dropped_frames,
			(uint64_t)skip, memory_order_relaxed);
	}
	to_copy = min_size_t(nframes, avail);

	if (to_copy == 0)
		return 0;

	idx = tail & RING_MASK;
	first = min_size_t(to_copy, RING_FRAMES - idx);
	memcpy(dst, r->buf + idx * CHANNELS, first * FRAME_BYTES);
	if (to_copy > first)
		memcpy(dst + first * CHANNELS, r->buf,
			(to_copy - first) * FRAME_BYTES);

	atomic_store_explicit(&r->tail, tail + to_copy, memory_order_release);
	return to_copy;
}

/* Discard everything currently buffered (after a USB disconnect). */
static void ring_discard(struct ring *r)
{
	size_t head = atomic_load_explicit(&r->head, memory_order_acquire);

	atomic_store_explicit(&r->tail, head, memory_order_release);
}

/* ------------------------------------------------------------------ */
/* Lock-free SPSC mic ring (USB EP3 IN producer -> PipeWire consumer) */
/* 24 kHz mono S16LE; 4096 samples = ~170 ms cap, trimmed at 42->21ms */
/* ------------------------------------------------------------------ */

#define MIC_SAMPLE_RATE		24000U
#define MIC_RING_SAMPLES	4096U
#define MIC_RING_MASK		(MIC_RING_SAMPLES - 1U)
#define MIC_TRIM_HIGH		1024U	/* ~42.7 ms */
#define MIC_TRIM_TARGET		512U	/* ~21.3 ms */

struct mic_ring {
	int16_t *buf;
	_Atomic size_t head;
	_Atomic size_t tail;
};

static int mic_ring_init(struct mic_ring *r)
{
	memset(r, 0, sizeof(*r));
	r->buf = calloc(MIC_RING_SAMPLES, sizeof(int16_t));
	if (!r->buf)
		return -ENOMEM;
	atomic_init(&r->head, 0);
	atomic_init(&r->tail, 0);
	return 0;
}

static void mic_ring_free(struct mic_ring *r)
{
	free(r->buf);
	r->buf = NULL;
}

static size_t mic_ring_push(struct mic_ring *r, const int16_t *src, size_t n)
{
	size_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
	size_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);
	size_t space = MIC_RING_SAMPLES - (head - tail);
	size_t to_copy = min_size_t(n, space);
	size_t idx, first;

	if (to_copy == 0)
		return 0;
	idx = head & MIC_RING_MASK;
	first = min_size_t(to_copy, MIC_RING_SAMPLES - idx);
	memcpy(r->buf + idx, src, first * sizeof(int16_t));
	if (to_copy > first)
		memcpy(r->buf, src + first, (to_copy - first) * sizeof(int16_t));
	atomic_store_explicit(&r->head, head + to_copy, memory_order_release);
	return to_copy;
}

static size_t mic_ring_pop(struct mic_ring *r, int16_t *dst, size_t n)
{
	size_t head = atomic_load_explicit(&r->head, memory_order_acquire);
	size_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
	size_t avail = head - tail;
	size_t to_copy, idx, first;

	if (avail > MIC_TRIM_HIGH) {
		tail += avail - MIC_TRIM_TARGET;
		avail = MIC_TRIM_TARGET;
	}
	to_copy = min_size_t(n, avail);
	if (to_copy == 0)
		return 0;
	idx = tail & MIC_RING_MASK;
	first = min_size_t(to_copy, MIC_RING_SAMPLES - idx);
	memcpy(dst, r->buf + idx, first * sizeof(int16_t));
	if (to_copy > first)
		memcpy(dst + first, r->buf, (to_copy - first) * sizeof(int16_t));
	atomic_store_explicit(&r->tail, tail + to_copy, memory_order_release);
	return to_copy;
}

static void mic_ring_discard(struct mic_ring *r)
{
	size_t head = atomic_load_explicit(&r->head, memory_order_acquire);

	atomic_store_explicit(&r->tail, head, memory_order_release);
}

/* ------------------------------------------------------------------ */
/* Application state                                                  */
/* ------------------------------------------------------------------ */

struct app {
	struct ring ring;
	struct mic_ring mic_ring;

	/* Options */
	int volume;		/* 0..100, device output volume */
	int no_handshake;
	int tone_mode;		/* 0 = PipeWire, 1 = chord, 2 = pure 440 Hz sine */

	/* PipeWire (NULL in --tone mode) */
	struct pw_thread_loop *pw_loop;
	struct pw_context *pw_context;
	struct pw_core *pw_core;
	struct pw_stream *pw_stream;
	struct spa_hook pw_listener;
	struct pw_stream *pw_mic_stream;
	struct spa_hook pw_mic_listener;
	/* Negotiated format; written in param_changed, read in process.
	 * Defaults to our target format before negotiation completes. */
	_Atomic int pw_format;		/* enum spa_audio_format */
	_Atomic uint32_t pw_rate;
	_Atomic uint32_t pw_channels;

	/* USB session state shared with the transfer callback */
	_Atomic int usb_error;
	_Atomic int pw_streaming;
	_Atomic int pw_mic_streaming;
};

/* ------------------------------------------------------------------ */
/* PipeWire sink                                                      */
/* ------------------------------------------------------------------ */

static void pw_state_changed(void *data, enum pw_stream_state old,
		enum pw_stream_state state, const char *error)
{
	struct app *app = data;
	int streaming = (state == PW_STREAM_STATE_STREAMING) ? 1 : 0;
	(void)old;
	atomic_store_explicit(&app->pw_streaming, streaming, memory_order_release);
	if (state == PW_STREAM_STATE_ERROR)
		log_warn("PipeWire stream error: %s", error ? error : "(unknown)");
	else
		log_debug("PipeWire stream state: %s", pw_stream_state_as_string(state));
}

static void pw_param_changed(void *data, uint32_t id, const struct spa_pod *param)
{
	struct app *app = data;
	struct spa_audio_info_raw info;
	uint8_t buffer[1024];
	struct spa_pod_builder b;
	const struct spa_pod *params[1];
	int r;

	if (!param || id != SPA_PARAM_Format)
		return;

	if (spa_format_audio_raw_parse(param, &info) >= 0) {
		atomic_store_explicit(&app->pw_format, (int)info.format, memory_order_relaxed);
		atomic_store_explicit(&app->pw_rate, info.rate, memory_order_relaxed);
		atomic_store_explicit(&app->pw_channels, info.channels, memory_order_relaxed);
		log_debug("PipeWire negotiated format=%u rate=%u channels=%u",
			info.format, info.rate, info.channels);
	}
	(void)buffer;
	(void)b;
	(void)params;
	(void)r;
}

/* Push one already-converted stereo frame block into the ring. */
static void push_stereo_block(struct app *app, const int16_t *src, uint32_t nframes)
{
	(void)ring_push(&app->ring, src, nframes);
}

static void pw_process(void *data)
{
	struct app *app = data;
	struct pw_buffer *b;
	struct spa_buffer *buf;
	struct spa_data *d;
	const unsigned char *base;
	uint32_t fmt, chans, sample_bytes, frame_bytes, stride, nframes, i;
	int32_t chunk_stride;

	if (!app->pw_stream)
		return;
	b = pw_stream_dequeue_buffer(app->pw_stream);
	if (!b)
		return;

	buf = b->buffer;
	if (buf && buf->n_datas > 0) {
		d = &buf->datas[0];
		if (d->data && d->chunk && d->chunk->size > 0) {
			uint32_t pf = (uint32_t)atomic_load_explicit(&app->pw_format, memory_order_relaxed);
			uint32_t pc = atomic_load_explicit(&app->pw_channels, memory_order_relaxed);
			fmt = pf ? pf : SPA_AUDIO_FORMAT_S16_LE;
			chans = pc ? pc : CHANNELS;
			base = (const unsigned char *)d->data + d->chunk->offset;

			if (fmt == SPA_AUDIO_FORMAT_S16_LE) {
				sample_bytes = 2;
				frame_bytes = chans * sample_bytes;
				chunk_stride = d->chunk->stride;
				stride = chunk_stride > 0 ? (uint32_t)chunk_stride
							  : frame_bytes;
				if (stride >= frame_bytes && frame_bytes > 0) {
					nframes = d->chunk->size / stride;
					if (chans == 2 && stride == FRAME_BYTES) {
						/* Fast path: interleaved stereo S16LE. */
						push_stereo_block(app,
							(const int16_t *)base, nframes);
					} else {
						/* Generic: take FL/FR (or duplicate mono). */
						int16_t staging[1024 * CHANNELS];
						uint32_t staged = 0;

						for (i = 0; i < nframes; i++) {
							const int16_t *s = (const int16_t *)(base + i * stride);
							int16_t l = s[0];
							int16_t r = chans > 1 ? s[1] : s[0];

							staging[staged * 2] = l;
							staging[staged * 2 + 1] = r;
							if (++staged == 1024) {
								push_stereo_block(app, staging, staged);
								staged = 0;
							}
						}
						if (staged)
							push_stereo_block(app, staging, staged);
					}
				}
			} else if (fmt == SPA_AUDIO_FORMAT_F32_LE) {
				sample_bytes = 4;
				frame_bytes = chans * sample_bytes;
				chunk_stride = d->chunk->stride;
				stride = chunk_stride > 0 ? (uint32_t)chunk_stride
							  : frame_bytes;
				if (stride >= frame_bytes && frame_bytes > 0) {
					int16_t staging[1024 * CHANNELS];
					uint32_t staged = 0;

					nframes = d->chunk->size / stride;
					for (i = 0; i < nframes; i++) {
						const float *s = (const float *)(base + i * stride);
						float lf = s[0];
						float rf = chans > 1 ? s[1] : s[0];
						float cl, cr;

						cl = lf < -1.0f ? -1.0f : (lf > 1.0f ? 1.0f : lf);
						cr = rf < -1.0f ? -1.0f : (rf > 1.0f ? 1.0f : rf);
						staging[staged * 2] = (int16_t)lrintf(cl * 32767.0f);
						staging[staged * 2 + 1] = (int16_t)lrintf(cr * 32767.0f);
						if (++staged == 1024) {
							push_stereo_block(app, staging, staged);
							staged = 0;
						}
					}
					if (staged)
						push_stereo_block(app, staging, staged);
				}
			} else {
				log_debug("PipeWire format %u not converted; dropping block",
					fmt);
			}
		}
	}

	pw_stream_queue_buffer(app->pw_stream, b);
}

static void pw_mic_state_changed(void *data, enum pw_stream_state old,
		enum pw_stream_state state, const char *error)
{
	struct app *app = data;
	int streaming = (state == PW_STREAM_STATE_STREAMING) ? 1 : 0;
	(void)old;
	atomic_store_explicit(&app->pw_mic_streaming, streaming, memory_order_release);
	if (state == PW_STREAM_STATE_ERROR)
		log_warn("PipeWire mic stream error: %s", error ? error : "(unknown)");
	else
		log_debug("PipeWire mic stream state: %s", pw_stream_state_as_string(state));
}

static void pw_mic_process(void *data)
{
	struct app *app = data;
	struct pw_buffer *b;
	struct spa_buffer *buf;
	struct spa_data *d;
	int16_t *dst;
	uint32_t max_frames, nframes;
	size_t got;

	if (!app->pw_mic_stream)
		return;
	b = pw_stream_dequeue_buffer(app->pw_mic_stream);
	if (!b)
		return;

	buf = b->buffer;
	if (buf && buf->n_datas > 0) {
		d = &buf->datas[0];
		if (d->data && d->chunk) {
			max_frames = d->maxsize / (uint32_t)sizeof(int16_t);
			nframes = (b->requested > 0 && b->requested < max_frames)
				? (uint32_t)b->requested : (max_frames < 128 ? max_frames : 128);
			dst = (int16_t *)d->data;
			got = mic_ring_pop(&app->mic_ring, dst, nframes);
			if (got < nframes)
				memset(dst + got, 0, (nframes - (uint32_t)got) * sizeof(int16_t));
			d->chunk->offset = 0;
			d->chunk->stride = (int32_t)sizeof(int16_t);
			d->chunk->size = nframes * (uint32_t)sizeof(int16_t);
		}
	}

	pw_stream_queue_buffer(app->pw_mic_stream, b);
}

static int pw_setup(struct app *app)
{
	struct pw_properties *props, *mic_props;
	struct spa_audio_info_raw info, mic_info;
	uint8_t buffer[1024], mic_buffer[1024];
	struct spa_pod_builder b, mic_b;
	const struct spa_pod *params[1], *mic_params[1];
	static const struct pw_stream_events events = {
		PW_VERSION_STREAM_EVENTS,
		.state_changed = pw_state_changed,
		.param_changed = pw_param_changed,
		.process = pw_process,
	};
	static const struct pw_stream_events mic_events = {
		PW_VERSION_STREAM_EVENTS,
		.state_changed = pw_mic_state_changed,
		.process = pw_mic_process,
	};

	int r;

	app->pw_loop = pw_thread_loop_new("g7pro-audio", NULL);
	if (!app->pw_loop) {
		log_warn("pw_thread_loop_new failed");
		return -1;
	}
	r = pw_thread_loop_start(app->pw_loop);
	if (r < 0) {
		log_warn("pw_thread_loop_start failed: %d", r);
		return -1;
	}

	pw_thread_loop_lock(app->pw_loop);

	app->pw_context = pw_context_new(pw_thread_loop_get_loop(app->pw_loop), NULL, 0);
	if (!app->pw_context) {
		log_warn("pw_context_new failed");
		pw_thread_loop_unlock(app->pw_loop);
		return -1;
	}
	app->pw_core = pw_context_connect(app->pw_context, NULL, 0);
	if (!app->pw_core) {
		log_warn("pw_context_connect failed (is PipeWire running?)");
		pw_thread_loop_unlock(app->pw_loop);
		return -1;
	}

	/* A PW_DIRECTION_INPUT stream with media.class=Audio/Sink is a
	 * virtual sink: other streams *produce* into it, we consume. */
	props = pw_properties_new(
		PW_KEY_MEDIA_TYPE, "Audio",
		PW_KEY_MEDIA_CATEGORY, "Playback",
		PW_KEY_MEDIA_ROLE, "Game",
		PW_KEY_MEDIA_CLASS, "Audio/Sink",
		PW_KEY_NODE_NAME, "g7pro-headset",
		PW_KEY_NODE_DESCRIPTION, "GameSir G7 Pro Headset",
		PW_KEY_NODE_LATENCY, "256/48000",
		NULL);
	if (!props) {
		log_warn("pw_properties_new failed");
		pw_thread_loop_unlock(app->pw_loop);
		return -1;
	}

	app->pw_stream = pw_stream_new(app->pw_core, "g7pro-headset", props);
	if (!app->pw_stream) {
		log_warn("pw_stream_new failed");
		pw_thread_loop_unlock(app->pw_loop);
		return -1;
	}
	pw_stream_add_listener(app->pw_stream, &app->pw_listener, &events, app);

	info = SPA_AUDIO_INFO_RAW_INIT(
		.format = SPA_AUDIO_FORMAT_S16_LE,
		.rate = SAMPLE_RATE,
		.channels = CHANNELS,
		.position = { SPA_AUDIO_CHANNEL_FL, SPA_AUDIO_CHANNEL_FR });
	atomic_store_explicit(&app->pw_format, (int)info.format, memory_order_relaxed);
	atomic_store_explicit(&app->pw_rate, info.rate, memory_order_relaxed);
	atomic_store_explicit(&app->pw_channels, info.channels, memory_order_relaxed);

	spa_pod_builder_init(&b, buffer, sizeof(buffer));
	params[0] = spa_format_audio_raw_build(&b, SPA_PARAM_EnumFormat, &info);

	/* No AUTOCONNECT and no target object: we never hijack the user's
	 * default sink -- they pick "GameSir G7 Pro Headset" themselves. */
	r = pw_stream_connect(app->pw_stream, PW_DIRECTION_INPUT, PW_ID_ANY,
		PW_STREAM_FLAG_MAP_BUFFERS | PW_STREAM_FLAG_RT_PROCESS,
		params, 1);
	if (r < 0) {
		pw_thread_loop_unlock(app->pw_loop);
		log_warn("pw_stream_connect failed: %d", r);
		return -1;
	}

	/* Virtual PipeWire source: GameSir G7 Pro Mic (24 kHz mono S16LE). */
	mic_props = pw_properties_new(
		PW_KEY_MEDIA_TYPE, "Audio",
		PW_KEY_MEDIA_CATEGORY, "Capture",
		PW_KEY_MEDIA_ROLE, "Communication",
		PW_KEY_MEDIA_CLASS, "Audio/Source",
		PW_KEY_NODE_NAME, "g7pro-mic",
		PW_KEY_NODE_DESCRIPTION, "GameSir G7 Pro Mic",
		PW_KEY_NODE_LATENCY, "128/24000",
		NULL);
	if (mic_props) {
		app->pw_mic_stream = pw_stream_new(app->pw_core, "g7pro-mic", mic_props);
		if (app->pw_mic_stream) {
			pw_stream_add_listener(app->pw_mic_stream, &app->pw_mic_listener,
				&mic_events, app);
			mic_info = SPA_AUDIO_INFO_RAW_INIT(
				.format = SPA_AUDIO_FORMAT_S16_LE,
				.rate = MIC_SAMPLE_RATE,
				.channels = 1,
				.position = { SPA_AUDIO_CHANNEL_MONO });
			spa_pod_builder_init(&mic_b, mic_buffer, sizeof(mic_buffer));
			mic_params[0] = spa_format_audio_raw_build(&mic_b,
				SPA_PARAM_EnumFormat, &mic_info);
			r = pw_stream_connect(app->pw_mic_stream, PW_DIRECTION_OUTPUT,
				PW_ID_ANY,
				PW_STREAM_FLAG_MAP_BUFFERS | PW_STREAM_FLAG_RT_PROCESS,
				mic_params, 1);
			if (r < 0)
				log_warn("pw_stream_connect (mic) failed: %d (continuing output-only)", r);
		}
	}

	pw_thread_loop_unlock(app->pw_loop);
	return 0;
}

static void pw_teardown(struct app *app)
{
	if (!app->pw_loop)
		return;

	pw_thread_loop_lock(app->pw_loop);
	if (app->pw_mic_stream) {
		pw_stream_disconnect(app->pw_mic_stream);
		pw_stream_destroy(app->pw_mic_stream);
		app->pw_mic_stream = NULL;
	}
	if (app->pw_stream) {
		pw_stream_disconnect(app->pw_stream);
		pw_stream_destroy(app->pw_stream);
		app->pw_stream = NULL;
	}
	if (app->pw_core) {
		pw_core_disconnect(app->pw_core);
		app->pw_core = NULL;
	}
	if (app->pw_context) {
		pw_context_destroy(app->pw_context);
		app->pw_context = NULL;
	}
	pw_thread_loop_unlock(app->pw_loop);

	pw_thread_loop_stop(app->pw_loop);
	pw_thread_loop_destroy(app->pw_loop);
	app->pw_loop = NULL;
	atomic_store_explicit(&app->pw_streaming, 0, memory_order_release);
	atomic_store_explicit(&app->pw_mic_streaming, 0, memory_order_release);
}

/* ------------------------------------------------------------------ */
/* GIP headset handshake on interface 0                               */
/* ------------------------------------------------------------------ */

struct handshake_state {
	uint8_t seq;
	int volume;
	int format_echo;
	int vol_echo;
};

static uint8_t handshake_take_seq(struct handshake_state *hs)
{
	hs->seq = seq_next_value(hs->seq);
	return hs->seq;
}

static void log_hex(const char *prefix, const unsigned char *buf, int len)
{
	int i;

	if (!g_debug)
		return;
	fprintf(stderr, "g7pro-audio: debug: %s", prefix);
	for (i = 0; i < len; i++)
		fprintf(stderr, " %02x", buf[i]);
	fputc('\n', stderr);
}

/* Drain EP2 IN for up to window_ms, noting format/volume echoes. */
static void drain_rx(libusb_device_handle *handle, struct handshake_state *hs,
		int window_ms, int want_format, int want_volume)
{
	int64_t deadline = now_ms() + window_ms;
	unsigned char buf[64];

	while (!g_stop && now_ms() < deadline) {
		int remaining = (int)(deadline - now_ms());
		int transferred = 0;
		int r;

		if (remaining <= 0)
			break;
		r = libusb_interrupt_transfer(handle, EP_CONTROL_IN, buf,
			sizeof(buf), &transferred, remaining);
		if (r == LIBUSB_ERROR_TIMEOUT)
			break;
		if (r < 0) {
			log_debug("rx drain: %s", libusb_error_name(r));
			break;
		}
		if (transferred <= 0)
			continue;

		log_hex("rx(if0):", buf, transferred);

		/* Format echo: 08 21 seq 03 02 09 10 (seq byte ignored) */
		if (transferred >= 7 && buf[0] == 0x08 && buf[1] == 0x21 &&
		    buf[3] == 0x03 && buf[4] == 0x02 &&
		    buf[5] == GIP_FMT_IN_MONO_24K && buf[6] == GIP_FMT_OUT_STEREO_48K)
			hs->format_echo = 1;
		/* Volume echo: only check during post-VOL drain (ignore spontaneous PWR_ON report). */
		if (want_volume && transferred >= 7 && buf[0] == 0x08 && buf[1] == 0x21 &&
		    buf[3] == 0x08 && buf[4] == 0x03 && buf[5] == 0x84 &&
		    buf[6] == (unsigned char)(hs->volume | 0x80))
			hs->vol_echo = 1;

		if ((want_format && hs->format_echo) ||
		    (want_volume && hs->vol_echo))
			break;
	}
}

static int ctrl_out(libusb_device_handle *handle, const uint8_t *pkt, int len)
{
	unsigned char *buf = (unsigned char *)pkt;
	int transferred = 0;
	int r = libusb_interrupt_transfer(handle, EP_CONTROL_OUT, buf, len,
		&transferred, 500);

	if (r < 0) {
		log_warn("handshake send on if0 failed: %s", libusb_error_name(r));
		return r;
	}
	if (transferred != len) {
		log_warn("handshake send short: %d/%d bytes", transferred, len);
		return LIBUSB_ERROR_IO;
	}
	log_hex("tx(if0):", (const unsigned char *)pkt, len);
	return 0;
}

static int handshake_send(libusb_device_handle *handle,
		struct handshake_state *hs, const uint8_t *pkt, int len,
		int window_ms, int want_format, int want_volume)
{
	int r = ctrl_out(handle, pkt, len);

	if (r < 0)
		return r;
	drain_rx(handle, hs, window_ms, want_format, want_volume);
	return 0;
}

/*
 * Brief if0 handshake, exactly as verified on hardware:
 *   PWR_ON   c0 { 05 20 seq 01 00 }
 *   PWR_SLEEP c1 { 05 21 seq 01 01 }
 *   FMT      c1 { 08 21 seq 03 02 09 10 }   (in=24k mono, out=48k stereo)
 *   PWR_ON   c1 { 05 21 seq 01 00 }
 *   VOL      c1 { 08 21 seq 08 03 04 vol 50 100 00 00 00 }
 * RX is drained between commands; the 0x08 format echo is verified.
 * Returns 0 to proceed (even if client=1 stayed silent -- warned),
 * or a negative libusb error on a fatal transfer failure.
 */
static int do_handshake(libusb_device_handle *handle, struct app *app,
		int *format_ok)
{
	struct handshake_state hs;
	uint8_t pkt[12];
	int r;

	memset(&hs, 0, sizeof(hs));
	hs.volume = app->volume;
	*format_ok = 0;

	drain_rx(handle, &hs, 60, 0, 0);

	/* PWR_ON, client 0 */
	pkt[0] = 0x05; pkt[1] = 0x20; pkt[2] = handshake_take_seq(&hs);
	pkt[3] = 0x01; pkt[4] = 0x00;
	r = handshake_send(handle, &hs, pkt, 5, 100, 0, 0);
	if (r < 0 || g_stop)
		return r < 0 ? r : LIBUSB_ERROR_INTERRUPTED;

	/* PWR_SLEEP, client 1 */
	pkt[0] = 0x05; pkt[1] = 0x21; pkt[2] = handshake_take_seq(&hs);
	pkt[3] = 0x01; pkt[4] = 0x01;
	r = handshake_send(handle, &hs, pkt, 5, 100, 0, 0);
	if (r < 0 || g_stop)
		return r < 0 ? r : LIBUSB_ERROR_INTERRUPTED;

	/* Format, client 1: AUDIO_CONTROL with in=0x09, out=0x10 */
	pkt[0] = 0x08; pkt[1] = 0x21; pkt[2] = handshake_take_seq(&hs);
	pkt[3] = 0x03; pkt[4] = 0x02;
	pkt[5] = GIP_FMT_IN_MONO_24K; pkt[6] = GIP_FMT_OUT_STEREO_48K;
	r = handshake_send(handle, &hs, pkt, 7, 250, 1, 0);
	if (r < 0 || g_stop)
		return r < 0 ? r : LIBUSB_ERROR_INTERRUPTED;

	/* PWR_ON, client 1 */
	pkt[0] = 0x05; pkt[1] = 0x21; pkt[2] = handshake_take_seq(&hs);
	pkt[3] = 0x01; pkt[4] = 0x00;
	r = handshake_send(handle, &hs, pkt, 5, 150, 0, 0);
	if (r < 0 || g_stop)
		return r < 0 ? r : LIBUSB_ERROR_INTERRUPTED;

	/* Volume, client 1: AUDIO_CONTROL, out_vol, 50..100 ramp, zeros */
	hs.vol_echo = 0;
	memset(pkt, 0, sizeof(pkt));
	pkt[0] = 0x08; pkt[1] = 0x21; pkt[2] = handshake_take_seq(&hs);
	pkt[3] = 0x08; pkt[4] = 0x03; pkt[5] = 0x04;
	pkt[6] = (uint8_t)app->volume; pkt[7] = 50; pkt[8] = 100;
	/* pkt[9..11] stay 0x00 */
	r = handshake_send(handle, &hs, pkt, 12, 150, 0, 1);
	if (r < 0 || g_stop)
		return r < 0 ? r : LIBUSB_ERROR_INTERRUPTED;

	if (hs.format_echo) {
		*format_ok = 1;
		log_info("headset format accepted (08 21 .. 03 02 09 10 echo seen)");
	} else {
		log_warn("no format echo from client=1 (Windows.Xbox.Input.Headset) -- "
			"earbuds/headset may be unplugged or unpowered; "
			"continuing anyway (try --no-handshake if it was already set up)");
	}
	if (hs.vol_echo)
		log_debug("volume echo seen for vol=%d", app->volume);
	else
		log_debug("no volume echo seen (device may still have accepted it)");

	return 0;
}

/* ------------------------------------------------------------------ */
/* Isochronous streaming on interface 1                               */
/* ------------------------------------------------------------------ */

struct iso_session {
	struct app *app;
	uint8_t iso_seq;
	uint64_t tone_pos;	/* frames generated in --tone mode */
	int tone_finished;
	int error_code;		/* transfer status / libusb error, 0 = none */
	int64_t last_cb_us;
	int64_t last_stat_us;
	int64_t dt_min_us;
	int64_t dt_max_us;
	uint64_t cb_count;
	uint64_t pkt_errors;
	uint64_t pkt_short;
	uint64_t in_pkts;
	uint64_t in_nonempty;
	uint64_t in_empty;
	uint64_t in_errors;
	int in_logged;
	int in_flight;
	int in_active;
	int watch_hotplug;	/* 1 if waiting for user to select sink (if0 untouched) */
	int hotplug_detected;
	int hotplug_reported;
	uint16_t in_flow_min;
	uint16_t in_flow_max;
	uint8_t in_last_seq;
	uint64_t in_seq_gaps;
};

struct iso_xfer {
	struct iso_session *session;
	struct libusb_transfer *transfer;
	unsigned char *buffer;
	int active;
};

static const char *transfer_status_str(int status)
{
	switch (status) {
	case LIBUSB_TRANSFER_COMPLETED: return "COMPLETED";
	case LIBUSB_TRANSFER_ERROR: return "ERROR";
	case LIBUSB_TRANSFER_TIMED_OUT: return "TIMED_OUT";
	case LIBUSB_TRANSFER_CANCELLED: return "CANCELLED";
	case LIBUSB_TRANSFER_STALL: return "STALL";
	case LIBUSB_TRANSFER_NO_DEVICE: return "NO_DEVICE";
	case LIBUSB_TRANSFER_OVERFLOW: return "OVERFLOW";
	default: return "UNKNOWN";
	}
}

static int16_t tone_sample(uint64_t frame_pos)
{
	double t = (double)frame_pos / (double)SAMPLE_RATE;
	double env, v;

	if (frame_pos >= TONE_FRAMES)
		return 0;
	env = exp(-1.2 * t);				/* gentle decay */
	if (t < 0.01)
		env *= t / 0.01;			/* 10 ms fade-in, no click */
	if (t > 2.3)
		env *= (2.5 - t) / 0.2;		/* fade out over last 200 ms */

	v = 0.20 * (sin(2.0 * M_PI * 523.25 * t) +	/* C5 */
		    0.6 * sin(2.0 * M_PI * 659.25 * t) +	/* E5 */
		    0.4 * sin(2.0 * M_PI * 783.99 * t)) / 2.0;	/* G5 */
	if (v > 1.0)
		v = 1.0;
	if (v < -1.0)
		v = -1.0;
	return (int16_t)lrint(v * env * 32767.0);
}

static int16_t sine_sample(uint64_t frame_pos)
{
	double t = (double)frame_pos / (double)SAMPLE_RATE;
	double env = 1.0;

	if (frame_pos >= SINE_FRAMES)
		return 0;
	if (t < 0.02)
		env = t / 0.02;			/* 20 ms fade-in */
	else if (t > 4.95)
		env = (5.0 - t) / 0.05;		/* 50 ms fade-out */
	return (int16_t)lrint(0.12 * env * sin(2.0 * M_PI * 440.0 * t) * 32767.0);
}

/* Fill nframes stereo S16LE into dst from the ring (PipeWire mode,
 * zero-padded on underrun) or the tone generator (--tone / --sine mode). */
static void fill_audio_frames(struct app *app, struct iso_session *session,
		int16_t *dst, uint32_t nframes)
{
	if (app->tone_mode) {
		uint32_t i;
		uint64_t limit = app->tone_mode == 2 ? SINE_FRAMES : TONE_FRAMES;

		for (i = 0; i < nframes; i++) {
			int16_t s = app->tone_mode == 2
				? sine_sample(session->tone_pos)
				: tone_sample(session->tone_pos);

			dst[i * CHANNELS] = s;
			dst[i * CHANNELS + 1] = s;
			session->tone_pos++;
		}
		if (session->tone_pos >= limit)
			session->tone_finished = 1;
		return;
	}

	{
		size_t got = ring_pop(&app->ring, dst, nframes);

		if (got < nframes) {
			uint64_t ev;

			memset(dst + got * CHANNELS, 0,
				(nframes - (uint32_t)got) * FRAME_BYTES);
			ev = atomic_fetch_add_explicit(&app->ring.underrun_events,
				1, memory_order_relaxed);
			atomic_fetch_add_explicit(&app->ring.underrun_frames,
				(uint64_t)(nframes - (uint32_t)got),
				memory_order_relaxed);
			if (g_debug && (ev == 0 || (ev % 256) == 0))
				log_debug("ring underrun #%llu: padded %u frames with silence",
					(unsigned long long)(ev + 1),
					(unsigned)(nframes - (uint32_t)got));
		}
	}
}

static void fill_transfer_buffer(struct iso_xfer *xfer)
{
	struct iso_session *session = xfer->session;
	int p;

	for (p = 0; p < ISO_PACKETS_PER_TRANSFER; p++) {
		unsigned char *pkt = xfer->buffer + p * ISO_PACKET_BYTES;

		/* 6-byte GIP header: { 0x60, 0x21, seq, 0xC0, 0x81, 0x00 } */
		pkt[0] = 0x60;
		pkt[1] = 0x21;
		session->iso_seq = seq_next_value(session->iso_seq);
		pkt[2] = session->iso_seq;
		pkt[3] = 0xC0;
		pkt[4] = 0x81;
		pkt[5] = 0x00;

		fill_audio_frames(session->app, session,
			(int16_t *)(pkt + ISO_HDR_BYTES), ISO_FRAMES_PER_PACKET);
	}
}

static void iso_in_cb(struct libusb_transfer *transfer)
{
	struct iso_session *session = transfer->user_data;
	int p, r;

	if (!session)
		return;
	session->in_active = 0;
	if (session->in_flight > 0)
		session->in_flight--;
	if (transfer->status != LIBUSB_TRANSFER_COMPLETED) {
		if (transfer->status != LIBUSB_TRANSFER_CANCELLED) {
			session->in_errors++;
			if (transfer->status == LIBUSB_TRANSFER_NO_DEVICE ||
			    session->watch_hotplug)
				atomic_store_explicit(&session->app->usb_error, 1,
					memory_order_release);
		}
		return;
	}
	for (p = 0; p < transfer->num_iso_packets; p++) {
		struct libusb_iso_packet_descriptor *d = &transfer->iso_packet_desc[p];
		const unsigned char *buf = transfer->buffer + p * ISO_IN_MAX_PKT;

		session->in_pkts++;
		if (d->status != LIBUSB_TRANSFER_COMPLETED) {
			session->in_errors++;
			continue;
		}
		if (d->actual_length > 0) {
			session->in_nonempty++;
			if (g_debug && session->in_logged < 6) {
				char prefix[48];
				snprintf(prefix, sizeof(prefix), "ep3_in(%uB):", d->actual_length);
				log_hex(prefix, buf, d->actual_length < 16 ? (int)d->actual_length : 16);
				session->in_logged++;
			}
			if (d->actual_length >= 6 && buf[0] == 0x60) {
				/* GIP IN header (4 B: 60 21 seq 32) + LE16 flow_rate word */
				uint16_t w = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
				if (session->in_flow_min == 0 || w < session->in_flow_min)
					session->in_flow_min = w;
				if (w > session->in_flow_max)
					session->in_flow_max = w;
				if (session->in_last_seq != 0 &&
				    buf[2] != seq_next_value(session->in_last_seq))
					session->in_seq_gaps++;
				session->in_last_seq = buf[2];

				/* Forward 24 kHz mono S16LE mic PCM (bytes 6..end) to PipeWire source. */
				if (!session->watch_hotplug && buf[1] == 0x21 &&
				    d->actual_length >= 8 &&
				    atomic_load_explicit(&session->app->pw_mic_streaming,
					    memory_order_acquire)) {
					size_t pcm_samples = (size_t)(d->actual_length - 6) / sizeof(int16_t);
					if (pcm_samples > 0)
						(void)mic_ring_push(&session->app->mic_ring,
							(const int16_t *)(buf + 6), pcm_samples);
				}
			}
		} else {
			session->in_empty++;
		}
	}
	if (!g_stop && !atomic_load_explicit(&session->app->usb_error, memory_order_acquire)) {
		r = libusb_submit_transfer(transfer);
		if (r == 0) {
			session->in_active = 1;
			session->in_flight++;
		} else if (r != LIBUSB_ERROR_NO_DEVICE) {
			session->in_errors++;
		}
	}
}

static void iso_transfer_cb(struct libusb_transfer *transfer)
{
	struct iso_xfer *xfer = transfer->user_data;
	struct iso_session *session;
	int r, p;
	int64_t now;

	if (!xfer || !xfer->session)
		return;
	session = xfer->session;
	xfer->active = 0;
	if (session->in_flight > 0)
		session->in_flight--;

	if (transfer->status != LIBUSB_TRANSFER_COMPLETED) {
		if (transfer->status == LIBUSB_TRANSFER_CANCELLED) {
			log_debug("iso transfer cancelled (shutdown)");
			return;
		}
		session->error_code = transfer->status;
		log_warn("iso transfer failed: %s -- headset disconnected?",
			transfer_status_str(transfer->status));
		atomic_store_explicit(&session->app->usb_error, 1,
			memory_order_release);
		return;
	}

	for (p = 0; p < transfer->num_iso_packets; p++) {
		if (transfer->iso_packet_desc[p].status != LIBUSB_TRANSFER_COMPLETED)
			session->pkt_errors++;
		else if (transfer->iso_packet_desc[p].actual_length != ISO_PACKET_BYTES)
			session->pkt_short++;
	}

	/* Resubmit USB transfer immediately -- zero mutex contention with PipeWire. */
	fill_transfer_buffer(xfer);
	r = libusb_submit_transfer(transfer);
	if (r < 0) {
		if (!session->error_code)
			session->error_code = r;
		if (!atomic_exchange_explicit(&session->app->usb_error, 1,
				memory_order_acq_rel)) {
			if (r == LIBUSB_ERROR_NO_DEVICE)
				log_info("dongle disconnected");
			else
				log_warn("resubmitting iso transfer failed: %s",
					libusb_error_name(r));
		}
		return;
	}
	xfer->active = 1;
	session->in_flight++;

	if (g_debug) {
		now = now_us();
		if (session->last_cb_us > 0) {
			int64_t dt = now - session->last_cb_us;
			if (session->cb_count == 0 || dt < session->dt_min_us)
				session->dt_min_us = dt;
			if (session->cb_count == 0 || dt > session->dt_max_us)
				session->dt_max_us = dt;
			session->cb_count++;
		}
		session->last_cb_us = now;
		if (session->last_stat_us == 0)
			session->last_stat_us = now;
		else if (now - session->last_stat_us >= 2000000LL) {
			struct app *a = session->app;
			log_debug("stat: cb=%llu dt=[%lld..%lld]us ring=%zu ur=%llu drop=%llu iso_err=%llu short=%llu in=%llu/%llu(err=%llu,w=[%u..%u])",
				(unsigned long long)session->cb_count,
				(long long)session->dt_min_us,
				(long long)session->dt_max_us,
				ring_available(&a->ring),
				(unsigned long long)atomic_load_explicit(&a->ring.underrun_events, memory_order_relaxed),
				(unsigned long long)atomic_load_explicit(&a->ring.dropped_frames, memory_order_relaxed),
				(unsigned long long)session->pkt_errors,
				(unsigned long long)session->pkt_short,
				(unsigned long long)session->in_nonempty,
				(unsigned long long)session->in_pkts,
				(unsigned long long)session->in_errors,
				(unsigned)session->in_flow_min,
				(unsigned)session->in_flow_max);
			session->cb_count = 0;
			session->dt_min_us = 0;
			session->dt_max_us = 0;
			session->in_flow_min = 0;
			session->in_flow_max = 0;
			session->last_stat_us = now;
		}
	}
}

/*
 * One USB session: [handshake on if0 -> release if0] -> claim if1
 * alt 1 -> [bring up PipeWire sink dynamically] -> stream iso until
 * stop/error/tone-done -> clean teardown (PW sink down, alt 0, release,
 * close). Returns 0 on clean stop/tone completion, 1 on retryable error,
 * 2 when the dongle was absent (quiet retry).
 */
static int usb_run_session(libusb_context *ctx, struct app *app,
		int *logged_absent, int *boot_retries, int64_t *last_hs_ms)
{
	int result = 1;
	int r, i;
	libusb_device_handle *handle = NULL;
	struct iso_xfer *xfers[ISO_NUM_TRANSFERS];
	struct libusb_transfer *in_xfer = NULL;
	unsigned char *in_buf = NULL;
	struct iso_session session;
	int claimed0 = 0, claimed1 = 0, alt_set = 0;
	int submitted = 0;
	int format_ok = 1;	/* assumed true with --no-handshake */
	int pw_up = 0;
	int was_absent = *logged_absent;
	int prev_streaming = 0;

	memset(xfers, 0, sizeof(xfers));
	memset(&session, 0, sizeof(session));
	session.app = app;
	atomic_store_explicit(&app->usb_error, 0, memory_order_release);

	handle = libusb_open_device_with_vid_pid(ctx, G7PRO_VID, G7PRO_PID);
	if (!handle) {
		if (!*logged_absent) {
			log_info("waiting for GameSir G7 Pro (3537:109c) dongle...");
			*logged_absent = 1;
		}
		*boot_retries = 0;
		result = 2;
		goto out;
	}
	*logged_absent = 0;
	if (was_absent && !app->tone_mode) {
		/* Give freshly plugged dongle/controller RF link time to announce client=1. */
		if (!sleep_ms_interruptible(1500)) {
			result = 0;
			goto out;
		}
	}

	/* Detach-on-claim (and auto-reattach on release) for if0/xpad. */
	r = libusb_set_auto_detach_kernel_driver(handle, 1);
	if (r < 0)
		log_warn("libusb_set_auto_detach_kernel_driver failed: %s (continuing)",
			libusb_error_name(r));

	if (!app->no_handshake) {
		format_ok = 0;

		r = libusb_claim_interface(handle, IF_CONTROL);
		if (r < 0) {
			log_warn("cannot claim interface 0 for handshake: %s "
				"(udev uaccess rule for 3537:109c in place?)",
				libusb_error_name(r));
			goto out;
		}
		claimed0 = 1;

		*last_hs_ms = now_ms();
		r = do_handshake(handle, app, &format_ok);

		/* Release if0 immediately, whatever happened, so the
		 * kernel auto-reattaches xpad for gamepad input. Audio
		 * on if1 keeps working with xpad owning if0 (verified). */
		{
			int rr = libusb_release_interface(handle, IF_CONTROL);

			claimed0 = 0;
			if (rr < 0)
				log_warn("releasing interface 0 failed: %s",
					libusb_error_name(rr));
			else
				log_info("released interface 0 -- xpad should reattach for gamepad input");
		}
		if (g_stop) {
			result = 0;
			goto out;
		}
		if (r < 0) {
			log_warn("handshake aborted: %s -- will retry",
				libusb_error_name(r));
			goto out;
		}
		/* Brief pause so xpad reattach can settle before if1. */
		if (!sleep_ms_interruptible(200)) {
			result = 0;
			goto out;
		}
	} else {
		log_info("skipping if0 handshake (--no-handshake)");
	}

	r = libusb_claim_interface(handle, IF_AUDIO);
	if (r < 0) {
		log_warn("cannot claim interface 1 for audio: %s",
			libusb_error_name(r));
		goto out;
	}
	claimed1 = 1;

	r = libusb_set_interface_alt_setting(handle, IF_AUDIO, ALT_AUDIO);
	if (r < 0) {
		log_warn("cannot set interface 1 alt 1 (iso endpoints): %s",
			libusb_error_name(r));
		goto out;
	}
	alt_set = 1;

	/* Always expose the PipeWire sink while the dongle is connected so the user
	 * can switch to it after plugging earbuds in. If client=1 hasn't echoed yet:
	 * retry up to 3 times right after plug-in, then keep if0 untouched until the
	 * user selects the sink (paused -> streaming), which triggers a handshake on demand. */
	if (!app->tone_mode) {
		if (!app->pw_loop) {
			ring_discard(&app->ring);
			if (pw_setup(app) < 0) {
				result = 1;
				goto out;
			}
			log_info("PipeWire sink \"GameSir G7 Pro Headset\" is up "
				"(node g7pro-headset); select it in KDE/pavucontrol/wpctl "
				"to hear it -- your default sink is unchanged");
		}
		pw_up = 1;
	}
	if (!app->tone_mode && !format_ok) {
		if (*boot_retries < 1) {
			(*boot_retries)++;
			log_info("headset not ready yet -- retrying handshake once in 2 s");
			result = 4;
			goto out;
		}
		/* Do NOT auto-re-handshake on PipeWire stream transitions: apps/games
		 * probing g7pro-headset or g7pro-mic would repeatedly detach xpad. */
		log_info("headset not detected yet -- leaving if0/xpad untouched "
			"(restart g7pro-audio after plugging earbuds in)");
	} else {
		*boot_retries = 0;
		log_info("streaming headset audio on interface 1 alt 1 (EP3 OUT 0x03, "
			"48 kHz stereo) -- vol=%d", app->volume);
		for (i = 0; i < ISO_NUM_TRANSFERS; i++) {
			xfers[i] = calloc(1, sizeof(*xfers[i]));
			if (!xfers[i]) {
				log_warn("out of memory allocating transfer %d", i);
				atomic_store_explicit(&app->usb_error, 1, memory_order_release);
				break;
			}
			xfers[i]->session = &session;
			xfers[i]->transfer = libusb_alloc_transfer(ISO_PACKETS_PER_TRANSFER);
			xfers[i]->buffer = malloc(ISO_TRANSFER_BYTES);
			if (!xfers[i]->transfer || !xfers[i]->buffer) {
				log_warn("out of memory for iso transfer %d", i);
				atomic_store_explicit(&app->usb_error, 1, memory_order_release);
				break;
			}
			memset(xfers[i]->buffer, 0, ISO_TRANSFER_BYTES);
			libusb_fill_iso_transfer(xfers[i]->transfer, handle, EP_AUDIO_OUT,
				xfers[i]->buffer, ISO_TRANSFER_BYTES,
				ISO_PACKETS_PER_TRANSFER, iso_transfer_cb, xfers[i], 1000);
			libusb_set_iso_packet_lengths(xfers[i]->transfer, ISO_PACKET_BYTES);
			fill_transfer_buffer(xfers[i]);

			r = libusb_submit_transfer(xfers[i]->transfer);
			if (r < 0) {
				log_warn("submitting iso transfer %d failed: %s", i,
					libusb_error_name(r));
				session.error_code = r;
				atomic_store_explicit(&app->usb_error, 1, memory_order_release);
				break;
			}
			xfers[i]->active = 1;
			session.in_flight++;
			submitted++;
		}
	}

	if (!atomic_load_explicit(&app->usb_error, memory_order_acquire)) {
		in_xfer = libusb_alloc_transfer(ISO_IN_PKTS);
		in_buf = calloc(1, ISO_IN_BUF_BYTES);
		if (in_xfer && in_buf) {
			libusb_fill_iso_transfer(in_xfer, handle, EP_AUDIO_IN,
				in_buf, ISO_IN_BUF_BYTES, ISO_IN_PKTS,
				iso_in_cb, &session, 1000);
			libusb_set_iso_packet_lengths(in_xfer, ISO_IN_MAX_PKT);
			if (libusb_submit_transfer(in_xfer) == 0) {
				session.in_active = 1;
				session.in_flight++;
			} else {
				log_debug("submitting EP3 IN transfer failed");
			}
		}
	}

	if (!atomic_load_explicit(&app->usb_error, memory_order_acquire)) {
		int64_t tone_deadline_ms = 0;

		while (!g_stop &&
		       !atomic_load_explicit(&app->usb_error, memory_order_acquire)) {
			struct timeval tv;

			if (session.watch_hotplug && !app->tone_mode) {
				int cur_s = atomic_load_explicit(&app->pw_streaming,
					memory_order_acquire) ||
					atomic_load_explicit(&app->pw_mic_streaming,
					memory_order_acquire);
				if (cur_s && !prev_streaming &&
				    (now_ms() - *last_hs_ms >= 15000)) {
					log_info("sink/mic selected -- trying headset handshake once");
					session.hotplug_detected = 1;
					break;
				}
				prev_streaming = cur_s;
			}

			if (app->tone_mode && session.tone_finished) {
				/* Let the queued pool drain instead of clipping the tail. */
				if (tone_deadline_ms == 0)
					tone_deadline_ms = now_ms() + 150;
				else if (now_ms() >= tone_deadline_ms)
					break;
				tv.tv_sec = 0;
				tv.tv_usec = 10000;
			} else {
				tv.tv_sec = 0;
				tv.tv_usec = 100000;
			}

			r = libusb_handle_events_timeout(ctx, &tv);
			if (r < 0 && r != LIBUSB_ERROR_INTERRUPTED &&
			    r != LIBUSB_ERROR_TIMEOUT) {
				log_warn("libusb_handle_events failed: %s",
					libusb_error_name(r));
				session.error_code = r;
				atomic_store_explicit(&app->usb_error, 1,
					memory_order_release);
				break;
			}
		}
	}

	result = atomic_load_explicit(&app->usb_error, memory_order_acquire) ? 1 : 0;
	if (session.hotplug_detected)
		result = 3;
	if (g_stop)
		result = 0;

out:
	if (pw_up && result != 3 && result != 4) {
		pw_teardown(app);
		log_info("PipeWire sink \"GameSir G7 Pro Headset\" removed");
	}
	if (handle && session.in_flight > 0) {
		int64_t drain_deadline = now_ms() + 500;

		if (session.in_active && in_xfer)
			libusb_cancel_transfer(in_xfer);
		for (i = 0; i < submitted; i++)
			if (xfers[i] && xfers[i]->active)
				libusb_cancel_transfer(xfers[i]->transfer);
		while (session.in_flight > 0 && now_ms() < drain_deadline) {
			struct timeval tv;

			tv.tv_sec = 0;
			tv.tv_usec = 20000;
			if (libusb_handle_events_timeout(ctx, &tv) < 0)
				break;
		}
	}
	if (session.in_flight == 0) {
		if (in_xfer)
			libusb_free_transfer(in_xfer);
		free(in_buf);
		for (i = 0; i < ISO_NUM_TRANSFERS; i++) {
			if (!xfers[i])
				continue;
			if (xfers[i]->transfer)
				libusb_free_transfer(xfers[i]->transfer);
			free(xfers[i]->buffer);
			free(xfers[i]);
		}
	}

	if (handle && alt_set) {
		r = libusb_set_interface_alt_setting(handle, IF_AUDIO, 0);
		if (r < 0)
			log_debug("setting interface 1 alt 0 on teardown failed: %s",
				libusb_error_name(r));
	}
	if (handle && claimed1) {
		r = libusb_release_interface(handle, IF_AUDIO);
		if (r < 0)
			log_debug("releasing interface 1 failed: %s",
				libusb_error_name(r));
	}
	if (handle && claimed0) {
		r = libusb_release_interface(handle, IF_CONTROL);
		if (r < 0)
			log_debug("releasing interface 0 failed: %s",
				libusb_error_name(r));
	}
	if (handle)
		libusb_close(handle);

	return result;
}

/* ------------------------------------------------------------------ */
/* CLI                                                                */
/* ------------------------------------------------------------------ */

static void usage(FILE *out)
{
	fprintf(out,
		"Usage: g7pro-audio [options]\n"
		"\n"
		"PipeWire headset output bridge for the GameSir G7 Pro\n"
		"(3537:109c, 2.4G Xbox GIP). Output only. Does not change\n"
		"your default sink -- select \"GameSir G7 Pro Headset\" in\n"
		"KDE / pavucontrol / wpctl when you want the earbuds.\n"
		"\n"
		"Options:\n"
		"  --vol N          headset output volume, 0-100 (default 80)\n"
		"  --no-handshake   skip the interface-0 handshake, stream directly\n"
		"  --tone           play a 2.5 s chime instead of PipeWire (hardware test)\n"
		"  --sine           play a flat 5 s 440 Hz sine (pitch-warble test)\n"
		"  --debug, -v      verbose debug logging\n"
		"  --help, -h       show this help and exit\n"
		"\n"
		"Stop with Ctrl-C.\n");
}

static int parse_volume(const char *s, int *out)
{
	char *end = NULL;
	long v;

	errno = 0;
	v = strtol(s, &end, 10);
	if (errno != 0 || !end || *end != '\0' || end == s || v < 0 || v > 100)
		return -1;
	*out = (int)v;
	return 0;
}

struct options {
	int volume;
	int no_handshake;
	int tone_mode;		/* 0 = PipeWire, 1 = chord, 2 = pure 440 Hz sine */
	int debug;
};

/* Returns 0 ok, 1 help requested (already printed), 2 usage error. */
static int parse_args(int argc, char **argv, struct options *opts)
{
	int i;

	opts->volume = DEFAULT_VOLUME;
	opts->no_handshake = 0;
	opts->tone_mode = 0;
	opts->debug = 0;

	for (i = 1; i < argc; i++) {
		const char *arg = argv[i];

		if (strcmp(arg, "--help") == 0 || strcmp(arg, "-h") == 0) {
			usage(stdout);
			return 1;
		} else if (strcmp(arg, "--vol") == 0) {
			if (i + 1 >= argc || parse_volume(argv[++i], &opts->volume) < 0) {
				fprintf(stderr, "g7pro-audio: --vol needs a value 0-100\n");
				usage(stderr);
				return 2;
			}
		} else if (strncmp(arg, "--vol=", 6) == 0) {
			if (parse_volume(arg + 6, &opts->volume) < 0) {
				fprintf(stderr, "g7pro-audio: --vol needs a value 0-100\n");
				usage(stderr);
				return 2;
			}
		} else if (strcmp(arg, "--no-handshake") == 0) {
			opts->no_handshake = 1;
		} else if (strcmp(arg, "--tone") == 0) {
			opts->tone_mode = 1;
		} else if (strcmp(arg, "--sine") == 0) {
			opts->tone_mode = 2;
		} else if (strcmp(arg, "--debug") == 0 || strcmp(arg, "-v") == 0) {
			opts->debug = 1;
		} else {
			fprintf(stderr, "g7pro-audio: unknown option: %s\n", arg);
			usage(stderr);
			return 2;
		}
	}
	return 0;
}

int main(int argc, char **argv)
{
	struct options opts;
	struct app app;
	struct sigaction sa;
	int pr, rc, exit_code = 0;

	pr = parse_args(argc, argv, &opts);
	if (pr == 1)
		return 0;
	if (pr == 2)
		return 2;

	g_debug = opts.debug;

	memset(&app, 0, sizeof(app));
	app.volume = opts.volume;
	app.no_handshake = opts.no_handshake;
	app.tone_mode = opts.tone_mode;
	atomic_init(&app.pw_format, SPA_AUDIO_FORMAT_S16_LE);
	atomic_init(&app.pw_rate, SAMPLE_RATE);
	atomic_init(&app.pw_channels, CHANNELS);
	atomic_init(&app.usb_error, 0);

	if (ring_init(&app.ring) < 0 || mic_ring_init(&app.mic_ring) < 0) {
		log_warn("failed to allocate ring buffer");
		ring_free(&app.ring);
		mic_ring_free(&app.mic_ring);
		return 1;
	}

	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = on_signal;
	sigemptyset(&sa.sa_mask);
	sa.sa_flags = 0;	/* no SA_RESTART: sleeps/event waits wake up */
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);

	if (!app.tone_mode) {
		if (g_debug && !getenv("PW_DEBUG"))
			setenv("PW_DEBUG", "4", 0);
		pw_init(&argc, &argv);
	} else {
		log_info("tone mode: playing a %s to the headset, no PipeWire",
			app.tone_mode == 2 ? "flat 5 s 440 Hz sine" : "2.5 s chime");
	}

	{
		libusb_context *ctx = NULL;
		int logged_absent = 0;
		int boot_retries = 0;
		int64_t last_hs_ms = 0;

		if (libusb_init(&ctx) < 0) {
			log_warn("libusb_init failed");
			if (!app.tone_mode) {
				pw_teardown(&app);
				pw_deinit();
			}
			ring_free(&app.ring);
			return 1;
		}

		for (;;) {
			rc = usb_run_session(ctx, &app, &logged_absent,
				&boot_retries, &last_hs_ms);

			if (g_stop) {
				exit_code = 0;
				break;
			}
			if (app.tone_mode) {
				exit_code = rc == 0 ? 0 : 1;
				break;
			}
			if (rc == 3) {
				/* User selected the sink/mic after plugging earbuds in:
				 * try once (do NOT reset boot_retries to avoid spamming if0). */
				if (!sleep_ms_interruptible(200)) {
					exit_code = 0;
					break;
				}
				continue;
			}
			if (rc != 2 && rc != 4)
				log_warn("USB session ended (rc=%d); retrying in %d ms "
					"(Ctrl-C to stop)", rc, RECONNECT_DELAY_MS);
			ring_discard(&app.ring);
			mic_ring_discard(&app.mic_ring);
			if (!sleep_ms_interruptible(RECONNECT_DELAY_MS)) {
				exit_code = 0;
				break;
			}
		}

		libusb_exit(ctx);
	}

	if (g_debug) {
		log_debug("stats: ring underruns=%llu events (%llu frames padded), "
			"dropped=%llu frames, ring buffered=%zu frames",
			(unsigned long long)atomic_load(&app.ring.underrun_events),
			(unsigned long long)atomic_load(&app.ring.underrun_frames),
			(unsigned long long)atomic_load(&app.ring.dropped_frames),
			ring_available(&app.ring));
	}

	if (!app.tone_mode) {
		pw_teardown(&app);
		pw_deinit();
	}

	ring_free(&app.ring);
	mic_ring_free(&app.mic_ring);
	log_info("stopped cleanly");
	return exit_code;
}
