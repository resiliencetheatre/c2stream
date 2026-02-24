// c2receiver.c (final w/ adaptive jitter buffer + improved stats)
// Receive UDP packets containing (header + Codec2 frames), jitter-buffer them,
// then decode/play at steady timing (8kHz mono S16_LE) via ALSA.
//
// Build: gcc -O2 -Wall c2receiver.c -o c2receiver -lasound -lcodec2
//
// Examples:
//   ./c2receiver -p 5000 -D default -j 100 -t 1000 -v
//   ./c2receiver -p 5000 -D pulse   -j 120 -t 1000 -v --adapt-min-ms 400
//
// Notes:
// - Adaptive drift control via HOLD (duplicate) and SKIP (drop) in packet domain.
// - HOLD: play audio but do not consume a packet (slows down).
// - SKIP: consume an extra packet index (speeds up).
// - Designed for dev/testing; simple, robust, no resampler.

#include <alsa/asoundlib.h>
#include <errno.h>
#include <getopt.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <codec2/codec2.h>

static volatile sig_atomic_t g_stop = 0;
static void on_sigint(int sig) { (void)sig; g_stop = 1; }

static void die_alsa(const char* what, int err) {
  fprintf(stderr, "%s: %s\n", what, snd_strerror(err));
  exit(1);
}
static void die_errno(const char* what) {
  fprintf(stderr, "%s: %s\n", what, strerror(errno));
  exit(1);
}

static int parse_mode(int bps) {
  switch (bps) {
    case 3200: return CODEC2_MODE_3200;
    case 2400: return CODEC2_MODE_2400;
    case 1600: return CODEC2_MODE_1600;
    case 1400: return CODEC2_MODE_1400;
    case 1300: return CODEC2_MODE_1300;
    case 1200: return CODEC2_MODE_1200;
#if defined(CODEC2_MODE_700)
    case 700:  return CODEC2_MODE_700;
#elif defined(CODEC2_MODE_700C)
    case 700:  return CODEC2_MODE_700C;
#endif
    default:
      fprintf(stderr, "Unsupported mode %d. Try 3200,2400,1600,1400,1300,1200,700.\n", bps);
      exit(1);
  }
}

#pragma pack(push, 1)
typedef struct {
  uint32_t magic;          // 'C2JB'
  uint32_t seq;            // packet sequence number
  uint16_t mode_bps;       // e.g. 3200
  uint8_t  frames_per_pkt; // codec frames in payload
  uint8_t  bytes_per_fr;   // encoded bytes per frame
} c2jb_hdr_t;
#pragma pack(pop)

static uint32_t u32be(const void* p) {
  uint32_t v;
  memcpy(&v, p, 4);
  return ntohl(v);
}
static uint16_t u16be(const void* p) {
  uint16_t v;
  memcpy(&v, p, 2);
  return ntohs(v);
}

static int64_t now_ns(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

#define JB_SLOTS 256

typedef struct {
  int valid;
  uint32_t seq;
  size_t payload_len;
  uint8_t* payload;
} jb_slot_t;

static int32_t seq_diff(uint32_t a, uint32_t b) { return (int32_t)(a - b); }

static void jb_invalidate_all(jb_slot_t* slots) {
  for (int i = 0; i < JB_SLOTS; i++) slots[i].valid = 0;
}

static void reset_stream_state(
    jb_slot_t* slots,
    int* started,
    int* have_any,
    uint32_t* start_seq,
    uint32_t* next_play_seq,
    uint32_t* highest_seq,
    int64_t* last_rx_ns,
    int16_t* last_good_pcm,
    size_t last_good_samples,
    snd_pcm_t* play)
{
  jb_invalidate_all(slots);

  *started = 0;
  *have_any = 0;
  *start_seq = 0;
  *next_play_seq = 0;
  *highest_seq = 0;
  *last_rx_ns = 0;

  if (last_good_pcm && last_good_samples) {
    memset(last_good_pcm, 0, last_good_samples * sizeof(int16_t));
  }

  if (play) {
    snd_pcm_drop(play);
    snd_pcm_prepare(play);
  }
}

enum {
  OPT_ADAPT_MIN_MS = 1000,
  OPT_ADAPT_LOW_STREAK,
  OPT_ADAPT_LOW_DELTA,
  OPT_ADAPT_HIGH_DELTA,
  OPT_ALSA_LAT_US
};

static struct option long_opts[] = {
  {"adapt-min-ms",    required_argument, 0, OPT_ADAPT_MIN_MS},
  {"adapt-low-streak",required_argument, 0, OPT_ADAPT_LOW_STREAK},
  {"adapt-low-delta", required_argument, 0, OPT_ADAPT_LOW_DELTA},
  {"adapt-high-delta",required_argument, 0, OPT_ADAPT_HIGH_DELTA},
  {"alsa-lat-us",     required_argument, 0, OPT_ALSA_LAT_US},
  {0,0,0,0}
};

int main(int argc, char** argv) {
  const char* dev = "default";
  int listen_port = 5000;

  int jb_ms = 60;
  int timeout_ms = 700;
  int prefer_repeat = 1;

  // Debug options
  int verbose = 0;
  int stats_interval_ms = 1000;

  // Adaptive tuning knobs
  int adapt_min_ms = 500;        // minimum time between adapt events
  int adapt_low_streak = 3;      // require N consecutive low-fill ticks before HOLD
  int adapt_low_delta = 1;       // low threshold = target - adapt_low_delta
  int adapt_high_delta = 2;      // high threshold = target + adapt_high_delta

  // ALSA latency
  int alsa_latency_us = 100000;

  int opt;
  while ((opt = getopt_long(argc, argv, "D:p:j:t:sV:vh", long_opts, NULL)) != -1) {
    switch (opt) {
      case 'D': dev = optarg; break;
      case 'p': listen_port = atoi(optarg); break;
      case 'j': jb_ms = atoi(optarg); break;
      case 't': timeout_ms = atoi(optarg); break;
      case 's': prefer_repeat = 0; break;
      case 'v': verbose = 1; break;
      case 'V': stats_interval_ms = atoi(optarg); break;
      case OPT_ADAPT_MIN_MS: adapt_min_ms = atoi(optarg); break;
      case OPT_ADAPT_LOW_STREAK: adapt_low_streak = atoi(optarg); break;
      case OPT_ADAPT_LOW_DELTA: adapt_low_delta = atoi(optarg); break;
      case OPT_ADAPT_HIGH_DELTA: adapt_high_delta = atoi(optarg); break;
      case OPT_ALSA_LAT_US: alsa_latency_us = atoi(optarg); break;
      case 'h':
      default:
        fprintf(stderr,
          "Usage: %s [-D alsa_dev] [-p port] [-j jitter_ms] [-t timeout_ms] [-s] [-v] [-V stats_ms]\n"
          "          [--adapt-min-ms N] [--adapt-low-streak N] [--adapt-low-delta N] [--adapt-high-delta N]\n"
          "          [--alsa-lat-us N]\n"
          "\n"
          "Defaults: -D default -p 5000 -j 60 -t 700 (repeat-last PLC; use -s for silence)\n"
          "Debug: -v enable stats, -V interval (ms, default 1000)\n"
          "Adapt: --adapt-min-ms 500, --adapt-low-streak 3, --adapt-low-delta 1, --adapt-high-delta 2\n"
          "ALSA: --alsa-lat-us 100000\n",
          argv[0]);
        return 1;
    }
  }

  if (jb_ms < 0) jb_ms = 0;
  if (jb_ms > 5000) jb_ms = 5000;
  if (timeout_ms < 50) timeout_ms = 50;
  if (timeout_ms > 60000) timeout_ms = 60000;

  if (stats_interval_ms < 200) stats_interval_ms = 200;
  if (stats_interval_ms > 60000) stats_interval_ms = 60000;

  if (adapt_min_ms < 0) adapt_min_ms = 0;
  if (adapt_min_ms > 60000) adapt_min_ms = 60000;
  if (adapt_low_streak < 1) adapt_low_streak = 1;
  if (adapt_low_streak > 100) adapt_low_streak = 100;
  if (adapt_low_delta < 0) adapt_low_delta = 0;
  if (adapt_low_delta > 50) adapt_low_delta = 50;
  if (adapt_high_delta < 0) adapt_high_delta = 0;
  if (adapt_high_delta > 50) adapt_high_delta = 50;

  if (alsa_latency_us < 2000) alsa_latency_us = 2000;
  if (alsa_latency_us > 2000000) alsa_latency_us = 2000000;

  signal(SIGINT, on_sigint);
  signal(SIGTERM, on_sigint);

  // ALSA playback
  snd_pcm_t* play = NULL;
  int err = snd_pcm_open(&play, dev, SND_PCM_STREAM_PLAYBACK, 0);
  if (err < 0) die_alsa("snd_pcm_open(playback)", err);

  err = snd_pcm_set_params(
      play,
      SND_PCM_FORMAT_S16_LE,
      SND_PCM_ACCESS_RW_INTERLEAVED,
      1,
      8000,
      1,
      (unsigned int)alsa_latency_us);
  if (err < 0) die_alsa("snd_pcm_set_params(playback)", err);

  // UDP bind
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) die_errno("socket");

  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  int rcvbuf = 1 << 20;
  setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons((uint16_t)listen_port);
  if (bind(fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) die_errno("bind");

  // Jitter buffer
  jb_slot_t slots[JB_SLOTS];
  memset(slots, 0, sizeof(slots));

  // Learned params
  int mode_bps = 0, frames_per_pkt = 0, bytes_per_fr = 0, spf = 0;
  struct CODEC2* c2 = NULL;

  // Playout state
  int started = 0, have_any = 0;
  uint32_t start_seq = 0, next_play_seq = 0, highest_seq = 0;

  int target_prefill_pkts = 0;
  int64_t tick_ns = 0;
  int64_t next_tick_time = 0;

  // Timeout
  int64_t last_rx_ns = 0;
  const int64_t rx_timeout_ns = (int64_t)timeout_ms * 1000000LL;

  // PLC
  int16_t* last_good_pcm = NULL;
  size_t last_good_samples = 0;

  // Packet buffer
  uint8_t recvbuf[2048];

  // Debug counters
  uint64_t dbg_pkts_rx = 0, dbg_pkts_stored = 0;
  uint64_t dbg_pkts_drop_late = 0, dbg_pkts_drop_window = 0, dbg_pkts_drop_fmt = 0;
  uint64_t dbg_restarts = 0, dbg_timeouts = 0;
  uint64_t dbg_play_ticks = 0, dbg_play_missing = 0, dbg_alsa_xruns = 0;
  uint64_t dbg_adapt_hold = 0, dbg_adapt_skip = 0;
  uint64_t dbg_pkts_consumed = 0; // packets consumed (next_play_seq advanced normally)

  // Per-interval deltas
  uint64_t last_rx = 0, last_play = 0, last_miss = 0, last_cons = 0, last_hold = 0, last_skip = 0;

  int64_t next_stats_ns = now_ns() + (int64_t)stats_interval_ms * 1000000LL;

  // Adaptive control state
  int low_streak = 0;
  int64_t last_adapt_ns = 0;

  struct pollfd pfd;
  memset(&pfd, 0, sizeof(pfd));
  pfd.fd = fd;
  pfd.events = POLLIN;

  while (!g_stop) {
    int timeout_poll_ms;
    if (!started) {
      timeout_poll_ms = 200;
    } else {
      int64_t n = now_ns();
      int64_t d = next_tick_time - n;
      timeout_poll_ms = (d <= 0) ? 0 : (int)(d / 1000000LL);
      if (timeout_poll_ms > 50) timeout_poll_ms = 50;
    }

    int pr = poll(&pfd, 1, timeout_poll_ms);
    if (pr < 0) {
      if (errno == EINTR) continue;
      fprintf(stderr, "poll: %s\n", strerror(errno));
      continue;
    }

    // Receive packets
    if (pr > 0 && (pfd.revents & POLLIN)) {
      for (;;) {
        ssize_t n = recvfrom(fd, recvbuf, sizeof(recvbuf), MSG_DONTWAIT, NULL, NULL);
        if (n < 0) {
          if (errno == EAGAIN || errno == EWOULDBLOCK) break;
          if (errno == EINTR) break;
          fprintf(stderr, "recvfrom: %s\n", strerror(errno));
          break;
        }
        if ((size_t)n < sizeof(c2jb_hdr_t)) continue;

        dbg_pkts_rx++;

        c2jb_hdr_t hdr;
        memcpy(&hdr, recvbuf, sizeof(hdr));

        if (u32be(&hdr.magic) != 0x43324A42u) continue;

        uint32_t seq = u32be(&hdr.seq);
        int m_bps = (int)u16be(&hdr.mode_bps);
        int fpp = (int)hdr.frames_per_pkt;
        int bpf = (int)hdr.bytes_per_fr;
        if (fpp <= 0 || fpp > 20) continue;
        if (bpf <= 0 || bpf > 255) continue;

        size_t payload_len = (size_t)n - sizeof(c2jb_hdr_t);
        const uint8_t* payload = recvbuf + sizeof(c2jb_hdr_t);

        // Restart detection (seq jump backwards)
        if (have_any && started) {
          int32_t behind = seq_diff(seq, next_play_seq);
          if (behind < -(JB_SLOTS / 4)) {
            dbg_restarts++;
            if (c2) { codec2_destroy(c2); c2 = NULL; }
            reset_stream_state(slots, &started, &have_any, &start_seq, &next_play_seq, &highest_seq,
                               &last_rx_ns, last_good_pcm, last_good_samples, play);
          }
        }

        // Initialize stream on first packet
        if (!have_any) {
          mode_bps = m_bps;
          frames_per_pkt = fpp;
          bytes_per_fr = bpf;

          c2 = codec2_create(parse_mode(mode_bps));
          if (!c2) { fprintf(stderr, "codec2_create failed\n"); return 1; }
          spf = codec2_samples_per_frame(c2);

          tick_ns = (int64_t)frames_per_pkt * (int64_t)spf * 1000000000LL / 8000LL;
          double pkt_ms = (double)tick_ns / 1000000.0;

          target_prefill_pkts = (pkt_ms <= 0.0) ? 1 : (int)((double)jb_ms / pkt_ms + 0.999);
          if (target_prefill_pkts < 1) target_prefill_pkts = 1;
          if (target_prefill_pkts > (JB_SLOTS / 2)) target_prefill_pkts = (JB_SLOTS / 2);

          free(last_good_pcm);
          last_good_samples = (size_t)spf * (size_t)frames_per_pkt;
          last_good_pcm = (int16_t*)calloc(last_good_samples, sizeof(int16_t));
          if (!last_good_pcm) { fprintf(stderr, "Out of memory\n"); return 1; }

          jb_invalidate_all(slots);

          have_any = 1;
          started = 0;
          start_seq = seq;
          next_play_seq = seq;
          highest_seq = seq;
          last_rx_ns = now_ns();

          low_streak = 0;
          last_adapt_ns = 0;

          fprintf(stderr,
                  "Stream: mode=%d bps, frames/pkt=%d, bytes/frame=%d, spf=%d\n"
                  "Tick ~%.1f ms, jitter target=%d ms => prefill=%d pkts, timeout=%d ms\n"
                  "Adapt: min=%d ms, low_streak=%d, low=target-%d, high=target+%d\n"
                  "ALSA latency: %d us\n",
                  mode_bps, frames_per_pkt, bytes_per_fr, spf,
                  pkt_ms, jb_ms, target_prefill_pkts, timeout_ms,
                  adapt_min_ms, adapt_low_streak, adapt_low_delta, adapt_high_delta,
                  alsa_latency_us);
        } else {
          if (m_bps != mode_bps || fpp != frames_per_pkt || bpf != bytes_per_fr) {
            dbg_pkts_drop_fmt++;
            continue;
          }
          last_rx_ns = now_ns();
        }

        if (seq_diff(seq, highest_seq) > 0) highest_seq = seq;

        // Drop already-late packets
        if (started && seq_diff(seq, next_play_seq) < 0) {
          dbg_pkts_drop_late++;
          continue;
        }

        // Window check
        uint32_t base = started ? next_play_seq : start_seq;
        int32_t d = seq_diff(seq, base);
        if (d < 0 || d >= JB_SLOTS) {
          dbg_pkts_drop_window++;
          continue;
        }

        // Store
        int idx = (int)(seq % JB_SLOTS);
        jb_slot_t* s = &slots[idx];

        size_t max_pl = (size_t)bytes_per_fr * (size_t)frames_per_pkt;
        if (!s->payload) {
          s->payload = (uint8_t*)malloc(max_pl);
          if (!s->payload) { fprintf(stderr, "Out of memory\n"); return 1; }
        }

        size_t copy_len = payload_len;
        if (copy_len > max_pl) copy_len = max_pl;

        memcpy(s->payload, payload, copy_len);
        s->payload_len = copy_len;
        s->seq = seq;
        s->valid = 1;

        dbg_pkts_stored++;

        // Start playout once prefilled
        if (!started) {
          int32_t span = seq_diff(highest_seq, start_seq) + 1;
          if (span >= target_prefill_pkts) {
            started = 1;
            next_play_seq = start_seq;
            next_tick_time = now_ns();
            fprintf(stderr, "Playout started at seq=%u\n", next_play_seq);
          }
        }
      }
    }

    // Playout tick
    if (started && have_any) {
      int64_t tnow = now_ns();
      if (tnow >= next_tick_time) {
        dbg_play_ticks++;

        // Timeout: stream stopped
        if (last_rx_ns != 0 && (tnow - last_rx_ns) > rx_timeout_ns) {
          dbg_timeouts++;
          if (c2) { codec2_destroy(c2); c2 = NULL; }
          reset_stream_state(slots, &started, &have_any, &start_seq, &next_play_seq, &highest_seq,
                             &last_rx_ns, last_good_pcm, last_good_samples, play);
        } else {
          // ---- Adaptive hold/skip ----
          int32_t fill_pkts = seq_diff(highest_seq, next_play_seq) + 1;
          if (fill_pkts < 0) fill_pkts = 0;

          int target = target_prefill_pkts;
          int low = target - adapt_low_delta;
          int high = target + adapt_high_delta;
          if (low < 0) low = 0;

          int can_adapt = (last_adapt_ns == 0) ||
                          (tnow - last_adapt_ns > (int64_t)adapt_min_ms * 1000000LL);

          if (fill_pkts <= low) low_streak++;
          else low_streak = 0;

          int do_hold = 0;
          int do_skip = 0;

          if (can_adapt && low_streak >= adapt_low_streak && fill_pkts <= low) do_hold = 1;
          if (can_adapt && fill_pkts >= high) do_skip = 1;

          if (do_skip) {
            // Drop one packet
            next_play_seq++;
            dbg_adapt_skip++;
            last_adapt_ns = tnow;
          }

          // Decode/play current packet (or PLC)
          const uint32_t want = next_play_seq;
          const int idx = (int)(want % JB_SLOTS);
          jb_slot_t* s = &slots[idx];

          int16_t* out_pcm = (int16_t*)alloca(last_good_samples * sizeof(int16_t));
          memset(out_pcm, 0, last_good_samples * sizeof(int16_t));

          int have_pkt = (s->valid && s->seq == want);
          if (have_pkt) {
            int frames_avail = (int)(s->payload_len / (size_t)bytes_per_fr);
            if (frames_avail > frames_per_pkt) frames_avail = frames_per_pkt;

            for (int i = 0; i < frames_avail; i++) {
              codec2_decode(c2,
                            (short*)(out_pcm + (size_t)i * (size_t)spf),
                            s->payload + (size_t)i * (size_t)bytes_per_fr);
            }

            if (frames_avail < frames_per_pkt) {
              memset(out_pcm + (size_t)frames_avail * (size_t)spf, 0,
                     (size_t)(frames_per_pkt - frames_avail) * (size_t)spf * sizeof(int16_t));
            }

            memcpy(last_good_pcm, out_pcm, last_good_samples * sizeof(int16_t));
            s->valid = 0;
          } else {
            dbg_play_missing++;
            if (prefer_repeat) {
              memcpy(out_pcm, last_good_pcm, last_good_samples * sizeof(int16_t));
            }
          }

          int wrote = snd_pcm_writei(play, out_pcm, (snd_pcm_uframes_t)last_good_samples);
          if (wrote == -EPIPE) {
            dbg_alsa_xruns++;
            snd_pcm_prepare(play);
            next_tick_time = now_ns();
          } else if (wrote < 0) {
            fprintf(stderr, "snd_pcm_writei: %s\n", snd_strerror(wrote));
            snd_pcm_prepare(play);
          }

          if (do_hold) {
            dbg_adapt_hold++;
            last_adapt_ns = tnow;
            // do not consume packet
          } else {
            next_play_seq++;
            dbg_pkts_consumed++;
          }

          next_tick_time += tick_ns;

          // If we fell behind badly, resync time.
          if (now_ns() - next_tick_time > 5 * tick_ns) {
            next_tick_time = now_ns() + tick_ns;
          }
        }
      }
    }

    // Periodic stats
    if (verbose) {
      int64_t t = now_ns();
      if (t >= next_stats_ns) {
        next_stats_ns = t + (int64_t)stats_interval_ms * 1000000LL;

        if (have_any) {
          int32_t fill_pkts = seq_diff(highest_seq, next_play_seq) + 1;
          if (fill_pkts < 0) fill_pkts = 0;

          int64_t rx_age_ms = -1;
          if (last_rx_ns != 0) rx_age_ms = (t - last_rx_ns) / 1000000LL;

          uint64_t rx_delta = dbg_pkts_rx - last_rx;
          uint64_t play_delta = dbg_play_ticks - last_play;
          uint64_t miss_delta = dbg_play_missing - last_miss;
          uint64_t cons_delta = dbg_pkts_consumed - last_cons;
          uint64_t hold_delta = dbg_adapt_hold - last_hold;
          uint64_t skip_delta = dbg_adapt_skip - last_skip;

          last_rx = dbg_pkts_rx;
          last_play = dbg_play_ticks;
          last_miss = dbg_play_missing;
          last_cons = dbg_pkts_consumed;
          last_hold = dbg_adapt_hold;
          last_skip = dbg_adapt_skip;

          // Meaningful drift indicator now: received - consumed (holds will show up here)
          int64_t drift_rcv_cons = (int64_t)dbg_pkts_rx - (int64_t)dbg_pkts_consumed;

          fprintf(stderr,
                  "[stats] fill=%d pkts, rx_age=%lld ms, rx/s=%llu, play/s=%llu, consume/s=%llu, "
                  "miss/s=%llu, hold/s=%llu, skip/s=%llu, "
                  "drop_late=%llu, drop_win=%llu, drop_fmt=%llu, restarts=%llu, timeouts=%llu, alsa_xruns=%llu, "
                  "drift(rx-consume)=%lld\n",
                  (int)fill_pkts,
                  (long long)rx_age_ms,
                  (unsigned long long)rx_delta,
                  (unsigned long long)play_delta,
                  (unsigned long long)cons_delta,
                  (unsigned long long)miss_delta,
                  (unsigned long long)hold_delta,
                  (unsigned long long)skip_delta,
                  (unsigned long long)dbg_pkts_drop_late,
                  (unsigned long long)dbg_pkts_drop_window,
                  (unsigned long long)dbg_pkts_drop_fmt,
                  (unsigned long long)dbg_restarts,
                  (unsigned long long)dbg_timeouts,
                  (unsigned long long)dbg_alsa_xruns,
                  (long long)drift_rcv_cons);
        }
      }
    }
  }

  fprintf(stderr, "Stopping...\n");

  if (play) snd_pcm_drop(play);
  if (play) snd_pcm_close(play);
  close(fd);

  if (c2) codec2_destroy(c2);
  for (int i = 0; i < JB_SLOTS; i++) free(slots[i].payload);
  free(last_good_pcm);

  return 0;
}
