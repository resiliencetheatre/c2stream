// c2receiver.c
// Receive UDP, decode Codec2, play 8kHz mono S16_LE via ALSA.
// Improved termination with Ctrl+C by using poll() and non-blocking recv.
//
// Build: gcc -O2 -Wall c2receiver.c -o c2receiver -lasound -lcodec2
//
// Example:
//   ./c2receiver -p 5000 -D default -m 3200
//   ./c2receiver -p 5000 -D pulse   -m 3200

#include <alsa/asoundlib.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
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
    case 700:  return CODEC2_MODE_700C;
    default:
      fprintf(stderr, "Unsupported mode %d. Try 3200,2400,1600,1400,1300,1200,700.\n", bps);
      exit(1);
  }
}

int main(int argc, char** argv) {
  const char* dev = "default";
  int listen_port = 5000;
  int mode_bps = 3200;
  int frames_per_packet = 4;

  int opt;
  while ((opt = getopt(argc, argv, "D:p:m:f:h")) != -1) {
    switch (opt) {
      case 'D': dev = optarg; break;
      case 'p': listen_port = atoi(optarg); break;
      case 'm': mode_bps = atoi(optarg); break;
      case 'f': frames_per_packet = atoi(optarg); break;
      case 'h':
      default:
        fprintf(stderr,
          "Usage: %s [-D alsa_dev] [-p port] [-m codec2_bps] [-f frames_per_packet]\n"
          "Defaults: -D default -p 5000 -m 3200 -f 4\n",
          argv[0]);
        return 1;
    }
  }

  if (frames_per_packet < 1 || frames_per_packet > 20) {
    fprintf(stderr, "frames_per_packet should be 1..20\n");
    return 1;
  }

  // Install signal handlers
  signal(SIGINT, on_sigint);
  signal(SIGTERM, on_sigint);

  // Codec2 setup
  struct CODEC2* c2 = codec2_create(parse_mode(mode_bps));
  if (!c2) {
    fprintf(stderr, "codec2_create failed\n");
    return 1;
  }
  const int spf = codec2_samples_per_frame(c2);
  const int bpf = codec2_bits_per_frame(c2);
  const int bytes_per_frame = (bpf + 7) / 8;

  fprintf(stderr, "Codec2 mode %d bps: spf=%d, bits/frame=%d, bytes/frame=%d, frames/packet=%d\n",
          mode_bps, spf, bpf, bytes_per_frame, frames_per_packet);

  // ALSA playback setup
  snd_pcm_t* play = NULL;
  int err = snd_pcm_open(&play, dev, SND_PCM_STREAM_PLAYBACK, 0);
  if (err < 0) die_alsa("snd_pcm_open(playback)", err);

  // Small latency helps responsiveness/exit behavior
  err = snd_pcm_set_params(
      play,
      SND_PCM_FORMAT_S16_LE,
      SND_PCM_ACCESS_RW_INTERLEAVED,
      1,         // channels
      8000,      // rate
      1,         // soft_resample
      20000      // latency us
  );
  if (err < 0) die_alsa("snd_pcm_set_params(playback)", err);

  // UDP socket bind
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) die_errno("socket");

  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons((uint16_t)listen_port);

  if (bind(fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) die_errno("bind");

  // Make socket non-blocking so we can exit promptly
  int flags = fcntl(fd, F_GETFL, 0);
  if (flags < 0) die_errno("fcntl(F_GETFL)");
  if (fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) die_errno("fcntl(F_SETFL)");

  // Buffers
  const size_t pkt_bytes = (size_t)bytes_per_frame * (size_t)frames_per_packet;
  uint8_t* pkt = (uint8_t*)calloc(pkt_bytes, 1);
  int16_t* pcm = (int16_t*)calloc((size_t)spf * (size_t)frames_per_packet, sizeof(int16_t));
  if (!pkt || !pcm) {
    fprintf(stderr, "Out of memory\n");
    return 1;
  }

  struct pollfd pfd;
  memset(&pfd, 0, sizeof(pfd));
  pfd.fd = fd;
  pfd.events = POLLIN;

  while (!g_stop) {
    // Poll with timeout so we can notice Ctrl+C even when no packets arrive
    int pr = poll(&pfd, 1, 100); // 100ms
    if (pr < 0) {
      if (errno == EINTR) continue;
      fprintf(stderr, "poll: %s\n", strerror(errno));
      continue;
    }
    if (pr == 0) {
      // timeout: loop around and check g_stop
      continue;
    }

    if (!(pfd.revents & POLLIN)) continue;

    // Drain available packets (keeps latency down)
    for (;;) {
      ssize_t n = recvfrom(fd, pkt, pkt_bytes, 0, NULL, NULL);
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        if (errno == EINTR) break;
        fprintf(stderr, "recvfrom: %s\n", strerror(errno));
        break;
      }

      int frames = (int)(n / bytes_per_frame);
      if (frames <= 0) continue;
      if (frames > frames_per_packet) frames = frames_per_packet;

      for (int i = 0; i < frames; i++) {
        codec2_decode(c2, (short*)(pcm + i * spf), pkt + i * bytes_per_frame);
      }

      // If missing frames, pad with silence
      if (frames < frames_per_packet) {
        memset(pcm + frames * spf, 0,
               (size_t)(frames_per_packet - frames) * (size_t)spf * sizeof(int16_t));
        frames = frames_per_packet;
      }

      int total_samples = spf * frames;
      int wrote = snd_pcm_writei(play, pcm, total_samples);
      if (wrote == -EPIPE) {
        snd_pcm_prepare(play);
      } else if (wrote < 0) {
        fprintf(stderr, "snd_pcm_writei: %s\n", snd_strerror(wrote));
        snd_pcm_prepare(play);
      }
    }
  }

  fprintf(stderr, "Stopping...\n");
  // Stop playback quickly
  snd_pcm_drop(play);

  close(fd);
  snd_pcm_close(play);
  codec2_destroy(c2);
  free(pkt);
  free(pcm);
  return 0;
}
