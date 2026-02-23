// c2streamer.c
// Capture 8kHz mono S16_LE from ALSA, encode with Codec2, send via UDP.
// Adds a small packet header with sequence numbers for receiver jitter buffering.
//
// Build: gcc -O2 -Wall c2streamer.c -o c2streamer -lasound -lcodec2
//
// Example:
//   ./c2streamer -a 192.168.1.50 -p 5000 -D default -m 3200 -f 2
//   ./c2streamer -a 192.168.1.50 -p 5000 -D pulse   -m 3200 -f 2

#include <alsa/asoundlib.h>
#include <arpa/inet.h>
#include <errno.h>
#include <getopt.h>
#include <netinet/in.h>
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

// Simple network header (big-endian fields).
// Payload follows immediately: frames_per_packet * bytes_per_frame bytes.
#pragma pack(push, 1)
typedef struct {
  uint32_t magic;          // 'C2JB'
  uint32_t seq;            // packet sequence number
  uint16_t mode_bps;       // e.g. 3200
  uint8_t  frames_per_pkt; // how many codec2 frames in payload
  uint8_t  bytes_per_fr;   // encoded bytes per codec2 frame
} c2jb_hdr_t;
#pragma pack(pop)

static uint32_t be32(uint32_t x) { return htonl(x); }
static uint16_t be16(uint16_t x) { return htons(x); }

int main(int argc, char** argv) {
  const char* dev = "default";
  const char* dst_ip = "127.0.0.1";
  int dst_port = 5000;
  int mode_bps = 3200;
  int frames_per_packet = 2;

  int opt;
  while ((opt = getopt(argc, argv, "D:a:p:m:f:h")) != -1) {
    switch (opt) {
      case 'D': dev = optarg; break;
      case 'a': dst_ip = optarg; break;
      case 'p': dst_port = atoi(optarg); break;
      case 'm': mode_bps = atoi(optarg); break;
      case 'f': frames_per_packet = atoi(optarg); break;
      case 'h':
      default:
        fprintf(stderr,
          "Usage: %s [-D alsa_dev] [-a ip] [-p port] [-m codec2_bps] [-f frames_per_packet]\n"
          "Defaults: -D default -a 127.0.0.1 -p 5000 -m 3200 -f 2\n",
          argv[0]);
        return 1;
    }
  }

  if (frames_per_packet < 1 || frames_per_packet > 20) {
    fprintf(stderr, "frames_per_packet should be 1..20\n");
    return 1;
  }

  signal(SIGINT, on_sigint);
  signal(SIGTERM, on_sigint);

  // Codec2
  struct CODEC2* c2 = codec2_create(parse_mode(mode_bps));
  if (!c2) {
    fprintf(stderr, "codec2_create failed\n");
    return 1;
  }
  const int spf = codec2_samples_per_frame(c2);
  const int bpf = codec2_bits_per_frame(c2);
  const int bytes_per_frame = (bpf + 7) / 8;

  fprintf(stderr, "Codec2 %d bps: spf=%d, bits/frame=%d, bytes/frame=%d, frames/packet=%d\n",
          mode_bps, spf, bpf, bytes_per_frame, frames_per_packet);

  // ALSA capture (8k/mono/S16_LE)
  snd_pcm_t* cap = NULL;
  int err = snd_pcm_open(&cap, dev, SND_PCM_STREAM_CAPTURE, 0);
  if (err < 0) die_alsa("snd_pcm_open(capture)", err);

  err = snd_pcm_set_params(
      cap,
      SND_PCM_FORMAT_S16_LE,
      SND_PCM_ACCESS_RW_INTERLEAVED,
      1,
      8000,
      1,
      20000);
  if (err < 0) die_alsa("snd_pcm_set_params(capture)", err);

  // UDP socket
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) die_errno("socket");

  struct sockaddr_in dst;
  memset(&dst, 0, sizeof(dst));
  dst.sin_family = AF_INET;
  dst.sin_port = htons((uint16_t)dst_port);
  if (inet_pton(AF_INET, dst_ip, &dst.sin_addr) != 1) {
    fprintf(stderr, "Invalid IP: %s\n", dst_ip);
    return 1;
  }

  // Buffers
  const int total_samples = spf * frames_per_packet;
  int16_t* pcm_buf = (int16_t*)calloc((size_t)total_samples, sizeof(int16_t));
  const size_t payload_bytes = (size_t)bytes_per_frame * (size_t)frames_per_packet;
  const size_t packet_bytes = sizeof(c2jb_hdr_t) + payload_bytes;
  uint8_t* packet = (uint8_t*)calloc(packet_bytes, 1);
  if (!pcm_buf || !packet) {
    fprintf(stderr, "Out of memory\n");
    return 1;
  }

  uint32_t seq = 0;
  while (!g_stop) {
    int got = snd_pcm_readi(cap, pcm_buf, total_samples);
    if (got == -EPIPE) {
      snd_pcm_prepare(cap);
      continue;
    } else if (got < 0) {
      fprintf(stderr, "snd_pcm_readi: %s\n", snd_strerror(got));
      snd_pcm_prepare(cap);
      continue;
    } else if (got != total_samples) {
      memset(pcm_buf + got, 0, (size_t)(total_samples - got) * sizeof(int16_t));
    }

    // Fill header
    c2jb_hdr_t hdr;
    hdr.magic = be32(0x43324A42u); // 'C2JB'
    hdr.seq   = be32(seq++);
    hdr.mode_bps = be16((uint16_t)mode_bps);
    hdr.frames_per_pkt = (uint8_t)frames_per_packet;
    hdr.bytes_per_fr   = (uint8_t)bytes_per_frame;

    memcpy(packet, &hdr, sizeof(hdr));

    // Encode frames
    uint8_t* payload = packet + sizeof(hdr);
    for (int i = 0; i < frames_per_packet; i++) {
      codec2_encode(c2, payload + (size_t)i * (size_t)bytes_per_frame,
                    (short*)(pcm_buf + i * spf));
    }

    ssize_t sent = sendto(fd, packet, packet_bytes, 0,
                          (struct sockaddr*)&dst, sizeof(dst));
    if (sent < 0) {
      fprintf(stderr, "sendto: %s\n", strerror(errno));
    }
  }

  fprintf(stderr, "Stopping...\n");
  close(fd);
  snd_pcm_close(cap);
  codec2_destroy(c2);
  free(pcm_buf);
  free(packet);
  return 0;
}
