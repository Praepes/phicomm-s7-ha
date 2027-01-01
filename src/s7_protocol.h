#pragma once
#include <stdint.h>
#include <string.h>

namespace s7 {
inline uint8_t checksum(const uint8_t *p, unsigned n) {
  uint8_t v = 0;
  while (n--) v ^= *p++;
  return v;
}

// The length includes the command. Recover nested headers after a bad length,
// a bad checksum, or a truncated prefix. Do not treat an outbound C6 echo as RX.
struct Decoder {
  static constexpr unsigned capacity = 40;
  uint8_t data[capacity]{};
  unsigned used = 0;
  uint32_t last = 0, errors = 0;

  void drop(unsigned n) {
    used -= n;
    memmove(data, data + n, used);
  }

  template<class Handler> void drain(bool stale, Handler accept) {
    while (used) {
      if (data[0] != 0xC5 && data[0] != 0xC6) { drop(1); continue; }
      unsigned len = used < 2 ? 4u : unsigned(data[1]) + 3u;
      if (len >= 4 && len <= capacity) {
        if (used < len && !stale) return;
        if (used >= len && checksum(data, len) == 0) {
          accept(data, uint8_t(len));
          drop(len);
          continue;
        }
      }
      ++errors;
      drop(1);
    }
  }
  template<class Handler> void expire(uint32_t now, Handler accept) {
    if (used && now - last >= 100) drain(true, accept);
  }
  template<class Handler> void feed(uint8_t b, uint32_t now, Handler accept) {
    expire(now, accept);
    data[used++] = b;
    last = now;
    drain(false, accept);
  }
};

struct Link {
  uint32_t lastRx = 0, lastTx = 0, received = 0, probes = 0, losses = 0;
  uint32_t maxGap = 0, since = 0, lastFlags = 0, flagSince = 0;
  // Only fresh unloaded samples following a loaded sample in this session.
  // Keep the evidence after timeout. A forced release is not a step-off.
  uint32_t emptySince = 0, emptyFrames = 0;
  bool seenLoad = false;
  uint8_t flags = 0, samples = 0;
  bool alive = false, flagsValid = false;
  static constexpr uint32_t timeout = 5000;
  void tick(uint32_t now) {
    if (alive && now - lastRx >= timeout) {
      alive = false;
      flagsValid = false;
      ++losses;
    }
  }
  void record(uint32_t now, const uint8_t *payload, unsigned bytes, bool loaded) {
    tick(now);
    if (received && now - lastRx > maxGap) maxGap = now - lastRx;
    if (!alive) {
      since = now;
      seenLoad = false;
      emptyFrames = 0;
    }
    if (loaded) {
      seenLoad = true;
      emptyFrames = 0;
    } else if (seenLoad) {
      if (!emptyFrames) emptySince = now;
      ++emptyFrames;
    }
    lastRx = now;
    alive = true;
    ++received;
    if (bytes < 12) { flagsValid = false; samples = 0; return; }
    uint8_t value = payload[11];
    if (!flagsValid || (flags ^ value) & 0xe0 || now - lastFlags >= 2000) {
      flagSince = now;
      samples = 0;
    }
    flags = value;
    if (samples < 255) ++samples;
    flagsValid = true;
    lastFlags = now;
  }
  bool externalHint(uint32_t now, uint8_t mask) const {
    return (mask == 0x80 || mask == 0x40 || mask == 0x20) && alive &&
      flagsValid && now - lastFlags < 2000 && (flags & mask) &&
      !(flags & 0x0b) && samples >= 3 && now - flagSince >= 1000;
  }
  bool due(uint32_t now, bool hold) const {
    return hold && now - lastTx >= 1000;
  }
};

// v1.0 response by default. Never assert speculative completion or boot bits.
inline void status(uint8_t *f, uint8_t panel, bool heating) {
  f[0]=0xc6; f[1]=4; f[2]=0x10;
  f[3]=panel & 0x1f;
  f[4]=heating ? 1 : 0;
  f[5]=0;
  f[6]=checksum(f,6);
}

// PubSubClient 2.8 discards RETAIN before invoking its callback. Observe
// the fixed header as Client::read() consumes the packet, even across TCP reads.
struct MqttHeader {
  uint32_t remaining = 0;
  int shift = -1;
  uint8_t header = 0;
  bool valid = true;
  void push(int value) {
    if (value < 0) { valid = false; return; }
    if (remaining) { --remaining; return; }
    if (shift < 0) { header = uint8_t(value); shift = 0; return; }
    if (shift > 21) { valid = false; return; }
    remaining |= uint32_t(value & 127) << shift;
    if (value & 128) {
      // Store the partial length separately until all digits arrive.
      partial = remaining | partial;
      remaining = 0;
      shift += 7;
    } else {
      remaining |= partial;
      partial = 0;
      shift = -1;
    }
  }
  uint32_t partial = 0;
  bool freshPublish() const {
    return valid && remaining == 0 && shift == -1 && (header & 0xf9) == 0x30;
  }
};
} // namespace s7
