#pragma once

#include "fm7_program_tables.h"

static constexpr size_t kFm7SyncHeaderSize = 8;
static constexpr size_t kFm7SyncChunkSize = 192;

static inline uint32_t fm7SyncHash(const void *data, size_t size) {
  const uint8_t *bytes = static_cast<const uint8_t *>(data);
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < size; ++i) hash = (hash ^ bytes[i]) * 16777619u;
  return hash;
}

static inline void fm7SyncPut16(uint8_t *p, uint16_t value) {
  p[0] = static_cast<uint8_t>(value);
  p[1] = static_cast<uint8_t>(value >> 8);
}

static inline void fm7SyncPut32(uint8_t *p, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(value >> (i * 8));
}

static inline uint16_t fm7SyncGet16(const uint8_t *p) {
  return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t fm7SyncGet32(const uint8_t *p) {
  uint32_t value = 0;
  for (unsigned i = 0; i < 4; ++i) value |= static_cast<uint32_t>(p[i]) << (i * 8);
  return value;
}

static inline size_t fm7SyncMakeChunk(const Fm7ProgramTables &tables, uint32_t hash,
                                      uint16_t offset, uint8_t *out, size_t capacity) {
  if (offset >= sizeof(tables) || capacity <= kFm7SyncHeaderSize) return 0;
  size_t count = sizeof(tables) - offset;
  if (count > kFm7SyncChunkSize) count = kFm7SyncChunkSize;
  if (count > capacity - kFm7SyncHeaderSize) count = capacity - kFm7SyncHeaderSize;
  fm7SyncPut16(out, offset);
  fm7SyncPut16(out + 2, sizeof(tables));
  fm7SyncPut32(out + 4, hash);
  memcpy(out + kFm7SyncHeaderSize, reinterpret_cast<const uint8_t *>(&tables) + offset, count);
  return kFm7SyncHeaderSize + count;
}

class Fm7SyncReceiver {
 public:
  void reset() { offset_ = 0; hash_ = 0; verified_ = false; }
  size_t offset() const { return offset_; }
  bool complete() const { return verified_; }
  const Fm7ProgramTables &tables() const { return tables_; }

  bool accept(const uint8_t *packet, size_t length) {
    if (offset_ == sizeof(tables_) || length <= kFm7SyncHeaderSize ||
        length > kFm7SyncHeaderSize + kFm7SyncChunkSize ||
        fm7SyncGet16(packet) != offset_ ||
        fm7SyncGet16(packet + 2) != sizeof(tables_)) return false;
    const uint32_t hash = fm7SyncGet32(packet + 4);
    if (offset_ && hash != hash_) return false;
    const size_t count = length - kFm7SyncHeaderSize;
    if (count > sizeof(tables_) - offset_) return false;
    if (!offset_) hash_ = hash;
    memcpy(reinterpret_cast<uint8_t *>(&tables_) + offset_,
           packet + kFm7SyncHeaderSize, count);
    offset_ += count;
    if (offset_ == sizeof(tables_)) {
      if (fm7SyncHash(&tables_, sizeof(tables_)) != hash_ ||
          !fm7ValidProgramTables(tables_)) return false;
      verified_ = true;
    }
    return true;
  }

 private:
  Fm7ProgramTables tables_{};
  size_t offset_ = 0;
  uint32_t hash_ = 0;
  bool verified_ = false;
};
