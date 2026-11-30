#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace af
{

// Incremental SHA-256 (FIPS 180-4).
class Sha256
{
public:
  Sha256();

  void update(const void* data, size_t size);

  // Finalises the hash and returns 64 lower-case hex characters. Call once: a second
  // call, or update() after it, throws std::logic_error.
  std::string hex();

private:
  void process_block(const uint8_t* block);

  uint32_t state_[8];
  uint8_t buffer_[64];
  size_t buffer_len_;
  uint64_t total_bytes_;
  bool finished_;
};

std::string sha256_hex(const void* data, size_t size);

// Streams the file in binary chunks. Throws std::runtime_error if it cannot be opened.
std::string sha256_file(const std::string& path);

} // namespace af
