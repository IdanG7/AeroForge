#include "aeroforge/sha256.hpp"

#include <cstring>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace af
{

namespace
{

constexpr uint32_t kRoundConstants[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};

constexpr size_t kBlockSize = 64;
constexpr size_t kFileChunkSize = 64 * 1024;

inline uint32_t rotr(uint32_t x, unsigned n)
{
  return (x >> n) | (x << (32u - n));
}

} // namespace

Sha256::Sha256() : state_{}, buffer_{}, buffer_len_(0), total_bytes_(0), finished_(false)
{
  state_[0] = 0x6a09e667u;
  state_[1] = 0xbb67ae85u;
  state_[2] = 0x3c6ef372u;
  state_[3] = 0xa54ff53au;
  state_[4] = 0x510e527fu;
  state_[5] = 0x9b05688cu;
  state_[6] = 0x1f83d9abu;
  state_[7] = 0x5be0cd19u;
}

void Sha256::process_block(const uint8_t* block)
{
  uint32_t w[64];
  for (size_t i = 0; i < 16; ++i)
  {
    const uint8_t* p = block + i * 4;
    w[i] = (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
  }
  for (size_t i = 16; i < 64; ++i)
  {
    const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
    const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
    w[i] = w[i - 16] + s0 + w[i - 7] + s1;
  }

  uint32_t a = state_[0];
  uint32_t b = state_[1];
  uint32_t c = state_[2];
  uint32_t d = state_[3];
  uint32_t e = state_[4];
  uint32_t f = state_[5];
  uint32_t g = state_[6];
  uint32_t h = state_[7];

  for (size_t i = 0; i < 64; ++i)
  {
    const uint32_t big_s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
    const uint32_t ch = (e & f) ^ (~e & g);
    const uint32_t t1 = h + big_s1 + ch + kRoundConstants[i] + w[i];
    const uint32_t big_s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
    const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
    const uint32_t t2 = big_s0 + maj;
    h = g;
    g = f;
    f = e;
    e = d + t1;
    d = c;
    c = b;
    b = a;
    a = t1 + t2;
  }

  state_[0] += a;
  state_[1] += b;
  state_[2] += c;
  state_[3] += d;
  state_[4] += e;
  state_[5] += f;
  state_[6] += g;
  state_[7] += h;
}

void Sha256::update(const void* data, size_t size)
{
  if (finished_)
  {
    throw std::logic_error("sha256: update() after hex()");
  }
  if (size == 0)
  {
    return;
  }
  const uint8_t* bytes = static_cast<const uint8_t*>(data);
  total_bytes_ += static_cast<uint64_t>(size);

  if (buffer_len_ > 0)
  {
    const size_t take = (kBlockSize - buffer_len_ < size) ? kBlockSize - buffer_len_ : size;
    std::memcpy(buffer_ + buffer_len_, bytes, take);
    buffer_len_ += take;
    bytes += take;
    size -= take;
    if (buffer_len_ < kBlockSize)
    {
      return;
    }
    process_block(buffer_);
    buffer_len_ = 0;
  }

  while (size >= kBlockSize)
  {
    process_block(bytes);
    bytes += kBlockSize;
    size -= kBlockSize;
  }

  if (size > 0)
  {
    std::memcpy(buffer_, bytes, size);
    buffer_len_ = size;
  }
}

std::string Sha256::hex()
{
  if (finished_)
  {
    throw std::logic_error("sha256: hex() called twice");
  }
  const uint64_t bit_length = total_bytes_ * 8u;

  const uint8_t one = 0x80;
  update(&one, 1);
  const uint8_t zero = 0x00;
  while (buffer_len_ != kBlockSize - 8)
  {
    update(&zero, 1);
  }
  uint8_t length_bytes[8];
  for (unsigned i = 0; i < 8; ++i)
  {
    length_bytes[i] = static_cast<uint8_t>((bit_length >> (56u - 8u * i)) & 0xffu);
  }
  update(length_bytes, 8);
  finished_ = true;

  static const char digits[] = "0123456789abcdef";
  std::string out;
  out.reserve(64);
  for (size_t i = 0; i < 8; ++i)
  {
    for (unsigned shift = 28;; shift -= 4)
    {
      out.push_back(digits[(state_[i] >> shift) & 0xfu]);
      if (shift == 0)
      {
        break;
      }
    }
  }
  return out;
}

std::string sha256_hex(const void* data, size_t size)
{
  Sha256 hasher;
  hasher.update(data, size);
  return hasher.hex();
}

std::string sha256_file(const std::string& path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in)
  {
    throw std::runtime_error("sha256: cannot open " + path);
  }

  Sha256 hasher;
  std::vector<char> chunk(kFileChunkSize);
  while (in)
  {
    in.read(chunk.data(), static_cast<std::streamsize>(chunk.size()));
    const std::streamsize got = in.gcount();
    if (got > 0)
    {
      hasher.update(chunk.data(), static_cast<size_t>(got));
    }
  }
  if (in.bad())
  {
    throw std::runtime_error("sha256: read error on " + path);
  }
  return hasher.hex();
}

} // namespace af
