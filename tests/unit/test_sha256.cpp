#include "aeroforge/sha256.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

using Catch::Matchers::ContainsSubstring;

namespace
{

std::string hash_of(const std::string& text)
{
  return af::sha256_hex(text.data(), text.size());
}

std::string write_temp(const char* name, const std::string& bytes)
{
  const auto dir = std::filesystem::temp_directory_path() / "aeroforge_tests";
  std::filesystem::create_directories(dir);
  const auto path = dir / name;
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  return path.string();
}

std::string patterned_bytes(size_t count)
{
  std::string bytes(count, '\0');
  for (size_t i = 0; i < count; ++i)
  {
    bytes[i] = static_cast<char>((i * 31u + 7u) & 0xffu);
  }
  return bytes;
}

} // namespace

TEST_CASE("sha256 of the empty input matches the published value", "[sha256]")
{
  REQUIRE(hash_of("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
}

TEST_CASE("sha256 of abc matches the published value", "[sha256]")
{
  REQUIRE(hash_of("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}

TEST_CASE("sha256 of the two block FIPS message matches the published value", "[sha256]")
{
  REQUIRE(hash_of("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
          "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
}

TEST_CASE("sha256 of one million a characters fed in uneven chunks matches the published value", "[sha256]")
{
  const std::string data(1000000, 'a');
  const size_t sizes[] = {1, 63, 64, 65, 1000, 4097, 7};

  af::Sha256 hasher;
  size_t offset = 0;
  size_t next = 0;
  while (offset < data.size())
  {
    size_t take = sizes[next++ % (sizeof(sizes) / sizeof(sizes[0]))];
    if (take > data.size() - offset)
    {
      take = data.size() - offset;
    }
    hasher.update(data.data() + offset, take);
    offset += take;
  }

  REQUIRE(hasher.hex() == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST_CASE("sha256 of a file equals the hash of the same bytes in memory", "[sha256]")
{
  const std::string small = patterned_bytes(100);
  REQUIRE(af::sha256_file(write_temp("sha256_small.bin", small)) == hash_of(small));

  const std::string empty;
  REQUIRE(af::sha256_file(write_temp("sha256_empty.bin", empty)) == hash_of(empty));
}

TEST_CASE("sha256 of a file longer than one read chunk equals the in-memory hash", "[sha256]")
{
  const std::string large = patterned_bytes(200003);
  REQUIRE(af::sha256_file(write_temp("sha256_large.bin", large)) == hash_of(large));
}

TEST_CASE("sha256 of a missing file throws a runtime error naming the path", "[sha256]")
{
  const auto missing = std::filesystem::temp_directory_path() / "aeroforge_tests" / "no_such_file.bin";
  std::filesystem::remove(missing);
  REQUIRE_THROWS_AS(af::sha256_file(missing.string()), std::runtime_error);
  REQUIRE_THROWS_WITH(af::sha256_file(missing.string()), ContainsSubstring("sha256: cannot open"));
}

TEST_CASE("Messages that end at or next to a block boundary hash correctly", "[sha256]")
{
  // Reference digests computed independently (Python hashlib) for bytes (i * 7 + 3) % 251
  const std::pair<size_t, const char*> cases[] = {
      {55, "1deace58c745f3ecadde68a5923f494c3703fa73f0306483ccb898a5826e8d70"},
      {63, "47fb38b12335c9298d09280515c0666489a189d1554bb0ac1a0740806ce9d8b6"},
      {64, "dfa798724b1a8014994f363e5da7474ed26ce3757fb29e07aa47ad5a9352d37b"},
      {119, "c6e0f435df5d7d265baacca31e0602c00aa22fa6d3819aed664649294c743756"},
  };
  for (const auto& [size, expected] : cases)
  {
    std::vector<unsigned char> bytes(size);
    for (size_t i = 0; i < size; ++i)
    {
      bytes[i] = static_cast<unsigned char>((i * 7 + 3) % 251);
    }
    REQUIRE(af::sha256_hex(bytes.data(), bytes.size()) == expected);
  }
}

TEST_CASE("A finished hash cannot be read twice or extended", "[sha256][failure]")
{
  af::Sha256 hash;
  hash.update("abc", 3);
  REQUIRE(hash.hex() == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  REQUIRE_THROWS_AS(hash.hex(), std::logic_error);
  REQUIRE_THROWS_AS(hash.update("d", 1), std::logic_error);
}
