#include "mslam/utils/FileHash.hh"

#include <array>
#include <fstream>
#include <spdlog/fmt/fmt.h>
#include <stdexcept>

namespace mslam {

namespace {

constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

} // namespace

std::uint64_t fnv1a64(std::span<const std::byte> bytes, std::uint64_t hash) {
  for (const std::byte byte : bytes) {
    hash ^= static_cast<std::uint64_t>(byte);
    hash *= kFnvPrime;
  }
  return hash;
}

std::string fnv1a64HexOfFile(const std::filesystem::path &path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw std::runtime_error(
        fmt::format("cannot open {} for hashing", path.string()));
  }
  std::uint64_t hash = kFnvOffset;
  std::array<char, 1 << 16> buffer;
  while (file) {
    file.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const auto got = static_cast<std::size_t>(file.gcount());
    hash = fnv1a64(std::as_bytes(std::span(buffer).first(got)), hash);
  }
  if (!file.eof()) {
    throw std::runtime_error(fmt::format("cannot read {}", path.string()));
  }
  return fmt::format("{:016x}", hash);
}

} // namespace mslam
