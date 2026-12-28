#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>

namespace mslam {

/// The hash of no bytes.
inline constexpr std::uint64_t kFnvOffset = 14695981039346656037ULL;

/// FNV-1a, 64 bit, over @p bytes, after what gave @p hash (so calls chain over
/// the pieces of a whole). A fast fingerprint of a file, NOT a
/// cryptographic hash: it tells which file a result was made from, it does not
/// resist tampering.
std::uint64_t fnv1a64(std::span<const std::byte> bytes,
                      std::uint64_t hash = kFnvOffset);

/// fnv1a64() of the whole file, as 16 lower-case hex digits.
/// \throws std::runtime_error if the file cannot be read.
std::string fnv1a64HexOfFile(const std::filesystem::path &path);

} // namespace mslam
