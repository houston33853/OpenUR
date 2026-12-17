#pragma once

// Canonical FIPS 180-4 SHA-256 streaming digest and 64-character hexadecimal codec (`2.1b.2a`).
//
// Architectural Invariants:
// - Pure C++20 with zero external library headers so both `our_viewport_core` (`DiskAssetLruCache`)
//   and offline asset tooling (`our-gen-unit-assets`) share one canonical content-hash implementation
//   without leaking OpenSSL symbols across Filament's static-archive linkage boundary (`FIL-03`).
// - Matches `our_schema::ContentHash` (`crates/our-schema/src/hash.rs`): 32-byte raw digest,
//   64-character lowercase ASCII hex format, and Fail-Fast rejection of all-zero `[0u8; 32]` hashes.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>

namespace our::viewport {

using Sha256Digest = std::array<std::uint8_t, 32>;

/// Returns true iff all 32 bytes of `digest` are zero (`our_schema::ContentHash::ZERO`).
[[nodiscard]] inline constexpr bool is_zero_sha256(const Sha256Digest& digest) noexcept {
    for (const std::uint8_t b : digest) {
        if (b != 0U) {
            return false;
        }
    }
    return true;
}

/// Streaming FIPS 180-4 SHA-256 state machine (constant 112-byte stack footprint).
class Sha256Hasher {
public:
    constexpr Sha256Hasher() noexcept { reset(); }

    constexpr void reset() noexcept {
        state_[0] = 0x6a09e667U;
        state_[1] = 0xbb67ae85U;
        state_[2] = 0x3c6ef372U;
        state_[3] = 0xa54ff53aU;
        state_[4] = 0x510e527fU;
        state_[5] = 0x9b05688cU;
        state_[6] = 0x1f83d9abU;
        state_[7] = 0x5be0cd19U;
        total_bytes_ = 0U;
        buffer_len_ = 0U;
    }

    void update(const void* data, std::size_t byte_len) noexcept {
        if (byte_len == 0U || data == nullptr) {
            return;
        }
        const auto* ptr = static_cast<const std::uint8_t*>(data);
        total_bytes_ += static_cast<std::uint64_t>(byte_len);

        if (buffer_len_ > 0U) {
            const std::size_t need = 64U - buffer_len_;
            const std::size_t take = std::min(byte_len, need);
            std::memcpy(buffer_.data() + buffer_len_, ptr, take);
            buffer_len_ += take;
            ptr += take;
            byte_len -= take;
            if (buffer_len_ == 64U) {
                compress_block(buffer_.data());
                buffer_len_ = 0U;
            }
        }

        while (byte_len >= 64U) {
            compress_block(ptr);
            ptr += 64U;
            byte_len -= 64U;
        }

        if (byte_len > 0U) {
            std::memcpy(buffer_.data(), ptr, byte_len);
            buffer_len_ = byte_len;
        }
    }

    [[nodiscard]] Sha256Digest finalize() noexcept {
        const std::uint64_t total_bits = total_bytes_ * 8ULL;

        buffer_[buffer_len_++] = 0x80U;
        if (buffer_len_ > 56U) {
            while (buffer_len_ < 64U) {
                buffer_[buffer_len_++] = 0x00U;
            }
            compress_block(buffer_.data());
            buffer_len_ = 0U;
        }
        while (buffer_len_ < 56U) {
            buffer_[buffer_len_++] = 0x00U;
        }

        for (int i = 0; i < 8; ++i) {
            buffer_[56 + i] = static_cast<std::uint8_t>((total_bits >> ((7 - i) * 8)) & 0xFFULL);
        }
        compress_block(buffer_.data());
        buffer_len_ = 0U;

        Sha256Digest out{};
        for (std::size_t i = 0; i < 8U; ++i) {
            out[i * 4U + 0U] = static_cast<std::uint8_t>((state_[i] >> 24U) & 0xFFU);
            out[i * 4U + 1U] = static_cast<std::uint8_t>((state_[i] >> 16U) & 0xFFU);
            out[i * 4U + 2U] = static_cast<std::uint8_t>((state_[i] >> 8U) & 0xFFU);
            out[i * 4U + 3U] = static_cast<std::uint8_t>(state_[i] & 0xFFU);
        }
        return out;
    }

private:
    static constexpr std::uint32_t rotr32(std::uint32_t x, unsigned int n) noexcept {
        return (x >> n) | (x << (32U - n));
    }

    void compress_block(const std::uint8_t block[64]) noexcept {
        static constexpr std::array<std::uint32_t, 64> kRoundConstants = {
            0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
            0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
            0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
            0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
            0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
            0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
            0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
            0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
        };

        std::uint32_t w[64];
        for (std::size_t i = 0; i < 16U; ++i) {
            w[i] = (static_cast<std::uint32_t>(block[i * 4U + 0U]) << 24U) |
                   (static_cast<std::uint32_t>(block[i * 4U + 1U]) << 16U) |
                   (static_cast<std::uint32_t>(block[i * 4U + 2U]) << 8U) |
                   static_cast<std::uint32_t>(block[i * 4U + 3U]);
        }
        for (std::size_t i = 16U; i < 64U; ++i) {
            const std::uint32_t s0 = rotr32(w[i - 15U], 7U) ^ rotr32(w[i - 15U], 18U) ^ (w[i - 15U] >> 3U);
            const std::uint32_t s1 = rotr32(w[i - 2U], 17U) ^ rotr32(w[i - 2U], 19U) ^ (w[i - 2U] >> 10U);
            w[i] = w[i - 16U] + s0 + w[i - 7U] + s1;
        }

        std::uint32_t a = state_[0];
        std::uint32_t b = state_[1];
        std::uint32_t c = state_[2];
        std::uint32_t d = state_[3];
        std::uint32_t e = state_[4];
        std::uint32_t f = state_[5];
        std::uint32_t g = state_[6];
        std::uint32_t h = state_[7];

        for (std::size_t i = 0; i < 64U; ++i) {
            const std::uint32_t S1 = rotr32(e, 6U) ^ rotr32(e, 11U) ^ rotr32(e, 25U);
            const std::uint32_t ch = (e & f) ^ ((~e) & g);
            const std::uint32_t temp1 = h + S1 + ch + kRoundConstants[i] + w[i];
            const std::uint32_t S0 = rotr32(a, 2U) ^ rotr32(a, 13U) ^ rotr32(a, 22U);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t temp2 = S0 + maj;

            h = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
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

    std::array<std::uint32_t, 8> state_{};
    std::uint64_t total_bytes_ = 0U;
    std::array<std::uint8_t, 64> buffer_{};
    std::size_t buffer_len_ = 0U;
};

[[nodiscard]] inline Sha256Digest compute_sha256(const void* data, std::size_t byte_len) noexcept {
    Sha256Hasher hasher;
    hasher.update(data, byte_len);
    return hasher.finalize();
}

[[nodiscard]] inline Sha256Digest compute_sha256(std::span<const std::uint8_t> bytes) noexcept {
    return compute_sha256(bytes.data(), bytes.size());
}

[[nodiscard]] inline Sha256Digest compute_sha256(std::span<const std::byte> bytes) noexcept {
    return compute_sha256(bytes.data(), bytes.size());
}

/// Format a 32-byte digest as a 64-character lowercase hexadecimal string (`our_schema::ContentHash::to_hex`).
[[nodiscard]] inline std::string sha256_to_hex(const Sha256Digest& digest) {
    static constexpr char kHexDigits[16] = {
        '0', '1', '2', '3', '4', '5', '6', '7',
        '8', '9', 'a', 'b', 'c', 'd', 'e', 'f'};
    std::string out(64U, '0');
    for (std::size_t i = 0; i < 32U; ++i) {
        out[i * 2U + 0U] = kHexDigits[(digest[i] >> 4U) & 0x0FU];
        out[i * 2U + 1U] = kHexDigits[digest[i] & 0x0FU];
    }
    return out;
}

/// Parse a 64-character ASCII hexadecimal SHA-256 string (`[0-9a-fA-F]{64}`).
[[nodiscard]] inline bool try_parse_sha256_hex(std::string_view hex, Sha256Digest& out_digest) noexcept {
    if (hex.size() != 64U) {
        return false;
    }
    auto decode_nibble = [](char ch, std::uint8_t& out_nib) noexcept -> bool {
        if (ch >= '0' && ch <= '9') {
            out_nib = static_cast<std::uint8_t>(ch - '0');
            return true;
        }
        if (ch >= 'a' && ch <= 'f') {
            out_nib = static_cast<std::uint8_t>(ch - 'a' + 10);
            return true;
        }
        if (ch >= 'A' && ch <= 'F') {
            out_nib = static_cast<std::uint8_t>(ch - 'A' + 10);
            return true;
        }
        return false;
    };

    Sha256Digest parsed{};
    for (std::size_t i = 0; i < 32U; ++i) {
        std::uint8_t hi = 0U;
        std::uint8_t lo = 0U;
        if (!decode_nibble(hex[i * 2U + 0U], hi) || !decode_nibble(hex[i * 2U + 1U], lo)) {
            return false;
        }
        parsed[i] = static_cast<std::uint8_t>((hi << 4U) | lo);
    }
    out_digest = parsed;
    return true;
}

} // namespace our::viewport
