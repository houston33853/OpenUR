#pragma once

// Shared cross-dylib error boundary for every symbol-isolated `SHARED` bridge in `viewport/app/src`
// (`our_cesium_tiles`, `our_quic_net`), see `docs/UPSTREAM_DEPENDENCIES.md` `FIL-03`.
//
// Why: Filament's prebuilt static archives embed private-extern `std::exception` RTTI on macOS ARM64,
// so a C++ exception thrown inside a `.dylib` and unwound into a Filament-linked executable can no
// longer be matched by `catch` and ends in `std::terminate`.
//
// Rule (single canonical pattern for all bridges):
// 1. Exported functions/constructors that can fail are `noexcept` and return `AbiStatus` + error text;
// 2. `run_abi_boundary` (instantiated INSIDE the dylib) converts internal exceptions into `AbiStatus`;
// 3. Thin inline header wrappers call `throw_if_abi_error` so the exception is thrown in the caller's TU.

#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>

namespace our::viewport {

enum class AbiStatus : std::uint8_t {
    Ok = 0,
    InvalidArgument = 1,
    RuntimeError = 2,
};

/// Re-throw an `AbiStatus` failure inside the CALLER's translation unit (never inside a bridge dylib).
inline void throw_if_abi_error(AbiStatus status, const std::string& err) {
    if (status == AbiStatus::Ok) {
        return;
    }
    if (status == AbiStatus::InvalidArgument) {
        throw std::invalid_argument(err);
    }
    throw std::runtime_error(err);
}

/// Execute `fn` and translate any escaping exception into `AbiStatus` (use only inside bridge dylibs).
template <typename Fn>
AbiStatus run_abi_boundary(std::string& out_error, Fn&& fn) noexcept {
    try {
        fn();
        return AbiStatus::Ok;
    } catch (const std::invalid_argument& ex) {
        out_error = ex.what();
        return AbiStatus::InvalidArgument;
    } catch (const std::exception& ex) {
        out_error = ex.what();
        return AbiStatus::RuntimeError;
    } catch (...) {
        out_error = "unknown internal exception crossing bridge ABI boundary";
        return AbiStatus::RuntimeError;
    }
}

} // namespace our::viewport
