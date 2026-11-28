// Vita3K emulator project
// Copyright (C) 2026 Vita3K team
//
// This program is free software; you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation; either version 2 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License along
// with this program; if not, write to the Free Software Foundation, Inc.,
// 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.

#pragma once

#ifdef TRACY_ENABLE
#include <tracy/Tracy.hpp>
#endif

#include "bridge_types.h"
#include "call_result.h"
#include "lay_out_args.h"
#include "vargs.h"

#include <config/state.h>
#include <emuenv/state.h>
#include <kernel/types.h>
#include <mem/functions.h>
#include <util/log.h>

#include <array>
#include <cstring>

using ImportFn = CallResult (*)(EmuEnvState &emuenv, CPUState &cpu, SceUID thread_id);
using ImportVarFactory = std::function<Address(EmuEnvState &emuenv)>;
using LibraryInitFn = std::function<void(EmuEnvState &emuenv)>;

// Reads a scalar or vargs argument from the CPU state, applying the bridge types conversion.
template <ArgLayout Layout, LayoutArgsState VargsState, typename Arg>
Arg read_bridged_arg(CPUState &cpu, const MemState &mem) {
    if constexpr (std::is_same_v<Arg, module::vargs>) {
        return module::vargs{ VargsState };
    } else {
        using Arm = typename BridgeTypes<Arg>::ArmType;
        return BridgeTypes<Arg>::arm_to_host(read<Arm>(cpu, Layout, mem), mem);
    }
}

// Creates a bridge function that reads arguments from the CPU state and calls the export function.
template <auto ExportFn, typename Ret, typename... Args>
ImportFn make_bridge(const char *name, Ret (*)(EmuEnvState &, SceUID, const char *, Args...)) {
    static const char *export_name = name;
    static constexpr auto layout = lay_out<typename BridgeTypes<Args>::ArmType...>();

    return [](EmuEnvState &emuenv, CPUState &cpu, SceUID thread_id) {
#ifdef TRACY_ENABLE
        ZoneNamedC(___tracy_scoped_zone, 0xFFF34C, emuenv.cfg.tracy_primitive_impl);
        ZoneNameV(___tracy_scoped_zone, export_name, strlen(export_name));
#endif
        constexpr auto arr = std::get<0>(layout);
        constexpr auto vargs_state = std::get<1>(layout);
        return [&]<size_t... Is>(std::index_sequence<Is...>) -> CallResult {
            if constexpr (std::is_void_v<Ret>) {
                ExportFn(emuenv, thread_id, export_name, read_bridged_arg<arr[Is], vargs_state, Args>(cpu, emuenv.mem)...);
                return {};
            } else {
                return call_result(ExportFn(emuenv, thread_id, export_name, read_bridged_arg<arr[Is], vargs_state, Args>(cpu, emuenv.mem)...));
            }
        }(std::index_sequence_for<Args...>{});
    };
}

// Reads a syscall argument from the CPU state or from the copy of its block
template <ArgLayout Layout, typename Arg>
Arg read_syscall_arg(CPUState &cpu, const MemState &mem, const uint8_t *block) {
    using Arm = typename BridgeTypes<Arg>::ArmType;
    if constexpr (Layout.location == ArgLocation::block) {
        Arm value;
        std::memcpy(&value, block + Layout.offset, sizeof(Arm));
        return BridgeTypes<Arg>::arm_to_host(value, mem);
    } else {
        return BridgeTypes<Arg>::arm_to_host(read<Arm>(cpu, Layout, mem), mem);
    }
}

// Creates a bridge for a syscall export that takes the arguments of the user call. The arguments
// libkernel moves into a block come from a copy of BlockSize bytes of it, and a block that isn't
// mapped fails the call before the export runs, as the syscall copies it in first.
template <auto ExportFn, SceSize BlockSize, typename Ret, typename... Args>
ImportFn make_syscall_bridge(const char *name, Ret (*)(EmuEnvState &, SceUID, const char *, Args...)) {
    static const char *export_name = name;
    static constexpr auto layout = lay_out_syscall<typename BridgeTypes<Args>::ArmType...>();
    static_assert(layout.block_used <= BlockSize, "the arguments in the block don't fit in the bytes the syscall copies");

    return [](EmuEnvState &emuenv, CPUState &cpu, SceUID thread_id) -> CallResult {
#ifdef TRACY_ENABLE
        ZoneNamedC(___tracy_scoped_zone, 0xFFF34C, emuenv.cfg.tracy_primitive_impl);
        ZoneNameV(___tracy_scoped_zone, export_name, strlen(export_name));
#endif
        std::array<uint8_t, BlockSize> block{};
        if constexpr (layout.block_used != 0) {
            const Address address = cpu.get_reg(layout.block_register);
            if (!is_valid_addr_len(emuenv.mem, address, BlockSize))
                return call_result(static_cast<Ret>(RET_ERROR(SCE_KERNEL_ERROR_INVALID_MEMORY_ACCESS)));
            std::memcpy(block.data(), Ptr<const uint8_t>(address).get(emuenv.mem), BlockSize);
        }
        constexpr auto arr = layout.args;
        return [&]<size_t... Is>(std::index_sequence<Is...>) -> CallResult {
            return call_result(ExportFn(emuenv, thread_id, export_name, read_syscall_arg<arr[Is], Args>(cpu, emuenv.mem, block.data())...));
        }(std::index_sequence_for<Args...>{});
    };
}
