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

#include <kernel/kernel_object.h>
#include <kernel/types.h>

#include <array>
#include <map>
#include <mutex>
#include <optional>

struct EmuEnvState;
struct MemState;

// Shared SysmemState definition used by SceSysmem and kubridge HLE.

// The physical memory parts that an app's blocks take their pages from
enum class PhyMemPart : uint8_t {
    Game,
    PhyCont,
    GameCdram,
    GameCDialog,
    Count,
};

// A memory block that guest code refers to by UID
class MemBlock final : public WithClass<MemBlock, DLink> {
public:
    MemBlock(const char *name, SceKernelMemBlockType type, Address vbase, SceSize size, bool phycont = false)
        : WithClass(name)
        , type(type)
        , vbase(vbase)
        , size(size)
        , phycont(phycont) {}

    // Returns what the info calls report.
    SceKernelMemBlockInfo info() const;

    // Raises the pin count, which keeps the pages through a free, with the sysmem mutex held.
    void pin() { ++pins; }
    // Lowers the pin count without freeing the block, with the sysmem mutex held.
    SceInt32 unpin() {
        if (pins == 0)
            return SCE_KERNEL_ERROR_BLOCK_ERROR;
        --pins;
        return SCE_KERNEL_OK;
    }

    const SceKernelMemBlockType type;
    const Address vbase;
    const SceSize size;
    // Allocated with the PHYCONT attribute, so its pages are physically contiguous
    const bool phycont;
    // The GPU mappings and kernel users that keep the block
    uint16_t pins = 0;
};

using MemBlockRef = Ref<MemBlock>;

struct SysmemState {
    std::mutex mutex;
    // The blocks that own their pages, by base address. A block freed while pinned stays here
    // without a UID.
    std::map<Address, MemBlockRef> blocks;

    // The bytes the blocks take from each part
    std::array<SceSize, static_cast<size_t>(PhyMemPart::Count)> part_used{};

    // The blocks for code. Only sceKernelFreeMemBlockForVM takes one out and gives its space back.
    std::map<SceUID, SceKernelVARange> vm_blocks;
    // The address space they take, of the 16 MiB they share
    SceSize vm_space_used = 0;
    bool vm_domain_open = false;

    // Returns the block that holds addr, or null.
    MemBlockRef find_containing(Address addr) const {
        const auto it = blocks.upper_bound(addr);
        if (it == blocks.begin())
            return nullptr;
        const MemBlockRef &block = std::prev(it)->second;
        return addr - block->vbase < block->size ? block : nullptr;
    }

    // Returns the block at addr of exactly size bytes, or null.
    MemBlockRef find_exact(Address addr, SceSize size) const {
        const auto it = blocks.find(addr);
        if (it == blocks.end() || it->second->size != size)
            return nullptr;
        return it->second;
    }
};

// The shell keeps these fonts in shared blocks that libpvf and WebKit open by name before an app starts.
void create_system_font_blocks(EmuEnvState &emuenv);
