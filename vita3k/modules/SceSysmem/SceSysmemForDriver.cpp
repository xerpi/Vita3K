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

#include "SceSysmemForDriver.h"
#include "SceSysmem.h"
#include <modules/sysmem_state.h>

#include <kernel/state.h>
#include <mem/functions.h>
#include <util/align.h>

#include <util/log.h>

#include <algorithm>
#include <bit>
#include <cstring>

EXPORT(int, ksceGUIDClose) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceGUIDReferObject) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceGUIDReferObjectWithClass) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceGUIDReferObjectWithClassLevel) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceGUIDReleaseObject) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelAddressSpaceVAtoPABySW) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelAllocHeapMemory) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelAllocHeapMemoryFromGlobalHeap) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelAllocHeapMemoryFromGlobalHeapWithOpt) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelAllocHeapMemoryWithOpt1) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelAllocHeapMemoryWithOption) {
    return UNIMPLEMENTED();
}

// A range of user addresses that blocks of some types are placed in
struct Partition {
    Address base;
    SceSize size;
};

// The user partitions, with the game's part of CDRAM
constexpr Partition USER_CDRAM_PARTITION = { 0x61000000, 0x07000000 };
constexpr Partition USER_CDIALOG_NC_PARTITION = { 0x68000000, 0x08000000 };
constexpr Partition USER_UNCACHE_PARTITION = { 0x70000000, 0x10000000 };
constexpr Partition USER_IO_PARTITION = { 0x80000000, 0x01000000 };
constexpr Partition USER_MAIN_PARTITION = { 0x81000000, 0x4F000000 };
constexpr Partition USER_CDIALOG_PARTITION = { 0xD0000000, 0x10000000 };

// Where blocks of a type go and which part their pages come from
struct MemBlockKind {
    SceKernelMemBlockType type;
    Partition partition;
    PhyMemPart part;
};

constexpr MemBlockKind KINDS[] = {
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_L1WBWA_RW, USER_CDRAM_PARTITION, PhyMemPart::GameCdram },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_R, USER_CDRAM_PARTITION, PhyMemPart::GameCdram },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, USER_CDRAM_PARTITION, PhyMemPart::GameCdram },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_DEVICE_RW, USER_IO_PARTITION, PhyMemPart::Game },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_R, USER_MAIN_PARTITION, PhyMemPart::Game },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_RX, USER_MAIN_PARTITION, PhyMemPart::Game },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_RW, USER_MAIN_PARTITION, PhyMemPart::Game },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, USER_UNCACHE_PARTITION, PhyMemPart::Game },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_GAME_RW, USER_MAIN_PARTITION, PhyMemPart::Game },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_PHYCONT_RW, USER_MAIN_PARTITION, PhyMemPart::PhyCont },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_PHYCONT_NC_RW, USER_UNCACHE_PARTITION, PhyMemPart::PhyCont },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_CDIALOG_RW, USER_MAIN_PARTITION, PhyMemPart::GameCDialog },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_CDIALOG_NC_RW, USER_UNCACHE_PARTITION, PhyMemPart::GameCDialog },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_CDIALOG_RO_UNCACHE, USER_CDIALOG_NC_PARTITION, PhyMemPart::GameCDialog },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_CDIALOG_RW_UNCACHE, USER_CDIALOG_NC_PARTITION, PhyMemPart::GameCDialog },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_CDIALOG_RO, USER_CDIALOG_PARTITION, PhyMemPart::GameCDialog },
    { SCE_KERNEL_MEMBLOCK_TYPE_USER_CDIALOG_RW, USER_CDIALOG_PARTITION, PhyMemPart::GameCDialog },
};

// Returns where blocks of the type go. Kernel types go to main memory.
static MemBlockKind kind_of(SceKernelMemBlockType type) {
    const auto kind = std::ranges::find(KINDS, type, &MemBlockKind::type);
    return kind != std::end(KINDS) ? *kind : MemBlockKind{ type, USER_MAIN_PARTITION, PhyMemPart::Game };
}

// Returns the bytes a block takes from its part. A PHYCONT block takes a power of two below 1 MiB
// and whole MiB from there.
static uint64_t charge_of(SceSize size, bool phycont) {
    if (!phycont)
        return size;
    return size < MiB(1) ? std::bit_ceil(size) : align(static_cast<uint64_t>(size), MiB(1));
}

// Returns the base alignment of a block. CDRAM only takes its granule or the asked alignment.
static SceSize placement_alignment(PhyMemPart part, SceSize size, SceSize asked) {
    if (part == PhyMemPart::GameCdram)
        return std::max(asked, MEMBLOCK_CDRAM_MIN_ALIGNMENT);
    const SceSize alignment = std::max({ std::min<SceSize>(std::bit_floor(size), MiB(1)), asked, MEMBLOCK_MIN_ALIGNMENT });
    return std::min<SceSize>(alignment, MiB(16));
}

SceSize part_free(EmuEnvState &emuenv, const SysmemState &state, PhyMemPart part) {
    // The game's part size comes from its param.sfo
    constexpr SceSize SIZES[] = { 0, MiB(26), MiB(112), MiB(9) };
    const SceSize size = part == PhyMemPart::Game ? get_max_user_memory(emuenv) : SIZES[static_cast<size_t>(part)];
    const SceSize used = state.part_used[static_cast<size_t>(part)];
    return used < size ? size - used : 0;
}

SceKernelMemBlockInfo MemBlock::info() const {
    SceKernelMemBlockInfo info{};
    info.size = sizeof(info);
    info.mappedBase = Ptr<void>(vbase);
    info.mappedSize = size;
    // The normal memory type bits of the memory attributes, and an app's read and write access
    info.memoryType = ((type & MEMBLOCK_TYPE_MEMORY_ATTR_MASK) >> MEMBLOCK_TYPE_MEMORY_ATTR_SHIFT) & SCE_KERNEL_MEMORY_TYPE_NORMAL;
    info.access = ((type & MEMBLOCK_TYPE_USER_ACCESS_MASK) >> MEMBLOCK_TYPE_USER_ACCESS_SHIFT) & (SCE_KERNEL_MEMORY_ACCESS_R | SCE_KERNEL_MEMORY_ACCESS_W);
    info.type = type;
    return info;
}

SceUID add_block(KernelState &kernel, SysmemState &state, const MemBlockRef &block) {
    state.blocks.emplace(block->vbase, block);
    state.part_used[static_cast<size_t>(kind_of(block->type).part)] += charge_of(block->size, block->phycont);
    return kernel.objects.add(block, kernel.get_next_uid());
}

SceInt32 find_block(KernelState &kernel, SceUID uid, MemBlockRef &block) {
    block = kernel.objects.find<MemBlock>(uid);
    if (block)
        return 0;
    if (kernel.objects.find(uid))
        return SCE_KERNEL_ERROR_INVALID_UID_CLASS;
    return SCE_KERNEL_ERROR_INVALID_UID;
}

EXPORT(SceUID, ksceKernelAllocMemBlock, const char *name, SceKernelMemBlockType type, SceSize size, SceKernelAllocMemBlockOptKernel *opt) {
    if (!name || !size) {
        return RET_ERROR(SCE_KERNEL_ERROR_INVALID_ARGUMENT);
    }

    SceSize asked_alignment = 0;
    Address vbase = 0;
    bool phycont = false;
    if (opt) {
        constexpr SceUInt32 IMPLEMENTED_ATTRS = SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_HAS_VBASE | SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_HAS_ALIGNMENT | SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_PHYCONT;
        if (const SceUInt32 ignored = opt->attr & ~IMPLEMENTED_ATTRS)
            LOG_WARN("ksceKernelAllocMemBlock: ignoring attributes {} of block {}", log_hex(ignored), name);
        if (opt->attr & SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_HAS_VBASE)
            vbase = opt->vbase.address();
        if (opt->attr & SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_HAS_ALIGNMENT) {
            if (opt->alignment & (opt->alignment - 1))
                return RET_ERROR(SCE_KERNEL_ERROR_INVALID_ARGUMENT);
            asked_alignment = opt->alignment;
        }
        phycont = opt->attr & SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_PHYCONT;
    }

    const MemBlockKind kind = kind_of(type);
    const Partition &partition = kind.partition;
    const SceSize alignment = placement_alignment(kind.part, size, asked_alignment);
    const SceInt32 part_error = kind.part == PhyMemPart::GameCdram ? SCE_KERNEL_ERROR_NO_FREE_PHYSICAL_PAGE_CDRAM : SCE_KERNEL_ERROR_NO_FREE_PHYSICAL_PAGE;

    const auto state = emuenv.kernel.obj_store.get<SysmemState>();
    const auto guard = std::lock_guard<std::mutex>(state->mutex);

    // CDRAM takes its pages before its address, the other parts place the address first. A size
    // whose aligned end wraps passes the 32-bit fit test, so its pages run out.
    if (charge_of(size, phycont) > part_free(emuenv, *state, kind.part)) {
        const bool wraps = static_cast<SceSize>(size + alignment - 1) < size;
        if (vbase || kind.part == PhyMemPart::GameCdram || wraps || find_free(emuenv.mem, partition.base, partition.base + partition.size, size, alignment))
            return RET_ERROR(part_error);
    }

    const Address base = vbase ? try_alloc_at(emuenv.mem, vbase, size, name) : alloc_first_fit(emuenv.mem, partition.base, partition.base + partition.size, size, alignment, name);
    if (!base)
        return RET_ERROR(SCE_KERNEL_ERROR_PARTITION_NO_VIRTUAL_ADDRESS);

    return add_block(emuenv.kernel, *state, MemBlockRef::make(name, type, base, size, phycont));
}

EXPORT(int, ksceKernelAllocMemBlockWithInfo) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelCreateClass) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelCreateHeap) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelCreateUidObj2) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelCreateUidObjForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelCreateUserUidForClass) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelCreateUserUidForName) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelCreateUserUidForNameWithClass) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelDeleteHeap) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFindMemBlock) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFindMemBlockByAddr) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFindMemBlockByAddrForDefaultSize) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFindMemBlockByAddrForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFindMemBlockForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFirstDifferentBlock32User) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFirstDifferentBlock64User) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFirstDifferentBlock64UserForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFirstDifferentIntUserForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFreeHeapMemory) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFreeHeapMemoryFromGlobalHeap) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelFreeMemBlock, SceUID uid) {
    MemBlockRef block;
    if (const SceInt32 error = find_block(emuenv.kernel, uid, block))
        return RET_ERROR(error);

    const auto state = emuenv.kernel.obj_store.get<SysmemState>();
    const auto guard = std::lock_guard<std::mutex>(state->mutex);
    // Another thread freed it first
    if (!emuenv.kernel.objects.remove<MemBlock>(uid, thread_id))
        return RET_ERROR(SCE_KERNEL_ERROR_INVALID_UID);
    // The UID is gone anyway, and the pinned block keeps its pages and range
    if (block->pins)
        return RET_ERROR(SCE_KERNEL_ERROR_BLOCK_IN_USE);

    state->blocks.erase(block->vbase);
    free(emuenv.mem, block->vbase);
    state->part_used[static_cast<size_t>(kind_of(block->type).part)] -= charge_of(block->size, block->phycont);
    return SCE_KERNEL_OK;
}

EXPORT(int, ksceKernelGUIDGetObject) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetClassForPidForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetClassForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetMemBlockBase, SceUID uid, Ptr<void> *basep) {
    const MemBlockRef block = emuenv.kernel.objects.find<MemBlock>(uid);
    if (!block)
        return RET_ERROR(SCE_KERNEL_ERROR_INVALID_UID);

    *basep = block->vbase;
    return SCE_KERNEL_OK;
}

EXPORT(int, ksceKernelGetMemBlockMappedBase) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetMemBlockPARange) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetMemBlockPaddrListForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetMemBlockVBase) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetNameForPidByUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetNameForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetNameForUid2) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetObjectForPidForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetObjectForUidForAttr) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetObjectForUidForClassTree) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetPaddrListForLargePage) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetPaddrListForSmallPage) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetPaddrPair) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetPaddrPairForLargePage) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetPaddrPairForSmallPage) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetPhysicalMemoryType) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetPidContext) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelGetUidClass) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelIsPaddrWithinSameSectionForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelKernelUidForUserUidForClass) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMapBlockUserVisible) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMapBlockUserVisibleWithFlag) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMapUserBlock) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemBlockDecRefCounterAndReleaseUid, SceUID uid) {
    MemBlockRef block;
    if (const SceInt32 error = find_block(emuenv.kernel, uid, block))
        return RET_ERROR(error);
    const auto state = emuenv.kernel.obj_store.get<SysmemState>();
    const auto guard = std::lock_guard<std::mutex>(state->mutex);
    if (const SceInt32 error = block->unpin())
        return RET_ERROR(error);
    return SCE_KERNEL_OK;
}

EXPORT(int, ksceKernelMemBlockGetInfoEx) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemBlockGetInfoExForVisibilityLevel) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemBlockGetSomeSize) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemBlockIncRefCounterAndReleaseUid, SceUID uid) {
    MemBlockRef block;
    if (const SceInt32 error = find_block(emuenv.kernel, uid, block))
        return RET_ERROR(error);
    const auto state = emuenv.kernel.obj_store.get<SysmemState>();
    const auto guard = std::lock_guard<std::mutex>(state->mutex);
    block->pin();
    return SCE_KERNEL_OK;
}

EXPORT(int, ksceKernelMemBlockRelease) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemBlockType2Memtype) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemBlockTypeGetPrivileges) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemRangeRelease) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemRangeReleaseForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemRangeReleaseWithPerm) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemRangeRetain) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemRangeRetainForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemRangeRetainWithPerm) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemcpyKernelToUser) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemcpyKernelToUserForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemcpyKernelToUserForPidUnchecked) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemcpyUserToKernel, Ptr<void> dst, Ptr<const void> src, SceSize len) {
    memcpy(dst.get(emuenv.mem), src.get(emuenv.mem), len);
    return 0;
}

EXPORT(int, ksceKernelMemcpyUserToKernelForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemcpyUserToUser) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelMemcpyUserToUserForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelOpenUidForName) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelProcModeVAtoPA) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelProcUserMap) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelRemapBlock) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelRoMemcpyKernelToUserForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelSetNameForPidForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelSetObjectForUid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelStrncpyKernelToUser) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelStrncpyUserForPid) {
    return UNIMPLEMENTED();
}

EXPORT(SceInt32, ksceKernelStrncpyUserToKernel, Ptr<char> dst, Ptr<const char> src, SceSize len) {
    strncpy(dst.get(emuenv.mem), src.get(emuenv.mem), len);
    return static_cast<SceInt32>(strnlen(dst.get(emuenv.mem), len));
}

EXPORT(int, ksceKernelStrnlenUser) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelStrnlenUserForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelSwitchPidContext) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelSwitchVmaForPid) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelUnmapMemBlock) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelUserMap) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelVARangeToPAVector) {
    return UNIMPLEMENTED();
}

EXPORT(int, ksceKernelVAtoPA) {
    return UNIMPLEMENTED();
}

EXPORT(int, kscePUIDClose) {
    return UNIMPLEMENTED();
}

EXPORT(SceUID, kscePUIDOpenByGUID, SceUID pid, SceUID guid) {
    // In the emulator there is no user/kernel UID separation.
    // Return the same UID (GUID == PUID).
    return guid;
}

EXPORT(int, kscePUIDtoGUID) {
    return UNIMPLEMENTED();
}
