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

#include <kernel/memory.h>

#include <mem/functions.h>
#include <mem/state.h>

#include <gtest/gtest.h>

// Blocks of the main type in an empty address space
struct BlockPlacementTest : testing::Test {
    MemState mem;
    SysmemState sysmem;
    const MemBlockTypeInfo &info = *find_type_info(SCE_KERNEL_MEMBLOCK_TYPE_USER_RW);

    void SetUp() override {
        ASSERT_TRUE(init(mem, false));
    }

    void TearDown() override {
        for (const auto &[base, block] : std::map(sysmem.blocks))
            free_block(mem, sysmem, block);
        deinit_mem(mem);
    }

    Address alloc(SceSize size, const SceKernelAllocMemBlockOptKernel &opt = {}) {
        const auto block = alloc_block(mem, sysmem, "block", info, size, opt);
        return block ? (*block)->vbase : 0;
    }
};

TEST_F(BlockPlacementTest, blocks_never_share_a_host_page) {
    const Address first = alloc(KiB(4));
    const Address second = alloc(KiB(4));
    ASSERT_NE(first, 0U);
    ASSERT_NE(second, 0U);
    EXPECT_EQ(first % mem.host_page_size, 0U);
    EXPECT_EQ(second % mem.host_page_size, 0U);
    EXPECT_GE(second - first, mem.host_page_size);
}

TEST_F(BlockPlacementTest, blocks_start_on_the_block_alignment) {
    mem.block_alignment = KiB(16);
    const Address first = alloc(KiB(4));
    ASSERT_NE(first, 0U);
    EXPECT_EQ(first % KiB(16), 0U);
    EXPECT_EQ(alloc(KiB(4)), first + KiB(16));
    // A 12 KiB block takes the block alignment over the 8 KiB of its size
    EXPECT_EQ(alloc(KiB(12)), first + KiB(32));
    // A bigger alignment of the app still counts
    EXPECT_EQ(alloc(KiB(4), { .attr = SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_HAS_ALIGNMENT, .alignment = KiB(64) }), first + KiB(64));
}

TEST_F(BlockPlacementTest, the_guest_page_packs_small_blocks) {
    mem.block_alignment = GUEST_PAGE_SIZE;
    const Address first = alloc(KiB(4));
    ASSERT_NE(first, 0U);
    EXPECT_EQ(alloc(KiB(4)), first + KiB(4));
    EXPECT_EQ(alloc(KiB(12)), first + KiB(8));
}

TEST_F(BlockPlacementTest, a_fixed_base_keeps_its_address) {
    mem.block_alignment = KiB(16);
    const Address first = alloc(KiB(4));
    ASSERT_NE(first, 0U);
    EXPECT_EQ(alloc(KiB(4), { .attr = SCE_KERNEL_ALLOC_MEMBLOCK_ATTR_HAS_VBASE, .vbase = Ptr<void>(first + KiB(4)) }), first + KiB(4));
}
