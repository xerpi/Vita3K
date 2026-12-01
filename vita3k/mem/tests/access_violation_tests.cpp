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

#include <mem/functions.h>
#include <mem/state.h>

#include <gtest/gtest.h>

TEST(access_violation, a_write_to_the_null_pages_is_not_taken) {
    MemState mem;
    ASSERT_TRUE(init(mem, false));
    // A null pointer plus an offset lands in the null pages, whose fault must not make them accessible
    EXPECT_FALSE(handle_access_violation(mem, mem.memory.get() + 0x20, true));
    EXPECT_FALSE(handle_access_violation(mem, mem.memory.get() + 0x20, false));
    EXPECT_FALSE(is_valid_addr_len(mem, 0x20, 4));
}
