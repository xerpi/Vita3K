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

#include <algorithm>
#include <cstdint>

// The libraries that kernel modules export as syscalls
inline constexpr uint32_t SYSCALL_LIBRARY_NIDS[] = {
    0x8AF17416, // SceAppMgr
    0x438BB957, // SceAudio
    0xF8DC61A3, // SceAudioIn
    0xA166C96E, // SceAvcodec
    0x79E0F03F, // SceAVConfig
    0xB07B6A3F, // SceBacktrace
    0xEB0B15B7, // SceBbmc
    0x9785DB68, // SceBt
    0xDA91B3ED, // SceCamera
    0x5C9EE5B9, // SceCodecEngineWrapper
    0x0F35909D, // SceCompat
    0xF68A1AD0, // SceCompatForVsh
    0xA143A77F, // SceCoredump
    0x2646E9D8, // SceCoredumpNounlink
    0x45265161, // SceCpu
    0xD197E3C7, // SceCtrl
    0xAE004C0A, // SceDebugLed
    0xB36D5922, // SceDipsw
    0x5ED8F994, // SceDisplay
    0xA9E5B2F0, // SceDmacmgr
    0xFF4CD67F, // SceDrmBridge
    0x5CD2CAD1, // SceError
    0x8757B742, // SceFios2Kernel
    0xE83E40A6, // SceFios2Kernel02
    0x0B6F33FE, // SceGps
    0x6EC1443D, // SceGpuEs4ForUser
    0xE23FAD62, // SceHid
    0xF2FF276E, // SceIofilemgr
    0x17EDC66B, // SceKrm
    0x982E0032, // SceMarlinHci
    0x7937AA3F, // SceMgVideo
    0x11E50D9C, // SceMgVideoForMiniApp
    0xEAED1616, // SceModulemgr
    0x1F766AC7, // SceMotionDev
    0x5EFA4138, // SceMtpIf
    0x2CBED2C6, // SceNetPsForSyscalls
    0xE1825F41, // SceNgsInternal
    0xF2799B1B, // SceNpDrm
    0x88514DB2, // SceNpDrmPackage
    0x1082DA7F, // ScePower
    0x2DD91812, // SceProcessmgr
    0x3F2B0888, // ScePsmDrm
    0xC436F916, // SceRegMgr
    0x0B351269, // SceRegMgrForGame
    0x67E45817, // SceRegMgrForSDK
    0x23A10D9B, // SceRegMgrService
    0x3503487E, // SceRtc
    0xF069F219, // SceSblACMgr
    0xD473F968, // SceSblAimgr
    0x437366A2, // SceSblDmac5Mgr
    0x7B13BCF7, // SceSblGcAuthMgr
    0x62083C72, // SceSblLicMgr
    0xA9CE5795, // SceSblPmMgr
    0x756B7E89, // SceSblQafMgr
    0x1843F124, // SceSblRng
    0x44C5F209, // SceSblRtcMgr
    0x31406C49, // SceSblSsUpdateMgr
    0x000DF81A, // SceSblUtMgr
    0x32A0442E, // SceSharedFb
    0x37FE725A, // SceSysmem
    0x03FCF19D, // SceSysmodule
    0x859A24B1, // SceThreadmgr
    0x5E8D0E22, // SceThreadmgrCoredumpTime
    0x3E4F4A81, // SceTouch
    0xA84BDE8A, // SceUdcd
    0xDB18BB68, // SceUlobjMgr
    0x53AD0094, // SceUsbAudioIn
    0x125C67C7, // SceUsbDevSerial
    0xC3AEAB67, // SceUsbdForUser
    0xC06A361B, // SceUsbPspcm
    0x2820117D, // SceUsbSerial
    0xDA3C0EF0, // SceUsbServ
    0xADB9F5C0, // SceUsbstor
    0x17F294B9, // SceUsbstorVStor
    0x35C5ACD4, // SceVshBridge
    0x22821EA3, // SceWlan
};

inline bool is_syscall_library(uint32_t library_nid) {
    return std::ranges::contains(SYSCALL_LIBRARY_NIDS, library_nid);
}
