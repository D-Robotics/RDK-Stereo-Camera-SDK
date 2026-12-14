/**
 * @file file.cpp
 * @brief FileDevice implementation: whole-file image read and 16-bit addressed reads.
 * @brief FileDevice 实现：整文件读取与 16 位地址读取。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "base/file/file.hpp"

#include <cstdio>
#include <cstring>

namespace dsc {
namespace base {

FileDevice::FileDevice(const char *path)
{
    if(path == nullptr || path[0] == '\0')return;

    FILE *f = std::fopen(path, "rb");
    if(f == nullptr)return;

    if(std::fseek(f, 0, SEEK_END) != 0){std::fclose(f); return;}
    const long size = std::ftell(f);
    if(size <= 0 || std::fseek(f, 0, SEEK_SET) != 0){
        std::fclose(f);
        return;
    }

    data_.assign(static_cast<std::size_t>(size), 0);
    const std::size_t read = std::fread(data_.data(), 1, data_.size(), f);
    std::fclose(f);
    loaded_ = read == data_.size();
}

Status FileDevice::readBurst16(uint16_t reg, uint8_t *buf, uint32_t len) const
{
    if(!loaded_ || buf == nullptr || len == 0)return Status::ParamError;
    if(static_cast<std::size_t>(reg) + len > data_.size())return Status::HwError;
    std::memcpy(buf, data_.data() + reg, len);
    return Status::Ok;
}

} // namespace base
} // namespace dsc
