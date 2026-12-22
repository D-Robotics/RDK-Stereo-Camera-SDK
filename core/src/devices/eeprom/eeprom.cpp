/**
 * @file eeprom.cpp
 * @brief EEPROM model registry, probe loop, and raw-image calibration import.
 * @brief EEPROM 型号注册表、探测循环，以及原始镜像标定导入。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "devices/eeprom/eeprom.hpp"

#include <cctype>
#include <cstring>


namespace dsc {
namespace eeprom {

namespace {

/** @return true when @p path ends in .bin, case-insensitively. */
bool has_bin_extension(const char *path)
{
    if(path == nullptr)return false;
    const std::size_t len = std::strlen(path);
    if(len < 4)return false;
    const char *ext = path + len - 4;
    return std::tolower(static_cast<unsigned char>(ext[0])) == '.' &&
           std::tolower(static_cast<unsigned char>(ext[1])) == 'b' &&
           std::tolower(static_cast<unsigned char>(ext[2])) == 'i' &&
           std::tolower(static_cast<unsigned char>(ext[3])) == 'n';
}

std::vector<const ModelDesc *> &registry()
{
    static std::vector<const ModelDesc *> r;
    return r;
}

} // namespace

bool register_model(const ModelDesc *desc)
{
    registry().push_back(desc);
    return true;
}

// --------------------------------------------------

Eeprom::Eeprom(uint8_t bus, uint8_t addr)
    : bus_(bus, addr), source_(&bus_)
{
    if(!bus_)return;

    for(const ModelDesc *m : registry()){
        if(!m->probe(source_))continue;
        desc_ = m;
        return;
    }
}

Eeprom::Eeprom(const char *path)
    : file_(has_bin_extension(path) ? path : nullptr), source_(&file_)
{
    if(!file_)return;

    for(const ModelDesc *m : registry()){
        if(!m->probe(source_))continue;
        desc_ = m;
        return;
    }
}

Status Eeprom::read(StereoImuModel *out)
{
    if(out == nullptr)return Status::ParamError;
    if(desc_ == nullptr)return Status::HwError;
    return desc_->read(source_, out);
}

const char *Eeprom::name() const{return desc_ ? desc_->name : nullptr;}

const char *Eeprom::info() const{return desc_ ? desc_->info : nullptr;}

} // namespace eeprom
} // namespace dsc
