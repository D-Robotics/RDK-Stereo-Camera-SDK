/**
 * @file file.hpp
 * @brief File reader wrapper that addresses by file offset.
 * @brief 按文件偏移量寻址的文件读取器封装。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSC_BASE_FILE_HPP
#define DSC_BASE_FILE_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

#include "types.hpp"

namespace dsc {
namespace base {

class FileDevice {
public:
    /**
     * Read the whole file into memory.
     * 读取整个文件到内存。
     * @param path File path; the bytes are read immediately and the argument is not kept.
     * @param path 文件路径；构造时立即读入全部字节，不保留该参数。s
     */
    FileDevice() = default;
    explicit FileDevice(const char *path);
    ~FileDevice() = default;

    // non-copyable
    // 不可拷贝
    FileDevice(const FileDevice &)            = delete;
    FileDevice &operator=(const FileDevice &) = delete;

    explicit operator bool() const { return loaded_; }

    bool is_open() const { return loaded_; }

    /**
     * Read @p len consecutive bytes starting at address @p reg.
     * 从地址 @p reg 开始读取 @p len 个连续字节。
     * @return Status::Ok, Status::ParamError when the object is invalid, @p buf is null,
     *         or @p len is 0, Status::HwError when the range exceeds the image.
     * @return 成功返回 Status::Ok；对象无效、@p buf 为空或 @p len 为 0 时返回
     *         Status::ParamError；范围超出镜像时返回 Status::HwError。
     */
    Status readBurst16(uint16_t reg, uint8_t *buf, uint32_t len) const;

private:
    std::vector<uint8_t> data_;
    bool                 loaded_ = false;
};

} // namespace base
} // namespace dsc

#endif // DSC_BASE_FILE_HPP
