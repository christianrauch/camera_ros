// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <libcamera/base/unique_fd.h>
#include <libcamera/framebuffer.h>
#include <libcamera/stream.h>
#include <string>
#include <vector>

namespace camera
{
// One synchronous JPEG stream. The caller owns the camera buffer until encode
// returns and serializes calls for the lifetime of this stream.
class V4L2JpegEncoder
{
public:
  explicit V4L2JpegEncoder(const libcamera::StreamConfiguration &configuration);
  ~V4L2JpegEncoder();

  void
  encode(const libcamera::FrameBuffer &frame, uint8_t quality,
         std::vector<uint8_t> &jpeg);
  const std::string &
  device() const
  { return device_name; }

private:
  std::string device_name;
  libcamera::UniqueFD fd;
  uint32_t input_bytes = 0;
  std::size_t capture_size = 0;
  uint8_t *capture_data = nullptr;
  int last_quality = -1;
  bool streaming = false;
};
} // namespace camera
