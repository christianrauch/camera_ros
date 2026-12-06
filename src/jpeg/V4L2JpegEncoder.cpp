// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: MIT

#include "V4L2JpegEncoder.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <libcamera/formats.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <system_error>

namespace
{
constexpr auto input = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr auto capture = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
constexpr auto timeout = std::chrono::milliseconds(500);

int
device_ioctl(int fd, unsigned long op, void *arg)
{
  int rc;
  do {
    rc = ioctl(fd, op, arg);
  } while (rc < 0 && errno == EINTR);
  return rc;
}

void
checked_ioctl(int fd, unsigned long op, void *arg, const char *name)
{
  if (device_ioctl(fd, op, arg) < 0)
    throw std::system_error(errno, std::generic_category(), name);
}

struct QueueBuffer
{
  v4l2_plane plane {};
  v4l2_buffer buffer {};

  explicit QueueBuffer(v4l2_buf_type type)
  {
    buffer.type = type;
    buffer.memory = type == input ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
    buffer.length = 1;
    buffer.m.planes = &plane;
  }
};

bool
supports(int fd, v4l2_buf_type type, uint32_t fourcc)
{
  v4l2_fmtdesc fmt {};
  fmt.type = type;
  for (; device_ioctl(fd, VIDIOC_ENUM_FMT, &fmt) == 0; ++fmt.index)
    if (fmt.pixelformat == fourcc)
      return true;
  return false;
}

libcamera::UniqueFD
discover(uint32_t input_fourcc, std::string &name)
{
  libcamera::UniqueFD fallback;
  for (const auto &entry : std::filesystem::directory_iterator("/dev")) {
    const auto basename = entry.path().filename().string();
    if (!basename.starts_with("video") || basename.size() == 5 ||
        basename.find_first_not_of("0123456789", 5) != std::string::npos)
      continue;
    libcamera::UniqueFD fd(open(entry.path().c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC));
    v4l2_capability cap {};
    if (!fd.isValid() || device_ioctl(fd.get(), VIDIOC_QUERYCAP, &cap) < 0)
      continue;
    const auto caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
    constexpr auto required = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
    if ((caps & required) != required || !supports(fd.get(), capture, V4L2_PIX_FMT_JPEG) ||
        !supports(fd.get(), input, input_fourcc))
      continue;
    const std::string card(reinterpret_cast<const char *>(cap.card));
    const auto device_name = entry.path().string() + " (" + card + ")";
    if (card == "bcm2835-codec-encode_image") {
      name = device_name;
      return fd;
    }
    if (!fallback.isValid()) {
      name = device_name;
      fallback = std::move(fd);
    }
  }
  if (!fallback.isValid())
    throw std::runtime_error("no accessible streaming V4L2 M2M device supports this input and JPEG capture");
  return fallback;
}

uint32_t
set_format(int fd, v4l2_buf_type type, uint32_t fourcc,
           const libcamera::StreamConfiguration &config)
{
  v4l2_format fmt {};
  fmt.type = type;
  auto &pixels = fmt.fmt.pix_mp;
  pixels.width = config.size.width;
  pixels.height = config.size.height;
  pixels.pixelformat = fourcc;
  pixels.field = V4L2_FIELD_NONE;
  pixels.num_planes = 1;
  if (type == input) {
    pixels.colorspace = V4L2_COLORSPACE_SRGB;
    pixels.plane_fmt[0].bytesperline = config.stride;
  }
  checked_ioctl(fd, VIDIOC_S_FMT, &fmt, "VIDIOC_S_FMT");
  if (pixels.width != config.size.width || pixels.height != config.size.height ||
      pixels.pixelformat != fourcc || pixels.num_planes != 1 ||
      (type == input && pixels.plane_fmt[0].bytesperline != config.stride))
    throw std::runtime_error("V4L2 changed the camera dimensions, format, plane count or stride");
  return pixels.plane_fmt[0].sizeimage;
}

void
request_buffer(int fd, v4l2_buf_type type)
{
  v4l2_requestbuffers request {};
  request.type = type;
  request.memory = type == input ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
  request.count = 1;
  checked_ioctl(fd, VIDIOC_REQBUFS, &request, "VIDIOC_REQBUFS");
  if (request.count == 0)
    throw std::runtime_error("V4L2 returned no JPEG queue buffers");
}

void
dequeue(int fd, QueueBuffer &queue)
{
  const auto until = std::chrono::steady_clock::now() + timeout;
  while (device_ioctl(fd, VIDIOC_DQBUF, &queue.buffer) < 0) {
    if (errno != EAGAIN)
      throw std::system_error(errno, std::generic_category(), "VIDIOC_DQBUF");
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      until - std::chrono::steady_clock::now());
    pollfd wait {fd, static_cast<short>(queue.buffer.type == input ? POLLOUT : POLLIN), 0};
    if (remaining.count() <= 0)
      throw std::runtime_error("V4L2 JPEG completion timed out");
    const int rc = poll(&wait, 1, static_cast<int>(remaining.count()));
    if (rc < 0 && errno != EINTR)
      throw std::system_error(errno, std::generic_category(), "poll");
    if (wait.revents & (POLLERR | POLLHUP | POLLNVAL))
      throw std::runtime_error("V4L2 JPEG queue reported a device error");
  }
  if (queue.buffer.index != 0 || (queue.buffer.flags & V4L2_BUF_FLAG_ERROR))
    throw std::runtime_error("V4L2 failed to process the JPEG frame");
}
} // namespace

namespace camera
{
V4L2JpegEncoder::V4L2JpegEncoder(const libcamera::StreamConfiguration &config)
{
  // libcamera names RGB formats by their DRM FourCC, V4L2 by byte order
  uint32_t fourcc;
  if (config.pixelFormat == libcamera::formats::BGR888)
    fourcc = V4L2_PIX_FMT_RGB24;
  else if (config.pixelFormat == libcamera::formats::RGB888)
    fourcc = V4L2_PIX_FMT_BGR24;
  else
    throw std::runtime_error("unsupported camera DMA-BUF format " + config.pixelFormat.toString());

  fd = discover(fourcc, device_name);
  input_bytes = set_format(fd.get(), input, fourcc, config);
  set_format(fd.get(), capture, V4L2_PIX_FMT_JPEG, config);
  request_buffer(fd.get(), input);
  request_buffer(fd.get(), capture);
  QueueBuffer out(capture);
  checked_ioctl(fd.get(), VIDIOC_QUERYBUF, &out.buffer, "VIDIOC_QUERYBUF");
  capture_size = out.plane.length;
  void *mapping = mmap(nullptr, capture_size, PROT_READ | PROT_WRITE, MAP_SHARED,
                       fd.get(), out.plane.m.mem_offset);
  if (mapping == MAP_FAILED)
    throw std::system_error(errno, std::generic_category(), "mmap JPEG capture");
  capture_data = static_cast<uint8_t *>(mapping);
}

V4L2JpegEncoder::~V4L2JpegEncoder()
{
  // Closing the V4L2 context cancels even a partially queued request
  munmap(capture_data, capture_size);
}

void
V4L2JpegEncoder::encode(const libcamera::FrameBuffer &frame, uint8_t quality,
                        std::vector<uint8_t> &jpeg)
{
  if (frame.planes().size() != 1 || frame.metadata().planes().size() != 1 ||
      frame.planes()[0].offset != 0 || frame.planes()[0].length < input_bytes ||
      frame.metadata().planes()[0].bytesused < input_bytes ||
      frame.metadata().planes()[0].bytesused > frame.planes()[0].length)
    throw std::runtime_error("camera DMA-BUF cannot supply the negotiated V4L2 input plane");
  if (quality != last_quality) {
    v4l2_control value {};
    value.id = V4L2_CID_JPEG_COMPRESSION_QUALITY;
    value.value = quality;
    checked_ioctl(fd.get(), VIDIOC_S_CTRL, &value, "VIDIOC_S_CTRL JPEG quality");
    last_quality = quality;
  }

  QueueBuffer destination(capture);
  checked_ioctl(fd.get(), VIDIOC_QBUF, &destination.buffer, "VIDIOC_QBUF JPEG capture");
  QueueBuffer source(input);
  source.plane.m.fd = frame.planes()[0].fd.get();
  source.plane.length = frame.planes()[0].length;
  source.plane.bytesused = frame.metadata().planes()[0].bytesused;
  checked_ioctl(fd.get(), VIDIOC_QBUF, &source.buffer, "VIDIOC_QBUF camera DMA-BUF");

  if (!streaming) {
    auto input_type = input;
    auto capture_type = capture;
    checked_ioctl(fd.get(), VIDIOC_STREAMON, &capture_type, "VIDIOC_STREAMON JPEG capture");
    checked_ioctl(fd.get(), VIDIOC_STREAMON, &input_type, "VIDIOC_STREAMON camera input");
    streaming = true;
  }
  dequeue(fd.get(), destination);
  dequeue(fd.get(), source);
  if (destination.plane.bytesused > capture_size ||
      destination.plane.data_offset >= destination.plane.bytesused)
    throw std::runtime_error("V4L2 returned an invalid JPEG payload length");
  const auto *first = capture_data + destination.plane.data_offset;
  const auto *last = capture_data + destination.plane.bytesused;
  if (last - first < 2 || first[0] != 0xff || first[1] != 0xd8)
    throw std::runtime_error("V4L2 returned a payload without a JPEG start marker");
  jpeg.assign(first, last);
}
} // namespace camera
