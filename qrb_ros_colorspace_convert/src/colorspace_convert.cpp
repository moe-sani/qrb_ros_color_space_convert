// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_colorspace_convert/colorspace_convert.hpp"

#include <errno.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#ifdef USE_LIBJPEG
#include <jpeglib.h>
#endif

using namespace qrb_ros::transport::image_utils;
constexpr char input_topic_name[] = "cam0_stream1";
constexpr char output_topic_name[] = "image";
const int calculate_time = 5;

namespace qrb_ros::colorspace_convert
{
ColorspaceConvertNode::ColorspaceConvertNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("colorspace_convert_node", options)
  , frame_cnt_(0)
  , total_latency_(0)
  , convert_latency_(0)
  , test_flag_(false)
  , accelerator_()
{
  // set parameter
  this->declare_parameter<std::string>("conversion_type", "nv12_to_rgb8");
  conversion_type_ = this->get_parameter("conversion_type").as_string();
  latency_fps_test_ = this->declare_parameter("latency_fps_test", false);

  dump_images_ = this->declare_parameter("dump_images", false);
  dump_dir_ = this->declare_parameter<std::string>("dump_dir", "/tmp/qrb_ros_colorspace_convert");
  dump_every_n_ = this->declare_parameter("dump_every_n", 1);
  dump_max_ = this->declare_parameter("dump_max", 10);
  dump_seq_ = 0;
  dump_written_ = 0;
  rx_seq_ = 0;

  RCLCPP_INFO(this->get_logger(),
    "Params: conversion_type=%s latency_fps_test=%s dump_images=%s dump_dir=%s dump_every_n=%d dump_max=%d",
    conversion_type_.c_str(), latency_fps_test_ ? "true" : "false", dump_images_ ? "true" : "false",
    dump_dir_.c_str(), dump_every_n_, dump_max_);

  if (dump_images_) {
    if (dump_every_n_ < 1) {
      RCLCPP_WARN(this->get_logger(), "dump_every_n must be >= 1; forcing to 1");
      dump_every_n_ = 1;
    }
    if (dump_max_ < 0) {
      RCLCPP_WARN(this->get_logger(), "dump_max must be >= 0; forcing to 0 (no limit)");
      dump_max_ = 0;
    }
    if (!mkdir_p(dump_dir_)) {
      RCLCPP_WARN(this->get_logger(), "Failed to create dump_dir: %s", dump_dir_.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "Dumping images to: %s", dump_dir_.c_str());
    }
  }

  rclcpp::SubscriptionOptions sub_options;
  rclcpp::PublisherOptions pub_options;

  sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

  // create subscriber()
  if (conversion_type_ == "rgb8_to_nv12") {
    RCLCPP_DEBUG(this->get_logger(), "colorspace convert type: rgb8_to_nv12");
    handle_sub_ = this->create_subscription<qrb_ros::transport::type::Image>(input_topic_name, 10,
        std::bind(&ColorspaceConvertNode::rgb8_to_nv12_callback, this, std::placeholders::_1),
        sub_options);
  } else if (conversion_type_ == "nv12_to_rgb8") {
    RCLCPP_DEBUG(this->get_logger(), "colorspace convert type: nv12_to_rgb8");
    handle_sub_ = this->create_subscription<qrb_ros::transport::type::Image>(input_topic_name, 10,
        std::bind(&ColorspaceConvertNode::nv12_to_rgb8_callback, this, std::placeholders::_1),
        sub_options);
  } else {
    RCLCPP_ERROR(this->get_logger(), "Invalid conversion type: %s", conversion_type_.c_str());
    throw std::runtime_error("Invalid conversion type!");
  }

  // create publisher()
  handle_pub_ =
      this->create_publisher<qrb_ros::transport::type::Image>(output_topic_name, 10, pub_options);
}

bool ColorspaceConvertNode::convert_core(const qrb_ros::transport::type::Image & handler,
    const std::string & type)
{
  // For test: set up a timer to calculate FPS every 5 seconds
  if (latency_fps_test_ && !test_flag_) {
    test_flag_ = true;
    fps_timer_ = this->create_wall_timer(std::chrono::seconds(calculate_time),
        std::bind(&ColorspaceConvertNode::calculate_fps_and_latency, this));
  }
  if (latency_fps_test_)
    node_start_time_ = std::chrono::steady_clock::now();

  std::string encoding = handler.encoding;
  uint32_t alignd_width = align_width(handler.width);
  uint32_t alignd_height = align_height(handler.height);

  if (encoding != "nv12" && encoding != "rgb8") {
    RCLCPP_ERROR(this->get_logger(), "Unsupported image encoding: %s", encoding.c_str());
    return false;
  }

  // core part
  bool success = false;
  auto out_msg = std::make_unique<qrb_ros::transport::type::Image>();
  int img_size = 0;
  if (encoding == "nv12")
    img_size = get_image_align_size(handler.width, handler.height, "rgb8");
  else
    img_size = get_image_align_size(handler.width, handler.height, "nv12");

  auto dmabuf = lib_mem_dmabuf::DmaBuffer::alloc(img_size, "/dev/dma_heap/system");

  out_msg->dmabuf = std::move(dmabuf);
  out_msg->header = handler.header;
  out_msg->width = handler.width;
  out_msg->height = handler.height;
  auto input_fd = handler.dmabuf->fd();
  auto output_fd = out_msg->dmabuf->fd();

  if (latency_fps_test_)
    convert_start_time_ = std::chrono::steady_clock::now();

  if (type == "nv12_to_rgb8") {
    out_msg->encoding = "rgb8";
#ifdef USE_OPENCV_BACKEND
    success = accelerator_.nv12_to_rgb8_opencv(input_fd, output_fd, alignd_width, alignd_height);
#else
    success = accelerator_.nv12_to_rgb8_opengles(input_fd, output_fd, alignd_width, alignd_height);
#endif
  } else if (type == "rgb8_to_nv12") {
    out_msg->encoding = "nv12";
#ifdef USE_OPENCV_BACKEND
    success = accelerator_.rgb8_to_nv12_opencv(input_fd, output_fd, alignd_width, alignd_height);
#else
    success = accelerator_.rgb8_to_nv12_opengles(input_fd, output_fd, alignd_width, alignd_height);
#endif
  }

  if (latency_fps_test_)
    convert_end_time_ = std::chrono::steady_clock::now();

  if (!success) {
    RCLCPP_ERROR(this->get_logger(), "colorspace convert failed!");
    return false;
  }

  RCLCPP_INFO(this->get_logger(), "Converted (%s): %s -> %s (%ux%u)", type.c_str(), encoding.c_str(),
    out_msg->encoding.c_str(), out_msg->width, out_msg->height);

  if (dump_images_) {
    std::string dumped_path;
    const bool dumped = maybe_dump_image(
      *out_msg, alignd_width, alignd_height, static_cast<size_t>(img_size), &dumped_path);
    if (dumped) {
      RCLCPP_INFO(this->get_logger(), "Saved image: %s", dumped_path.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "Dump enabled, but this frame was not saved");
    }
  }

  // publish image
  handle_pub_->publish(std::move(out_msg));

  if (latency_fps_test_) {
    node_end_time_ = std::chrono::steady_clock::now();
    auto convert_time = std::chrono::duration_cast<std::chrono::microseconds>(
        convert_end_time_ - convert_start_time_)
                            .count();
    auto node_time =
        std::chrono::duration_cast<std::chrono::microseconds>(node_end_time_ - node_start_time_)
            .count();
    convert_latency_ += convert_time;
    total_latency_ += node_time;
    frame_cnt_++;
  }
  return true;
}

bool ColorspaceConvertNode::mkdir_p(const std::string & path)
{
  if (path.empty()) {
    return false;
  }

  std::string current;
  current.reserve(path.size());

  for (size_t i = 0; i < path.size(); ++i) {
    const char c = path[i];
    current.push_back(c);
    if (c != '/' && i + 1 != path.size()) {
      continue;
    }

    if (current.size() == 1 && current[0] == '/') {
      continue;
    }

    if (mkdir(current.c_str(), 0755) != 0) {
      if (errno == EEXIST) {
        continue;
      }
      return false;
    }
  }
  return true;
}

bool ColorspaceConvertNode::maybe_dump_image(
  const qrb_ros::transport::type::Image & msg, uint32_t aligned_width, uint32_t aligned_height,
  size_t mapped_size, std::string * dumped_path)
{
  if (dumped_path) {
    dumped_path->clear();
  }
  if (dump_every_n_ < 1) {
    return false;
  }
  const uint64_t seq = dump_seq_++;
  if ((seq % static_cast<uint64_t>(dump_every_n_)) != 0) {
    RCLCPP_INFO(this->get_logger(), "Dump skipped (every_n=%d)", dump_every_n_);
    return false;
  }
  if (dump_max_ > 0 && dump_written_ >= dump_max_) {
    RCLCPP_INFO(this->get_logger(), "Dump skipped (reached dump_max=%d)", dump_max_);
    return false;
  }
  if (!msg.dmabuf) {
    RCLCPP_WARN(this->get_logger(), "Dump skipped: dmabuf is null");
    return false;
  }

  const int fd = msg.dmabuf->fd();
  void * mapped = mmap(nullptr, mapped_size, PROT_READ, MAP_SHARED, fd, 0);
  if (mapped == MAP_FAILED) {
    RCLCPP_WARN(this->get_logger(), "mmap failed for dump (fd=%d)", fd);
    return false;
  }

  std::ostringstream name;
  name << dump_dir_ << "/frame_" << std::setw(6) << std::setfill('0') << dump_written_;

  bool ok = false;
  if (msg.encoding == "rgb8") {
    const size_t row_stride = static_cast<size_t>(aligned_width) * 3U;
    const size_t row_bytes = static_cast<size_t>(msg.width) * 3U;
    const size_t needed = row_stride * static_cast<size_t>(aligned_height);
    if (needed <= mapped_size && row_bytes <= row_stride) {
      name << "_" << msg.width << "x" << msg.height << ".ppm";
      std::ofstream out(name.str(), std::ios::binary);
      if (out.good()) {
        out << "P6\n" << msg.width << " " << msg.height << "\n255\n";
        const uint8_t * base = static_cast<const uint8_t *>(mapped);

        // Log a small sample of bytes for debugging (first pixel)
        if (msg.height > 0 && msg.width > 0) {
          const uint8_t * p0 = base;
          RCLCPP_INFO(this->get_logger(), "RGB first bytes: %u %u %u", p0[0], p0[1], p0[2]);
        }

        for (uint32_t y = 0; y < msg.height; ++y) {
          out.write(reinterpret_cast<const char *>(base + static_cast<size_t>(y) * row_stride),
            static_cast<std::streamsize>(row_bytes));
        }
        ok = out.good();
      }

#ifdef USE_LIBJPEG
      // Also write a JPEG for easier viewing
      if (ok) {
        std::string jpg_name = name.str();
        jpg_name.replace(jpg_name.size() - 4, 4, ".jpg");
        struct jpeg_compress_struct cinfo;
        struct jpeg_error_mgr jerr;
        cinfo.err = jpeg_std_error(&jerr);
        jpeg_create_compress(&cinfo);
        FILE * jpg_file = fopen(jpg_name.c_str(), "wb");
        if (jpg_file) {
          jpeg_stdio_dest(&cinfo, jpg_file);
          cinfo.image_width = msg.width;
          cinfo.image_height = msg.height;
          cinfo.input_components = 3;
          cinfo.in_color_space = JCS_RGB;
          jpeg_set_defaults(&cinfo);
          jpeg_set_quality(&cinfo, 90, TRUE);
          jpeg_start_compress(&cinfo, TRUE);
          JSAMPROW row_pointer[1];
          const uint8_t * base_ptr = static_cast<const uint8_t *>(mapped);
          while (cinfo.next_scanline < cinfo.image_height) {
            row_pointer[0] = const_cast<JSAMPLE *>(base_ptr + cinfo.next_scanline * row_stride);
            jpeg_write_scanlines(&cinfo, row_pointer, 1);
          }
          jpeg_finish_compress(&cinfo);
          fclose(jpg_file);
        }
        jpeg_destroy_compress(&cinfo);
      }
#endif
    }
  } else if (msg.encoding == "nv12") {
    name << "_" << msg.width << "x" << msg.height << ".nv12";
    std::ofstream out(name.str(), std::ios::binary);
    if (out.good()) {
      out.write(reinterpret_cast<const char *>(mapped), static_cast<std::streamsize>(mapped_size));
      ok = out.good();
    }
  }

  munmap(mapped, mapped_size);

  if (ok) {
    dump_written_++;
    RCLCPP_INFO(this->get_logger(), "Dumped frame %d (%s)", dump_written_, msg.encoding.c_str());
    if (dumped_path) {
      *dumped_path = name.str();
    }
    return true;
  }

  return false;
}

void ColorspaceConvertNode::nv12_to_rgb8_callback(const qrb_ros::transport::type::Image & handler)
{
  const uint64_t seq = rx_seq_++;
  RCLCPP_INFO(this->get_logger(), "RX frame #%lu encoding=%s %ux%u",
    static_cast<unsigned long>(seq), handler.encoding.c_str(), handler.width, handler.height);
  bool ret = convert_core(handler, "nv12_to_rgb8");
  if (!ret)
    RCLCPP_ERROR(this->get_logger(), "nv12_to_rgb8 convert fail!");
  else
    RCLCPP_DEBUG(this->get_logger(), "Convert done: nv12_to_rgb8");
}

void ColorspaceConvertNode::rgb8_to_nv12_callback(const qrb_ros::transport::type::Image & handler)
{
  const uint64_t seq = rx_seq_++;
  RCLCPP_INFO(this->get_logger(), "RX frame #%lu encoding=%s %ux%u",
    static_cast<unsigned long>(seq), handler.encoding.c_str(), handler.width, handler.height);
  bool ret = convert_core(handler, "rgb8_to_nv12");
  if (!ret)
    RCLCPP_ERROR(this->get_logger(), "rgb8_to_nv12 convert fail!");
  else
    RCLCPP_DEBUG(this->get_logger(), "Convert done: rgb8_to_nv12");
}

void ColorspaceConvertNode::calculate_fps_and_latency()
{
  double fps = static_cast<double>(frame_cnt_) / static_cast<double>(calculate_time);
  auto convert_latency = (static_cast<double>(convert_latency_) / frame_cnt_) / 1000;
  auto total_latency = (static_cast<double>(total_latency_) / frame_cnt_) / 1000;

  RCLCPP_INFO(this->get_logger(), "FPS: %.4f, convert_latency: %.4f ms, total_latency: %.4f ms",
      fps, convert_latency, total_latency);

  // Reset counters and start time
  frame_cnt_ = 0;
  convert_latency_ = 0;
  total_latency_ = 0;
}
}  // namespace qrb_ros::colorspace_convert

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::colorspace_convert::ColorspaceConvertNode)
