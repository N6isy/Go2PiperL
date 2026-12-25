// Capture aligned D435i RGB-D on the Go2 Orin and stream paired frames over TCP.
// This process has no ROS, Unitree SDK, policy, or robot-command dependency.

#include <librealsense2/rs.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <csetjmp>
#include <jpeglib.h>
#include <chrono>
#include <memory>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr char kMagic[4] = {'G', '2', 'R', 'D'};
constexpr std::uint16_t kProtocolVersion = 1;
constexpr std::uint16_t kHeaderBytes = 56;
constexpr std::uint16_t kColorBgr8 = 1;
constexpr std::uint16_t kColorJpeg = 2;
constexpr std::uint16_t kDepthZ16 = 1;
volatile sig_atomic_t g_running = 1;

void handle_signal(int) { g_running = 0; }

struct Settings {
  int port = 5601;
  int width = 640;
  int height = 480;
  int fps = 15;
  int send_every = 3;
  int jpeg_quality = 90;
  bool jpeg = true;
  std::string exclude_serial;
  std::string serial;
};

int parse_positive(const char* text, const char* name) {
  const int value = std::stoi(text);
  if (value <= 0) {
    throw std::invalid_argument(std::string(name) + " must be positive");
  }
  return value;
}

Settings parse_args(int argc, char** argv) {
  Settings settings;
  for (int index = 1; index < argc; ++index) {
    const std::string option(argv[index]);
    if (index + 1 >= argc) {
      throw std::invalid_argument("missing value after " + option);
    }
    const char* value = argv[++index];
    if (option == "--port") {
      settings.port = parse_positive(value, "port");
    } else if (option == "--width") {
      settings.width = parse_positive(value, "width");
    } else if (option == "--height") {
      settings.height = parse_positive(value, "height");
    } else if (option == "--fps") {
      settings.fps = parse_positive(value, "fps");
    } else if (option == "--send-every") {
      settings.send_every = parse_positive(value, "send-every");
    } else if (option == "--serial") {
      settings.serial = value;
    } else if (option == "--exclude-serial") {
      settings.exclude_serial = value;
    } else if (option == "--color-format") {
      if (std::string(value) != "jpeg" && std::string(value) != "bgr8")
        throw std::invalid_argument("color-format must be jpeg or bgr8");
      settings.jpeg = std::string(value) == "jpeg";
    } else if (option == "--jpeg-quality") {
      settings.jpeg_quality = parse_positive(value, "jpeg-quality");
      if (settings.jpeg_quality > 100)
        throw std::invalid_argument("jpeg-quality must be <= 100");
    } else {
      throw std::invalid_argument("unknown option: " + option);
    }
  }
  if (settings.port > 65535) {
    throw std::invalid_argument("port must be <= 65535");
  }
  return settings;
}

void append_u16(std::vector<std::uint8_t>& output, std::uint16_t value) {
  output.push_back(static_cast<std::uint8_t>((value >> 8) & 0xff));
  output.push_back(static_cast<std::uint8_t>(value & 0xff));
}

void append_u32(std::vector<std::uint8_t>& output, std::uint32_t value) {
  output.push_back(static_cast<std::uint8_t>((value >> 24) & 0xff));
  output.push_back(static_cast<std::uint8_t>((value >> 16) & 0xff));
  output.push_back(static_cast<std::uint8_t>((value >> 8) & 0xff));
  output.push_back(static_cast<std::uint8_t>(value & 0xff));
}

void append_u64(std::vector<std::uint8_t>& output, std::uint64_t value) {
  for (int shift = 56; shift >= 0; shift -= 8) {
    output.push_back(static_cast<std::uint8_t>((value >> shift) & 0xff));
  }
}

void append_float(std::vector<std::uint8_t>& output, float value) {
  std::uint32_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value), "unexpected float size");
  std::memcpy(&bits, &value, sizeof(bits));
  append_u32(output, bits);
}

void append_double(std::vector<std::uint8_t>& output, double value) {
  std::uint64_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value), "unexpected double size");
  std::memcpy(&bits, &value, sizeof(bits));
  append_u64(output, bits);
}

std::vector<std::uint8_t> copy_video_frame(
    const rs2::video_frame& frame, int bytes_per_pixel) {
  const int width = frame.get_width();
  const int height = frame.get_height();
  const int row_bytes = width * bytes_per_pixel;
  const int stride = frame.get_stride_in_bytes();
  const auto* source = static_cast<const std::uint8_t*>(frame.get_data());
  std::vector<std::uint8_t> output(
      static_cast<std::size_t>(row_bytes) * static_cast<std::size_t>(height));
  for (int row = 0; row < height; ++row) {
    std::memcpy(output.data() + static_cast<std::size_t>(row) * row_bytes,
                source + static_cast<std::size_t>(row) * stride, row_bytes);
  }
  return output;
}

bool send_all(int socket_fd, const std::uint8_t* data, std::size_t size) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  std::size_t sent = 0;
  while (sent < size && g_running) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    const ssize_t result =
        ::send(socket_fd, data + sent, size - sent, MSG_NOSIGNAL);
    if (result > 0) {
      sent += static_cast<std::size_t>(result);
      continue;
    }
    if (result < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
      continue;
    }
    return false;
  }
  return sent == size;
}

struct JpegError { jpeg_error_mgr manager; std::jmp_buf jump; };
void jpeg_failure(j_common_ptr info) {
  auto* error = reinterpret_cast<JpegError*>(info->err);
  std::longjmp(error->jump, 1);
}

std::vector<std::uint8_t> encode_jpeg(const rs2::video_frame& frame, int quality) {
  jpeg_compress_struct encoder{};
  JpegError error{};
  encoder.err = jpeg_std_error(&error.manager);
  error.manager.error_exit = jpeg_failure;
  // Allocate before setjmp: no C++ objects are skipped by libjpeg longjmp.
  std::vector<std::uint8_t> row(frame.get_width() * 3);
  struct Buffer { unsigned char* data = nullptr; unsigned long size = 0; };
  const auto buffer = std::make_unique<Buffer>();
  if (setjmp(error.jump)) {
    jpeg_destroy_compress(&encoder);
    std::free(buffer->data);
    throw std::runtime_error("JPEG encoding failed");
  }
  jpeg_create_compress(&encoder);
  jpeg_mem_dest(&encoder, &buffer->data, &buffer->size);
  encoder.image_width = frame.get_width();
  encoder.image_height = frame.get_height();
  encoder.input_components = 3;
  encoder.in_color_space = JCS_RGB;
  jpeg_set_defaults(&encoder);
  // Preserve color detail for HSV basket recognition (4:4:4, no subsampling).
  for (int i = 0; i < 3; ++i) {
    encoder.comp_info[i].h_samp_factor = 1;
    encoder.comp_info[i].v_samp_factor = 1;
  }
  jpeg_set_quality(&encoder, quality, TRUE);
  jpeg_start_compress(&encoder, TRUE);
  const auto* pixels = static_cast<const std::uint8_t*>(frame.get_data());
  while (encoder.next_scanline < encoder.image_height) {
    const auto* source = pixels + encoder.next_scanline * frame.get_stride_in_bytes();
    for (int x = 0; x < frame.get_width(); ++x) {
      row[3*x] = source[3*x+2]; row[3*x+1] = source[3*x+1]; row[3*x+2] = source[3*x];
    }
    JSAMPROW rows[] = {row.data()};
    jpeg_write_scanlines(&encoder, rows, 1);
  }
  jpeg_finish_compress(&encoder);
  std::vector<std::uint8_t> result(buffer->data, buffer->data + buffer->size);
  jpeg_destroy_compress(&encoder);
  std::free(buffer->data);
  return result;
}

int create_server(int port) {
  const int server = ::socket(AF_INET, SOCK_STREAM, 0);
  if (server < 0) {
    throw std::runtime_error("socket failed: " + std::string(std::strerror(errno)));
  }
  int enabled = 1;
  ::setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  address.sin_port = htons(static_cast<std::uint16_t>(port));
  if (::bind(server, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
    const std::string detail(std::strerror(errno));
    ::close(server);
    throw std::runtime_error("bind failed: " + detail);
  }
  if (::listen(server, 1) < 0) {
    const std::string detail(std::strerror(errno));
    ::close(server);
    throw std::runtime_error("listen failed: " + detail);
  }
  return server;
}

std::vector<std::uint8_t> make_header(
    std::uint32_t frame_id, int width, int height, double timestamp_ms,
    float depth_scale, const rs2_intrinsics& intrinsics,
    std::uint32_t color_bytes, std::uint32_t depth_bytes, bool jpeg) {
  std::vector<std::uint8_t> header;
  header.reserve(kHeaderBytes);
  header.insert(header.end(), kMagic, kMagic + 4);
  append_u16(header, kProtocolVersion);
  append_u16(header, kHeaderBytes);
  append_u32(header, frame_id);
  append_u16(header, static_cast<std::uint16_t>(width));
  append_u16(header, static_cast<std::uint16_t>(height));
  append_u16(header, jpeg ? kColorJpeg : kColorBgr8);
  append_u16(header, kDepthZ16);
  append_double(header, timestamp_ms);
  append_float(header, depth_scale);
  append_float(header, intrinsics.fx);
  append_float(header, intrinsics.fy);
  append_float(header, intrinsics.ppx);
  append_float(header, intrinsics.ppy);
  append_u32(header, color_bytes);
  append_u32(header, depth_bytes);
  if (header.size() != kHeaderBytes) {
    throw std::logic_error("internal protocol header size mismatch");
  }
  return header;
}

}  // namespace

int main(int argc, char** argv) {
  signal(SIGINT, handle_signal);
  signal(SIGTERM, handle_signal);
  signal(SIGPIPE, SIG_IGN);

  try {
    const Settings settings = parse_args(argc, argv);
    rs2::pipeline pipeline;
    rs2::config config;
    if (!settings.serial.empty()) {
      config.enable_device(settings.serial);
      std::cout << "Selecting exact RealSense serial=" << settings.serial << std::endl;
    } else if (!settings.exclude_serial.empty()) {
      rs2::context context;
      std::string selected_serial;
      for (const rs2::device& device : context.query_devices()) {
        if (!device.supports(RS2_CAMERA_INFO_SERIAL_NUMBER)) continue;
        const std::string serial =
            device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
        if (serial != settings.exclude_serial) {
          if (!selected_serial.empty()) {
            throw std::runtime_error(
                "more than one RealSense remains after excluding serial " +
                settings.exclude_serial + "; specify the camera explicitly");
          }
          selected_serial = serial;
        }
      }
      if (selected_serial.empty()) {
        throw std::runtime_error(
            "no RealSense remains after excluding serial " +
            settings.exclude_serial);
      }
      config.enable_device(selected_serial);
      std::cout << "Selecting front RealSense serial=" << selected_serial
                << " (excluded wrist=" << settings.exclude_serial << ")\n";
    }
    config.enable_stream(RS2_STREAM_DEPTH, settings.width, settings.height,
                         RS2_FORMAT_Z16, settings.fps);
    config.enable_stream(RS2_STREAM_COLOR, settings.width, settings.height,
                         RS2_FORMAT_BGR8, settings.fps);
    const rs2::pipeline_profile profile = pipeline.start(config);
    const float depth_scale =
        profile.get_device().first<rs2::depth_sensor>().get_depth_scale();
    rs2::align align_to_color(RS2_STREAM_COLOR);
    const int server = create_server(settings.port);

    std::cout << "Go2 aligned RGB-D sender ready\n"
              << "  capture=" << settings.width << "x" << settings.height
              << " @ " << settings.fps << " FPS\n"
              << "  network_rate="
              << static_cast<double>(settings.fps) / settings.send_every
              << " FPS (send every " << settings.send_every << " frames)\n"
              << "  depth_scale=" << depth_scale << " m/unit\n"
              << "  listen=0.0.0.0:" << settings.port << std::endl;

    std::uint32_t frame_id = 0;
    int capture_index = 0;
    while (g_running) {
      std::cout << "Waiting for laptop connection..." << std::endl;
      sockaddr_in client_address{};
      socklen_t client_length = sizeof(client_address);
      const int client = ::accept(
          server, reinterpret_cast<sockaddr*>(&client_address), &client_length);
      if (client < 0) {
        if (errno == EINTR && !g_running) break;
        if (errno == EINTR) continue;
        throw std::runtime_error("accept failed: " +
                                 std::string(std::strerror(errno)));
      }
      int enabled = 1;
      ::setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
      timeval send_timeout{0, 250000};
      ::setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout));
      std::cout << "Laptop connected: " << inet_ntoa(client_address.sin_addr)
                << std::endl;

      bool connected = true;
      while (g_running && connected) {
        const auto started = std::chrono::steady_clock::now();
        rs2::frameset frames;
        if (!pipeline.try_wait_for_frames(&frames, 3000)) {
          std::cerr << "RGBD_CAPTURE_TIMEOUT: no frames within 3000 ms; retrying" << std::endl;
          continue;
        }
        frames = align_to_color.process(frames);
        const rs2::video_frame color = frames.get_color_frame();
        const rs2::depth_frame depth = frames.get_depth_frame();
        if (!color || !depth) continue;
        ++capture_index;
        if (capture_index % settings.send_every != 0) continue;

        const int width = color.get_width();
        const int height = color.get_height();
        if (depth.get_width() != width || depth.get_height() != height) {
          throw std::runtime_error("aligned RGB/depth dimensions differ");
        }
        const rs2_intrinsics intrinsics =
            color.get_profile().as<rs2::video_stream_profile>().get_intrinsics();
        const std::vector<std::uint8_t> color_data = settings.jpeg
            ? encode_jpeg(color, settings.jpeg_quality) : copy_video_frame(color, 3);
        const std::vector<std::uint8_t> depth_data = copy_video_frame(depth, 2);
        const std::vector<std::uint8_t> header = make_header(
            ++frame_id, width, height, color.get_timestamp(), depth_scale,
            intrinsics, static_cast<std::uint32_t>(color_data.size()),
            static_cast<std::uint32_t>(depth_data.size()), settings.jpeg);

        connected = send_all(client, header.data(), header.size()) &&
                    send_all(client, color_data.data(), color_data.size()) &&
                    send_all(client, depth_data.data(), depth_data.size());
        if (frame_id % 25 == 0 || !connected) {
          const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
          std::cout << "RGBD_SEND frame=" << frame_id << " color_bytes=" << color_data.size()
                    << " depth_bytes=" << depth_data.size() << " total_s=" << elapsed
                    << " connected=" << connected << std::endl;
        }
      }
      ::close(client);
      if (g_running) {
        std::cout << "Laptop disconnected; keeping camera active." << std::endl;
      }
    }

    ::close(server);
    pipeline.stop();
    std::cout << "RGB-D sender stopped." << std::endl;
    return 0;
  } catch (const rs2::error& error) {
    std::cerr << "RealSense error in " << error.get_failed_function() << ": "
              << error.what() << std::endl;
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << std::endl;
  }
  return 2;
}
