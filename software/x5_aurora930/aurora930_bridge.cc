// Minimal C interface to the Aurora 930 ARM64 SDK v1.1.19.
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "deptrum/aurora900_series.h"
#include "deptrum/device.h"
#include "deptrum/stream.h"

namespace {
using namespace deptrum;
using namespace deptrum::stream;

void check(int result, const char* operation) {
  if (result != 0) {
    throw std::runtime_error(std::string(operation) + " failed: " + std::to_string(result));
  }
}

struct Camera {
  std::shared_ptr<Device> device;
  Stream* stream = nullptr;
  StreamFrames frames{};
  bool opened = false;
  bool started = false;

  ~Camera() {
    if (started && stream->Stop() != 0) std::fprintf(stderr, "Aurora Stop failed\n");
    if (stream && device->DestroyStream(stream) != 0) std::fprintf(stderr, "Aurora DestroyStream failed\n");
    if (opened && device->Close() != 0) std::fprintf(stderr, "Aurora Close failed\n");
  }

  void start() {
    auto manager = DeviceManager::GetInstance();
    manager->RegisterDeviceConnectedCallback();
    std::vector<DeviceInformation> devices;
    check(manager->GetDeviceList(devices), "GetDeviceList");
    std::fprintf(stderr, "Aurora SDK enumerated %zu device(s)\n", devices.size());
    devices.erase(std::remove_if(devices.begin(), devices.end(), [](const auto& entry) {
      const auto matches = [](const auto& id) { return id.vid == 0x3251 && id.pid == 0x1930; };
      std::fprintf(stderr, "SDK model %s, IR %04x:%04x, RGB %04x:%04x\n", entry.model.c_str(),
                   entry.ir_camera.vid, entry.ir_camera.pid, entry.rgb_camera.vid, entry.rgb_camera.pid);
      return !matches(entry.ir_camera) && !matches(entry.rgb_camera) &&
             entry.model != "Aurora930" && entry.model != "Aurora 930";
    }), devices.end());
    if (devices.size() != 1) {
      throw std::runtime_error("Expected one accessible Aurora 930 (USB 3251:1930), found " +
                               std::to_string(devices.size()));
    }
    device = manager->CreateDevice(devices.front());
    if (!device) throw std::runtime_error("CreateDevice returned null");
    check(device->Open(), "Open");
    opened = true;

    std::vector<std::tuple<FrameMode, FrameMode, FrameMode>> modes;
    check(device->GetSupportedFrameMode(modes), "GetSupportedFrameMode");
    const auto mode = std::find_if(modes.begin(), modes.end(), [](const auto& entry) {
      return std::get<1>(entry) == kRes640x400RgbYuv;
    });
    if (mode == modes.end()) throw std::runtime_error("Device did not report a 640x400 RGB mode");
    check(device->SetMode(std::get<0>(*mode), std::get<1>(*mode), std::get<2>(*mode)), "SetMode");
    auto aurora = std::dynamic_pointer_cast<Aurora900>(device);
    if (!aurora) throw std::runtime_error("SDK did not return an Aurora 900-series device");
    check(aurora->SetIrFps(10), "SetIrFps");
    check(device->CreateStream(stream, {StreamType::kRgb}), "CreateStream(RGB)");
    if (!stream) throw std::runtime_error("CreateStream returned null");
    check(stream->Start(), "Start");
    started = true;
  }
};
}  // namespace

extern "C" {
struct AuroraFrame {
  const std::uint8_t* data;
  int size;
  int width;
  int height;
  int index;
  int format;
  std::uint64_t timestamp;
};

void* aurora930_open() {
  try {
    auto camera = std::make_unique<Camera>();
    camera->start();
    return camera.release();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "Aurora 930: %s\n", error.what());
    return nullptr;
  }
}

// The payload is valid until the next read or close.
int aurora930_read(void* handle, AuroraFrame* output, std::uint32_t timeout_ms) {
  try {
    auto& camera = *static_cast<Camera*>(handle);
    const int result = camera.stream->GetFrames(camera.frames, timeout_ms);
    if (result != 0) return result;
    for (const auto& frame : camera.frames.frame_ptr) {
      if (frame && frame->frame_type == kRgbFrame && frame->data) {
        // The selected RGB mode is NV12. SDK 1.1.19 does not reliably set
        // StreamFrame::image_format for this mode on the Aurora 930.
        *output = {static_cast<const std::uint8_t*>(frame->data.get()), frame->size, frame->cols, frame->rows,
                   frame->index, kYuv420Nv12, frame->timestamp};
        return 0;
      }
    }
    return -1;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "Aurora 930: %s\n", error.what());
    return -1;
  }
}

void aurora930_close(void* handle) { delete static_cast<Camera*>(handle); }
}
