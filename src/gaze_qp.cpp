/**
 * @file src/gaze_qp.cpp
 * @brief FlatBuffers gaze reception and per-frame quantization metadata.
 */
// standard includes
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <locale>
#include <numbers>
#include <thread>

// lib includes
#include <boost/asio.hpp>
#include <flatbuffers/verifier.h>
#include <gaze_packet_generated.h>

// local includes
#include "gaze_qp.h"
#include "logging.h"

namespace gaze_qp {
  namespace {
    state_t received;  ///< Process-wide gaze state.

    /**
     * @brief Append horizontal strips enclosing a circle, omitting empty or already covered rectangles.
     *
     * Equal angular steps in each quadrant give narrower strips near the poles. Each strip uses the
     * widest circle chord in its vertical interval, so outward pixel rounding never cuts into the circle.
     * @param result Higher-priority regions followed by the new strips, from top to bottom.
     * @param center_x Circle center in frame pixels.
     * @param center_y Circle center in frame pixels.
     * @param radius Circle radius in frame pixels.
     * @param width Frame width used for clipping.
     * @param height Frame height used for clipping.
     * @param strips Odd strip budget; one produces the enclosing square.
     * @param offset Normalized QP offset shared by every strip in this band.
     */
    void append_circle(std::vector<AVRegionOfInterest> &result, double center_x, double center_y, double radius, int width, int height, unsigned int strips, AVRational offset) {
      const auto step = std::numbers::pi / (strips + 1);
      auto top = center_y - radius;
      for (unsigned int i = 1; i <= strips; ++i) {
        const auto bottom = i == strips     ? center_y + radius :
                            i <= strips / 2 ? center_y - radius * std::cos(i * step) :
                                              center_y + radius * std::cos((strips - i) * step);
        const auto clipped_top = std::clamp(top, 0.0, double(height));
        const auto clipped_bottom = std::clamp(bottom, 0.0, double(height));
        top = bottom;
        if (clipped_top >= clipped_bottom) {
          continue;
        }
        const auto distance = std::clamp(center_y, clipped_top, clipped_bottom) - center_y;
        const auto half_width = std::sqrt(std::max(0.0, radius * radius - distance * distance));
        AVRegionOfInterest roi {};
        roi.self_size = sizeof(roi);
        roi.left = static_cast<int>(std::clamp(std::floor(center_x - half_width), 0.0, double(width)));
        roi.right = static_cast<int>(std::clamp(std::ceil(center_x + half_width), 0.0, double(width)));
        roi.top = static_cast<int>(std::floor(clipped_top));
        roi.bottom = static_cast<int>(std::ceil(clipped_bottom));
        roi.qoffset = offset;
        if (roi.left == roi.right || std::any_of(result.begin(), result.end(), [&](const auto &previous) {
              return previous.left <= roi.left && previous.right >= roi.right && previous.top <= roi.top && previous.bottom >= roi.bottom;
            })) {
          continue;
        }
        if (!result.empty()) {
          auto &previous = result.back();
          if (previous.qoffset.num == offset.num && previous.left == roi.left && previous.right == roi.right && previous.bottom >= roi.top) {
            previous.bottom = roi.bottom;
            continue;
          }
        }
        result.push_back(roi);
      }
    }

    /**
     * @brief Read the optional UDP port override.
     * @return Valid override or the protocol default.
     */
    std::uint16_t port() {
      const auto *value = std::getenv("SUNSHINE_GAZE_PORT");
      if (value && *value) {
        unsigned int parsed {};
        const auto end = value + std::strlen(value);
        const auto result = std::from_chars(value, end, parsed);
        if (result.ec == std::errc {} && result.ptr == end && parsed > 0 && parsed <= 65535) {
          return static_cast<std::uint16_t>(parsed);
        }
        BOOST_LOG(warning) << "Invalid SUNSHINE_GAZE_PORT; using " << DEFAULT_PORT;
      }
      return DEFAULT_PORT;
    }

    /**
     * @brief Own the UDP socket and its receiver thread for the process lifetime.
     */
    class receiver_t {
    public:
      /**
       * @brief Bind the configured port and start asynchronous reception.
       */
      receiver_t():
          socket(io) {
        boost::system::error_code error;
        socket.open(boost::asio::ip::udp::v4(), error);
        if (!error) {
          socket.bind({boost::asio::ip::udp::v4(), port()}, error);
        }
        if (error) {
          BOOST_LOG(warning) << "Gaze QP receiver unavailable: " << error.message();
          return;
        }
        const auto *path = std::getenv("SUNSHINE_GAZE_CSV");
        if (path && *path) {
          csv.open(path, std::ios::app);
          csv.imbue(std::locale::classic());
          if (csv && csv.tellp() == 0) {
            csv << "utc_epoch_seconds,sequence,tracker_timestamp,center_x,center_y,status\n";
          }
          if (!csv) {
            BOOST_LOG(warning) << "Cannot open gaze telemetry: " << path;
          }
        }
        receive();
        worker = std::thread([this] {
          io.run();
        });
        BOOST_LOG(info) << "Gaze QP receiver listening on UDP port " << socket.local_endpoint().port();
      }

      /**
       * @brief Stop reception and join the worker before destroying socket state.
       */
      ~receiver_t() {
        io.stop();
        if (worker.joinable()) {
          worker.join();
        }
      }

    private:
      /**
       * @brief Receive and verify one datagram, then rearm the socket.
       */
      void receive() {
        socket.async_receive_from(boost::asio::buffer(buffer), sender, [this](const boost::system::error_code &error, std::size_t size) {
          if (!error) {
            const auto now = std::chrono::steady_clock::now();
            const auto status = received.accept({buffer.data(), size}, now);
            if (csv) {
              const auto sample = received.latest(now);
              csv << std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() << ',';
              if (status == "accepted" && sample) {
                csv << sample->sequence << ',' << sample->tracker_timestamp << ',' << sample->center_x << ',' << sample->center_y;
              } else {
                csv << ",,,";
              }
              csv << ',' << status << '\n';
              csv.flush();
            }
          }
          if (socket.is_open()) {
            receive();
          }
        });
      }

      boost::asio::io_context io;  ///< Receiver event loop.
      boost::asio::ip::udp::socket socket;  ///< Bound UDP socket.
      boost::asio::ip::udp::endpoint sender;  ///< Source endpoint for the current datagram.
      std::array<std::uint8_t, 512> buffer {};  ///< Maximum accepted gaze datagram.
      std::ofstream csv;  ///< Optional receiver telemetry.
      std::thread worker;  ///< Receiver thread.
    };
  }  // namespace

  std::string_view state_t::accept(std::span<const std::uint8_t> data, std::chrono::steady_clock::time_point now) {
    flatbuffers::Verifier verifier(data.data(), data.size());
    if (!Sunshine::Foveation::VerifyGazePacketBuffer(verifier)) {
      return "malformed";
    }
    const auto *packet = Sunshine::Foveation::GetGazePacket(data.data());
    if (packet->protocol_version() != 1) {
      return "unsupported_version";
    }
    sample_t next {
      packet->sequence(),
      packet->tracker_timestamp(),
      packet->center_x(),
      packet->center_y(),
      {packet->radius_level_1(), packet->radius_level_2(), packet->radius_level_3(), packet->radius_level_4()},
      packet->confidence()
    };
    const auto next_valid = packet->valid() && std::isfinite(next.tracker_timestamp) && next.tracker_timestamp >= 0 &&
                            std::isfinite(next.center_x) && next.center_x >= 0 && next.center_x <= 1 &&
                            std::isfinite(next.center_y) && next.center_y >= 0 && next.center_y <= 1 &&
                            next.confidence >= 1 && next.confidence <= 3 &&
                            std::all_of(next.radii.begin(), next.radii.end(), [](float r) {
                              return std::isfinite(r) && r >= 0 && r <= 2;
                            }) &&
                            std::is_sorted(next.radii.begin(), next.radii.end());
    std::lock_guard lock(mutex);
    const auto distance = next.sequence - sample.sequence;
    if (has_sequence && now - received_at <= TIMEOUT && (distance == 0 || distance >= (std::uint64_t {1} << 63))) {
      return "reordered";
    }
    sample = next;
    received_at = now;
    has_sequence = true;
    valid = next_valid;
    return valid ? "accepted" : "invalid";
  }

  std::optional<sample_t> state_t::latest(std::chrono::steady_clock::time_point now) const {
    std::lock_guard lock(mutex);
    if (!valid || now - received_at > TIMEOUT) {
      return std::nullopt;
    }
    return sample;
  }

  void start_receiver() {
    static receiver_t receiver;
  }

  std::optional<sample_t> latest() {
    return received.latest(std::chrono::steady_clock::now());
  }

  unsigned int usable_regions(unsigned int count, bool delta_supported, bool constant_qp) {
    return count >= 2 && (delta_supported || constant_qp) ? std::min(count, MAX_REGIONS) : 0;
  }

  std::vector<AVRegionOfInterest> regions(const sample_t &sample, int width, int height, unsigned int count, int strength, std::array<int, 4> viewport, int radius_scale) {
    if (width <= 0 || height <= 0 || count < 2 || strength <= 0 || strength > 100 || radius_scale < 1 || radius_scale > 100) {
      return {};
    }
    count = std::min(count, MAX_REGIONS);
    const std::array<int, 4> indices = count >= 5 ? std::array {0, 1, 2, 3} :
                                       count == 4 ? std::array {0, 1, 3, -1} :
                                       count == 3 ? std::array {0, 3, -1, -1} :
                                                    std::array {0, -1, -1, -1};
    const std::array<int, 5> offsets {-2, -1, 0, 1, 2};
    if (viewport[2] <= 0 || viewport[3] <= 0) {
      viewport = {0, 0, width, height};
    }
    const auto center_x = viewport[0] + sample.center_x * viewport[2];
    const auto center_y = viewport[1] + sample.center_y * viewport[3];
    std::vector<int> levels;
    for (auto index : indices) {
      if (index >= 0 && sample.radii[index] > 0 && (levels.empty() || sample.radii[index] != sample.radii[levels.back()])) {
        levels.push_back(index);
      }
    }
    if (levels.empty()) {
      return {};
    }
    const auto bands = static_cast<unsigned int>(levels.size());
    const auto pairs = (count - 1 - bands) / 2;
    std::vector<AVRegionOfInterest> result;
    result.reserve(count);
    for (unsigned int band = 0; band < bands; ++band) {
      const auto index = levels[band];
      const double radius = sample.radii[index] * viewport[2] * (radius_scale / 100.0);
      const auto strips = 1 + 2 * (pairs / bands + (band < pairs % bands));
      append_circle(result, center_x, center_y, radius, width, height, strips, {offsets[index] * strength, 200});
    }
    // First matching ROI wins, so the peripheral region must be last.
    if (!result.empty() && !(result.back().left == 0 && result.back().top == 0 && result.back().right == width && result.back().bottom == height)) {
      result.push_back({sizeof(AVRegionOfInterest), 0, height, 0, width, {strength, 100}});
    }
    return result;
  }

  bool apply(AVFrame *frame, const std::optional<sample_t> &sample, unsigned int count, int strength, std::array<int, 4> viewport, int radius_scale) {
    av_frame_remove_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST);
    if (!sample) {
      return true;
    }
    const auto roi = regions(*sample, frame->width, frame->height, count, strength, viewport, radius_scale);
    if (roi.empty()) {
      return true;
    }
    auto *side_data = av_frame_new_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST, roi.size() * sizeof(AVRegionOfInterest));
    if (!side_data) {
      return false;
    }
    std::memcpy(side_data->data, roi.data(), side_data->size);
    return true;
  }

  bool frame_logger_t::log_status(const AVFrame *frame, const std::optional<sample_t> &sample, unsigned int count, int strength, int radius_scale) {
    const auto *data = av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST);
    const std::string_view status = strength <= 0 ? "strength is zero" :
                                    count < 2     ? "encoder does not support gaze ROI" :
                                    !sample       ? "waiting for valid gaze received within 250 ms" :
                                    !data         ? "gaze regions are empty; check sender radii" :
                                                    "submitting encoder ROI metadata";
    if (status == previous) {
      return false;
    }
    previous = status;
    BOOST_LOG(info) << "Gaze QP: " << status << " (strength " << strength << "%, radius scale " << radius_scale << "%)";
    if (data && sample) {
      BOOST_LOG(info) << "Gaze QP: " << data->size / sizeof(AVRegionOfInterest) << " regions, gaze ("
                      << sample->center_x << ", " << sample->center_y << "), tracker radii {"
                      << sample->radii[0] << ", " << sample->radii[1] << ", " << sample->radii[2] << ", " << sample->radii[3] << "}";
      const auto *roi = reinterpret_cast<const AVRegionOfInterest *>(data->data);
      auto core = roi[0];
      std::size_t strips = 1;
      while (strips < data->size / sizeof(*roi) && roi[strips].qoffset.num == core.qoffset.num && roi[strips].qoffset.den == core.qoffset.den) {
        core.left = std::min(core.left, roi[strips].left);
        core.right = std::max(core.right, roi[strips].right);
        core.bottom = std::max(core.bottom, roi[strips].bottom);
        ++strips;
      }
      BOOST_LOG(info) << "Gaze QP: effective core bounds (" << core.left << ", " << core.top << ")-("
                      << core.right << ", " << core.bottom << ") in " << frame->width << 'x' << frame->height
                      << ", " << strips << " horizontal strips";
    }
    return true;
  }
}  // namespace gaze_qp
