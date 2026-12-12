/**
 * @file src/gaze_qp.h
 * @brief Gaze reception and encoder region-of-interest quantization.
 */
#pragma once

// standard includes
#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

// lib includes
extern "C" {
#include <libavutil/frame.h>
}

namespace gaze_qp {
  inline constexpr std::uint16_t DEFAULT_PORT = 48001;  ///< Default out-of-band gaze UDP port.
  inline constexpr auto TIMEOUT = std::chrono::milliseconds(250);  ///< Maximum age of a usable sample.
  inline constexpr unsigned int MAX_REGIONS = 255;  ///< Maximum ROI count representable by VA-API's capability field.

  /**
   * @brief Validated gaze coordinates in the selected captured display.
   */
  struct sample_t {
    std::uint64_t sequence {};  ///< Sender sequence number, with wraparound.
    double tracker_timestamp {};  ///< Sender timestamp, retained for telemetry only.
    float center_x {};  ///< Horizontal coordinate normalized to display width.
    float center_y {};  ///< Vertical coordinate normalized to display height.
    std::array<float, 4> radii {};  ///< Ordered circular region radii normalized to display width.
    std::uint8_t confidence {};  ///< Tracker confidence from one through three.
  };

  /**
   * @brief Thread-safe gaze state with an injectable clock for deterministic testing.
   */
  class state_t {
  public:
    /**
     * @brief Verify and publish a gaze datagram, invalidating tracking when instructed by the sender.
     * @param data Complete FlatBuffers datagram.
     * @param now Local monotonic reception time.
     * @return Acceptance status for diagnostics.
     */
    std::string_view accept(std::span<const std::uint8_t> data, std::chrono::steady_clock::time_point now);

    /**
     * @brief Return the latest sample only while tracking is valid and fresh.
     * @param now Local monotonic time.
     * @return Fresh sample or no gaze.
     */
    std::optional<sample_t> latest(std::chrono::steady_clock::time_point now) const;

  private:
    mutable std::mutex mutex;  ///< Protects all published state.
    sample_t sample;  ///< Most recently accepted sequence.
    std::chrono::steady_clock::time_point received_at {};  ///< Local reception time.
    bool has_sequence = false;  ///< Whether a sender sequence has been received.
    bool valid = false;  ///< Whether the current sample is usable.
  };

  /**
   * @brief Start the process-wide UDP receiver once; a bind failure leaves gaze unavailable.
   */
  void start_receiver();

  /**
   * @brief Obtain the latest fresh gaze sample from the UDP receiver.
   * @return Fresh gaze or no gaze.
   */
  std::optional<sample_t> latest();

  /**
   * @brief Determine the usable ROI count for the selected VA-API rate-control mode.
   * @param count Driver-advertised ROI count.
   * @param delta_supported Whether bitrate-controlled encoding supports QP deltas.
   * @param constant_qp Whether the selected mode is constant QP.
   * @return Driver ROI budget capped at MAX_REGIONS, or zero when gaze quantization cannot be used.
   */
  unsigned int usable_regions(unsigned int count, bool delta_supported, bool constant_qp);

  /**
   * @brief Approximate nested circular QP bands with horizontal encoder ROI strips.
   *
   * Preserve the available quality bands, then distribute spare ROI slots in pairs, innermost first.
   * Each band uses an odd number of strips enclosing its circle; one strip falls back to a square.
   * Reserve one slot for the full-frame periphery, and round strip boundaries outward to pixels.
   * @param sample Validated gaze coordinates.
   * @param width Encoded frame width.
   * @param height Encoded frame height.
   * @param count Driver ROI budget, capped at MAX_REGIONS.
   * @param strength Quantizer-range percentage, from zero to 100; extreme values can saturate encoder limits.
   * @param viewport Encoded content rectangle as left, top, width, height; zero size uses the full frame.
   * @param radius_scale Percentage of tracker radii, from one to 100; 100 preserves the received sizes.
   * @return Regions in descending priority, with the full-frame periphery last.
   */
  std::vector<AVRegionOfInterest> regions(const sample_t &sample, int width, int height, unsigned int count, int strength, std::array<int, 4> viewport = {}, int radius_scale = 100);

  /**
   * @brief Replace frame ROI metadata, clearing previous metadata even when gaze is unavailable.
   * @param frame Reusable encoder input frame.
   * @param sample Fresh gaze sample, or no gaze.
   * @param count Usable ROI count; zero disables gaze quantization.
   * @param strength Quantizer-range percentage.
   * @param viewport Encoded content rectangle, excluding letterboxing.
   * @param radius_scale Percentage of tracker radii, from one to 100.
   * @return True on success, false if side-data allocation failed.
   */
  bool apply(AVFrame *frame, const std::optional<sample_t> &sample, unsigned int count, int strength, std::array<int, 4> viewport = {}, int radius_scale = 100);

  /**
   * @brief Report per-session changes in actual frame ROI submission without logging every frame.
   */
  class frame_logger_t {
  public:
    /**
     * @brief Explain whether a frame carries gaze quantization metadata.
     * @param frame Encoder frame after applying gaze metadata.
     * @param sample Fresh gaze sample, or no gaze.
     * @param count Usable ROI count.
     * @param strength Configured quantizer-range percentage.
     * @param radius_scale Configured percentage of tracker radii.
     * @return True when a changed status was logged.
     */
    bool log_status(const AVFrame *frame, const std::optional<sample_t> &sample, unsigned int count, int strength, int radius_scale = 100);

  private:
    std::string_view previous;  ///< Last reported frame status; initially unreported.
  };
}  // namespace gaze_qp
