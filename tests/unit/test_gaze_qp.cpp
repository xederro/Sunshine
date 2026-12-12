/**
 * @file tests/unit/test_gaze_qp.cpp
 * @brief Regression tests for gaze validation, freshness, and encoder ROI metadata.
 */
// test includes
#include "../tests_common.h"
#include "../tests_log_checker.h"

// standard includes
#include <algorithm>
#include <array>
#include <limits>
#include <thread>
#include <tuple>

// lib includes
#include <boost/asio.hpp>
#include <flatbuffers/flatbuffers.h>
#include <gaze_packet_generated.h>
#include <lizardbyte/common/env.h>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
}

// local includes
#include "src/gaze_qp.h"
#include "src/utility.h"

namespace {
  /**
   * @brief Construct a representative gaze sample.
   * @return Centered gaze and four width-relative radii.
   */
  gaze_qp::sample_t sample() {
    return {1, 12.5, 0.5f, 0.5f, {0.0625f, 0.125f, 0.25f, 0.5f}, 3};
  }

  /**
   * @brief Serialize a gaze datagram using the unchanged sender protocol.
   * @param value Sample fields.
   * @param valid Tracker validity flag.
   * @param version Protocol version.
   * @return FlatBuffers datagram.
   */
  std::vector<std::uint8_t> packet(gaze_qp::sample_t value = sample(), bool valid = true, unsigned int version = 1) {
    flatbuffers::FlatBufferBuilder builder;
    const auto root = Sunshine::Foveation::CreateGazePacket(builder, version, value.sequence, value.tracker_timestamp, value.center_x, value.center_y, value.radii[0], value.radii[1], value.radii[2], value.radii[3], value.confidence, valid);
    Sunshine::Foveation::FinishGazePacketBuffer(builder, root);
    return {builder.GetBufferPointer(), builder.GetBufferPointer() + builder.GetSize()};
  }

  /**
   * @brief Find the first matching ROI, following the encoder's overlap priority.
   * @param regions Submitted ROI metadata.
   * @param x Horizontal frame coordinate in pixels.
   * @param y Vertical frame coordinate in pixels.
   * @return Applicable region, or null when no region covers the point.
   */
  const AVRegionOfInterest *region_at(const std::vector<AVRegionOfInterest> &regions, double x, double y) {
    const auto found = std::find_if(regions.begin(), regions.end(), [&](const auto &roi) {
      return x >= roi.left && x < roi.right && y >= roi.top && y < roi.bottom;
    });
    return found == regions.end() ? nullptr : &*found;
  }
}  // namespace

TEST(GazeQpTest, ValidatesProtocolAndExpiresAtLocalTimeout) {
  gaze_qp::state_t state;
  const auto now = std::chrono::steady_clock::time_point {};
  EXPECT_FALSE(state.latest(now));
  EXPECT_EQ(state.accept({}, now), "malformed");
  EXPECT_EQ(state.accept(packet(sample(), true, 2), now), "unsupported_version");
  EXPECT_EQ(state.accept(packet(), now), "accepted");
  ASSERT_TRUE(state.latest(now));
  EXPECT_EQ(state.latest(now)->sequence, 1);
  EXPECT_TRUE(state.latest(now + gaze_qp::TIMEOUT));
  EXPECT_FALSE(state.latest(now + gaze_qp::TIMEOUT + std::chrono::nanoseconds(1)));
  auto corrupted = packet();
  corrupted[4] = 'X';
  EXPECT_EQ(state.accept(corrupted, now), "malformed");
}

TEST(GazeQpTest, RejectsReorderingHandlesWrapAndAllowsSenderRestart) {
  gaze_qp::state_t state;
  const auto now = std::chrono::steady_clock::time_point {};
  auto value = sample();
  value.sequence = UINT64_MAX;
  EXPECT_EQ(state.accept(packet(value), now), "accepted");
  EXPECT_EQ(state.accept(packet(value), now), "reordered");
  value.sequence = 0;
  EXPECT_EQ(state.accept(packet(value), now), "accepted");
  EXPECT_EQ(state.accept(packet(value, false), now), "reordered");
  value.sequence = 1;
  EXPECT_EQ(state.accept(packet(value, false), now), "invalid");
  EXPECT_FALSE(state.latest(now));
  value.sequence = 0;
  EXPECT_EQ(state.accept(packet(value), now), "reordered");
  EXPECT_EQ(state.accept(packet(value), now + gaze_qp::TIMEOUT + std::chrono::nanoseconds(1)), "accepted");
}

TEST(GazeQpTest, InvalidFieldsImmediatelyInvalidatePreviousGaze) {
  const auto now = std::chrono::steady_clock::time_point {};
  std::vector<gaze_qp::sample_t> invalid;
  for (auto bad : {-1.0f, 1.01f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()}) {
    auto value = sample();
    value.center_x = bad;
    invalid.push_back(value);
    value = sample();
    value.center_y = bad;
    invalid.push_back(value);
  }
  for (auto bad : {-1.0f, 2.01f, std::numeric_limits<float>::quiet_NaN()}) {
    auto value = sample();
    value.radii[3] = bad;
    invalid.push_back(value);
  }
  for (auto bad : {-1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    auto value = sample();
    value.tracker_timestamp = bad;
    invalid.push_back(value);
  }
  for (auto confidence : {0, 4}) {
    auto value = sample();
    value.confidence = confidence;
    invalid.push_back(value);
  }
  auto unordered = sample();
  unordered.radii[0] = 1;
  invalid.push_back(unordered);
  for (auto value : invalid) {
    gaze_qp::state_t state;
    ASSERT_EQ(state.accept(packet(), now), "accepted");
    value.sequence = 2;
    EXPECT_EQ(state.accept(packet(value), now), "invalid");
    EXPECT_FALSE(state.latest(now));
  }
}

TEST(GazeQpTest, AcceptsBoundaryCoordinatesConfidenceAndEqualRadii) {
  for (auto confidence : {1, 2, 3}) {
    gaze_qp::state_t state;
    auto value = sample();
    value.confidence = confidence;
    value.center_x = 0;
    value.center_y = 1;
    value.tracker_timestamp = 0;
    value.radii = {0, 0, 2, 2};
    EXPECT_EQ(state.accept(packet(value), {}), "accepted");
  }
}

TEST(GazeQpTest, RequiresSupportedRateControlAndAtLeastTwoRegions) {
  EXPECT_EQ(gaze_qp::usable_regions(5, true, false), 5);
  EXPECT_EQ(gaze_qp::usable_regions(13, true, false), 13);
  EXPECT_EQ(gaze_qp::usable_regions(255, false, true), 255);
  EXPECT_EQ(gaze_qp::usable_regions(std::numeric_limits<unsigned int>::max(), true, false), 255);
  EXPECT_EQ(gaze_qp::usable_regions(2, true, false), 2);
  EXPECT_EQ(gaze_qp::usable_regions(5, false, false), 0);
  EXPECT_EQ(gaze_qp::usable_regions(1, true, true), 0);
  EXPECT_EQ(gaze_qp::usable_regions(0, true, true), 0);
}

TEST(GazeQpTest, MapsGazeToLetterboxedContentAndPrioritizesInnerRegions) {
  const auto roi = gaze_qp::regions(sample(), 1920, 1080, 5, 12, {160, 40, 1600, 1000});
  ASSERT_EQ(roi.size(), 5);
  EXPECT_EQ(roi[0].left, 860);
  EXPECT_EQ(roi[0].right, 1060);
  EXPECT_EQ(roi[0].top, 440);
  EXPECT_EQ(roi[0].bottom, 640);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(roi[i].self_size, sizeof(AVRegionOfInterest));
    EXPECT_DOUBLE_EQ(av_q2d(roi[i].qoffset), (i - 2) * 0.06);
    EXPECT_GE(roi[i].left, 0);
    EXPECT_LE(roi[i].right, 1920);
  }
  EXPECT_EQ(roi.back().top, 0);
  EXPECT_EQ(roi.back().bottom, 1080);
  EXPECT_EQ(roi.back().right, 1920);
}

TEST(GazeQpTest, RetainsCoreAndPeripheryWithinDriverRegionLimits) {
  auto value = sample();
  value.radii = {0.03125f, 0.0625f, 0.125f, 0.25f};
  for (unsigned int count : {2, 3, 4, 5, 10}) {
    const auto roi = gaze_qp::regions(value, 1024, 1024, count, 12);
    ASSERT_EQ(roi.size(), count == 10 ? 9 : count);
    EXPECT_DOUBLE_EQ(av_q2d(roi.front().qoffset), -0.12);
    EXPECT_DOUBLE_EQ(av_q2d(roi.back().qoffset), 0.12);
    if (count == 3 || count == 4) {
      EXPECT_DOUBLE_EQ(av_q2d(roi[roi.size() - 2].qoffset), 0.06);
    }
  }
}

/**
 * @brief Circular bands use narrower polar strips while retaining all QP levels and inner priority.
 */
TEST(GazeQpTest, ApproximatesCirclesWithHorizontalStripsAndPreservesBandPriority) {
  auto gaze = sample();
  gaze.radii = {0.0625f, 0.125f, 0.1875f, 0.25f};
  const auto roi = gaze_qp::regions(gaze, 1024, 1024, 13, 12);
  ASSERT_EQ(roi.size(), 13);
  EXPECT_EQ(roi[0].left, 466);
  EXPECT_EQ(roi[0].right, 558);
  EXPECT_EQ(roi[0].top, 448);
  EXPECT_EQ(roi[0].bottom, 467);
  EXPECT_EQ(roi[1].left, 448);
  EXPECT_EQ(roi[1].right, 576);
  EXPECT_EQ(roi[1].top, 466);
  EXPECT_EQ(roi[1].bottom, 558);
  EXPECT_EQ(roi[2].left, roi[0].left);
  EXPECT_EQ(roi[2].right, roi[0].right);
  EXPECT_EQ(roi[2].top, 557);
  EXPECT_EQ(roi[2].bottom, 576);
  for (int band = 0; band < 4; ++band) {
    for (int strip = 0; strip < 3; ++strip) {
      EXPECT_DOUBLE_EQ(av_q2d(roi[band * 3 + strip].qoffset), (band - 2) * 0.06);
    }
  }
  const auto *center = region_at(roi, 512, 512);
  ASSERT_NE(center, nullptr);
  EXPECT_DOUBLE_EQ(av_q2d(center->qoffset), -0.12);
  const auto *corner = region_at(roi, 448.5, 448.5);
  ASSERT_NE(corner, nullptr);
  EXPECT_DOUBLE_EQ(av_q2d(corner->qoffset), -0.06);
  EXPECT_EQ(region_at(roi, -1, -1), nullptr);
  EXPECT_EQ(roi.back().left, 0);
  EXPECT_EQ(roi.back().top, 0);
  EXPECT_EQ(roi.back().right, 1024);
  EXPECT_EQ(roi.back().bottom, 1024);
  EXPECT_DOUBLE_EQ(av_q2d(roi.back().qoffset), 0.12);
}

/**
 * @brief Additional strips reduce extra core coverage in the enclosing square's corners.
 */
TEST(GazeQpTest, ReducesProtectedCornerAreaAsStripBudgetIncreases) {
  std::size_t previous_area = 128 * 128 + 1;
  for (unsigned int count : {5, 13, 29}) {
    const auto roi = gaze_qp::regions(sample(), 1024, 1024, count, 12);
    std::size_t area = 0;
    for (int y = 448; y < 576; ++y) {
      for (int x = 448; x < 576; ++x) {
        const auto *region = region_at(roi, x + 0.5, y + 0.5);
        ASSERT_NE(region, nullptr);
        area += av_q2d(region->qoffset) == -0.12;
      }
    }
    EXPECT_LT(area, previous_area);
    previous_area = area;
  }
}

/**
 * @brief Spare ROI pairs refine the core first without exceeding any driver budget or dropping QP bands.
 */
TEST(GazeQpTest, RefinesInnerBandsFirstWithinEveryDriverBudget) {
  auto gaze = sample();
  gaze.radii = {0.03125f, 0.0625f, 0.125f, 0.25f};
  for (unsigned int count = 2; count <= gaze_qp::MAX_REGIONS; ++count) {
    SCOPED_TRACE(count);
    const auto roi = gaze_qp::regions(gaze, 4096, 4096, count, 25);
    ASSERT_FALSE(roi.empty());
    ASSERT_LE(roi.size(), count);
    EXPECT_DOUBLE_EQ(av_q2d(roi.front().qoffset), -0.25);
    EXPECT_DOUBLE_EQ(av_q2d(roi.back().qoffset), 0.25);
    std::array<unsigned int, 5> bands {};
    double previous = -1;
    for (const auto &strip : roi) {
      EXPECT_EQ(strip.self_size, sizeof(strip));
      EXPECT_GE(strip.left, 0);
      EXPECT_GT(strip.right, strip.left);
      EXPECT_LE(strip.right, 4096);
      EXPECT_GE(strip.top, 0);
      EXPECT_GT(strip.bottom, strip.top);
      EXPECT_LE(strip.bottom, 4096);
      const auto offset = av_q2d(strip.qoffset);
      EXPECT_GE(offset, previous);
      previous = offset;
      ++bands[static_cast<int>(offset * 8) + 2];
    }
    if (count >= 5) {
      EXPECT_TRUE(std::all_of(bands.begin(), bands.end(), [](auto strips) {
        return strips > 0;
      }));
    }
    if (count == 7) {
      EXPECT_EQ(bands, (std::array<unsigned int, 5> {3, 1, 1, 1, 1}));
    } else if (count == 13) {
      EXPECT_EQ(bands, (std::array<unsigned int, 5> {3, 3, 3, 3, 1}));
    } else if (count == 15) {
      EXPECT_EQ(bands, (std::array<unsigned int, 5> {5, 3, 3, 3, 1}));
    }
  }
  const auto capped = gaze_qp::regions(gaze, 4096, 4096, std::numeric_limits<unsigned int>::max(), 25);
  EXPECT_LE(capped.size(), gaze_qp::MAX_REGIONS);
}

/**
 * @brief Outward strip rounding covers each circular band even at fractional coordinates and clipped display edges.
 */
TEST(GazeQpTest, EnclosesCircularBandsInLetterboxedContentAtEdgesAndFractionalCoordinates) {
  constexpr std::array<int, 4> viewport {8, 4, 112, 84};
  for (const auto center : {std::array {0.5f, 0.5f}, std::array {0.0f, 0.0f}, std::array {1.0f, 1.0f}, std::array {0.003f, 0.997f}, std::array {0.5f, 0.0f}, std::array {1.0f, 0.5f}}) {
    auto gaze = sample();
    gaze.center_x = center[0];
    gaze.center_y = center[1];
    for (unsigned int count : {13, 29, 255}) {
      SCOPED_TRACE(count);
      SCOPED_TRACE(testing::PrintToString(center));
      const auto roi = gaze_qp::regions(gaze, 128, 96, count, 25, viewport, 75);
      ASSERT_LE(roi.size(), count);
      const auto center_x = viewport[0] + gaze.center_x * viewport[2];
      const auto center_y = viewport[1] + gaze.center_y * viewport[3];
      for (int y = 0; y < 96; ++y) {
        for (int x = 0; x < 128; ++x) {
          const auto dx = x + 0.5 - center_x;
          const auto dy = y + 0.5 - center_y;
          double expected = 0.25;
          for (int band = 0; band < 4; ++band) {
            const auto radius = gaze.radii[band] * viewport[2] * 0.75;
            if (dx * dx + dy * dy <= radius * radius) {
              expected = (band - 2) * 0.125;
              break;
            }
          }
          const auto *actual = region_at(roi, x + 0.5, y + 0.5);
          ASSERT_NE(actual, nullptr) << x << ',' << y;
          ASSERT_LE(av_q2d(actual->qoffset), expected) << x << ',' << y;
        }
      }
    }
  }
}

/**
 * @brief Zero and repeated radii free strip capacity while preserving the earliest QP offset.
 */
TEST(GazeQpTest, RefinesDistinctNonemptyBandsAndMergesRoundedStrips) {
  auto gaze = sample();
  gaze.radii = {0, 0.125f, 0.125f, 0.25f};
  auto roi = gaze_qp::regions(gaze, 1024, 1024, 13, 12);
  ASSERT_LE(roi.size(), 13);
  EXPECT_GT(roi.size(), 3);
  EXPECT_DOUBLE_EQ(av_q2d(roi.front().qoffset), -0.06);
  for (const auto &strip : roi) {
    EXPECT_NE(av_q2d(strip.qoffset), -0.12);
    EXPECT_NE(av_q2d(strip.qoffset), 0);
  }
  gaze.radii.fill(0.125f);
  roi = gaze_qp::regions(gaze, 1024, 1024, 13, 12);
  ASSERT_GT(roi.size(), 2);
  ASSERT_LE(roi.size(), 13);
  for (std::size_t i = 0; i + 1 < roi.size(); ++i) {
    EXPECT_DOUBLE_EQ(av_q2d(roi[i].qoffset), -0.12);
  }
  roi = gaze_qp::regions(gaze, 2, 2, 255, 12);
  ASSERT_EQ(roi.size(), 1);
  EXPECT_EQ(roi.front().left, 0);
  EXPECT_EQ(roi.front().top, 0);
  EXPECT_EQ(roi.front().right, 2);
  EXPECT_EQ(roi.front().bottom, 2);
  gaze.radii.fill(2);
  roi = gaze_qp::regions(gaze, std::numeric_limits<int>::max(), 1, 255, 12);
  ASSERT_EQ(roi.size(), 1);
  EXPECT_EQ(roi.front().right, std::numeric_limits<int>::max());
  EXPECT_EQ(roi.front().bottom, 1);
  EXPECT_TRUE(gaze_qp::regions(gaze, 1024, 1024, 13, 12, {4096, 0, 1024, 1024}).empty());
  EXPECT_TRUE(gaze_qp::regions(gaze, 1024, 1024, 13, 12, {0, 4096, 1024, 1024}).empty());
}

/**
 * @brief Reused frames replace strip metadata when driver budgets change and clear it on tracking loss.
 */
TEST(GazeQpTest, ReplacesCircularStripMetadataAndReportsFullCoreBounds) {
  auto *frame = av_frame_alloc();
  ASSERT_NE(frame, nullptr);
  const auto cleanup = util::fail_guard([&] {
    av_frame_free(&frame);
  });
  frame->width = frame->height = 1024;
  auto gaze = sample();
  gaze.radii = {0.0625f, 0.125f, 0.1875f, 0.25f};
  ASSERT_TRUE(gaze_qp::apply(frame, gaze, 13, 12));
  auto *data = av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST);
  ASSERT_NE(data, nullptr);
  EXPECT_EQ(data->size, 13 * sizeof(AVRegionOfInterest));
  gaze_qp::frame_logger_t logger;
  EXPECT_TRUE(logger.log_status(frame, gaze, 13, 12));
  EXPECT_TRUE(log_checker::line_contains("test_sunshine.log", "effective core bounds (448, 448)-(576, 576) in 1024x1024, 3 horizontal strips"));
  EXPECT_FALSE(logger.log_status(frame, gaze, 13, 12));
  ASSERT_TRUE(gaze_qp::apply(frame, gaze, 5, 12));
  data = av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST);
  ASSERT_NE(data, nullptr);
  EXPECT_EQ(data->size, 5 * sizeof(AVRegionOfInterest));
  ASSERT_TRUE(gaze_qp::apply(frame, std::nullopt, 13, 12));
  EXPECT_EQ(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
}

TEST(GazeQpTest, ScalesTrackerRadiiWithoutChangingGazeOrQuantizationOffsets) {
  auto gaze = sample();
  gaze.radii = {0.3f, 0.4f, 0.5f, 0.6f};
  const auto roi = gaze_qp::regions(gaze, 1920, 1080, 5, 25, {}, 25);
  ASSERT_EQ(roi.size(), 5);
  EXPECT_EQ(roi[0].left, 816);
  EXPECT_EQ(roi[0].right, 1104);
  EXPECT_EQ(roi[0].top, 396);
  EXPECT_EQ(roi[0].bottom, 684);
  for (int i = 0; i < 5; ++i) {
    EXPECT_DOUBLE_EQ(av_q2d(roi[i].qoffset), (i - 2) * 0.125);
  }
  EXPECT_EQ(roi.back().left, 0);
  EXPECT_EQ(roi.back().right, 1920);
  EXPECT_EQ(roi.back().top, 0);
  EXPECT_EQ(roi.back().bottom, 1080);
  EXPECT_FLOAT_EQ(gaze.center_x, 0.5f);
  EXPECT_FLOAT_EQ(gaze.radii[0], 0.3f);

  const auto original = gaze_qp::regions(gaze, 1920, 1080, 5, 25);
  const auto unscaled = gaze_qp::regions(gaze, 1920, 1080, 5, 25, {}, 100);
  ASSERT_EQ(unscaled.size(), original.size());
  EXPECT_EQ(unscaled.front().left, original.front().left);
  EXPECT_EQ(unscaled.front().bottom, original.front().bottom);
  EXPECT_GT(unscaled.front().right - unscaled.front().left, roi.front().right - roi.front().left);
  EXPECT_EQ(unscaled.front().top, 0);
  EXPECT_EQ(unscaled.front().bottom, 1080);
}

TEST(GazeQpTest, ScalesWithinLetterboxedContentAndClipsEdges) {
  auto gaze = sample();
  gaze.radii = {0.25f, 0.5f, 0.75f, 1.0f};
  auto roi = gaze_qp::regions(gaze, 1920, 1080, 5, 25, {160, 40, 1600, 1000}, 25);
  ASSERT_EQ(roi.size(), 5);
  EXPECT_EQ(roi.front().left, 860);
  EXPECT_EQ(roi.front().right, 1060);
  EXPECT_EQ(roi.front().top, 440);
  EXPECT_EQ(roi.front().bottom, 640);
  gaze.center_x = 0;
  gaze.center_y = 1;
  roi = gaze_qp::regions(gaze, 1920, 1080, 5, 25, {}, 25);
  ASSERT_FALSE(roi.empty());
  EXPECT_EQ(roi.front().left, 0);
  EXPECT_EQ(roi.front().bottom, 1080);
  EXPECT_EQ(roi.front().right, 120);
  EXPECT_EQ(roi.front().top, 960);
  EXPECT_FALSE(gaze_qp::regions(gaze, 1920, 1080, 5, 25, {}, 1).empty());
  for (int scale : {-1, 0, 101}) {
    EXPECT_TRUE(gaze_qp::regions(gaze, 1920, 1080, 5, 25, {}, scale).empty());
  }
}

TEST(GazeQpTest, RebuildsScaledFrameMetadataAndClearsItWithoutTracking) {
  auto *frame = av_frame_alloc();
  ASSERT_NE(frame, nullptr);
  const auto cleanup = util::fail_guard([&] {
    av_frame_free(&frame);
  });
  frame->width = 1920;
  frame->height = 1080;
  auto gaze = sample();
  gaze.radii = {0.3f, 0.4f, 0.5f, 0.6f};
  ASSERT_TRUE(gaze_qp::apply(frame, gaze, 5, 25, {}, 25));
  const auto *data = av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST);
  ASSERT_NE(data, nullptr);
  EXPECT_EQ(data->size, 5 * sizeof(AVRegionOfInterest));
  EXPECT_EQ(reinterpret_cast<const AVRegionOfInterest *>(data->data)->left, 816);
  gaze_qp::frame_logger_t logger;
  EXPECT_TRUE(logger.log_status(frame, gaze, 5, 25, 25));
  EXPECT_FALSE(logger.log_status(frame, gaze, 5, 25, 25));
  ASSERT_TRUE(gaze_qp::apply(frame, std::nullopt, 5, 25, {}, 25));
  EXPECT_EQ(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
  ASSERT_TRUE(gaze_qp::apply(frame, gaze, 5, 25, {}, 0));
  EXPECT_EQ(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
}

TEST(GazeQpTest, ClipsEdgesAndOmitsEmptyOrDuplicateRectangles) {
  auto value = sample();
  value.center_x = 0;
  value.center_y = 1;
  auto roi = gaze_qp::regions(value, 1024, 512, 5, 25);
  ASSERT_FALSE(roi.empty());
  EXPECT_EQ(roi[0].left, 0);
  EXPECT_EQ(roi[0].bottom, 512);
  value.radii.fill(0);
  EXPECT_TRUE(gaze_qp::regions(value, 1024, 512, 5, 12).empty());
  value.radii.fill(2);
  roi = gaze_qp::regions(value, 1024, 512, 5, 12);
  ASSERT_EQ(roi.size(), 1);
  EXPECT_DOUBLE_EQ(av_q2d(roi[0].qoffset), -0.12);
  EXPECT_TRUE(gaze_qp::regions(value, 0, 512, 5, 12).empty());
  EXPECT_TRUE(gaze_qp::regions(value, 512, 0, 5, 12).empty());
  EXPECT_TRUE(gaze_qp::regions(value, 512, 512, 1, 12).empty());
  EXPECT_TRUE(gaze_qp::regions(value, 512, 512, 5, 0).empty());
  EXPECT_TRUE(gaze_qp::regions(value, 512, 512, 5, -1).empty());
  EXPECT_TRUE(gaze_qp::regions(value, 512, 512, 5, 101).empty());
}

/**
 * @brief Strengths through 100 preserve geometry and submit legal normalized offsets without leaving stale metadata.
 */
TEST(GazeQpTest, SupportsFullQuantizerRangeAtMaximumStrength) {
  auto *frame = av_frame_alloc();
  ASSERT_NE(frame, nullptr);
  const auto cleanup = util::fail_guard([&] {
    av_frame_free(&frame);
  });
  frame->width = 1920;
  frame->height = 1080;
  auto gaze = sample();
  gaze.radii = {0.3f, 0.4f, 0.5f, 0.6f};
  const auto reference = gaze_qp::regions(gaze, frame->width, frame->height, 5, 25, {}, 10);
  ASSERT_EQ(reference.size(), 5);
  for (int strength : {1, 25, 26, 50, 75, 100}) {
    ASSERT_TRUE(gaze_qp::apply(frame, gaze, 5, strength, {}, 10));
    const auto *data = av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST);
    ASSERT_NE(data, nullptr);
    ASSERT_EQ(data->size, 5 * sizeof(AVRegionOfInterest));
    const auto *roi = reinterpret_cast<const AVRegionOfInterest *>(data->data);
    for (int i = 0; i < 5; ++i) {
      EXPECT_DOUBLE_EQ(av_q2d(roi[i].qoffset), (i - 2) * strength / 200.0);
      EXPECT_GE(av_q2d(roi[i].qoffset), -1.0);
      EXPECT_LE(av_q2d(roi[i].qoffset), 1.0);
      EXPECT_EQ(roi[i].left, reference[i].left);
      EXPECT_EQ(roi[i].right, reference[i].right);
      EXPECT_EQ(roi[i].top, reference[i].top);
      EXPECT_EQ(roi[i].bottom, reference[i].bottom);
    }
  }
  for (int strength : {-1, 0, 101}) {
    ASSERT_TRUE(gaze_qp::apply(frame, gaze, 5, 100, {}, 10));
    ASSERT_TRUE(gaze_qp::apply(frame, gaze, 5, strength, {}, 10));
    EXPECT_EQ(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
  }
}

TEST(GazeQpTest, ReplacesMetadataAndClearsItWhenGazeExpiresOrIsDisabled) {
  auto *frame = av_frame_alloc();
  ASSERT_NE(frame, nullptr);
  const auto cleanup = util::fail_guard([&] {
    av_frame_free(&frame);
  });
  frame->width = 1920;
  frame->height = 1080;
  ASSERT_TRUE(gaze_qp::apply(frame, sample(), 5, 12));
  ASSERT_NE(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
  auto moved = sample();
  moved.center_x = 0;
  ASSERT_TRUE(gaze_qp::apply(frame, moved, 2, 12));
  const auto *sd = av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST);
  ASSERT_NE(sd, nullptr);
  EXPECT_EQ(sd->size, 2 * sizeof(AVRegionOfInterest));
  EXPECT_EQ(reinterpret_cast<const AVRegionOfInterest *>(sd->data)->left, 0);
  EXPECT_TRUE(gaze_qp::apply(frame, std::nullopt, 5, 12));
  EXPECT_EQ(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
  EXPECT_TRUE(gaze_qp::apply(frame, sample(), 0, 12));
  EXPECT_EQ(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
  EXPECT_TRUE(gaze_qp::apply(frame, sample(), 5, 0));
  EXPECT_EQ(av_frame_get_side_data(frame, AV_FRAME_DATA_REGIONS_OF_INTEREST), nullptr);
}

TEST(GazeQpTest, ReportsSubmissionTrackingLossAndEmptyRegionsOnlyOnTransitions) {
  auto *frame = av_frame_alloc();
  ASSERT_NE(frame, nullptr);
  const auto cleanup = util::fail_guard([&] {
    av_frame_free(&frame);
  });
  frame->width = frame->height = 1024;
  gaze_qp::frame_logger_t logger;
  EXPECT_TRUE(logger.log_status(frame, std::nullopt, 0, 25));
  EXPECT_FALSE(logger.log_status(frame, std::nullopt, 0, 25));
  EXPECT_TRUE(logger.log_status(frame, sample(), 5, 0));
  EXPECT_FALSE(logger.log_status(frame, sample(), 5, 0));
  EXPECT_FALSE(logger.log_status(frame, sample(), 0, 0));
  EXPECT_TRUE(logger.log_status(frame, std::nullopt, 5, 25));
  EXPECT_FALSE(logger.log_status(frame, std::nullopt, 5, 25));
  auto empty = sample();
  empty.radii.fill(0);
  ASSERT_TRUE(gaze_qp::apply(frame, empty, 5, 25));
  EXPECT_TRUE(logger.log_status(frame, empty, 5, 25));
  EXPECT_FALSE(logger.log_status(frame, empty, 5, 25));
  ASSERT_TRUE(gaze_qp::apply(frame, sample(), 5, 25));
  EXPECT_TRUE(logger.log_status(frame, sample(), 5, 25));
  EXPECT_FALSE(logger.log_status(frame, sample(), 5, 25));
  ASSERT_TRUE(gaze_qp::apply(frame, std::nullopt, 5, 25));
  EXPECT_TRUE(logger.log_status(frame, std::nullopt, 5, 25));
}

#if defined(__linux__) && defined(SUNSHINE_BUILD_VAAPI)
  // standard includes
  #include <fcntl.h>
  #include <unistd.h>

  // lib includes
  #include <va/va.h>
  #include <va/va_drm.h>

extern "C" {
  #include <libavutil/hwcontext_vaapi.h>
}

  // local includes
  #include "src/platform/linux/vaapi.h"

TEST(VaapiQualityTest, AppliesQuantizerToQualityModesForEverySupportedCodec) {
  for (const auto *name : {"h264_vaapi", "hevc_vaapi", "av1_vaapi"}) {
    auto *context = avcodec_alloc_context3(avcodec_find_encoder_by_name(name));
    ASSERT_NE(context, nullptr);
    const auto cleanup = util::fail_guard([&] {
      avcodec_free_context(&context);
    });
    for (const auto mode : {VA_RC_CQP, VA_RC_ICQ, VA_RC_QVBR}) {
      va::set_rate_control_quality(context, mode, 40);
      EXPECT_EQ(context->global_quality, 40);
      va::set_rate_control_quality(context, mode, 12);
      EXPECT_EQ(context->global_quality, 12);
    }
    for (const auto mode : {VA_RC_CBR, VA_RC_VBR, VA_RC_AVBR}) {
      context->global_quality = 40;
      va::set_rate_control_quality(context, mode, 12);
      EXPECT_EQ(context->global_quality, 0);
    }
  }
}

namespace {
  /**
   * @brief Decoded luma error measured separately inside and outside the gaze core.
   */
  struct quality_t {
    double core = 0;  ///< Mean squared error inside the gaze core.
    double periphery = 0;  ///< Mean squared error outside the outer gaze band.
  };

  /**
   * @brief Encode and decode a textured frame using the production ROI builder on a real VA-API device.
   * @param codec_name VA-API encoder name.
   * @param device DRM render node explicitly selected for hardware testing.
   * @param constant_qp Whether to use CQP instead of bitrate-controlled encoding.
   * @param strength Gaze strength; zero supplies the comparison without ROI.
   * @param quality Output decoded luma error.
   */
  void measure_quality(const char *codec_name, const std::string &device, bool constant_qp, int strength, quality_t &quality) {
    constexpr int size = 512;
    auto *encoder = avcodec_alloc_context3(avcodec_find_encoder_by_name(codec_name));
    ASSERT_NE(encoder, nullptr);
    auto *decoder = avcodec_alloc_context3(avcodec_find_decoder(encoder->codec_id));
    auto *source = av_frame_alloc();
    auto *input = av_frame_alloc();
    auto *decoded = av_frame_alloc();
    auto *packet = av_packet_alloc();
    AVBufferRef *hardware = nullptr;
    AVBufferRef *frames = nullptr;
    VADisplay display = nullptr;
    int render_fd = -1;
    AVDictionary *options = nullptr;
    const auto cleanup = util::fail_guard([&] {
      av_dict_free(&options);
      avcodec_free_context(&decoder);
      avcodec_free_context(&encoder);
      av_frame_free(&source);
      av_frame_free(&input);
      av_frame_free(&decoded);
      av_packet_free(&packet);
      av_buffer_unref(&frames);
      av_buffer_unref(&hardware);
      if (display) {
        vaTerminate(display);
      }
      if (render_fd >= 0) {
        close(render_fd);
      }
    });
    ASSERT_NE(decoder, nullptr);
    ASSERT_NE(source, nullptr);
    ASSERT_NE(input, nullptr);
    ASSERT_NE(decoded, nullptr);
    ASSERT_NE(packet, nullptr);
    // Sunshine supplies its own DRM display; the bundled FFmpeg need not include DRM device creation.
    render_fd = open(device.c_str(), O_RDWR);
    ASSERT_GE(render_fd, 0);
    display = vaGetDisplayDRM(render_fd);
    ASSERT_NE(display, nullptr);
    int major = 0;
    int minor = 0;
    ASSERT_EQ(vaInitialize(display, &major, &minor), VA_STATUS_SUCCESS);
    hardware = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_VAAPI);
    ASSERT_NE(hardware, nullptr);
    auto *device_context = reinterpret_cast<AVHWDeviceContext *>(hardware->data);
    reinterpret_cast<AVVAAPIDeviceContext *>(device_context->hwctx)->display = display;
    ASSERT_GE(av_hwdevice_ctx_init(hardware), 0);
    frames = av_hwframe_ctx_alloc(hardware);
    ASSERT_NE(frames, nullptr);
    auto *frame_context = reinterpret_cast<AVHWFramesContext *>(frames->data);
    frame_context->format = AV_PIX_FMT_VAAPI;
    frame_context->sw_format = AV_PIX_FMT_NV12;
    frame_context->width = size;
    frame_context->height = size;
    ASSERT_GE(av_hwframe_ctx_init(frames), 0);
    encoder->hw_frames_ctx = av_buffer_ref(frames);
    encoder->pix_fmt = AV_PIX_FMT_VAAPI;
    encoder->width = encoder->height = size;
    encoder->time_base = {1, 60};
    encoder->framerate = {60, 1};
    encoder->gop_size = 1;
    encoder->max_b_frames = 0;
    av_dict_set(&options, "rc_mode", constant_qp ? "CQP" : "CBR", 0);
    va::set_rate_control_quality(encoder, constant_qp ? VA_RC_CQP : VA_RC_CBR, encoder->codec_id == AV_CODEC_ID_AV1 ? 140 : 28);
    if (!constant_qp) {
      encoder->bit_rate = encoder->rc_min_rate = encoder->rc_max_rate = 2000000;
      encoder->rc_buffer_size = 2000000;
    }
    ASSERT_GE(avcodec_open2(encoder, encoder->codec, &options), 0);
    ASSERT_GE(avcodec_open2(decoder, decoder->codec, nullptr), 0);
    source->format = AV_PIX_FMT_NV12;
    source->width = source->height = size;
    ASSERT_GE(av_frame_get_buffer(source, 0), 0);
    for (int y = 0; y < size; ++y) {
      for (int x = 0; x < size; ++x) {
        source->data[0][y * source->linesize[0] + x] = 16 + ((x * 17 + y * 31 + (x ^ y) * 13) % 220);
      }
    }
    for (int y = 0; y < size / 2; ++y) {
      std::fill_n(source->data[1] + y * source->linesize[1], size, 128);
    }
    ASSERT_GE(av_hwframe_get_buffer(frames, input, 0), 0);
    ASSERT_GE(av_hwframe_transfer_data(input, source, 0), 0);
    input->pts = 0;
    auto gaze = sample();
    gaze.radii = {0.3f, 0.4f, 0.5f, 0.6f};
    ASSERT_TRUE(gaze_qp::apply(input, gaze, 5, strength, {}, 25));
    ASSERT_GE(avcodec_send_frame(encoder, input), 0);
    ASSERT_GE(avcodec_send_frame(encoder, nullptr), 0);
    ASSERT_GE(avcodec_receive_packet(encoder, packet), 0);
    ASSERT_GE(avcodec_send_packet(decoder, packet), 0);
    ASSERT_GE(avcodec_send_packet(decoder, nullptr), 0);
    ASSERT_GE(avcodec_receive_frame(decoder, decoded), 0);
    ASSERT_EQ(decoded->width, size);
    ASSERT_EQ(decoded->height, size);
    for (int y = 0; y < size; ++y) {
      for (int x = 0; x < size; ++x) {
        const int error = decoded->data[0][y * decoded->linesize[0] + x] - source->data[0][y * source->linesize[0] + x];
        if (x >= 224 && x < 288 && y >= 224 && y < 288) {
          quality.core += error * error / double(64 * 64);
        } else if (x < 64 || x >= 448 || y < 64 || y >= 448) {
          quality.periphery += error * error / double(size * size - 384 * 384);
        }
      }
    }
  }

  /**
   * @brief Codec variants for optional decoded-output tests on the target GPU.
   */
  class GazeQpHardwareTest: public BaseTest, public testing::WithParamInterface<std::tuple<const char *, bool>> {};
}  // namespace

TEST_P(GazeQpHardwareTest, ImprovesCoreAndCompressesPeripheryInDecodedOutput) {
  std::string device;
  if (!lizardbyte::common::get_env("SUNSHINE_TEST_VAAPI_DEVICE", device) || device.empty()) {
    GTEST_SKIP() << "Set SUNSHINE_TEST_VAAPI_DEVICE to a DRM render node to test decoded GPU output";
  }
  quality_t baseline;
  quality_t foveated;
  quality_t aggressive;
  const auto [codec_name, constant_qp] = GetParam();
  ASSERT_NO_FATAL_FAILURE(measure_quality(codec_name, device, constant_qp, 0, baseline));
  ASSERT_NO_FATAL_FAILURE(measure_quality(codec_name, device, constant_qp, 25, foveated));
  ASSERT_NO_FATAL_FAILURE(measure_quality(codec_name, device, constant_qp, 100, aggressive));
  RecordProperty("core_mse_baseline", std::to_string(baseline.core));
  RecordProperty("core_mse_gaze", std::to_string(foveated.core));
  RecordProperty("periphery_mse_baseline", std::to_string(baseline.periphery));
  RecordProperty("periphery_mse_gaze", std::to_string(foveated.periphery));
  RecordProperty("core_mse_strength_100", std::to_string(aggressive.core));
  RecordProperty("periphery_mse_strength_100", std::to_string(aggressive.periphery));
  EXPECT_GT(aggressive.periphery, foveated.periphery * 1.2);
  EXPECT_LT(aggressive.core / baseline.core, aggressive.periphery / baseline.periphery);
  EXPECT_LT(foveated.core, baseline.core * 0.8);
  // Bitrate control can shift the base QP as well as applying the spatial offsets.
  // Require a greater improvement in the core than in the periphery, independent of that shift.
  EXPECT_LT(foveated.core / baseline.core, foveated.periphery / baseline.periphery);
  if (constant_qp) {
    EXPECT_GT(foveated.periphery, baseline.periphery * 1.2);
  }
}

INSTANTIATE_TEST_SUITE_P(Vaapi, GazeQpHardwareTest, testing::Combine(testing::Values("h264_vaapi", "hevc_vaapi", "av1_vaapi"), testing::Bool()));
#endif

/**
 * @brief Exercise the real UDP channel without relying on a fixed port or packet sleep.
 */
TEST(GazeQpReceiverTest, ReceivesUnchangedSenderProtocolAndStartsOnlyOnce) {
  using udp = boost::asio::ip::udp;
  boost::asio::io_context io;
  udp::socket probe(io, udp::endpoint(udp::v4(), 0));
  const auto port = probe.local_endpoint().port();
  probe.close();
  std::string old_port;
  std::string old_csv;
  const auto had_port = lizardbyte::common::get_env("SUNSHINE_GAZE_PORT", old_port);
  const auto had_csv = lizardbyte::common::get_env("SUNSHINE_GAZE_CSV", old_csv);
  const auto restore = util::fail_guard([&] {
    if (had_port) {
      lizardbyte::common::set_env("SUNSHINE_GAZE_PORT", old_port);
    } else {
      lizardbyte::common::unset_env("SUNSHINE_GAZE_PORT");
    }
    if (had_csv) {
      lizardbyte::common::set_env("SUNSHINE_GAZE_CSV", old_csv);
    } else {
      lizardbyte::common::unset_env("SUNSHINE_GAZE_CSV");
    }
  });
  ASSERT_EQ(lizardbyte::common::set_env("SUNSHINE_GAZE_PORT", std::to_string(port)), 0);
  ASSERT_EQ(lizardbyte::common::set_env("SUNSHINE_GAZE_CSV", ""), 0);
  gaze_qp::start_receiver();
  gaze_qp::start_receiver();
  udp::socket sender(io, udp::v4());
  const auto bytes = packet();
  sender.send_to(boost::asio::buffer(bytes), {boost::asio::ip::address_v4::loopback(), port});
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (!gaze_qp::latest() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto received = gaze_qp::latest();
  ASSERT_TRUE(received);
  EXPECT_EQ(received->sequence, 1);
  EXPECT_FLOAT_EQ(received->center_x, 0.5f);
}
