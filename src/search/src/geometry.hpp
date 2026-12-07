#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <set>
#include <utility>
#include <vector>

namespace warehouse {

struct Point {
  double x;
  double y;
  double z;
};

inline Point deproject(double u, double v, double d,
  double fx, double fy, double cx, double cy)
{
  return {(u - cx) * d / fx, (v - cy) * d / fy, d};
}

// REP 118 uses 32-bit float meters or unsigned 16-bit millimeters.
inline double depth_meters(const std::uint8_t * bytes, bool is_float, bool big_endian)
{
  if (!is_float) {
    const int high = big_endian ? 0 : 1;
    return (256 * bytes[high] + bytes[1 - high]) * 0.001;
  }
  std::uint32_t bits = 0;
  for (int i = 0; i < 4; ++i) {
    bits = (bits << 8) | bytes[big_endian ? i : 3 - i];
  }
  float value;
  static_assert(sizeof(value) == sizeof(bits) && std::numeric_limits<float>::is_iec559);
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

struct Track {
  Point position;
  int count;
  std::int64_t last_stamp;
};

inline constexpr double merge_radius = 0.6;
using SeparateTracks = std::set<std::pair<std::size_t, std::size_t>>;

inline double xy_distance(Point first, Point second)
{
  return std::hypot(first.x - second.x, first.y - second.y);
}

inline std::size_t merge_observation(
  std::vector<Track> & tracks, Point point, std::int64_t stamp)
{
  std::size_t nearest = tracks.size();
  double distance = merge_radius;
  for (std::size_t i = 0; i < tracks.size(); ++i) {
    const auto & track = tracks[i];
    if (stamp <= track.last_stamp) {
      continue;
    }
    const double gap = xy_distance(point, track.position);
    if (gap <= distance) {
      distance = gap;
      nearest = i;
    }
  }
  if (nearest == tracks.size()) {
    tracks.push_back({point, 1, stamp});
    return nearest;
  }
  auto & track = tracks[nearest];
  ++track.count;
  track.position.x += (point.x - track.position.x) / track.count;
  track.position.y += (point.y - track.position.y) / track.count;
  track.position.z += (point.z - track.position.z) / track.count;
  track.last_stamp = stamp;
  return nearest;
}

inline void merge_duplicate_tracks(std::vector<Track> & tracks, SeparateTracks separate)
{
  // Keep the original indices so a retired track's RViz marker can be deleted.
  while (true) {
    double closest = merge_radius;
    std::size_t first = tracks.size();
    std::size_t second = tracks.size();
    for (std::size_t i = 0; i < tracks.size(); ++i) {
      if (tracks[i].count < 2) {
        continue;
      }
      for (std::size_t j = i + 1; j < tracks.size(); ++j) {
        if (tracks[j].count < 2 || separate.count({i, j}) != 0) {
          continue;
        }
        const double distance = xy_distance(tracks[i].position, tracks[j].position);
        if (distance <= closest) {
          closest = distance;
          first = i;
          second = j;
        }
      }
    }
    if (first == tracks.size()) {
      break;
    }

    auto & keep = tracks[first];
    auto & duplicate = tracks[second];
    const int total = keep.count + duplicate.count;
    const double weight = static_cast<double>(duplicate.count) / total;
    keep.position.x += weight * (duplicate.position.x - keep.position.x);
    keep.position.y += weight * (duplicate.position.y - keep.position.y);
    keep.position.z += weight * (duplicate.position.z - keep.position.z);
    keep.count = total;
    duplicate.count = 0;

    SeparateTracks updated;
    for (auto [left, right] : separate) {
      if (left == second) {
        left = first;
      }
      if (right == second) {
        right = first;
      }
      updated.emplace(std::min(left, right), std::max(left, right));
    }
    separate.swap(updated);
  }
}

}  // namespace warehouse
