#pragma once

#include <array>
#include <memory>

#include "common_types.h"

namespace usv {

// A time-aligned set of 5 lidar frames (topics topic_lidar_0..4).
// All timestamps are in seconds.
struct SyncedLidar5Package {
    double timestamp = 0.0;
    std::array<LidarFramePtr, 5> lidars{};
};

using SyncedLidar5PackagePtr = std::shared_ptr<const SyncedLidar5Package>;

} // namespace usv

