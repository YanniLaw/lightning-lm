// Copyright 2026
//
// Immutable input captured for one loop-matching task.

#ifndef SRC_CORE_LOOP_CLOSING_LOOP_MATCH_DATA_H_
#define SRC_CORE_LOOP_CLOSING_LOOP_MATCH_DATA_H_

#include <array>
#include <optional>

#include "common/eigen_types.h"
#include "common/loop_candidate.h"
#include "common/point_def.h"

namespace lightning {

struct LoopValidationScan {
  unsigned long id = 0;
  CloudConstPtr cloud;
  Mat4f query_from_scan = Mat4f::Identity();
};

struct LoopMatchInput {
    LoopCandidate candidate;
    CloudConstPtr target_cloud;
    CloudConstPtr source_cloud;
    SE3 reference_world_pose;
    Mat4f initial_source_world_pose = Mat4f::Identity();
    // Optional descriptor guess; geometry checks retain the original baseline.
    std::optional<Mat4f> registration_guess;
    // Map-from-query rotation when a descriptor does not estimate translation.
    std::optional<SO3> registration_rotation_guess;
    std::array<LoopValidationScan, 2> validation_scans;
};

}  // namespace lightning

#endif  // SRC_CORE_LOOP_CLOSING_LOOP_MATCH_DATA_H_
