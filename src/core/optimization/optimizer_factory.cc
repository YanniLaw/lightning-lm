// Copyright 2026
//
// Graph optimizer factory.

#include "core/optimization/optimizer_factory.h"

#include <glog/logging.h>

#include "core/optimization/gtsam_optimizer.h"
#include "core/optimization/miao_optimizer.h"

namespace lightning {

std::unique_ptr<GraphOptimizer> CreateGraphOptimizer(const std::string& type) {
    if (type == "miao") {
        return std::make_unique<MiaoOptimizer>();
    }
    if (type == "gtsam") {
        return std::make_unique<GtsamOptimizer>();
    }
    LOG(ERROR) << "Unsupported graph optimizer type '" << type
               << "'. Use 'miao' or 'gtsam'.";
    return nullptr;
}

}  // namespace lightning
