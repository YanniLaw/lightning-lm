//
// Created by xiang on 23-2-7.
//

#include "tiled_map_chunk.h"

#include <pcl/io/pcd_io.h>

namespace lightning {

void MapChunk::AddPoint(const PointType& pt) {
    if (cloud_ == nullptr) {
        cloud_.reset(new PointCloudType);
        cloud_->reserve(50000);
    }
    cloud_->push_back(pt);
}

bool MapChunk::LoadCloud() {
    if (cloud_ == nullptr) {
        cloud_.reset(new PointCloudType);
    }
    const bool success = pcl::io::loadPCDFile(filename_, *cloud_) == 0 && !cloud_->empty();
    // A fresh dynamic tile stays resident and can accumulate new points.
    loaded_ = true;
    return success;
}

void MapChunk::Unload() {
    cloud_ = nullptr;
    loaded_ = false;
}

}  // namespace lightning
