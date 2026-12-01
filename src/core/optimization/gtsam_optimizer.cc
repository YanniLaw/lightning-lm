// Copyright 2026

#include "core/optimization/gtsam_optimizer.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>

#include <Eigen/Cholesky>
#include <boost/make_shared.hpp>
#include <glog/logging.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/ISAM2UpdateParams.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearEquality.h>

#include "core/optimization/gtsam_factors.h"

namespace lightning {
namespace {

constexpr double kIsam2RelinearizationThreshold = 1e-4;
constexpr int kMaxIsam2Updates = 6;

gtsam::Pose3 ToGtsamPose(const SE3& pose) {
  return gtsam::Pose3(gtsam::Rot3(pose.rotationMatrix()), pose.translation());
}

}  // namespace

GtsamOptimizer::GtsamOptimizer() {
  if (kSolverType == SolverType::kIsam2) {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = kIsam2RelinearizationThreshold;
    isam2_ = std::make_unique<gtsam::ISAM2>(params);
  }
  LOG(INFO) << "GTSAM pose graph solver: " << (isam2_ ? "iSAM2" : "LM");
}

GtsamOptimizer::~GtsamOptimizer() = default;

bool GtsamOptimizer::HasNode(gtsam::Key key) const {
  return initial_poses_.exists(key) || (isam2_ && isam2_->valueExists(key));
}

bool GtsamOptimizer::AddNode(const GraphNode& node) {
  if (failed_ || node.fixed || !node.pose.matrix().allFinite() ||
      HasNode(node.id)) {
    LOG(ERROR) << "GTSAM cannot add pose graph node: " << node.id;
    return false;
  }

  const gtsam::Pose3 pose = ToGtsamPose(node.pose);
  // 添加首帧约束，确保图优化有一个固定的参考系
  if (initial_poses_.empty() &&
      (!isam2_ || isam2_->getLinearizationPoint().empty())) {
    factor_graph_.emplace_shared<gtsam::NonlinearEquality<gtsam::Pose3>>(
        node.id, pose);
  }
  initial_poses_.insert(node.id, pose);
  return true;
}

bool GtsamOptimizer::AddRelativeConstraint(
    const RelativeConstraint& constraint) {
  if (failed_ || constraint.id == 0 || constraint_ids_.count(constraint.id) ||
      constraint.from_id == constraint.to_id || !HasNode(constraint.from_id) ||
      !HasNode(constraint.to_id) || !constraint.measurement.matrix().allFinite() ||
      !constraint.information.allFinite() ||
      !constraint.information.isApprox(constraint.information.transpose())) {
    LOG(ERROR) << "GTSAM cannot add relative constraint: " << constraint.id;
    return false;
  }

  const double delta = constraint.robust_delta;
  const double squared_threshold = delta * delta;
  if (constraint.is_loop &&
      (!(delta > 0.0) || !std::isfinite(squared_threshold))) {
    LOG(ERROR) << "GTSAM loop constraint has invalid delta: " << constraint.id;
    return false;
  }
  const Mat6d& information = constraint.information;
  gtsam::SharedNoiseModel noise;
  if (information.isDiagonal(0.0)) {
    const Vec6d precisions = information.diagonal();
    if ((precisions.array() > 0.0).all()) {
      noise = gtsam::noiseModel::Diagonal::Precisions(precisions,
                                                     /*smart=*/false);
    }
  } else {
    const Eigen::LLT<Mat6d> factorization(information);
    if (factorization.info() == Eigen::Success) {
      const Mat6d sqrt_information = factorization.matrixU();
      noise = gtsam::noiseModel::Gaussian::SqrtInformation(sqrt_information,
                                                          /*smart=*/false);
    }
  }
  if (!noise) {
    LOG(ERROR) << "GTSAM constraint information is not positive definite: "
               << constraint.id;
    return false;
  }
  if (constraint.is_loop) {
    noise = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Cauchy::Create(delta), noise);
  }
  const auto factor = boost::make_shared<GtsamRelativePoseFactor>(
      constraint.from_id, constraint.to_id, ToGtsamPose(constraint.measurement),
      noise);
  if (constraint.is_loop) {
    loop_factors_.push_back(
        {factor, factor_graph_.size(), squared_threshold, {constraint.id}});
  }
  factor_graph_.push_back(factor);
  constraint_ids_.insert(constraint.id);
  return true;
}

bool GtsamOptimizer::AddHeightConstraint(const HeightConstraint& constraint) {
  if (failed_ || constraint.id == 0 || constraint_ids_.count(constraint.id) ||
      !HasNode(constraint.node_id) || !std::isfinite(constraint.height) ||
      !std::isfinite(constraint.information) || constraint.information <= 0.0) {
    LOG(ERROR) << "GTSAM cannot add height constraint: " << constraint.id;
    return false;
  }

  factor_graph_.emplace_shared<GtsamHeightFactor>(
      constraint.node_id, constraint.height,
      gtsam::noiseModel::Isotropic::Precision(1, constraint.information));
  constraint_ids_.insert(constraint.id);
  return true;
}

gtsam::Values GtsamOptimizer::Solve(
    int max_iterations, const gtsam::FactorIndices& remove_indices,
    Isam2UpdateStats& update_stats) {
  if (!isam2_) {
    for (std::size_t index : remove_indices) {
      factor_graph_.remove(index);
    }
    gtsam::LevenbergMarquardtParams params;
    params.setMaxIterations(max_iterations);
    return gtsam::LevenbergMarquardtOptimizer(factor_graph_, initial_poses_,
                                             params)
        .optimize();
  }

  if (!factor_graph_.empty() || !remove_indices.empty()) {
    const bool has_active_loop =
        std::any_of(loop_factors_.begin(), loop_factors_.end(),
                    [](const LoopFactor& loop) { return !loop.state.is_outlier; });
    const bool refine = has_active_loop || !remove_indices.empty();
    const int max_updates = std::min(max_iterations, kMaxIsam2Updates);
    gtsam::ISAM2UpdateParams update_params;
    update_params.removeFactorIndices = remove_indices;
    update_params.force_relinearize = refine;
    const auto update =
        isam2_->update(factor_graph_, initial_poses_, update_params);
    ++update_stats.updates;
    update_stats.limit_reached = update_stats.limit_reached || max_updates == 1;
    for (std::size_t i = first_pending_loop_; i < loop_factors_.size(); ++i) {
      auto& loop = loop_factors_[i];
      loop.index = update.newFactorsIndices.at(loop.index);
    }
    first_pending_loop_ = loop_factors_.size();
    factor_graph_.resize(0);
    initial_poses_.clear();

    // Recompute robust weights at the updated poses before testing or
    // publishing a loop. An initial linear step can leave its chi squared high.
    if (refine) {
      update_params.removeFactorIndices.clear();
      for (int iteration = 1; iteration < max_updates; ++iteration) {
        // Use the full delta for the relinearization check. The default
        // partial back-substitution uses a coarser threshold.
        auto estimates = isam2_->calculateBestEstimate();
        const auto refinement = isam2_->update({}, {}, update_params);
        ++update_stats.updates;
        update_stats.limit_reached =
            update_stats.limit_reached || iteration + 1 == max_updates;
        if (refinement.variablesRelinearized == 0) {
          return estimates;
        }
      }
    }
  }
  return isam2_->calculateBestEstimate();
}

gtsam::FactorIndices GtsamOptimizer::MarkLoopOutliers(
    const gtsam::Values& estimates) {
  gtsam::FactorIndices outlier_indices;
  for (auto& loop : loop_factors_) {
    if (loop.state.is_outlier) {
      continue;
    }

    // This is e.transpose() * information * e before Cauchy reweighting.
    loop.state.chi2 =
        loop.factor->unweightedWhitenedError(estimates).squaredNorm();
    const bool invalid_chi2 = !std::isfinite(loop.state.chi2);
    if (invalid_chi2 || loop.state.chi2 > loop.squared_threshold) {
      const auto& keys = loop.factor->keys();
      const auto severity =
          invalid_chi2 ? google::GLOG_WARNING : google::GLOG_INFO;
      LOG_AT_LEVEL(severity)
          << "GTSAM rejected loop " << loop.state.id << " (" << keys[0] << " -> "
          << keys[1] << ") with "
          << (invalid_chi2 ? "non-finite chi2 " : "chi2 ") << loop.state.chi2
          << ", threshold " << loop.squared_threshold;
      outlier_indices.push_back(loop.index);
      loop.state.is_outlier = true;
      loop.factor.reset();
    }
  }
  return outlier_indices;
}

OptimizationResult GtsamOptimizer::Optimize(int max_iterations) {
  if (failed_ || max_iterations <= 0 ||
      (initial_poses_.empty() &&
       (!isam2_ || isam2_->getLinearizationPoint().empty()))) {
    return {};
  }

  try {
    gtsam::Values estimates;
    gtsam::FactorIndices outlier_indices;
    Isam2UpdateStats update_stats;
    do {
      estimates = Solve(max_iterations, outlier_indices, update_stats);
      for (const auto& item : estimates) {
        const auto& pose = item.value.cast<gtsam::Pose3>();
        if (!pose.translation().allFinite() ||
            !pose.rotation().matrix().allFinite()) {
          throw std::runtime_error("non-finite pose for node " +
                                   std::to_string(item.key));
        }
      }
      outlier_indices = MarkLoopOutliers(estimates);
    } while (!outlier_indices.empty());

    OptimizationResult result;
    result.nodes.reserve(estimates.size());
    for (const auto& item : estimates) {
      const auto& pose = item.value.cast<gtsam::Pose3>();
      result.nodes.push_back(
          {item.key, SE3(pose.rotation().toQuaternion(), pose.translation())});
    }
    result.loops.reserve(loop_factors_.size());
    for (const auto& loop : loop_factors_) {
      result.loops.push_back(loop.state);
    }
    if (isam2_) {
      VLOG(1) << "iSAM2 batch used " << update_stats.updates
              << " updates, per-solve limit reached "
              << (update_stats.limit_reached ? "yes" : "no");
    } else {
      initial_poses_.swap(estimates);
    }
    result.usable = true;
    return result;
  } catch (const std::exception& error) {
    // A failed iSAM2 update can leave its state partially updated.
    failed_ = true;
    LOG(ERROR) << "GTSAM pose graph optimization failed: " << error.what();
    return {};
  }
}

}  // namespace lightning
