#pragma once

#include <cstddef>
#include <cmath>
#include <stdexcept>

#include <mrpt/slam/CRangeBearingKFSLAM2D.h>
#include <mrpt/obs/CActionCollection.h>
#include <mrpt/obs/CActionRobotMovement2D.h>
#include <mrpt/obs/CObservationBearingRange.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPosePDFGaussian.h>

namespace mrpt_ekf_slam_2d
{

// Compatibility layer for the MRPT 2D range-bearing EKF used by the live
// pipeline. In the installed MRPT, the transition is skipped while the state
// contains only the three vehicle components, even with valid odometry.
// Apply the vehicle-only Gaussian prediction in that phase, then hand the
// original measurement back to MRPT for augmentation and data association.
// Once at least one landmark exists, all updates are performed by MRPT itself.
// No simulated truth, artificial landmarks, or map/route-specific parameters.
class EKFInitialPrediction : public mrpt::slam::CRangeBearingKFSLAM2D
{
public:
  void processLiveActionObservation(
    mrpt::obs::CActionCollection::Ptr & actions,
    mrpt::obs::CSensoryFrame::Ptr & observations,
    const mrpt::obs::CObservationBearingRange & measurement)
  {
    if (m_xkk.size() < 3) {
      throw std::runtime_error("EKF state not initialized");
    }

    if (m_xkk.size() > 3) {
      // Retain MRPT's complete joint pose/landmark filter after augmentation.
      first_live_step_ = false;
      mrpt::slam::CRangeBearingKFSLAM2D::processActionObservation(actions, observations);
      return;
    }

    const auto motion = actions->getBestMovementEstimation();
    if (!motion || !motion->poseChange) {
      // The live wrapper requires odometry at the exact measurement stamp.
      // Never invent a displacement or consume missing odometry silently.
      throw std::runtime_error("EKF initial prediction requires a valid 2D odometry action");
    }

    mrpt::poses::CPosePDFGaussian increment;
    increment.copyFrom(*motion->poseChange);
    if (!std::isfinite(increment.mean.x()) || !std::isfinite(increment.mean.y()) ||
      !std::isfinite(increment.mean.phi()))
    {
      throw std::runtime_error("EKF initial prediction received non-finite odometry");
    }
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        if (!std::isfinite(increment.cov(i, j))) {
          throw std::runtime_error("EKF initial prediction received non-finite covariance");
        }
      }
    }
    // The first live action is only the odometry baseline (zero displacement)
    // in the wrapper. Keep the initial map origin fixed and avoid adding a
    // noise increment before the robot has received its first motion sample.
    const bool baseline = first_live_step_ &&
      increment.mean.x() == 0.0 && increment.mean.y() == 0.0 &&
      increment.mean.phi() == 0.0;
    first_live_step_ = false;
    if (!baseline) {
      mrpt::poses::CPosePDFGaussian prior;
      prior.mean = mrpt::poses::CPose2D(m_xkk[0], m_xkk[1], m_xkk[2]);
      for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
          prior.cov(i, j) = m_pkk(i, j);
        }
      }
      // MRPT's Gaussian SE(2) composition applies both Jacobians:
      // P' = F P F^T + G Q G^T, with Q from the SAME odometry action
      // / motion model used by the native filter (not a tuned covariance).
      prior += increment;
      m_xkk[0] = prior.mean.x();
      m_xkk[1] = prior.mean.y();
      m_xkk[2] = prior.mean.phi();
      for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
          m_pkk(i, j) = prior.cov(i, j);
        }
      }
    }

    if (measurement.sensedData.empty()) {
      // Pure prediction: the full state still consists only of robot pose.
      // Do not ask MRPT to process an empty observation in its skipped phase.
      return;
    }

    // The first real range/bearing observation must be inserted using the
    // already predicted pose AND covariance. Hand it to native MRPT with a
    // zero deterministic action, so the motion is neither lost nor counted
    // twice and no extra process noise is introduced at this timestamp.
    using mrpt::obs::CActionRobotMovement2D;
    CActionRobotMovement2D no_motion;
    CActionRobotMovement2D::TMotionModelOptions zero;
    zero.modelSelection = CActionRobotMovement2D::mmGaussian;
    zero.gaussianModel.a1 = 0.0;
    zero.gaussianModel.a2 = 0.0;
    zero.gaussianModel.a3 = 0.0;
    zero.gaussianModel.a4 = 0.0;
    zero.gaussianModel.minStdXY = 0.0;
    zero.gaussianModel.minStdPHI = 0.0;
    no_motion.timestamp = motion->timestamp;
    no_motion.computeFromOdometry(mrpt::poses::CPose2D(0, 0, 0), zero);
    auto correction_only = mrpt::obs::CActionCollection::Create();
    correction_only->insert(no_motion);
    mrpt::slam::CRangeBearingKFSLAM2D::processActionObservation(
      correction_only, observations);
  }

private:
  bool first_live_step_{true};
};

}  // namespace mrpt_ekf_slam_2d
