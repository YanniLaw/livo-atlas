/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIVO_ATLAS_FRONTEND_VISION_FEATURE_H_
#define LIVO_ATLAS_FRONTEND_VISION_FEATURE_H_

#include <sophus/se3.h>

#include <opencv2/core/mat.hpp>

#include "livo_atlas/mapping/visual_point.h"

namespace livo_atlas {

// A salient image region that is tracked across frames.
struct Feature {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  enum FeatureType { CORNER, EDGELET };
  int frame_id;       //!< Frame that supplied this observation.
  FeatureType type_;  //!< Type can be corner or edgelet.
  cv::Mat img_;       //!< Image associated with the patch feature
  Vector2d px_;       //!< Coordinates in pixels on pyramid level 0.
  Vector3d f_;        //!< Unit-bearing vector of the patch feature.
  int level_;  //!< Image pyramid level where patch feature was extracted.
  VisualPoint
      *point_;  //!< Pointer to 3D point which corresponds to the patch feature.
  Vector2d grad_;  //!< Dominant gradient direction for edglets, normalized.
  Sophus::SE3
      T_f_w_;     //!< Pose of the frame where the patch feature was extracted.
  float *patch_;  //!< Pointer to the image patch data.
  float score_;   //!< Score of the patch feature.
  float mean_;    //!< Mean intensity of the image patch feature, used for
                  //!< normalization.
  double inv_expo_time_;  //!< Inverse exposure time of the image where the
                          //!< patch feature was extracted.

  Feature(VisualPoint *landmark, float *owned_patch, const Vector2d &pixel,
          const Vector3d &bearing, const Sophus::SE3 &camera_from_world,
          int pyramid_level)
      : type_(CORNER),
        px_(pixel),
        f_(bearing),
        T_f_w_(camera_from_world),
        mean_(0),
        score_(0),
        level_(pyramid_level),
        patch_(owned_patch),
        point_(landmark) {}

  inline Vector3d CameraPositionInWorld() const {
    return T_f_w_.inverse().translation();
  }

  ~Feature() {
    delete[] patch_;
  }
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_FRONTEND_VISION_FEATURE_H_
