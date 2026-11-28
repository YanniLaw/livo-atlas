#ifndef LIVO_ATLAS_SRC_GAUSSIAN_FREE_CAMERA_PROTOCOL_H_
#define LIVO_ATLAS_SRC_GAUSSIAN_FREE_CAMERA_PROTOCOL_H_

#include <string>

#include "gaussian/wire_protocol.h"
#include "livo_atlas/gaussian/gaussian_free_camera.h"

namespace livo_atlas {

std::vector<GaussianFreeCameraSource> CollectFreeCameraSources(
    const GaussianMapSnapshot& map, const PoseSnapshot& poses);

GaussianMessage EncodeFreeCameraRequest(
    const std::string& session_id, std::uint64_t job_id,
    const GaussianFreeCameraRequest& camera, std::uint64_t map_sequence,
    std::uint64_t pose_version,
    const std::vector<GaussianFreeCameraSource>& sources);

// The framing reader has validated the reply shape. This also checks its echo
// and that the chosen sources and count belong to the request.
GaussianFreeCameraResult DecodeFreeCameraReply(
    GaussianMessage response, const std::string& session_id,
    std::uint64_t job_id, const GaussianFreeCameraRequest& camera,
    std::uint64_t map_sequence, std::uint64_t pose_version,
    const std::vector<GaussianFreeCameraSource>& sources, std::string* error);

bool IsCurrentFreeCameraReply(const GaussianFreeCameraResult& result,
                              std::uint64_t map_sequence,
                              const PoseFrontier& frontier,
                              std::uint64_t last_accepted_id) noexcept;

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_SRC_GAUSSIAN_FREE_CAMERA_PROTOCOL_H_
