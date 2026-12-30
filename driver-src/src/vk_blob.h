#pragma once
#include <cstdint>
#include <vector>

struct VkBlobHit {
	int cam = 0;
	int label = 0;
	int n = 0;
	int peak = 0;
	int sx = 0;
	int sy = 0;
	int sw = 0;
};

struct VkCoreHit {
	int cam = 0;
	int blob_label = 0;
	int n = 0;
	int sx = 0;
	int sy = 0;
	int sw = 0;
};

// packed is cams * 480 * 640 luminance values, one 640x480 crop per camera.
// cores holds the bright cores inside blobs large enough to split (n > 60 and peak >= 200).
// Returns false if Vulkan is unavailable.
bool VkFindBlobs(const uint32_t *packed, int cams, int grow, int seed, int cent_sub, std::vector<VkBlobHit> &hits,
                 std::vector<VkCoreHit> &cores);
