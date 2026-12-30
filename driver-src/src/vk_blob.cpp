#include "vk_blob.h"
#include "blob_scan_spv.h"
#include "cam_timing.h"

#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>

#include <windows.h>

#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

namespace {

constexpr int kW = 640;
constexpr int kH = 480;
constexpr int kMaxBlobs = 8192;
constexpr int kMaxCores = 8192;
constexpr int kBindings = 18;
constexpr int kCounterBytes = 32;

std::mutex g_mu;
bool g_tried = false;
bool g_ok = false;
HMODULE g_mod = nullptr;

PFN_vkGetInstanceProcAddr gipa = nullptr;
#define VKFN(name) PFN_##name name = nullptr
VKFN(vkCreateInstance);
VKFN(vkDestroyInstance);
VKFN(vkEnumeratePhysicalDevices);
VKFN(vkGetPhysicalDeviceProperties);
VKFN(vkGetPhysicalDeviceQueueFamilyProperties);
VKFN(vkGetPhysicalDeviceMemoryProperties);
VKFN(vkCreateDevice);
VKFN(vkDestroyDevice);
VKFN(vkGetDeviceQueue);
VKFN(vkCreateBuffer);
VKFN(vkDestroyBuffer);
VKFN(vkGetBufferMemoryRequirements);
VKFN(vkAllocateMemory);
VKFN(vkFreeMemory);
VKFN(vkBindBufferMemory);
VKFN(vkMapMemory);
VKFN(vkUnmapMemory);
VKFN(vkCreateShaderModule);
VKFN(vkDestroyShaderModule);
VKFN(vkCreateDescriptorSetLayout);
VKFN(vkDestroyDescriptorSetLayout);
VKFN(vkCreatePipelineLayout);
VKFN(vkDestroyPipelineLayout);
VKFN(vkCreateComputePipelines);
VKFN(vkDestroyPipeline);
VKFN(vkCreateDescriptorPool);
VKFN(vkDestroyDescriptorPool);
VKFN(vkAllocateDescriptorSets);
VKFN(vkUpdateDescriptorSets);
VKFN(vkCreateCommandPool);
VKFN(vkDestroyCommandPool);
VKFN(vkAllocateCommandBuffers);
VKFN(vkBeginCommandBuffer);
VKFN(vkEndCommandBuffer);
VKFN(vkCmdBindPipeline);
VKFN(vkCmdBindDescriptorSets);
VKFN(vkCmdPushConstants);
VKFN(vkCmdDispatch);
VKFN(vkCmdDispatchIndirect);
VKFN(vkCmdPipelineBarrier);
VKFN(vkCmdCopyBuffer);
VKFN(vkCmdFillBuffer);
VKFN(vkQueueSubmit);
VKFN(vkCreateFence);
VKFN(vkDestroyFence);
VKFN(vkWaitForFences);
VKFN(vkResetFences);
VKFN(vkResetCommandBuffer);
VKFN(vkGetDeviceProcAddr);
#undef VKFN

VkInstance g_inst = VK_NULL_HANDLE;
VkPhysicalDevice g_phys = VK_NULL_HANDLE;
VkDevice g_dev = VK_NULL_HANDLE;
VkQueue g_queue = VK_NULL_HANDLE;
uint32_t g_qfam = 0;
VkPhysicalDeviceMemoryProperties g_mem{};
VkCommandPool g_pool = VK_NULL_HANDLE;
VkCommandBuffer g_cmd = VK_NULL_HANDLE;
VkFence g_fence = VK_NULL_HANDLE;
VkDescriptorSetLayout g_dsl = VK_NULL_HANDLE;
VkPipelineLayout g_plo = VK_NULL_HANDLE;
VkPipeline g_pipe = VK_NULL_HANDLE;
VkDescriptorPool g_dpool = VK_NULL_HANDLE;
VkDescriptorSet g_dset = VK_NULL_HANDLE;
VkShaderModule g_shader = VK_NULL_HANDLE;

struct Buf {
	VkBuffer buf = VK_NULL_HANDLE;
	VkDeviceMemory mem = VK_NULL_HANDLE;
	VkDeviceSize size = 0;
	void *map = nullptr;
};

Buf g_stage, g_pix, g_labels, g_n, g_peak, g_sw, g_sx, g_sy, g_blobs, g_counters;
Buf g_core_labels, g_core_n, g_core_sw, g_core_sx, g_core_sy, g_cores;
Buf g_bright, g_core_idx, g_indirect;
int g_cams_cap = 0;

uint32_t FindMem(uint32_t bits, VkMemoryPropertyFlags flags)
{
	for (uint32_t i = 0; i < g_mem.memoryTypeCount; i++) {
		if ((bits & (1u << i)) && (g_mem.memoryTypes[i].propertyFlags & flags) == flags) return i;
	}
	return UINT32_MAX;
}

bool MakeBuf(Buf &b, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags flags, bool map)
{
	VkBufferCreateInfo bi{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
	bi.size = size;
	bi.usage = usage;
	bi.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	if (vkCreateBuffer(g_dev, &bi, nullptr, &b.buf) != VK_SUCCESS) return false;
	VkMemoryRequirements req{};
	vkGetBufferMemoryRequirements(g_dev, b.buf, &req);
	uint32_t mt = FindMem(req.memoryTypeBits, flags);
	if (mt == UINT32_MAX) return false;
	VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
	ai.allocationSize = req.size;
	ai.memoryTypeIndex = mt;
	if (vkAllocateMemory(g_dev, &ai, nullptr, &b.mem) != VK_SUCCESS) return false;
	if (vkBindBufferMemory(g_dev, b.buf, b.mem, 0) != VK_SUCCESS) return false;
	b.size = size;
	if (map && vkMapMemory(g_dev, b.mem, 0, size, 0, &b.map) != VK_SUCCESS) return false;
	return true;
}

void DropBuf(Buf &b)
{
	if (b.map) vkUnmapMemory(g_dev, b.mem);
	if (b.buf) vkDestroyBuffer(g_dev, b.buf, nullptr);
	if (b.mem) vkFreeMemory(g_dev, b.mem, nullptr);
	b = {};
}

bool LoadFns()
{
	g_mod = LoadLibraryA("vulkan-1.dll");
	if (!g_mod) return false;
	gipa = (PFN_vkGetInstanceProcAddr)GetProcAddress(g_mod, "vkGetInstanceProcAddr");
	if (!gipa) return false;
	vkCreateInstance = (PFN_vkCreateInstance)gipa(nullptr, "vkCreateInstance");
	return vkCreateInstance != nullptr;
}

#define LOADI(name) name = (PFN_##name)gipa(g_inst, #name); if (!name) return false
#define LOADD(name) name = (PFN_##name)vkGetDeviceProcAddr(g_dev, #name); if (!name) return false

bool InitVulkan()
{
	if (!LoadFns()) return false;
	VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
	app.pApplicationName = "deoculus-blobs";
	app.apiVersion = VK_API_VERSION_1_0;
	VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
	ici.pApplicationInfo = &app;
	if (vkCreateInstance(&ici, nullptr, &g_inst) != VK_SUCCESS) return false;
	LOADI(vkDestroyInstance);
	LOADI(vkEnumeratePhysicalDevices);
	LOADI(vkGetPhysicalDeviceProperties);
	LOADI(vkGetPhysicalDeviceQueueFamilyProperties);
	LOADI(vkGetPhysicalDeviceMemoryProperties);
	LOADI(vkCreateDevice);
	LOADI(vkGetDeviceProcAddr);

	uint32_t n = 0;
	vkEnumeratePhysicalDevices(g_inst, &n, nullptr);
	if (!n) return false;
	std::vector<VkPhysicalDevice> devs(n);
	vkEnumeratePhysicalDevices(g_inst, &n, devs.data());
	int best = -1;
	for (uint32_t i = 0; i < n; i++) {
		VkPhysicalDeviceProperties p{};
		vkGetPhysicalDeviceProperties(devs[i], &p);
		uint32_t qn = 0;
		vkGetPhysicalDeviceQueueFamilyProperties(devs[i], &qn, nullptr);
		std::vector<VkQueueFamilyProperties> qs(qn);
		vkGetPhysicalDeviceQueueFamilyProperties(devs[i], &qn, qs.data());
		int q = -1, q_any = -1;
		for (uint32_t k = 0; k < qn; k++) {
			if (!(qs[k].queueFlags & VK_QUEUE_COMPUTE_BIT)) continue;
			if (q_any < 0) q_any = (int)k;
			// Compute-only family: queue 0 is the controller blob scan (Task Manager Compute 0).
			if (!(qs[k].queueFlags & VK_QUEUE_GRAPHICS_BIT)) { q = (int)k; break; }
		}
		if (q < 0) q = q_any;
		if (q < 0) continue;
		int score = p.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 2 : 1;
		if (score > best) {
			best = score;
			g_phys = devs[i];
			g_qfam = (uint32_t)q;
		}
	}
	if (!g_phys) return false;
	vkGetPhysicalDeviceMemoryProperties(g_phys, &g_mem);

	float prio = 1.f;
	VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
	qci.queueFamilyIndex = g_qfam;
	qci.queueCount = 1;
	qci.pQueuePriorities = &prio;
	VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
	dci.queueCreateInfoCount = 1;
	dci.pQueueCreateInfos = &qci;
	if (vkCreateDevice(g_phys, &dci, nullptr, &g_dev) != VK_SUCCESS) return false;
	LOADD(vkDestroyDevice);
	LOADD(vkGetDeviceQueue);
	LOADD(vkCreateBuffer);
	LOADD(vkDestroyBuffer);
	LOADD(vkGetBufferMemoryRequirements);
	LOADD(vkAllocateMemory);
	LOADD(vkFreeMemory);
	LOADD(vkBindBufferMemory);
	LOADD(vkMapMemory);
	LOADD(vkUnmapMemory);
	LOADD(vkCreateShaderModule);
	LOADD(vkDestroyShaderModule);
	LOADD(vkCreateDescriptorSetLayout);
	LOADD(vkDestroyDescriptorSetLayout);
	LOADD(vkCreatePipelineLayout);
	LOADD(vkDestroyPipelineLayout);
	LOADD(vkCreateComputePipelines);
	LOADD(vkDestroyPipeline);
	LOADD(vkCreateDescriptorPool);
	LOADD(vkDestroyDescriptorPool);
	LOADD(vkAllocateDescriptorSets);
	LOADD(vkUpdateDescriptorSets);
	LOADD(vkCreateCommandPool);
	LOADD(vkDestroyCommandPool);
	LOADD(vkAllocateCommandBuffers);
	LOADD(vkBeginCommandBuffer);
	LOADD(vkEndCommandBuffer);
	LOADD(vkCmdBindPipeline);
	LOADD(vkCmdBindDescriptorSets);
	LOADD(vkCmdPushConstants);
	LOADD(vkCmdDispatch);
	LOADD(vkCmdDispatchIndirect);
	LOADD(vkCmdPipelineBarrier);
	LOADD(vkCmdCopyBuffer);
	LOADD(vkCmdFillBuffer);
	LOADD(vkQueueSubmit);
	LOADD(vkCreateFence);
	LOADD(vkDestroyFence);
	LOADD(vkWaitForFences);
	LOADD(vkResetFences);
	LOADD(vkResetCommandBuffer);
	vkGetDeviceQueue(g_dev, g_qfam, 0, &g_queue);

	VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
	sm.codeSize = kBlobScanSpv_words * 4;
	sm.pCode = kBlobScanSpv;
	if (vkCreateShaderModule(g_dev, &sm, nullptr, &g_shader) != VK_SUCCESS) return false;

	VkDescriptorSetLayoutBinding binds[kBindings]{};
	for (uint32_t i = 0; i < kBindings; i++) {
		binds[i].binding = i;
		binds[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		binds[i].descriptorCount = 1;
		binds[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
	}
	VkDescriptorSetLayoutCreateInfo dl{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
	dl.bindingCount = kBindings;
	dl.pBindings = binds;
	if (vkCreateDescriptorSetLayout(g_dev, &dl, nullptr, &g_dsl) != VK_SUCCESS) return false;
	VkPushConstantRange pcr{VK_SHADER_STAGE_COMPUTE_BIT, 0, 32};
	VkPipelineLayoutCreateInfo pl{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
	pl.setLayoutCount = 1;
	pl.pSetLayouts = &g_dsl;
	pl.pushConstantRangeCount = 1;
	pl.pPushConstantRanges = &pcr;
	if (vkCreatePipelineLayout(g_dev, &pl, nullptr, &g_plo) != VK_SUCCESS) return false;
	VkComputePipelineCreateInfo cp{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
	cp.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	cp.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
	cp.stage.module = g_shader;
	cp.stage.pName = "main";
	cp.layout = g_plo;
	if (vkCreateComputePipelines(g_dev, VK_NULL_HANDLE, 1, &cp, nullptr, &g_pipe) != VK_SUCCESS) return false;

	VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kBindings};
	VkDescriptorPoolCreateInfo dp{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
	dp.maxSets = 1;
	dp.poolSizeCount = 1;
	dp.pPoolSizes = &ps;
	if (vkCreateDescriptorPool(g_dev, &dp, nullptr, &g_dpool) != VK_SUCCESS) return false;
	VkDescriptorSetAllocateInfo da{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
	da.descriptorPool = g_dpool;
	da.descriptorSetCount = 1;
	da.pSetLayouts = &g_dsl;
	if (vkAllocateDescriptorSets(g_dev, &da, &g_dset) != VK_SUCCESS) return false;

	VkCommandPoolCreateInfo cpi{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
	cpi.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
	cpi.queueFamilyIndex = g_qfam;
	if (vkCreateCommandPool(g_dev, &cpi, nullptr, &g_pool) != VK_SUCCESS) return false;
	VkCommandBufferAllocateInfo ca{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
	ca.commandPool = g_pool;
	ca.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
	ca.commandBufferCount = 1;
	if (vkAllocateCommandBuffers(g_dev, &ca, &g_cmd) != VK_SUCCESS) return false;
	VkFenceCreateInfo fi{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
	if (vkCreateFence(g_dev, &fi, nullptr, &g_fence) != VK_SUCCESS) return false;
	return true;
}

bool EnsureCams(int cams)
{
	if (cams <= g_cams_cap && g_pix.buf) return true;
	DropBuf(g_stage); DropBuf(g_pix); DropBuf(g_labels); DropBuf(g_n); DropBuf(g_peak);
	DropBuf(g_sw); DropBuf(g_sx); DropBuf(g_sy); DropBuf(g_blobs); DropBuf(g_counters);
	DropBuf(g_core_labels); DropBuf(g_core_n); DropBuf(g_core_sw); DropBuf(g_core_sx); DropBuf(g_core_sy); DropBuf(g_cores);
	DropBuf(g_bright); DropBuf(g_core_idx); DropBuf(g_indirect);
	const VkDeviceSize pix = (VkDeviceSize)cams * kW * kH * 4;
	const VkDeviceSize lab = (VkDeviceSize)cams * kW * kH * 4;
	const VkDeviceSize stage = pix + lab * 5 + (VkDeviceSize)(kMaxBlobs + kMaxCores) * 8 * 4 + kCounterBytes;
	const auto dev = VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
	const auto host = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
	const auto use = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
	const auto cached = host | VK_MEMORY_PROPERTY_HOST_CACHED_BIT;
	if (!MakeBuf(g_stage, stage, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, cached, true)) {
		DropBuf(g_stage);
		if (!MakeBuf(g_stage, stage, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, host, true))
			return false;
	}
	if (!MakeBuf(g_pix, pix, use, dev, false)) return false;
	if (!MakeBuf(g_labels, lab, use, dev, false)) return false;
	if (!MakeBuf(g_n, lab, use, dev, false)) return false;
	if (!MakeBuf(g_peak, lab, use, dev, false)) return false;
	if (!MakeBuf(g_sw, lab, use, dev, false)) return false;
	if (!MakeBuf(g_sx, lab, use, dev, false)) return false;
	if (!MakeBuf(g_sy, lab, use, dev, false)) return false;
	if (!MakeBuf(g_blobs, kMaxBlobs * 8 * 4, use, dev, false)) return false;
	if (!MakeBuf(g_counters, kCounterBytes, use, dev, false)) return false;
	if (!MakeBuf(g_core_labels, lab, use, dev, false)) return false;
	if (!MakeBuf(g_core_n, lab, use, dev, false)) return false;
	if (!MakeBuf(g_core_sw, lab, use, dev, false)) return false;
	if (!MakeBuf(g_core_sx, lab, use, dev, false)) return false;
	if (!MakeBuf(g_core_sy, lab, use, dev, false)) return false;
	if (!MakeBuf(g_cores, kMaxCores * 8 * 4, use, dev, false)) return false;
	if (!MakeBuf(g_bright, lab, use, dev, false)) return false;
	if (!MakeBuf(g_core_idx, lab, use, dev, false)) return false;
	if (!MakeBuf(g_indirect, 16, use | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT, dev, false)) return false;

	Buf *bufs[kBindings] = {&g_pix,     &g_labels, &g_n,       &g_peak,    &g_sw,      &g_sx,       &g_sy,     &g_blobs,
	                        &g_counters, &g_core_labels, &g_core_n, &g_core_sw, &g_core_sx, &g_core_sy, &g_cores,
	                        &g_bright, &g_core_idx, &g_indirect};
	VkDescriptorBufferInfo info[kBindings]{};
	VkWriteDescriptorSet wr[kBindings]{};
	for (int i = 0; i < kBindings; i++) {
		info[i].buffer = bufs[i]->buf;
		info[i].range = bufs[i]->size;
		wr[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		wr[i].dstSet = g_dset;
		wr[i].dstBinding = (uint32_t)i;
		wr[i].descriptorCount = 1;
		wr[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		wr[i].pBufferInfo = &info[i];
	}
	vkUpdateDescriptorSets(g_dev, kBindings, wr, 0, nullptr);
	g_cams_cap = cams;
	return true;
}

void Barrier()
{
	VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
	mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
	mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_READ_BIT;
	vkCmdPipelineBarrier(g_cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
	                     VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &mb, 0, nullptr, 0,
	                     nullptr);
}

void BarrierIndirect()
{
	VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
	mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
	mb.dstAccessMask = VK_ACCESS_INDIRECT_COMMAND_READ_BIT | VK_ACCESS_SHADER_READ_BIT;
	vkCmdPipelineBarrier(g_cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT, 0, 1, &mb, 0,
	                     nullptr, 0, nullptr);
}

struct Push {
	int width, height, cam, pass_id, grow, seed, cent_sub, max_blobs;
};

bool SubmitWait()
{
	if (vkEndCommandBuffer(g_cmd) != VK_SUCCESS) return false;
	VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
	si.commandBufferCount = 1;
	si.pCommandBuffers = &g_cmd;
	if (vkQueueSubmit(g_queue, 1, &si, g_fence) != VK_SUCCESS) return false;
	if (vkWaitForFences(g_dev, 1, &g_fence, VK_TRUE, 2000000000ull) != VK_SUCCESS) return false;
	vkResetFences(g_dev, 1, &g_fence);
	return true;
}

bool BeginCmd()
{
	vkResetCommandBuffer(g_cmd, 0);
	VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
	bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	return vkBeginCommandBuffer(g_cmd, &bi) == VK_SUCCESS;
}

void DispatchPass(const Push &pc, int cams)
{
	vkCmdPushConstants(g_cmd, g_plo, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc), &pc);
	vkCmdDispatch(g_cmd, (kW + 15) / 16, (kH + 15) / 16, (uint32_t)cams);
	Barrier();
}

void DispatchIndirectPass(const Push &pc)
{
	vkCmdPushConstants(g_cmd, g_plo, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc), &pc);
	vkCmdDispatchIndirect(g_cmd, g_indirect.buf, 0);
	Barrier();
}

void DispatchOne(const Push &pc)
{
	vkCmdPushConstants(g_cmd, g_plo, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc), &pc);
	vkCmdDispatch(g_cmd, 1, 1, 1);
	BarrierIndirect();
}

}  // namespace

bool VkFindBlobs(const uint32_t *packed, int cams, int grow, int seed, int cent_sub, std::vector<VkBlobHit> &hits,
                 std::vector<VkCoreHit> &cores)
{
	hits.clear();
	cores.clear();
	if (cams <= 0 || !packed) return false;
	std::lock_guard<std::mutex> lock(g_mu);
	if (!g_tried) {
		g_tried = true;
		g_ok = InitVulkan();
		std::fprintf(stderr, "[deoculus leds] vulkan blob scan %s, compute queue 0\n", g_ok ? "ready" : "unavailable");
	}
	if (!g_ok || !EnsureCams(cams)) return false;

	const size_t pix_n = (size_t)cams * kW * kH;
	const VkDeviceSize pix_bytes = pix_n * 4;
	const VkDeviceSize lab_bytes = pix_n * 4;
	const int64_t t_upload = CamNowUs();
	std::memcpy(g_stage.map, packed, (size_t)pix_bytes);
	uint8_t *stage = (uint8_t *)g_stage.map;
	std::memset(stage + pix_bytes, 0, (size_t)(lab_bytes * 5 + (kMaxBlobs + kMaxCores) * 32 + kCounterBytes));

	if (!BeginCmd()) {
		CamTimes().Add(kBlobUpload, CamNowUs() - t_upload);
		return false;
	}
	VkBufferCopy up{0, 0, pix_bytes};
	vkCmdCopyBuffer(g_cmd, g_stage.buf, g_pix.buf, 1, &up);
	// Stats start at zero. Filling them on the GPU avoids a host-memory copy that
	// held the device for about 10 ms and made the compositor repeat a frame.
	vkCmdFillBuffer(g_cmd, g_n.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_peak.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_sw.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_sx.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_sy.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_core_n.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_core_sw.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_core_sx.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_core_sy.buf, 0, lab_bytes, 0);
	vkCmdFillBuffer(g_cmd, g_counters.buf, 0, kCounterBytes, 0);
	Barrier();
	vkCmdBindPipeline(g_cmd, VK_PIPELINE_BIND_POINT_COMPUTE, g_pipe);
	vkCmdBindDescriptorSets(g_cmd, VK_PIPELINE_BIND_POINT_COMPUTE, g_plo, 0, 1, &g_dset, 0, nullptr);

	// Full-frame work is only the threshold and the core seed. Union, compress, and
	// stats run over the bright-pixel list, so the scan no longer holds the GPU
	// across a display frame.
	Push pc{kW, kH, 0, 0, grow, seed, cent_sub, kMaxBlobs};
	pc.pass_id = 0;
	DispatchPass(pc, cams);
	pc.pass_id = 10;
	DispatchOne(pc);
	for (int iter = 0; iter < 16; iter++) {
		pc.pass_id = 1;
		DispatchIndirectPass(pc);
		pc.pass_id = 2;
		DispatchIndirectPass(pc);
	}
	pc.pass_id = 3;
	DispatchIndirectPass(pc);
	pc.pass_id = 4;
	DispatchIndirectPass(pc);
	pc.pass_id = 5;
	DispatchPass(pc, cams);
	pc.pass_id = 11;
	DispatchOne(pc);
	for (int iter = 0; iter < 16; iter++) {
		pc.pass_id = 6;
		DispatchIndirectPass(pc);
		pc.pass_id = 7;
		DispatchIndirectPass(pc);
	}
	pc.pass_id = 8;
	DispatchIndirectPass(pc);
	pc.pass_id = 9;
	DispatchIndirectPass(pc);
	const VkDeviceSize blob_bytes = (VkDeviceSize)kMaxBlobs * 32;
	const VkDeviceSize core_bytes = (VkDeviceSize)kMaxCores * 32;
	VkBufferCopy dl_blob{0, 0, blob_bytes};
	vkCmdCopyBuffer(g_cmd, g_blobs.buf, g_stage.buf, 1, &dl_blob);
	VkBufferCopy dl_core{0, blob_bytes, core_bytes};
	vkCmdCopyBuffer(g_cmd, g_cores.buf, g_stage.buf, 1, &dl_core);
	VkBufferCopy dl_cnt{0, blob_bytes + core_bytes, kCounterBytes};
	vkCmdCopyBuffer(g_cmd, g_counters.buf, g_stage.buf, 1, &dl_cnt);
	CamTimes().Add(kBlobUpload, CamNowUs() - t_upload);
	const int64_t t_gpu = CamNowUs();
	if (!SubmitWait()) {
		CamTimes().Add(kBlobGpu, CamNowUs() - t_gpu);
		return false;
	}
	CamTimes().Add(kBlobGpu, CamNowUs() - t_gpu);

	const int64_t t_download = CamNowUs();
	const VkDeviceSize blob_bytes_host = (VkDeviceSize)kMaxBlobs * 32;
	const int *counts = (const int *)(stage + blob_bytes_host + (VkDeviceSize)kMaxCores * 32);
	int count = counts[0];
	int core_count = counts[2];
	if (count < 0 || count > kMaxBlobs || core_count < 0 || core_count > kMaxCores || counts[3] != 0) {
		CamTimes().Add(kBlobDownload, CamNowUs() - t_download);
		return false;
	}
	const int *words = (const int *)stage;
	hits.reserve((size_t)count);
	for (int i = 0; i < count; i++) {
		VkBlobHit h;
		h.cam = words[i * 8 + 0];
		h.label = words[i * 8 + 1];
		h.n = words[i * 8 + 2];
		h.peak = words[i * 8 + 3];
		h.sx = words[i * 8 + 4];
		h.sy = words[i * 8 + 5];
		h.sw = words[i * 8 + 6];
		hits.push_back(h);
	}
	const int *core_words = (const int *)(stage + blob_bytes_host);
	cores.reserve((size_t)core_count);
	for (int i = 0; i < core_count; i++) {
		VkCoreHit c;
		c.cam = core_words[i * 8 + 0];
		c.blob_label = core_words[i * 8 + 1];
		c.n = core_words[i * 8 + 2];
		c.sx = core_words[i * 8 + 3];
		c.sy = core_words[i * 8 + 4];
		c.sw = core_words[i * 8 + 5];
		cores.push_back(c);
	}
	CamTimes().Add(kBlobDownload, CamNowUs() - t_download);
	return true;
}
