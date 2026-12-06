#ifndef GPU_H
#include "BasicHeaders.h"
namespace Gpu {
    struct GpuInfo {
        uint32_t platform_count = 0;
        uint32_t device_count = 0;
        uint32_t max_compute_units = 0;
        size_t max_work_group_size = 0;
        std::string device_name;
        bool ok = false;
        GpuInfo() = default;
    };
    static void QueryOpenCL(GpuInfo& out) {
        out = GpuInfo();
#if defined(OPENCL_INCLUDED)
        cl_uint np = 0;
        if (clGetPlatformIDs(0, nullptr, &np) != CL_SUCCESS || np == 0) return;
        out.platform_count = np;
        std::vector<cl_platform_id> plats(np);
        if (clGetPlatformIDs(np, plats.data(), nullptr) != CL_SUCCESS) return;
        cl_uint nd = 0;
        if (clGetDeviceIDs(plats[0], CL_DEVICE_TYPE_ALL, 0, nullptr, &nd) != CL_SUCCESS || nd == 0) return;
        out.device_count = nd;
        std::vector<cl_device_id> devs(nd);
        if (clGetDeviceIDs(plats[0], CL_DEVICE_TYPE_ALL, nd, devs.data(), nullptr) != CL_SUCCESS) return;
        cl_uint cu = 0;
        clGetDeviceInfo(devs[0], CL_DEVICE_MAX_COMPUTE_UNITS, sizeof(cu), &cu, nullptr);
        out.max_compute_units = cu;
        size_t wg = 0;
        clGetDeviceInfo(devs[0], CL_DEVICE_MAX_WORK_GROUP_SIZE, sizeof(wg), &wg, nullptr);
        out.max_work_group_size = wg;
        char name[256] = { 0 };
        clGetDeviceInfo(devs[0], CL_DEVICE_NAME, sizeof(name), name, nullptr);
        out.device_name = name;
        out.ok = true;
#else
        (void)out;
#endif
    }
}
#define GPU_H
#endif