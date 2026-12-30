#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <thread>
#include "livox_lidar_api.h"

static std::atomic<bool> g_sent{false};
static std::atomic<bool> g_done{false};

void RebootCb(livox_status status, uint32_t handle, LivoxLidarRebootResponse* resp, void*) {
    std::printf("RebootCb status=%d handle=%u ret_code=%d\n",
                (int)status, handle, resp ? (int)resp->ret_code : -1);
    std::fflush(stdout);
    g_done = true;
}

void InfoChangeCb(const uint32_t handle, const LivoxLidarInfo* info, void*) {
    if (!info || g_sent.exchange(true)) return;
    std::printf("Detected SN=%s ip=%s handle=%u, requesting reboot...\n",
                info->sn, info->lidar_ip, handle);
    std::fflush(stdout);
    LivoxLidarRequestReboot(handle, RebootCb, nullptr);
}

int main(int argc, char** argv) {
    const char* cfg = argc > 1 ? argv[1]
        : "/home/kanin/cod26/src/livox_ros_driver2/src/config/mid360_user_config.json";
    if (!LivoxLidarSdkInit(cfg)) {
        std::fprintf(stderr, "LivoxLidarSdkInit failed\n");
        return 1;
    }
    SetLivoxLidarInfoChangeCallback(InfoChangeCb, nullptr);
    for (int i = 0; i < 60 && !g_done.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    LivoxLidarSdkUninit();
    return g_done.load() ? 0 : 2;
}
