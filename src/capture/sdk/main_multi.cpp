#include <iostream>
#include <fstream>
#include <string>
#include <cstdlib>
#include <cstring>
#include <unistd.h>
#include <sys/wait.h>
#include <filesystem>
#include <future>
#include <chrono>
#include <thread>
#include <mutex>
#include <queue>
#include <set>
#include <vector>
#include <atomic>
#include <optional>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <sys/stat.h>
#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <camera/photography_settings.h>
#include <libusb-1.0/libusb.h>

namespace fs = std::filesystem;

static int _main(int argc, char* argv[]);  // forward declaration

// Multi-camera continuous mode: host-controlled alternating TakePhoto() loop.
//
// Supports 1-3 cameras. When N cameras are connected, shots are fired in
// round-robin order with interval/N spacing between consecutive shots.
// Each camera gets its own timer thread; the download queue is shared.
//
// Protocol (INSTA360_SESSION_DIR):
//   .sdk_ready / .sdk_capture_trigger / .sdk_capture_done / .sdk_capture_failed
//   .sdk_downloads_pending / .session_done
//   .sdk_camera_count (written at startup: number of active cameras)

static ins_camera::DeviceDiscovery g_discovery;
static std::mutex              g_log_mutex;

#define LOG_OUT(msg) do { std::unique_lock<std::mutex> _lk(g_log_mutex); std::cout << msg << std::endl; } while(0)
#define LOG_ERR(msg) do { std::unique_lock<std::mutex> _lk(g_log_mutex); std::cerr << msg << std::endl; } while(0)

static constexpr int MAX_CAMERAS = 3;

static double now_sec() {
    return static_cast<double>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count()) / 1e6;
}

static std::string sanitise(std::string s) {
    s.erase(std::remove_if(s.begin(), s.end(),
        [](unsigned char c) { return c < 0x20 || c == 0x7f; }), s.end());
    return s;
}

static void write_shutter_event(const std::string& session_dir, int index, double t, int cam_idx) {
    std::string safe_dir = sanitise(session_dir);
    fs::path base = fs::weakly_canonical(fs::path(safe_dir));
    char idx_buf[8];
    std::snprintf(idx_buf, sizeof(idx_buf), "%03d", index + 1);
    fs::path scan = fs::weakly_canonical(base / ("fusion_scan_" + std::string(idx_buf)));
    if (scan.string().rfind(base.string(), 0) != 0) return;
    fs::create_directories(scan);
    fs::path event = scan / ("capture_" + std::to_string(index) + ".shutter_event");
    if (event.string().rfind(base.string(), 0) != 0) return;
    std::ofstream se(event);
    se << std::fixed << std::setprecision(6) << t << " " << cam_idx;
}

static bool http_download(const std::string& url_base, const std::string& remote_path, const std::string& local_path) {
    std::string url = url_base;
    if (!url.empty() && url.back() == '/' && !remote_path.empty() && remote_path.front() == '/')
        url += remote_path.substr(1);
    else
        url += remote_path;

    pid_t pid = fork();
    if (pid < 0) { return false; }
    if (pid == 0) {
        const char* argv[] = {
            "curl", "-sf", "--max-time", "30", "--retry", "2", "--retry-delay", "5",
            "-o", local_path.c_str(),
            url.c_str(),
            nullptr
        };
        execvp("curl", const_cast<char* const*>(argv));
        _exit(127);
    }
    int status = 0;
    waitpid(pid, &status, 0);
    int ret = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    if (ret != 0) { std::remove(local_path.c_str()); return false; }
    struct stat st;
    if (stat(local_path.c_str(), &st) != 0 || st.st_size < 100000) {
        std::remove(local_path.c_str()); return false;
    }
    return true;
}

static bool open_session(ins_camera::Camera* cam) {
    auto f = std::async(std::launch::async, [cam]() {
        try { return cam->Open(); }
        catch (...) { return false; }
    });
    if (f.wait_for(std::chrono::seconds(20)) != std::future_status::ready) {
        LOG_ERR("Open() timed out");
        // Must call f.get() or let f go out of scope cleanly before returning.
        // Abandoning a std::future whose async thread is still running causes
        // std::terminate() when the future destructor fires.
        // Detach by moving into a thread that waits in the background.
        std::thread([f = std::move(f)]() mutable {
            try { f.get(); } catch (...) {}
        }).detach();
        return false;
    }
    try { return f.get(); }
    catch (...) { return false; }
}

// Cached settings parsed once from env vars, applied uniformly to all cameras.
struct CameraSettings {
    int exposure_mode = 2;
    int wb_mode = 2;
    int photo_size = -1;
    int ev_bias = 0;

    void load_from_env() {
        if (auto* v = std::getenv("INSTA360_EXPOSURE"))
            exposure_mode = std::atoi(v);
        if (auto* v = std::getenv("INSTA360_WB"))
            wb_mode = std::atoi(v);
        if (auto* v = std::getenv("INSTA360_PHOTO_SIZE_DEFAULT"))
            photo_size = std::atoi(v);
        if (auto* v = std::getenv("INSTA360_EV_BIAS"))
            ev_bias = std::atoi(v);
    }
};
static CameraSettings g_settings;

static bool apply_camera_settings(ins_camera::Camera* cam, int cam_idx, int per_cam_photo_size = -1, int per_cam_sub_mode = 0, int per_cam_photo_size_hdr = -1, int per_cam_ev_bias_hdr = 0) {
    bool ok = true;

    // Exposure
    if (g_settings.exposure_mode != 0) {
        auto exp = std::make_shared<ins_camera::ExposureSettings>();
        auto mode = (g_settings.exposure_mode == 4)
            ? ins_camera::PhotographyOptions_ExposureMode::ADAPTIVE
            : ins_camera::PhotographyOptions_ExposureMode::SHUTTER_PRIORITY;
        exp->SetExposureMode(mode);
        exp->SetShutterSpeed(1.0 / 100.0);
        exp->SetEVBias(g_settings.ev_bias);
        if (!cam->SetExposureSettings(ins_camera::CameraFunctionMode::FUNCTION_MODE_NORMAL_IMAGE, exp)) {
            LOG_ERR("Camera [" << cam_idx << "] SetExposureSettings failed");
            ok = false;
        }
    } else if (g_settings.ev_bias != 0) {
        // AUTO mode with non-zero EV bias (e.g. outdoor scene) — apply bias only
        auto exp = std::make_shared<ins_camera::ExposureSettings>();
        exp->SetExposureMode(ins_camera::PhotographyOptions_ExposureMode::AUTO);
        exp->SetEVBias(g_settings.ev_bias);
        if (!cam->SetExposureSettings(ins_camera::CameraFunctionMode::FUNCTION_MODE_NORMAL_IMAGE, exp)) {
            LOG_ERR("Camera [" << cam_idx << "] SetExposureSettings (AUTO+EV) failed");
            ok = false;
        } else {
            LOG_OUT("Camera [" << cam_idx << "] AUTO exposure with EV bias=" << g_settings.ev_bias);
        }
    }

    // White balance
    {
        static const ins_camera::PhotographyOptions_WhiteBalance wb_map[] = {
            ins_camera::PhotographyOptions_WhiteBalance::WB_AUTO,
            ins_camera::PhotographyOptions_WhiteBalance::WB_2700K,
            ins_camera::PhotographyOptions_WhiteBalance::WB_4000K,
            ins_camera::PhotographyOptions_WhiteBalance::WB_5000K,
            ins_camera::PhotographyOptions_WhiteBalance::WB_6500K,
            ins_camera::PhotographyOptions_WhiteBalance::WB_7500K,
        };
        auto wb = (g_settings.wb_mode >= 0 && g_settings.wb_mode <= 5)
            ? wb_map[g_settings.wb_mode]
            : ins_camera::PhotographyOptions_WhiteBalance::WB_AUTO;
        auto cap = std::make_shared<ins_camera::CaptureSettings>();
        cap->SetWhiteBalance(wb);
        if (!cam->SetCaptureSettings(ins_camera::CameraFunctionMode::FUNCTION_MODE_NORMAL_IMAGE, cap)) {
            LOG_ERR("Camera [" << cam_idx << "] SetCaptureSettings failed");
            ok = false;
        }
    }

    // Photo size: per-camera override takes priority over global setting.
    // per_cam_photo_size=-1 means use global; global=-1 means don't set (firmware default).
    int effective_photo_size = (per_cam_photo_size >= 0) ? per_cam_photo_size : g_settings.photo_size;
    if (effective_photo_size >= 0) {
        if (!cam->SetPhotoSize(ins_camera::CameraFunctionMode::FUNCTION_MODE_NORMAL_IMAGE,
                              static_cast<ins_camera::PhotoSize>(effective_photo_size))) {
            LOG_ERR("Camera [" << cam_idx << "] SetPhotoSize(" << effective_photo_size << ") failed");
            ok = false;
        } else {
            LOG_OUT("Camera [" << cam_idx << "] photo_size=" << effective_photo_size);
        }
    }

    // HDR mode: configure settings under FUNCTION_MODE_HDR_IMAGE so the
    // camera uses HDR when TakePhoto() is called. SetPhotoSubMode alone is
    // ignored by some firmware versions (e.g. X3).
    if (per_cam_sub_mode == 1) {
        // Apply exposure/WB/size settings under HDR function mode
        if (g_settings.exposure_mode == 0) {
            // AUTO exposure for HDR
            auto exp_hdr = std::make_shared<ins_camera::ExposureSettings>();
            exp_hdr->SetExposureMode(ins_camera::PhotographyOptions_ExposureMode::AUTO);
            exp_hdr->SetEVBias(per_cam_ev_bias_hdr != 0 ? per_cam_ev_bias_hdr : g_settings.ev_bias);
            cam->SetExposureSettings(ins_camera::CameraFunctionMode::FUNCTION_MODE_HDR_IMAGE, exp_hdr);
        }
        {
            static const ins_camera::PhotographyOptions_WhiteBalance wb_map[] = {
                ins_camera::PhotographyOptions_WhiteBalance::WB_AUTO,
                ins_camera::PhotographyOptions_WhiteBalance::WB_2700K,
                ins_camera::PhotographyOptions_WhiteBalance::WB_4000K,
                ins_camera::PhotographyOptions_WhiteBalance::WB_5000K,
                ins_camera::PhotographyOptions_WhiteBalance::WB_6500K,
                ins_camera::PhotographyOptions_WhiteBalance::WB_7500K,
            };
            auto wb = (g_settings.wb_mode >= 0 && g_settings.wb_mode <= 5)
                ? wb_map[g_settings.wb_mode]
                : ins_camera::PhotographyOptions_WhiteBalance::WB_AUTO;
            auto cap_hdr = std::make_shared<ins_camera::CaptureSettings>();
            cap_hdr->SetWhiteBalance(wb);
            cam->SetCaptureSettings(ins_camera::CameraFunctionMode::FUNCTION_MODE_HDR_IMAGE, cap_hdr);
        }
        int effective_photo_size_hdr = (per_cam_photo_size_hdr >= 0) ? per_cam_photo_size_hdr
                                      : (per_cam_photo_size >= 0)    ? per_cam_photo_size
                                      : g_settings.photo_size;
        if (effective_photo_size_hdr >= 0)
            cam->SetPhotoSize(ins_camera::CameraFunctionMode::FUNCTION_MODE_HDR_IMAGE,
                              static_cast<ins_camera::PhotoSize>(effective_photo_size_hdr));
        // Switch active mode to HDR
        if (!cam->SetPhotoSubMode(ins_camera::SubPhotoMode::PHOTO_HDR))
            LOG_ERR("Camera [" << cam_idx << "] SetPhotoSubMode(HDR) failed");
        else
            LOG_OUT("Camera [" << cam_idx << "] sub_mode=1 (HDR) configured");
    } else {
        if (!cam->SetPhotoSubMode(ins_camera::SubPhotoMode::PHOTO_SINGLE))
            LOG_ERR("Camera [" << cam_idx << "] SetPhotoSubMode(SINGLE) failed");
        else
            LOG_OUT("Camera [" << cam_idx << "] sub_mode=0 (SINGLE)");
    }

    // Sync host clock to camera RTC so all cameras share the same time base
    auto now = std::chrono::system_clock::now();
    uint64_t utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    // offset_time: local timezone offset in minutes (not critical for our use)
    auto tt = std::chrono::system_clock::to_time_t(now);
    struct tm local_tm;
    localtime_r(&tt, &local_tm);
    int32_t tz_offset_min = static_cast<int32_t>(local_tm.tm_gmtoff / 60);
    if (!cam->SyncLocalTimeToCamera(utc_ms, static_cast<uint32_t>(tz_offset_min))) {
        LOG_ERR("Camera [" << cam_idx << "] SyncLocalTimeToCamera failed (non-fatal)");
        // Non-fatal: RTC sync failure doesn't prevent capture
    }

    return ok;
}

static void flush_usb_endpoints(const std::string& target_serial = "") {
    // Only flush when opening a single specific camera — flushing all endpoints
    // in multi-camera mode can interfere with cameras that are already open.
    // When target_serial is empty (multi-camera), skip the flush.
    if (target_serial.empty()) return;

    libusb_context* ctx = nullptr;
    if (libusb_init(&ctx) != 0) return;

    static const uint16_t VID = 0x2e1a;
    static const uint16_t PIDS[] = {0x0002, 0x1000, 0x0001, 0x0003};

    libusb_device** devs = nullptr;
    ssize_t cnt = libusb_get_device_list(ctx, &devs);
    libusb_device_handle* handle = nullptr;

    // When a serial is specified, try to match it via the string descriptor
    // so we only flush the one camera we're about to open.
    for (ssize_t i = 0; i < cnt && !handle; ++i) {
        struct libusb_device_descriptor desc;
        if (libusb_get_device_descriptor(devs[i], &desc) != 0) continue;
        bool vid_match = desc.idVendor == VID;
        bool pid_match = false;
        for (auto pid : PIDS) { if (desc.idProduct == pid) { pid_match = true; break; } }
        if (!vid_match || !pid_match) continue;
        libusb_device_handle* h = nullptr;
        if (libusb_open(devs[i], &h) != 0) continue;
        char sn_buf[64] = {};
        if (desc.iSerialNumber &&
            libusb_get_string_descriptor_ascii(h, desc.iSerialNumber,
                (unsigned char*)sn_buf, sizeof(sn_buf)) > 0 &&
            target_serial == sn_buf) {
            handle = h;
        } else {
            libusb_close(h);
        }
    }
    if (devs) libusb_free_device_list(devs, 1);

    if (!handle) { libusb_exit(ctx); return; }

    if (libusb_kernel_driver_active(handle, 0) == 1)
        libusb_detach_kernel_driver(handle, 0);
    if (libusb_claim_interface(handle, 0) != 0) {
        libusb_close(handle); libusb_exit(ctx); return;
    }
    unsigned char buf[16384];
    int transferred = 0, drained = 0;
    for (int i = 0; i < 512; ++i) {
        int rc = libusb_bulk_transfer(handle, 0x81, buf, sizeof(buf), &transferred, 50);
        if (rc == LIBUSB_ERROR_TIMEOUT || rc == LIBUSB_ERROR_NO_DEVICE || transferred == 0) break;
        drained += transferred;
    }
    if (drained > 0)
        LOG_OUT("Flushed " << drained << " stale bytes from USB endpoint (" << target_serial << ")");
    libusb_release_interface(handle, 0);
    libusb_close(handle);
    libusb_exit(ctx);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
}

// Parse INSTA360_CAMERA_SERIALS env var: comma-separated serial numbers.
// If empty, accept all discovered cameras (up to MAX_CAMERAS).
static std::vector<std::string> parse_serial_filter() {
    std::vector<std::string> serials;
    if (auto* v = std::getenv("INSTA360_CAMERA_SERIALS")) {
        std::string s(v);
        size_t pos = 0;
        while ((pos = s.find(',')) != std::string::npos) {
            std::string tok = s.substr(0, pos);
            if (!tok.empty()) serials.push_back(tok);
            s.erase(0, pos + 1);
        }
        if (!s.empty()) serials.push_back(s);
    }
    return serials;
}

// Parse a comma-separated int env var into a vector of size n_cameras.
static std::vector<int> parse_int_csv_env(const char* env_name, size_t n_cameras) {
    std::vector<int> sizes(n_cameras, -1);
    if (auto* v = std::getenv(env_name)) {
        std::string s(v);
        size_t idx = 0;
        size_t pos = 0;
        while (idx < n_cameras) {
            pos = s.find(',');
            std::string tok = (pos != std::string::npos) ? s.substr(0, pos) : s;
            if (!tok.empty()) {
                try { sizes[idx] = std::stoi(tok); } catch (...) {}
            }
            if (pos == std::string::npos) break;
            s.erase(0, pos + 1);
            ++idx;
        }
    }
    return sizes;
}

static std::vector<int> parse_photo_sizes(size_t n_cameras) {
    return parse_int_csv_env("INSTA360_CAMERA_PHOTO_SIZES", n_cameras);
}

static std::vector<int> parse_photo_sizes_hdr(size_t n_cameras) {
    return parse_int_csv_env("INSTA360_CAMERA_PHOTO_SIZES_HDR", n_cameras);
}

static std::vector<int> parse_ev_biases_hdr(size_t n_cameras) {
    return parse_int_csv_env("INSTA360_CAMERA_EV_BIASES_HDR", n_cameras);
}

// Parse INSTA360_CAMERA_PHOTO_SUB_MODES: comma-separated sub-mode enums.
// 0=PHOTO_SINGLE, 1=PHOTO_HDR. Default 0.
static std::vector<int> parse_photo_sub_modes(size_t n_cameras) {
    std::vector<int> modes(n_cameras, 0);
    if (auto* v = std::getenv("INSTA360_CAMERA_PHOTO_SUB_MODES")) {
        std::string s(v);
        size_t idx = 0;
        while (idx < n_cameras) {
            size_t pos = s.find(',');
            std::string tok = (pos != std::string::npos) ? s.substr(0, pos) : s;
            if (!tok.empty()) { try { modes[idx] = std::stoi(tok); } catch (...) {} }
            if (pos == std::string::npos) break;
            s.erase(0, pos + 1); ++idx;
        }
    }
    return modes;
}

struct CameraSlot {
    ins_camera::Camera* cam = nullptr;
    std::string         serial;
    std::string         http_base;
    int                 index = 0;
    bool                active = false;
    // Shutter timestamp from SetCaptureStateNotification(is_capture=true).
    // Fires when the sensor opens — before SD write — eliminating USB
    // command round-trip latency (~50-200ms) from the t_before estimate.
    // Heap-allocated so CameraSlot remains movable for std::vector.
    std::shared_ptr<std::atomic<double>> t_shutter_callback{std::make_shared<std::atomic<double>>(0.0)};
    std::shared_ptr<std::atomic<bool>>   shutter_fired{std::make_shared<std::atomic<bool>>(false)};
    std::shared_ptr<std::atomic<int>>    current_shot{std::make_shared<std::atomic<int>>(0)};
    std::shared_ptr<std::atomic<int>>    num_cameras_ref{std::make_shared<std::atomic<int>>(1)};
};

struct DownloadJob {
    int         global_shot;
    int         cam_idx;
    std::string http_base;
    std::string remote_path;
    std::string local_path;
    double      t_shutter;
    double      t_after;
};

int main(int argc, char* argv[]) {
    // Install a terminate handler so SDK-internal throws that escape to
    // std::terminate produce a log line instead of a silent abort.
    std::set_terminate([]() {
        try {
            auto eptr = std::current_exception();
            if (eptr) std::rethrow_exception(eptr);
        } catch (const std::exception& e) {
            std::cerr << "[fatal] uncaught exception: " << e.what() << std::endl;
        } catch (...) {
            std::cerr << "[fatal] uncaught unknown exception" << std::endl;
        }
        std::cerr << "[fatal] std::terminate called — exiting cleanly" << std::endl;
        std::cerr.flush();
        _exit(1);  // skip destructors to avoid secondary crashes
    });

    try {
    return _main(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "[fatal] exception in main: " << e.what() << std::endl;
        return 1;
    } catch (...) {
        std::cerr << "[fatal] unknown exception in main" << std::endl;
        return 1;
    }
}

int _main(int argc, char* argv[]) {
    // --discover mode: list cameras and exit
    if (argc > 1 && std::string(argv[1]) == "--discover") {
        flush_usb_endpoints();
        auto list = g_discovery.GetAvailableDevices();
        std::cout << "Found " << list.size() << " camera(s):" << std::endl;
        for (size_t i = 0; i < list.size(); ++i) {
            std::cout << "  [" << i << "] serial=" << sanitise(list[i].serial_number)
                      << "  type=" << int(list[i].camera_type)
                      << "  name=" << sanitise(list[i].camera_name) << std::endl;
        }
        return 0;
    }

    std::string session_dir = "./output";
    if (auto* v = std::getenv("INSTA360_SESSION_DIR")) session_dir = sanitise(v);
    if (session_dir.empty()) session_dir = "./output";
    if (session_dir[0] != '/') session_dir = fs::current_path().string() + "/" + session_dir;
    fs::create_directories(session_dir);

    flush_usb_endpoints();

    // The Insta360 SDK's GetAvailableDevices() may only return one device at a
    // time if multiple cameras share the same VID:PID. Work around this by
    // discovering and opening cameras sequentially: discover → open first →
    // re-discover → open second (the already-opened device won't appear again).
    auto serial_filter = parse_serial_filter();

    // When serial_filter is set, we open cameras in the ORDER specified by the
    // filter list. serial_filter[0] = cam_0, serial_filter[1] = cam_1, etc.
    // This guarantees deterministic index assignment regardless of USB discovery order.
    std::vector<CameraSlot> slots;
    std::set<std::string> opened_serials;

    if (!serial_filter.empty()) {
        // Flush each camera's USB endpoint before opening it to clear stale
        // protocol bytes from a previous session. In multi-camera mode we
        // flush sequentially (one at a time) before opening any camera so
        // the libusb claim doesn't interfere with the SDK's open sequence.
        for (const auto& sn : serial_filter)
            flush_usb_endpoints(sn);

        // When opening a single camera, flush was already done above.
        // (kept for clarity — flush_usb_endpoints is idempotent)

        // Open cameras in the exact order specified by serial_filter
        for (size_t target_idx = 0; target_idx < serial_filter.size(); ++target_idx) {
            const std::string& target_sn = serial_filter[target_idx];
            bool found = false;
            for (int attempt = 0; attempt < 3 && !found; ++attempt) {
                if (attempt > 0)
                    std::this_thread::sleep_for(std::chrono::seconds(2));
                auto dev_list = g_discovery.GetAvailableDevices();
                LOG_OUT("[discover] attempt " << attempt << " for '" << target_sn
                        << "': " << dev_list.size() << " device(s)");
                for (size_t i = 0; i < dev_list.size(); ++i) {
                    std::string sn = sanitise(dev_list[i].serial_number);
                    // Empty serial means the USB descriptor isn't readable yet
                    // (device still re-enumerating after reset). Skip and retry.
                    if (sn.empty()) {
                        LOG_OUT("[discover]   [" << i << "] serial='' (not ready, will retry)");
                        continue;
                    }
                    LOG_OUT("[discover]   [" << i << "] serial='" << sn << "'"
                            << (opened_serials.count(sn) ? " (already opened)" : ""));
                    if (sn != target_sn) continue;
                    if (opened_serials.count(sn)) { found = true; break; }

                    CameraSlot slot;
                    slot.serial = sn;
                    slot.index = static_cast<int>(target_idx);
                    slot.cam = new ins_camera::Camera(dev_list[i].info);
                    slot.cam->SetTimeout(20000);
                    slot.cam->SetServicePort(8090 + slot.index);

                    bool opened = false;
                    for (int retry = 1; retry <= 5 && !opened; ++retry) {
                        if (retry > 1) {
                            // Exponential backoff: 2s, 4s, 6s, 8s
                            // The OneX2 needs up to 15s to recover from a stuck state.
                            int wait_s = retry * 2;
                            LOG_OUT("[open] cam '" << target_sn << "' retry " << retry
                                    << " in " << wait_s << "s...");
                            std::this_thread::sleep_for(std::chrono::seconds(wait_s));
                        }
                        if (open_session(slot.cam)) {
                            opened = true;
                        } else {
                            delete slot.cam;
                            slot.cam = nullptr;
                            auto fresh = g_discovery.GetAvailableDevices();
                            for (auto& d : fresh) {
                                if (sanitise(d.serial_number) == sn) {
                                    slot.cam = new ins_camera::Camera(d.info);
                                    slot.cam->SetTimeout(20000);
                                    slot.cam->SetServicePort(8090 + slot.index);
                                    break;
                                }
                            }
                            if (!slot.cam) break;  // device disappeared
                        }
                    }
                    if (opened) {
                        slot.active = true;
                        slot.http_base = slot.cam->GetHttpBaseUrl();
                        opened_serials.insert(sn);
                        slots.push_back(slot);
                        LOG_OUT("Camera [" << slot.index << "] " << sn << " opened  HTTP=" << sanitise(slot.http_base));
                        found = true;
                    } else {
                        LOG_ERR("Camera [" << slot.index << "] " << sn << " FAILED to open");
                        delete slot.cam;
                    }
                    break;
                }
            }
            if (!found) {
                LOG_ERR("Camera serial " << target_sn << " not found after retries");
            }
        }
    } else {
        // No serial filter: accept cameras in discovery order (original behavior)
        for (int pass = 0; pass < MAX_CAMERAS; ++pass) {
            auto dev_list = g_discovery.GetAvailableDevices();
            if (dev_list.empty()) {
                if (pass == 0) {
                    LOG_ERR("No camera found on first attempt, retrying in 3s...");
                    std::this_thread::sleep_for(std::chrono::seconds(3));
                    dev_list = g_discovery.GetAvailableDevices();
                    if (dev_list.empty()) { LOG_ERR("No camera found"); _exit(1); }
                } else {
                    break;
                }
            }
            for (size_t i = 0; i < dev_list.size() && slots.size() < MAX_CAMERAS; ++i) {
                std::string sn = sanitise(dev_list[i].serial_number);
                if (opened_serials.count(sn)) continue;
                CameraSlot slot;
                slot.serial = sn;
                slot.index = static_cast<int>(slots.size());
                slot.cam = new ins_camera::Camera(dev_list[i].info);
                slot.cam->SetTimeout(20000);
                slot.cam->SetServicePort(8090 + slot.index);

                bool opened = false;
                for (int retry = 1; retry <= 3 && !opened; ++retry) {
                    if (retry > 1)
                        std::this_thread::sleep_for(std::chrono::seconds(retry * 2));
                    if (open_session(slot.cam)) {
                        opened = true;
                    } else {
                        delete slot.cam;
                        auto fresh = g_discovery.GetAvailableDevices();
                        for (auto& d : fresh) {
                            if (sanitise(d.serial_number) == sn) {
                                slot.cam = new ins_camera::Camera(d.info);
                                slot.cam->SetTimeout(20000);
                                slot.cam->SetServicePort(8090 + slot.index);
                                break;
                            }
                        }
                    }
                }
                if (opened) {
                    slot.active = true;
                    slot.http_base = slot.cam->GetHttpBaseUrl();
                    opened_serials.insert(sn);
                    slots.push_back(slot);
                    LOG_OUT("Camera [" << slot.index << "] " << sn << " opened  HTTP=" << sanitise(slot.http_base));
                    break;  // re-discover on next pass
                } else {
                    LOG_ERR("Camera [" << slot.index << "] " << sn << " FAILED to open");
                    delete slot.cam;
                }
            }
        }
    }

    // Remove inactive slots
    slots.erase(std::remove_if(slots.begin(), slots.end(),
        [](const CameraSlot& s) { return !s.active; }), slots.end());
    // Re-index
    for (size_t i = 0; i < slots.size(); ++i) slots[i].index = static_cast<int>(i);

    if (slots.empty()) { LOG_ERR("No cameras opened successfully"); _exit(1); }

    // Apply uniform settings to all opened cameras
    g_settings.load_from_env();
    auto per_cam_sizes = parse_photo_sizes(slots.size());
    auto per_cam_sizes_hdr = parse_photo_sizes_hdr(slots.size());
    auto per_cam_sub_modes = parse_photo_sub_modes(slots.size());
    auto per_cam_ev_biases_hdr = parse_ev_biases_hdr(slots.size());
    LOG_OUT("Settings: exposure=" << g_settings.exposure_mode
            << " wb=" << g_settings.wb_mode
            << " photo_size=" << g_settings.photo_size);
    for (auto& slot : slots) {
        int ps     = (slot.index < (int)per_cam_sizes.size())        ? per_cam_sizes[slot.index]        : -1;
        int ps_hdr = (slot.index < (int)per_cam_sizes_hdr.size())    ? per_cam_sizes_hdr[slot.index]    : -1;
        int sm     = (slot.index < (int)per_cam_sub_modes.size())    ? per_cam_sub_modes[slot.index]    : 0;
        int ev_hdr = (slot.index < (int)per_cam_ev_biases_hdr.size()) ? per_cam_ev_biases_hdr[slot.index] : 0;
        LOG_OUT("Camera [" << slot.index << "] per_cam_sub_mode=" << sm << " ev_bias_hdr=" << ev_hdr);
        if (apply_camera_settings(slot.cam, slot.index, ps, sm, ps_hdr, ev_hdr))
            LOG_OUT("Camera [" << slot.index << "] " << slot.serial << " configured OK");
        else
            LOG_OUT("Camera [" << slot.index << "] " << slot.serial << " configured with warnings");
        // Register shutter callback. is_capture=true fires when the sensor
        // opens (before SD write), giving a more accurate shutter time than
        // t_before which includes USB command round-trip latency (~50-200ms).
        slot.cam->SetCaptureStateNotification(
            [&slot, &session_dir](bool is_capture) {
                if (is_capture) {
                    slot.t_shutter_callback->store(now_sec());
                    slot.shutter_fired->store(true);
                    // Write OAK-1 trigger into a per-shot staging dir — continuous
                    // mode only. In stationary mode the shell writes .oak1_trigger
                    // directly to the correct fusion_scan_NNN dir; firing it here
                    // too causes a double capture that bloats inter-scan time.
                    if (slot.index == 0 && fs::exists(session_dir + "/.sdk_stitch_continuous")) {
                        int shot = slot.current_shot->load();
                        char buf[8];
                        std::snprintf(buf, sizeof(buf), "%03d", shot + 1);
                        std::string oak1_scan = session_dir + "/.oak1_shot_" + std::string(buf);
                        fs::create_directories(oak1_scan);
                        std::ofstream trig(session_dir + "/.oak1_trigger");
                        trig << oak1_scan << "\n";
                    }
                }
            });
    }

    int num_cameras = static_cast<int>(slots.size());
    LOG_OUT(num_cameras << " camera(s) active — alternating interval will be divided by " << num_cameras);
    for (auto& s : slots) s.num_cameras_ref->store(num_cameras);

    // Write camera count for shell script
    { std::ofstream f(session_dir + "/.sdk_camera_count"); f << num_cameras; }
    // Write camera serial mapping for post-processing
    {
        std::ofstream f(session_dir + "/.sdk_camera_map");
        for (auto& s : slots)
            f << s.index << " " << s.serial << "\n";
    }

    { std::ofstream f(session_dir + "/.sdk_ready"); }

    const std::string trigger_path = session_dir + "/.sdk_capture_trigger";
    const std::string done_path    = session_dir + "/.sdk_capture_done";
    const std::string failed_path  = session_dir + "/.sdk_capture_failed";
    const std::string quit_path    = session_dir + "/.sdk_quit";
    const std::string pending_path = session_dir + "/.sdk_downloads_pending";

    bool   continuous_active = false;
    int    interval_s        = 5;
    double t_start           = 0.0;

    std::atomic<bool>   timer_stop{false};
    std::atomic<int>    global_shot_counter{0};

    // Download queue (shared across all cameras)
    std::queue<DownloadJob>  dl_queue;
    std::mutex               dl_mutex;
    std::condition_variable  dl_cv;
    std::atomic<bool>        dl_stop{false};
    std::thread              dl_thread;

    // Per-camera timer threads
    std::vector<std::thread> timer_threads;

    static std::atomic<int> stat_dl_pending{0};

    while (true) {

        if (fs::exists(quit_path)) {
            LOG_OUT("Session done — stopping capture...");
            if (continuous_active) {
                timer_stop.store(true);
                for (auto& t : timer_threads) { if (t.joinable()) t.join(); }
                timer_threads.clear();
                continuous_active = false;
                LOG_OUT("Capture stopped. Total shots: " << global_shot_counter.load());
            }
            // Drain stationary download queue before exiting
            while (stat_dl_pending.load() > 0) {
                LOG_OUT("Waiting for " << stat_dl_pending.load() << " download(s) to finish...");
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            { std::ofstream pf(pending_path); pf << 0; }
            break;
        }

        if (!fs::exists(trigger_path)) {
            // Update pending count for shell to read during download-wait
            static int last_pending = -1;
            static int poll_count = 0;
            int cur = stat_dl_pending.load();
            if (cur != last_pending) {
                { std::ofstream pf(pending_path); pf << cur; }
                last_pending = cur;
            }
            // Log every ~5s so we can confirm the loop is alive
            if (++poll_count % 100 == 0)
                LOG_OUT("[poll] waiting for trigger (" << poll_count / 20 << "s, pending=" << cur << ") path=" << trigger_path);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

        std::string trigger_content;
        { std::ifstream f(trigger_path); if (f) std::getline(f, trigger_content); }
        fs::remove(trigger_path);
        LOG_OUT("[trigger] read: '" << trigger_content << "'");

        if (trigger_content.empty()) {
            // Empty trigger = file was created but content not yet written (write race).
            // Wait briefly and re-read before giving up.
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            { std::ifstream f2(trigger_path); if (f2) std::getline(f2, trigger_content); }
            fs::remove(trigger_path);
            if (trigger_content.empty()) {
                LOG_OUT("[trigger] empty after retry — writing failed");
                std::ofstream ff(failed_path); ff << "fail";
                continue;
            }
            LOG_OUT("[trigger] read after retry: '" << trigger_content << "'");
        }
        if (trigger_content[0] != '/') trigger_content = fs::current_path().string() + "/" + trigger_content;

        if (trigger_content == session_dir) {
            // --- Continuous mode: evenly-staggered TakePhoto() across N cameras ---
            //
            // Goal: produce a shutter event every (interval_s) seconds by cycling
            // through cameras in round-robin. With 3 cameras at 3s interval, the
            // timeline should be:
            //   t=0  cam_0 fires
            //   t=3  cam_1 fires
            //   t=6  cam_2 fires
            //   t=9  cam_0 fires (its TakePhoto from t=0 finished ~t=8)
            //   ...
            //
            // Challenge: TakePhoto() blocks for 7-9s (X5). A fixed-cadence
            // scheduler fails because the camera is still busy when its next
            // slot arrives. Instead we use a pipeline approach:
            //
            //   - Each camera has a dedicated worker thread that calls
            //     TakePhoto() as soon as it receives a dispatch signal.
            //   - A single dispatcher thread maintains a wall-clock schedule
            //     and dispatches the next camera in round-robin order.
            //   - The dispatcher does NOT wait for the previous camera to
            //     finish — it fires the next camera at the scheduled time
            //     regardless. Since each camera has its own thread, they
            //     overlap: cam_1 can be mid-TakePhoto while cam_0 is still
            //     blocking.
            //   - If a camera is still busy from its previous shot when its
            //     turn comes again (i.e., TakePhoto took longer than
            //     interval * N), the dispatcher skips it and moves to the
            //     next available camera to maintain even spacing.

            interval_s = 5;
            if (auto* v = std::getenv("INSTA360_INTERVAL_MS"))
                interval_s = std::max(1, std::atoi(v) / 1000);

            t_start = now_sec();
            continuous_active = true;
            timer_stop.store(false);
            global_shot_counter.store(0);

            // Download worker
            dl_stop.store(false);
            dl_thread = std::thread([&]() {
                while (true) {
                    DownloadJob job;
                    {
                        std::unique_lock<std::mutex> lk(dl_mutex);
                        dl_cv.wait(lk, [&]{ return !dl_queue.empty() || dl_stop.load(); });
                        if (dl_queue.empty()) break;
                        job = dl_queue.front();
                        dl_queue.pop();
                    }
                    LOG_OUT("[dl] cam[" << job.cam_idx << "] downloading shot " << job.global_shot
                            << " <- " << sanitise(fs::path(job.remote_path).filename().string()));
                    bool ok = http_download(job.http_base, job.remote_path, job.local_path);
                    if (ok) {
                        // t_shutter is already the midpoint estimate; write it as the canonical time.
                        std::ofstream ct(job.local_path + ".capture_time");
                        ct << std::fixed << std::setprecision(6)
                           << job.t_shutter << " " << job.t_after << " " << job.cam_idx
                           << " " << (job.t_after - job.t_shutter) * 2.0;  // original latency for diagnostics

                        char idx_buf[8];
                        std::snprintf(idx_buf, sizeof(idx_buf), "%03d", job.global_shot + 1);
                        fs::path scan_dir = fs::path(session_dir) / ("fusion_scan_" + std::string(idx_buf));
                        fs::create_directories(scan_dir);
                        fs::path insp_name = fs::path(job.local_path).filename();
                        std::ofstream ct2(scan_dir / (insp_name.string() + ".capture_time"));
                        ct2 << std::fixed << std::setprecision(6)
                            << job.t_shutter << " " << job.t_after << " " << job.cam_idx;

                        std::ofstream ci(scan_dir / ".cam_index");
                        ci << job.cam_idx << " " << slots[job.cam_idx].serial;

                        LOG_OUT("[dl] saved shot " << job.global_shot << " cam[" << job.cam_idx << "]: "
                                << sanitise(insp_name.string()));

                        if (!slots[job.cam_idx].cam->DeleteCameraFile(job.remote_path))
                            LOG_ERR("[dl] failed to delete " << sanitise(insp_name.string()) << " from cam[" << job.cam_idx << "]");
                    } else {
                        LOG_ERR("[dl] download failed: " << sanitise(job.remote_path));
                    }
                }
                LOG_OUT("[dl] download worker exiting");
            });

            // Per-camera state
            static std::atomic<bool> cam_busy[MAX_CAMERAS];
            for (int i = 0; i < MAX_CAMERAS; ++i) cam_busy[i].store(false);

            // Per-camera dispatch signal: worker waits on this.
            // Must be static so it outlives the if-block scope (threads
            // reference it for the entire session lifetime).
            struct CamDispatch {
                std::mutex mtx;
                std::condition_variable cv;
                bool pending = false;
                int shot_num = 0;
            };
            static CamDispatch cam_dispatches[MAX_CAMERAS];
            for (int i = 0; i < MAX_CAMERAS; ++i) {
                cam_dispatches[i].pending = false;
                cam_dispatches[i].shot_num = 0;
            }

            // Per-camera worker threads: wait for dispatch, then call TakePhoto()
            for (int ci = 0; ci < num_cameras; ++ci) {
                timer_threads.emplace_back([&, ci]() {
                    while (!timer_stop.load()) {
                        int shot_num;
                        {
                            std::unique_lock<std::mutex> lk(cam_dispatches[ci].mtx);
                            cam_dispatches[ci].cv.wait(lk, [&]{
                                return cam_dispatches[ci].pending || timer_stop.load();
                            });
                            if (timer_stop.load()) break;
                            cam_dispatches[ci].pending = false;
                            shot_num = cam_dispatches[ci].shot_num;
                        }

                        cam_busy[ci].store(true);
                        double t_before = now_sec();
                        // Set current_shot before TakePhoto so the shutter callback
                        // knows which shot number to use for the OAK-1 trigger.
                        slots[ci].current_shot->store(shot_num);
                        slots[ci].shutter_fired->store(false);

                        LOG_OUT("[cam" << ci << "] taking shot " << shot_num << " at t+"
                                << std::fixed << std::setprecision(1) << (t_before - t_start) << "s");

                        auto url = slots[ci].cam->TakePhoto();
                        double t_after = now_sec();

                        // OneX2 firmware occasionally returns NOT_CAPTURE after a
                        // successful prior shot. One immediate retry usually recovers.
                        if (url.Empty() || !url.IsSingleOrigin()) {
                            LOG_ERR("[stat] cam[" << ci << "] TakePhoto failed — retrying once");
                            std::this_thread::sleep_for(std::chrono::milliseconds(500));
                            slots[ci].shutter_fired->store(false);
                            t_before = now_sec();
                            url = slots[ci].cam->TakePhoto();
                            t_after = now_sec();
                        }
                        cam_busy[ci].store(false);

                        if (url.Empty() || !url.IsSingleOrigin()) {
                            LOG_ERR("[cam" << ci << "] shot " << shot_num << " TakePhoto FAILED");
                            continue;
                        }

                        // Use the callback shutter time if it fired; fall back to
                        // midpoint estimate if the callback didn't arrive (e.g. older fw).
                        double t_shutter_est;
                        if (slots[ci].shutter_fired->load()) {
                            t_shutter_est = slots[ci].t_shutter_callback->load();
                            LOG_OUT("[cam" << ci << "] shot " << shot_num
                                    << " latency: " << std::fixed << std::setprecision(3)
                                    << (t_after - t_before) << "s  shutter_cb=" << std::setprecision(6) << t_shutter_est);
                        } else {
                            t_shutter_est = t_before + (t_after - t_before) * 0.5;
                            LOG_OUT("[cam" << ci << "] shot " << shot_num
                                    << " latency: " << std::fixed << std::setprecision(3)
                                    << (t_after - t_before) << "s  shutter_est(fallback)=" << std::setprecision(6) << t_shutter_est);
                        }
                        write_shutter_event(session_dir, shot_num, t_shutter_est, ci);

                        std::string remote_path = url.GetSingleOrigin();
                        std::string shot_dir = session_dir + "/.sdk_shot_" + std::to_string(shot_num);
                        fs::create_directories(shot_dir);
                        std::string local_path = shot_dir + "/" + fs::path(remote_path).filename().string();
                        {
                            std::unique_lock<std::mutex> lk(dl_mutex);
                            dl_queue.push({shot_num, ci, slots[ci].http_base,
                                          remote_path, local_path, t_shutter_est, t_after});
                        }
                        dl_cv.notify_one();
                    }
                    LOG_OUT("[cam" << ci << "] worker exiting");
                });
            }

            // Batch dispatcher: fire ALL cameras simultaneously, wait for all
            // to finish, then wait interval_s before the next batch.
            //
            // This gives a predictable rhythm:
            //   - All cameras fire at once (~simultaneous shutters)
            //   - All cameras finish within ~9s (slowest = OneX2 ~8-9s)
            //   - Clean gap of interval_s seconds where it is safe to move
            //   - Repeat
            //
            // With interval_s=5 and 3 cameras: capture ~9s, move ~5s, repeat.
            // The "safe to move" window starts when the last camera finishes
            // and ends when the next batch fires.
            int spacing_ms = interval_s * 1000;
            timer_threads.emplace_back([&, spacing_ms, session_dir]() {
                // Wait for OAK-1 secondary to be ready before firing first shot.
                // Falls back to spacing_ms delay if no OAK-1 present (file never appears).
                const std::string oak1_ready = session_dir + "/.oak1_ready";
                int waited_ms = 0;
                while (waited_ms < 30000) {
                    if (fs::exists(oak1_ready)) { LOG_OUT("[dispatch] OAK-1 ready"); break; }
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                    waited_ms += 200;
                }
                if (waited_ms >= 30000)
                    LOG_OUT("[dispatch] OAK-1 not detected — starting without it");
                // Brief additional delay so operator is ready
                std::this_thread::sleep_for(std::chrono::milliseconds(spacing_ms));

                while (!timer_stop.load()) {
                    // Wait until all cameras are free before firing the batch
                    bool all_free = false;
                    while (!timer_stop.load() && !all_free) {
                        all_free = true;
                        for (int ci = 0; ci < num_cameras; ++ci) {
                            if (cam_busy[ci].load()) { all_free = false; break; }
                        }
                        if (!all_free)
                            std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    if (timer_stop.load()) break;

                    // Fire all cameras simultaneously
                    LOG_OUT("[dispatch] batch firing " << num_cameras << " cameras at t+"
                            << std::fixed << std::setprecision(1) << (now_sec() - t_start) << "s");
                    for (int ci = 0; ci < num_cameras; ++ci) {
                        int shot = global_shot_counter.fetch_add(1);
                        {
                            std::unique_lock<std::mutex> lk(cam_dispatches[ci].mtx);
                            cam_dispatches[ci].shot_num = shot;
                            cam_dispatches[ci].pending = true;
                        }
                        cam_dispatches[ci].cv.notify_one();
                    }

                    // Wait for all cameras to finish, then wait the move interval.
                    // First wait for all workers to set cam_busy=true (they may not
                    // have been scheduled yet when the dispatcher checks all_done).
                    for (int ci = 0; ci < num_cameras; ++ci) {
                        int waited = 0;
                        while (!cam_busy[ci].load() && waited < 2000 && !timer_stop.load()) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(10));
                            waited += 10;
                        }
                    }
                    // Now wait for all cameras to finish TakePhoto()
                    bool all_done = false;
                    while (!timer_stop.load() && !all_done) {
                        all_done = true;
                        for (int ci = 0; ci < num_cameras; ++ci) {
                            if (cam_busy[ci].load()) { all_done = false; break; }
                        }
                        if (!all_done)
                            std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    if (timer_stop.load()) break;

                    // All cameras done — safe to move window starts now
                    LOG_OUT("[dispatch] batch complete — move window " << interval_s << "s");
                    std::this_thread::sleep_for(std::chrono::milliseconds(spacing_ms));
                }

                // Wake all workers so they can exit
                for (int ci = 0; ci < num_cameras; ++ci) {
                    {
                        std::unique_lock<std::mutex> lk(cam_dispatches[ci].mtx);
                        cam_dispatches[ci].pending = true;
                    }
                    cam_dispatches[ci].cv.notify_one();
                }
                LOG_OUT("[dispatch] exiting");
            });

            LOG_OUT("Continuous capture started (" << num_cameras << " cameras, "
                    << "batch mode: all cameras fire simultaneously, "
                    << interval_s << "s move window between batches)");
            { std::ofstream df(done_path); df << "ok"; }

        } else {
            // --- Stationary mode: parallel batch capture across all cameras ---
            // Fire TakePhoto() on all cameras concurrently so shutter times are
            // within ~100ms of each other regardless of per-camera blocking time.
            fs::create_directories(trigger_content);

            // Ensure per-camera download workers are running (one thread per slot).
            // Parallel workers eliminate the serial bottleneck where cam_1 and cam_2
            // had to wait for cam_0's curl to finish before their downloads started.
            if (!dl_thread.joinable()) {
                dl_stop.store(false);
                // Per-camera queues so each camera downloads independently
                static std::queue<DownloadJob> cam_dl_queues[MAX_CAMERAS];
                static std::mutex             cam_dl_mutexes[MAX_CAMERAS];
                static std::condition_variable cam_dl_cvs[MAX_CAMERAS];
                for (int i = 0; i < MAX_CAMERAS; ++i)
                    while (!cam_dl_queues[i].empty()) cam_dl_queues[i].pop();

                // Redirect the shared dl_queue enqueue path: override dl_cv notify
                // by launching a fan-out thread that reads the shared queue and
                // routes each job to its camera's dedicated queue.
                dl_thread = std::thread([&]() {
                    while (true) {
                        DownloadJob job;
                        {
                            std::unique_lock<std::mutex> lk(dl_mutex);
                            dl_cv.wait(lk, [&]{ return !dl_queue.empty() || dl_stop.load(); });
                            if (dl_queue.empty()) break;
                            job = dl_queue.front();
                            dl_queue.pop();
                        }
                        int ci = std::max(0, std::min(job.cam_idx, MAX_CAMERAS - 1));
                        { std::unique_lock<std::mutex> lk(cam_dl_mutexes[ci]); cam_dl_queues[ci].push(job); }
                        cam_dl_cvs[ci].notify_one();
                    }
                    // Drain: wake all per-camera workers so they can exit
                    for (int i = 0; i < MAX_CAMERAS; ++i) cam_dl_cvs[i].notify_all();
                });

                // One download worker per camera slot
                for (int ci = 0; ci < num_cameras; ++ci) {
                    timer_threads.emplace_back([&, ci]() {
                        while (true) {
                            DownloadJob job;
                            {
                                std::unique_lock<std::mutex> lk(cam_dl_mutexes[ci]);
                                cam_dl_cvs[ci].wait(lk, [&]{
                                    return !cam_dl_queues[ci].empty() || dl_stop.load();
                                });
                                if (cam_dl_queues[ci].empty()) break;
                                job = cam_dl_queues[ci].front();
                                cam_dl_queues[ci].pop();
                            }
                            LOG_OUT("[dl] cam[" << ci << "] downloading shot " << job.global_shot);
                            bool ok = http_download(job.http_base, job.remote_path, job.local_path);
                            if (ok) {
                                LOG_OUT("[dl] cam[" << ci << "] saved: " << sanitise(fs::path(job.local_path).filename().string()));
                                if (!slots[ci].cam->DeleteCameraFile(job.remote_path))
                                    LOG_ERR("[dl] cam[" << ci << "] delete failed: " << sanitise(fs::path(job.remote_path).filename().string()));
                            } else {
                                LOG_ERR("[dl] cam[" << ci << "] download FAILED: " << sanitise(fs::path(job.remote_path).filename().string()));
                            }
                            stat_dl_pending.fetch_sub(1);
                            { std::ofstream pf(pending_path); pf << stat_dl_pending.load(); }
                        }
                    });
                }
            }

            // Fire all cameras in parallel threads
            struct ParallelResult {
                bool ok = false;
                int cam_idx = 0;
                int shot_num = 0;
                double t_shutter = 0.0;
                std::string remote_path;
                std::string local_path;
            };
            std::vector<ParallelResult> results(num_cameras);
            std::vector<std::thread> fire_threads;

            // Determine per-camera output directories from trigger_content base
            // trigger_content = ".../fusion_scan_NNN" (first scan dir)
            std::string base_scan_dir = trigger_content;

            for (int ci = 0; ci < num_cameras; ++ci) {
                fire_threads.emplace_back([&, ci]() {
                    int shot = global_shot_counter.fetch_add(1);
                    results[ci].cam_idx = ci;
                    results[ci].shot_num = shot;

                    // Each camera writes to its own scan dir
                    // cam_0 -> trigger_content (base), cam_1 -> base+1, cam_2 -> base+2
                    std::string cam_dir = base_scan_dir;
                    if (ci > 0) {
                        // Parse scan number from base dir and increment
                        // e.g. fusion_scan_001 -> fusion_scan_002 for cam_1
                        fs::path bp(base_scan_dir);
                        std::string dirname = bp.filename().string();
                        // Extract NNN from fusion_scan_NNN
                        size_t upos = dirname.rfind('_');
                        if (upos != std::string::npos) {
                            int base_num = std::atoi(dirname.substr(upos + 1).c_str());
                            char buf[8];
                            std::snprintf(buf, sizeof(buf), "%03d", base_num + ci);
                            cam_dir = (bp.parent_path() / (dirname.substr(0, upos + 1) + buf)).string();
                        }
                    }
                    fs::create_directories(cam_dir);

                    LOG_OUT("[stat] cam[" << ci << "] firing shot " << shot << "...");
                    slots[ci].shutter_fired->store(false);
                    double t_before = now_sec();
                    // Run TakePhoto() in a thread with a 30s timeout so a hung
                    // camera (e.g. X3 SD write stall) doesn't block the session.
                    std::optional<ins_camera::MediaUrl> url_opt;
                    {
                        auto prom = std::make_shared<std::promise<ins_camera::MediaUrl>>();
                        auto fut = prom->get_future();
                        std::thread th([&slots, ci, prom]() {
                            prom->set_value(slots[ci].cam->TakePhoto());
                        });
                        th.detach();
                        if (fut.wait_for(std::chrono::seconds(30)) == std::future_status::ready) {
                            url_opt = fut.get();
                        } else {
                            LOG_ERR("[stat] cam[" << ci << "] TakePhoto timed out after 30s");
                        }
                    }
                    double t_after = now_sec();
                    // Treat timeout or failed TakePhoto as empty url
                    bool url_empty = !url_opt.has_value() || url_opt->Empty() || !url_opt->IsSingleOrigin();

                    if (url_empty) {
                        LOG_ERR("[stat] cam[" << ci << "] TakePhoto failed — retrying once");
                        std::this_thread::sleep_for(std::chrono::milliseconds(500));
                        slots[ci].shutter_fired->store(false);
                        t_before = now_sec();
                        // Retry also uses a 30s timeout — the bare TakePhoto() call
                        // can block indefinitely on a stalled camera, causing the
                        // shell-side 90s timeout to fire instead of a clean failure.
                        {
                            auto prom2 = std::make_shared<std::promise<ins_camera::MediaUrl>>();
                            auto fut2 = prom2->get_future();
                            std::thread th2([&slots, ci, prom2]() {
                                prom2->set_value(slots[ci].cam->TakePhoto());
                            });
                            th2.detach();
                            if (fut2.wait_for(std::chrono::seconds(30)) == std::future_status::ready) {
                                url_opt = fut2.get();
                            } else {
                                LOG_ERR("[stat] cam[" << ci << "] TakePhoto retry timed out after 30s");
                                url_opt = std::nullopt;
                            }
                        }
                        t_after = now_sec();
                        url_empty = !url_opt.has_value() || url_opt->Empty() || !url_opt->IsSingleOrigin();
                    }

                    if (url_empty) {
                        LOG_ERR("[stat] cam[" << ci << "] TakePhoto failed");
                        results[ci].ok = false;
                        return;
                    }

                    results[ci].ok = true;
                    double t_shutter_stat;
                    if (slots[ci].shutter_fired->load()) {
                        t_shutter_stat = slots[ci].t_shutter_callback->load();
                        LOG_OUT("[stat] cam[" << ci << "] shot " << shot
                                << " latency: " << std::fixed << std::setprecision(3)
                                << (t_after - t_before) << "s  shutter_cb=" << std::setprecision(6) << t_shutter_stat);
                    } else {
                        t_shutter_stat = t_before + (t_after - t_before) * 0.5;
                        LOG_OUT("[stat] cam[" << ci << "] shot " << shot
                                << " latency: " << std::fixed << std::setprecision(3)
                                << (t_after - t_before) << "s  shutter_est(fallback)=" << std::setprecision(6) << t_shutter_stat);
                    }
                    results[ci].t_shutter = t_shutter_stat;
                    results[ci].remote_path = url_opt->GetSingleOrigin();
                    results[ci].local_path = cam_dir + "/" + fs::path(results[ci].remote_path).filename().string();

                    // Write cam_index and capture_time immediately
                    { std::ofstream cif(fs::path(cam_dir) / ".cam_index"); cif << ci << " " << slots[ci].serial; }
                    { std::ofstream ct(results[ci].local_path + ".capture_time");
                      ct << std::fixed << std::setprecision(6)
                         << t_shutter_stat << " " << t_after << " " << ci; }
                    // Write shutter event directly to cam_dir so it lands in the
                    // correct scan dir regardless of shot-number ordering.
                    // write_shutter_event() uses shot index -> fusion_scan_{shot+1}
                    // which is wrong when cameras fire out of cam-index order.
                    { fs::path se_path = fs::path(cam_dir) / ("capture_" + std::to_string(shot) + ".shutter_event");
                      std::ofstream se(se_path);
                      se << std::fixed << std::setprecision(6) << t_shutter_stat << " " << ci; }
                });
            }

            // Wait for all cameras to complete
            for (auto& t : fire_threads) t.join();

            // Check if any camera succeeded
            bool any_ok = false;
            for (auto& r : results) {
                if (r.ok) { any_ok = true; break; }
            }

            if (!any_ok) {
                std::ofstream ff(failed_path); ff << "fail";
                continue;
            }

            // Enqueue downloads for all successful shots
            for (auto& r : results) {
                if (!r.ok) continue;
                {
                    std::unique_lock<std::mutex> lk(dl_mutex);
                    dl_queue.push({r.shot_num, r.cam_idx, slots[r.cam_idx].http_base,
                                  r.remote_path, r.local_path, r.t_shutter, r.t_shutter});
                }
                stat_dl_pending.fetch_add(1);
            }
            { std::ofstream pf(pending_path); pf << stat_dl_pending.load(); }
            dl_cv.notify_all();

            // Signal done
            // Wait for all CAMERA_NOTIFICATION_STORAGE_UPDATE callbacks to
            // settle before writing .sdk_capture_done. Without this delay the
            // SDK's internal notification lock can deadlock the next TakePhoto()
            // call when the storage callback arrives after the download finishes.
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));
            { std::ofstream df(done_path); df << "ok"; df.flush(); }
            LOG_OUT("[stat] batch capture done: " << num_cameras << " cameras fired in parallel");
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    }

    timer_stop.store(true);
    dl_stop.store(true);
    dl_cv.notify_one();
    // Wake all per-camera download CVs so stationary workers can exit
    if (dl_thread.joinable()) dl_thread.join();
    for (auto& t : timer_threads) { if (t.joinable()) t.join(); }

    for (auto& slot : slots) {
        slot.cam->Close();
        delete slot.cam;
    }
    return 0;
}  // end _main
