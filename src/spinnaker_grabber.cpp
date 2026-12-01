#include "spinnaker_grabber.hpp"

#include <stdexcept>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <cmath>

#include <rclcpp/rclcpp.hpp>

using namespace Spinnaker;
using namespace Spinnaker::GenApi;

namespace passive_stereo_capture
{

// ─────────────────────────────────────────────────────────────────────────────
// GenICam helpers
// ─────────────────────────────────────────────────────────────────────────────

static std::string getCameraSerial(CameraPtr cam)
{
    std::string s;
    try {
        GenApi::INodeMap & tlMap = cam->GetTLDeviceNodeMap();
        GenApi::CStringPtr ptrSerial = tlMap.GetNode("DeviceSerialNumber");
        if (GenApi::IsAvailable(ptrSerial) && GenApi::IsReadable(ptrSerial)) {
            s = ptrSerial->GetValue().c_str();
        }
    } catch (...) {}

    if (s.empty()) {
        bool wasInit = cam->IsInitialized();
        if (!wasInit) cam->Init();
        try {
            s = cam->DeviceSerialNumber.GetValue().c_str();
        } catch (...) {}
        if (!wasInit) cam->DeInit();
    }
    return s;
}

static CameraPtr findCameraBySerial(
    const CameraList & camList, const std::string & serial)
{
    for (unsigned int i = 0; i < camList.GetSize(); ++i) {
        CameraPtr cam = camList.GetByIndex(i);
        if (getCameraSerial(cam) == serial) return cam;
    }
    return nullptr;
}

static void setEnum(CameraPtr & cam, const std::string & node_name, const std::string & value)
{
    INodeMap & nm = cam->GetNodeMap();
    CEnumerationPtr node = nm.GetNode(node_name.c_str());
    if (!IsAvailable(node) || !IsWritable(node)) return;
    CEnumEntryPtr entry = node->GetEntryByName(value.c_str());
    if (!IsAvailable(entry) || !IsReadable(entry)) return;
    node->SetIntValue(entry->GetValue());
}

static void setFloat(CameraPtr & cam, const std::string & node_name, double value)
{
    INodeMap & nm = cam->GetNodeMap();
    CFloatPtr node = nm.GetNode(node_name.c_str());
    if (!IsAvailable(node) || !IsWritable(node)) return;
    double min_val = node->GetMin();
    double max_val = node->GetMax();
    value = std::clamp(value, min_val, max_val);
    node->SetValue(value);
}

static void setBool(CameraPtr & cam, const std::string & node_name, bool value)
{
    INodeMap & nm = cam->GetNodeMap();
    CBooleanPtr node = nm.GetNode(node_name.c_str());
    if (!IsAvailable(node) || !IsWritable(node)) return;
    node->SetValue(value);
}

static void setInt(CameraPtr & cam, const std::string & node_name, int64_t value)
{
    INodeMap & nm = cam->GetNodeMap();
    CIntegerPtr node = nm.GetNode(node_name.c_str());
    if (!IsAvailable(node) || !IsWritable(node)) return;
    node->SetValue(value);
}

// Never interpret a missing or gated node as false.
static std::string readNode(CameraPtr cam, const char * name)
{
    try {
        INode * node = cam->GetNodeMap().GetNode(name);
        if (!node || !IsAvailable(node)) return "unavailable";
        if (!IsReadable(node)) return "unreadable";
        CValuePtr value(node);
        return value->ToString().c_str();
    } catch (const Spinnaker::Exception & e) {
        return std::string("error:") + e.what();
    }
}

static bool nodeFalse(const std::string & value) {
    return value == "false" || value == "0" || value == "False";
}

static FrameMetadata readSettings(CameraPtr cam)
{
    FrameMetadata result;
    for (const char * name : {
        "DeviceModelName", "DeviceSerialNumber", "DeviceFirmwareVersion", "PixelFormat",
        "PixelColorFilter", "PixelSize", "AdcBitDepth", "PixelDynamicRangeMin",
        "PixelDynamicRangeMax", "Width", "Height", "WidthMax", "HeightMax", "OffsetX", "OffsetY",
        "BinningSelector", "BinningHorizontal", "BinningVertical", "DecimationSelector",
        "DecimationHorizontal", "DecimationVertical", "ReverseX", "ReverseY", "IspEnable",
        "GammaEnable", "Gamma", "LUTSelector", "LUTEnable", "ColorTransformationSelector",
        "ColorTransformationEnable", "SaturationEnable", "SharpeningEnable", "BlackLevel",
        "BlackLevelClampingEnable", "BalanceWhiteAuto", "ExposureAuto", "ExposureMode",
        "GainAuto", "GainSelector", "Gain", "ExposureTime", "AcquisitionMode", "AcquisitionFrameRateEnable", "AcquisitionFrameRate",
        "AcquisitionResultingFrameRate", "DeviceLinkThroughputLimit", "TestPattern",
        "TriggerMode", "TriggerSelector", "TriggerSource", "TriggerActivation", "TriggerOverlap",
        "TriggerDelay", "ChunkModeActive"}) result[name] = readNode(cam, name);
    return result;
}

static void readWhiteBalance(CameraPtr cam, FrameMetadata & metadata)
{
    const auto original = readNode(cam, "BalanceRatioSelector");
    for (const char * channel : {"Red", "Blue"}) {
        setEnum(cam, "BalanceRatioSelector", channel);
        const bool selected = readNode(cam, "BalanceRatioSelector") == channel;
        metadata[std::string("BalanceRatio") + channel] = selected ?
            readNode(cam, "BalanceRatio") : "unavailable";
    }
    setEnum(cam, "BalanceRatioSelector", original);
    metadata["BalanceRatioSource"] = "node_sample_after_receipt_not_frame_latched";
}

// ─────────────────────────────────────────────────────────────────────────────
// SpinnakerGrabber
// ─────────────────────────────────────────────────────────────────────────────

SpinnakerGrabber::SpinnakerGrabber(const CameraConfig & cfg)
: cfg_(cfg)
{
    if (cfg_.acquisition_mode != "legacy" && cfg_.acquisition_mode != "raw_bayer")
        throw std::invalid_argument("acquisition_mode must be legacy or raw_bayer");
    if (!std::isfinite(cfg_.frame_rate) || cfg_.frame_rate <= 0)
        throw std::invalid_argument("frame_rate must be positive and finite");
    if (cfg_.acquisition_mode == "raw_bayer" && cfg_.raw_pixel_format != "BayerRG12p" &&
        cfg_.raw_pixel_format != "BayerRG8")
        throw std::invalid_argument("raw_pixel_format must be BayerRG12p or BayerRG8");
    system_ = System::GetInstance();
    CameraList camList = system_->GetCameras();
    const unsigned int num_cams = camList.GetSize();

    std::cout << "[SpinnakerGrabber] Found " << num_cams << " camera(s) attached.\n";

    // Try finding configured serials first
    if (!cfg_.serial_left.empty()) {
        cam_left_ = findCameraBySerial(camList, cfg_.serial_left);
    }
    if (!cfg_.serial_right.empty()) {
        cam_right_ = findCameraBySerial(camList, cfg_.serial_right);
    }

    if (cfg_.acquisition_mode == "raw_bayer" &&
        ((cfg_.serial_left.empty() != cfg_.serial_right.empty()) ||
         (!cfg_.serial_left.empty() && !cam_left_) ||
         (!cfg_.serial_right.empty() && !cam_right_) ||
         (cam_left_ && cam_right_ && getCameraSerial(cam_left_) == getCameraSerial(cam_right_)))) {
        camList.Clear();
        cam_left_ = nullptr;
        cam_right_ = nullptr;
        system_->ReleaseInstance();
        system_ = nullptr;
        throw std::runtime_error("raw_bayer requires two distinct cameras matching configured serials");
    }

    // Auto-detection fallback: "believe in what you get from cameras"
    if (!cam_left_ || !cam_right_) {
        if (num_cams >= 2) {
            std::cout << "[SpinnakerGrabber] Configured serials ("
                      << cfg_.serial_left << ", " << cfg_.serial_right
                      << ") not matched. Auto-assigning first two detected cameras.\n";
            std::vector<std::pair<std::string, CameraPtr>> detected;
            for (unsigned int i = 0; i < num_cams; ++i) {
                CameraPtr c = camList.GetByIndex(i);
                std::string s = getCameraSerial(c);
                detected.push_back({s, c});
            }
            // Sort by serial to ensure deterministic left/right assignment
            std::sort(detected.begin(), detected.end(),
                      [](const auto & a, const auto & b) { return a.first < b.first; });

            cfg_.serial_left  = detected[0].first;
            cam_left_         = detected[0].second;
            cfg_.serial_right = detected[1].first;
            cam_right_        = detected[1].second;

            std::cout << "[SpinnakerGrabber] Selected Left: " << cfg_.serial_left
                      << ", Right: " << cfg_.serial_right << "\n";
        } else {
            camList.Clear();
            throw std::runtime_error("SpinnakerGrabber: Need at least 2 cameras connected, but found " +
                                     std::to_string(num_cams));
        }
    }

    camList.Clear();

    // Preserve the legacy 75% frame-period arrival tolerance.
    if (cfg_.sync_tolerance_ms > 0.0) {
        sync_tol_ms_ = cfg_.sync_tolerance_ms;
    } else {
        double frame_period_ms = (cfg_.frame_rate > 0.0) ? (1000.0 / cfg_.frame_rate) : 33.3;
        sync_tol_ms_ = frame_period_ms * 0.75; // allow up to 75% frame period difference
    }
}

SpinnakerGrabber::~SpinnakerGrabber()
{
    stop();
}

GrabberStats SpinnakerGrabber::stats() const
{
    GrabberStats s;
    s.left_frames        = n_left_.load();
    s.right_frames       = n_right_.load();
    s.pairs              = n_pairs_.load();
    s.dropped_unmatched  = n_dropped_.load();
    s.incomplete         = n_incomplete_.load();
    return s;
}

void SpinnakerGrabber::configureCamera(CameraPtr cam, bool is_left)
{
    auto & settings = is_left ? left_settings_ : right_settings_;
    const bool raw_mode = cfg_.acquisition_mode == "raw_bayer";
    if (raw_mode) {
        if (readNode(cam, "DeviceModelName").find("BFS-U3-50S4C") == std::string::npos)
            throw std::runtime_error("raw_bayer profile requires BFS-U3-50S4C cameras");
        setEnum(cam, "AcquisitionMode", "Continuous");
        // Reset persisted geometry, including binning=1 (legacy only writes >1).
        setEnum(cam, "BinningSelector", "All");
        setInt(cam, "BinningHorizontal", 1);
        setInt(cam, "BinningVertical", 1);
        setEnum(cam, "DecimationSelector", "All");
        setInt(cam, "DecimationHorizontal", 1);
        setInt(cam, "DecimationVertical", 1);
        setInt(cam, "OffsetX", 0);
        setInt(cam, "OffsetY", 0);
        setBool(cam, "ReverseX", false);
        setBool(cam, "ReverseY", false);
        for (const char * dimension : {"Width", "Height"}) {
            CIntegerPtr node = cam->GetNodeMap().GetNode(dimension);
            if (IsAvailable(node) && IsWritable(node)) node->SetValue(node->GetMax());
        }
    }
    // ── Pixel format — keep as raw Bayer ─────────────────────────────────────
    const std::string pixel_format = raw_mode ? cfg_.raw_pixel_format : "BayerRG8";
    setEnum(cam, "PixelFormat", pixel_format);
    if (raw_mode && pixel_format == "BayerRG12p") {
        setEnum(cam, "AdcBitDepth", "Bit12");
    }

    // Host CCM is applied after demosaicing; avoid applying a second camera CCM.
    if (cfg_.host_color_correction) {
        CBooleanPtr enabled = cam->GetNodeMap().GetNode("ColorTransformationEnable");
        if (IsAvailable(enabled)) {
            if (IsWritable(enabled)) enabled->SetValue(false);
            if (!IsReadable(enabled) || enabled->GetValue())
                throw std::runtime_error("Cannot disable camera CCM for host color correction");
        }
    }

    // ── Binning ───────────────────────────────────────────────────────────────
    if (!raw_mode && cfg_.binning > 1) {
        setInt(cam, "BinningHorizontal", cfg_.binning);
        setInt(cam, "BinningVertical",   cfg_.binning);
    }

    // ── Frame rate & Exposure ─────────────────────────────────────────────────
    setBool(cam, "AcquisitionFrameRateEnable", true);
    setFloat(cam, "AcquisitionFrameRate", cfg_.frame_rate);

    setEnum(cam, "ExposureAuto", "Off");
    setEnum(cam, "ExposureMode", "Timed");
    // Max exposure time safely below frame period to avoid frame drops
    double max_safe_exp_us = (cfg_.frame_rate > 0.0) ? (1000000.0 / cfg_.frame_rate) - 500.0 : 33000.0;
    double exp_us = std::min(cfg_.exposure_time_us, max_safe_exp_us);
    setFloat(cam, "ExposureTime", exp_us);

    // ── Gain ──────────────────────────────────────────────────────────────────
    if (cfg_.gain_auto) {
        setEnum(cam, "GainAuto", "Continuous");
    } else {
        setEnum(cam, "GainAuto", "Off");
        setFloat(cam, "Gain", cfg_.gain_db);
    }

    // ── White balance ─────────────────────────────────────────────────────────
    if (!raw_mode && cfg_.balance_white_auto) {
        setEnum(cam, "BalanceWhiteAuto", "Continuous");
    } else {
        setEnum(cam, "BalanceWhiteAuto", "Off");
    }

    if (raw_mode) {
        // Try disabling individual processing stages before ISP gates their nodes.
        setBool(cam, "GammaEnable", false);
        setEnum(cam, "LUTSelector", "LUT1");
        setBool(cam, "LUTEnable", false);
        setEnum(cam, "ColorTransformationSelector", "RGBtoRGB");
        setBool(cam, "ColorTransformationEnable", false);
        setBool(cam, "SaturationEnable", false);
        setBool(cam, "SharpeningEnable", false);
        readWhiteBalance(cam, settings);
        for (const char * name : {"GammaEnable", "LUTEnable", "ColorTransformationEnable"})
            settings[std::string(name) + "BeforeIspBypass"] = readNode(cam, name);
        setBool(cam, "IspEnable", false);
        if (pixel_format == "BayerRG12p") {
            // Retry after bypass in case ISP dependencies gated this node earlier.
            setEnum(cam, "AdcBitDepth", "Bit12");
            if (readNode(cam, "AdcBitDepth") != "Bit12")
                throw std::runtime_error("BayerRG12p requires verified 12-bit ADC (AdcBitDepth=Bit12)");
            setFloat(cam, "AcquisitionFrameRate", cfg_.frame_rate);
            setFloat(cam, "ExposureTime", exp_us);
        }
        // A verified ISP bypass is mandatory. Gated gamma/LUT nodes remain unknown,
        // never silently reported as disabled.
        if (!nodeFalse(readNode(cam, "IspEnable")))
            throw std::runtime_error("raw_bayer requires readable, disabled IspEnable");
        for (const char * stage : {"GammaEnable", "LUTEnable", "ColorTransformationEnable"}) {
            const auto value = readNode(cam, stage);
            if (value == "true" || value == "True" || value == "1")
                throw std::runtime_error(std::string("Processing stage still enabled: ") + stage);
        }
        if (readNode(cam, "AcquisitionMode") != "Continuous")
            throw std::runtime_error("Cannot verify continuous acquisition mode");
        if (readNode(cam, "PixelFormat") != pixel_format ||
            readNode(cam, "Width") != "2448" || readNode(cam, "Height") != "2048" ||
            readNode(cam, "OffsetX") != "0" || readNode(cam, "OffsetY") != "0" ||
            !nodeFalse(readNode(cam, "ReverseX")) || !nodeFalse(readNode(cam, "ReverseY")))
            throw std::runtime_error("raw_bayer requires full 2448x2048 with requested pixel format, zero ROI offset, no mirrors");
    }

    // ── Chunk data (FrameID + Timestamp) ──────────────────────────────────────
    setBool(cam, "ChunkModeActive", true);

    auto enableChunk = [&](const std::string & selector) {
        setEnum(cam, "ChunkSelector", selector);
        setBool(cam, "ChunkEnable", true);
    };
    enableChunk("FrameID");
    enableChunk("Timestamp");
    enableChunk("ExposureTime");
    enableChunk("Gain");
    for (const char * name : {"FrameID", "Timestamp", "ExposureTime", "Gain"}) {
        setEnum(cam, "ChunkSelector", name);
        settings[std::string("ChunkEnable_") + name] =
            readNode(cam, "ChunkSelector") == name ? readNode(cam, "ChunkEnable") : "unavailable";
    }

    // ── Trigger ───────────────────────────────────────────────────────────────
    if (cfg_.trigger_mode) {
        setEnum(cam, "TriggerMode", "Off");
        setEnum(cam, "LineSelector", cfg_.trigger_source);
        setEnum(cam, "LineMode",      "Input");
        setEnum(cam, "TriggerSelector", "FrameStart");
        setEnum(cam, "TriggerSource", cfg_.trigger_source);
        setEnum(cam, "TriggerActivation", cfg_.trigger_activation);
        setEnum(cam, "TriggerOverlap",  "ReadOut");
        setFloat(cam, "TriggerDelay",   static_cast<double>(cfg_.trigger_delay_us));
        setEnum(cam, "TriggerMode",     "On");
    } else {
        setEnum(cam, "TriggerMode", "Off");
    }

    if (raw_mode && (readNode(cam, "TriggerMode") != (cfg_.trigger_mode ? "On" : "Off") ||
        (cfg_.trigger_mode && (readNode(cam, "TriggerSource") != cfg_.trigger_source ||
         readNode(cam, "TriggerActivation") != cfg_.trigger_activation))))
        throw std::runtime_error("Cannot verify requested trigger configuration");

    // ── Stream buffer ─────────────────────────────────────────────────────────
    INodeMap & sNodeMap = cam->GetTLStreamNodeMap();
    CEnumerationPtr bufHandling = sNodeMap.GetNode("StreamBufferHandlingMode");
    if (IsAvailable(bufHandling) && IsWritable(bufHandling)) {
        CEnumEntryPtr entry = bufHandling->GetEntryByName("NewestOnly");
        if (IsAvailable(entry)) bufHandling->SetIntValue(entry->GetValue());
    }

    for (const auto & [name, value] : readSettings(cam)) settings[name] = value;
    settings["acquisition_mode"] = cfg_.acquisition_mode;
    settings["host_processing"] = "none";
    settings["raw_processing_evidence"] = raw_mode ?
        "IspEnable_readback_false; gated_stages_unknown_see_individual_readbacks" : "legacy";
    settings["ExposureTime_node_at_configuration_us"] = readNode(cam, "ExposureTime");
    settings["Gain_node_at_configuration_dB"] = readNode(cam, "Gain");
    settings["settings_source"] = "node_readback_before_acquisition";
    settings["white_balance_application"] = raw_mode ? "ISP_bypassed" : "camera_ISP_dependent";
    std::cout << "[SpinnakerGrabber] effective settings " << metadataJson(settings) << "\n";

    std::cout << "[SpinnakerGrabber] Camera (" << (is_left ? "Left" : "Right")
              << " " << (is_left ? cfg_.serial_left : cfg_.serial_right)
              << ") configured: " << (cfg_.trigger_mode ? "HW Trigger (" + cfg_.trigger_source + ")" : "Continuous")
              << ", FPS target=" << cfg_.frame_rate
              << ", Exp=" << exp_us << " us\n";
}
void SpinnakerGrabber::configurePTP(Spinnaker::CameraPtr cam)
{
    INodeMap& nodeMap = cam->GetNodeMap();

    CBooleanPtr enable = nodeMap.GetNode("GevIEEE1588");

    if (!IsWritable(enable))
        throw std::runtime_error("PTP not supported");

    enable->SetValue(false);

    CEnumerationPtr mode =
        nodeMap.GetNode("GevIEEE1588Mode");

    if (IsWritable(mode))
    {
        CEnumEntryPtr slave = mode->GetEntryByName("SlaveOnly");

        if (IsReadable(slave))
            mode->SetIntValue(slave->GetValue());
    }

    enable->SetValue(true);
}
void SpinnakerGrabber::start()
{
    if (running_.load()) return;

    try {
        if (!cam_left_->IsInitialized())  cam_left_->Init();
        if (!cam_right_->IsInitialized()) cam_right_->Init();
        // configurePTP(cam_left_);
        // configurePTP(cam_right_);
        configureCamera(cam_left_, true);
        configureCamera(cam_right_, false);
        // Arm BOTH cameras before starting the external trigger.
        cam_left_->BeginAcquisition();
        cam_right_->BeginAcquisition();
    } catch (...) { stop(); throw; }

    running_.store(true);

    left_grab_thread_  = std::thread(&SpinnakerGrabber::grabThread, this, cam_left_,  true);
    right_grab_thread_ = std::thread(&SpinnakerGrabber::grabThread, this, cam_right_, false);
    sync_thread_       = std::thread(&SpinnakerGrabber::syncThread, this);
}

void SpinnakerGrabber::stop()
{
    if (!system_) return;
    running_.store(false);

    cv_.notify_all();

    if (left_grab_thread_.joinable())  left_grab_thread_.join();
    if (right_grab_thread_.joinable()) right_grab_thread_.join();
    if (sync_thread_.joinable())       sync_thread_.join();

    left_queue_.clear();
    right_queue_.clear();

    for (CameraPtr cam : {cam_left_, cam_right_}) {
        try {
            if (cam && cam->IsStreaming()) cam->EndAcquisition();
            if (cam && cam->IsInitialized()) cam->DeInit();
        } catch (const Spinnaker::Exception & e) {
            std::cerr << "SpinnakerGrabber::stop exception: " << e.what() << "\n";
        }
    }

    cam_left_ = nullptr;
    cam_right_ = nullptr;

    if (system_) {
        system_->ReleaseInstance();
        system_ = nullptr;
    }
}

void SpinnakerGrabber::grabThread(CameraPtr cam, bool is_left)
{
    int consecutive_errors = 0;

    while (running_.load()) {
        try {
            ImagePtr raw = cam->GetNextImage(cfg_.acquire_timeout_ms);

            if (raw->IsIncomplete()) {
                raw->Release();
                n_incomplete_++;
                continue;
            }

            auto now_ns = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count());

            // RAII guarantees SDK buffer return even if metadata/copy throws.
            auto release = std::shared_ptr<void>(raw->GetData(), [raw](void *) { raw->Release(); });
            RawFrame frame;
            frame.metadata = is_left ? left_settings_ : right_settings_;
            frame.frame_id = raw->GetFrameID();
            frame.timestamp_ns = raw->GetTimeStamp();
            frame.received_at = std::chrono::steady_clock::now();
            frame.host_ns = now_ns;
            auto & metadata = frame.metadata;
            metadata["camera"] = is_left ? "left" : "right";
            metadata["serial"] = is_left ? cfg_.serial_left : cfg_.serial_right;
            metadata["frame_id"] = std::to_string(frame.frame_id);
            metadata["timestamp_ns"] = std::to_string(frame.timestamp_ns);
            metadata["timestamp_clock"] = "camera_clock_unmapped";
            metadata["host_receipt_ns"] = std::to_string(now_ns);
            metadata["pixel_format"] = raw->GetPixelFormatName().c_str();
            const bool packed12 = cfg_.acquisition_mode == "raw_bayer" && cfg_.raw_pixel_format == "BayerRG12p";
            if (raw->GetPixelFormat() != (packed12 ? PixelFormat_BayerRG12p : PixelFormat_BayerRG8))
                throw std::runtime_error("Unexpected Bayer payload; refusing to mislabel format/CFA");
            if (packed12 && raw->GetWidth() % 2 != 0)
                throw std::runtime_error("BayerRG12p requires even width in this capture path");
            const auto row_bytes = packed12 ? raw->GetWidth() * 3 / 2 : raw->GetWidth();
            metadata["cfa"] = "RGGB"; // PFNC BayerRG8: R G / G B at delivered origin.
            metadata["width"] = std::to_string(raw->GetWidth());
            metadata["height"] = std::to_string(raw->GetHeight());
            metadata["sdk_stride_bytes"] = std::to_string(raw->GetStride());
            metadata["valid_bits"] = packed12 ? "12" : "8";
            metadata["storage_bits"] = packed12 ? "12_packed" : "8";
            metadata["bit_alignment"] = packed12 ? "PFNC_12p_lsb_first_2_pixels_in_3_bytes" : "LSB=MSB_for_8_bit_unpacked";
            metadata["packing"] = packed12 ? "PFNC_BayerRG12p_not_BayerRG12Packed" : "unpacked";
            metadata["row_bytes"] = std::to_string(row_bytes);
            metadata["ExposureTime_us"] = "unavailable";
            metadata["Gain_dB"] = "unavailable";
            // Only chunk values are exposure-latched. Never substitute a current
            // node value and pretend it belongs to this image.
            try { metadata["ExposureTime_us"] = std::to_string(raw->GetChunkData().GetExposureTime()); }
            catch (const Spinnaker::Exception &) {}
            try { metadata["Gain_dB"] = std::to_string(raw->GetChunkData().GetGain()); }
            catch (const Spinnaker::Exception &) {}
            metadata["exposure_gain_source"] = "chunk_or_unavailable";
            if (cfg_.acquisition_mode == "legacy") readWhiteBalance(cam, metadata);
            cv::Mat view(static_cast<int>(raw->GetHeight()), static_cast<int>(row_bytes),
                         CV_8UC1, raw->GetData(), raw->GetStride());
            frame.image = view.clone(); // sole acquisition copy; releases USB buffers promptly
            metadata["stride_bytes"] = std::to_string(frame.image.step[0]);
            release.reset();

            consecutive_errors = 0;

            {
                std::lock_guard<std::mutex> lock(mtx_);
                auto & q = is_left ? left_queue_ : right_queue_;
                if (q.size() >= kQueueDepth) {
                    q.pop_front();
                    n_dropped_++;
                }
                q.push_back(std::move(frame));
                if (is_left) n_left_++; else n_right_++;
            }
            cv_.notify_one();

        } catch (const std::exception & e) {
            if (!running_.load()) break;

            ++consecutive_errors;
            std::cerr << "SpinnakerGrabber grab error ["
                      << (is_left ? "left" : "right") << "] "
                      << consecutive_errors << "/" << cfg_.max_consecutive_errors
                      << ": " << e.what() << "\n";

            if (consecutive_errors >= cfg_.max_consecutive_errors) {
                std::cerr << "SpinnakerGrabber: camera "
                          << (is_left ? "left" : "right")
                          << " appears disconnected — triggering shutdown!\n";
                running_.store(false);
                cv_.notify_all();
                rclcpp::shutdown();
                break;
            }
        }
    }
}

void SpinnakerGrabber::syncThread()
{
    const int64_t tol_ns = static_cast<int64_t>(sync_tol_ms_ * 1e6);

    while (running_.load()) {
        RawFrame left_frame;
        RawFrame right_frame;
        bool matched = false;

        {
            std::unique_lock<std::mutex> lock(mtx_);
            cv_.wait_for(lock, std::chrono::milliseconds(100), [this] {
                return (!left_queue_.empty() && !right_queue_.empty()) || !running_.load();
            });

            if (!running_.load()) break;

            while (!left_queue_.empty() && !right_queue_.empty()) {
                const auto & l = left_queue_.front();
                const auto & r = right_queue_.front();

                // If hardware trigger with matching FrameIDs
                if (cfg_.trigger_mode && l.frame_id == r.frame_id) {
                    left_frame = std::move(left_queue_.front());
                    right_frame = std::move(right_queue_.front());
                    left_queue_.pop_front();
                    right_queue_.pop_front();
                    matched = true;
                    break;
                }

                // Match by arrival host timestamp (ns)
                int64_t dt_ns = static_cast<int64_t>(l.host_ns) - static_cast<int64_t>(r.host_ns);

                if (std::abs(dt_ns) <= tol_ns) {
                    left_frame = std::move(left_queue_.front());
                    right_frame = std::move(right_queue_.front());
                    left_queue_.pop_front();
                    right_queue_.pop_front();
                    matched = true;
                    break;
                } else if (dt_ns > tol_ns) {
                    // Left arrived later than right -> Right is too old, discard right
                    right_queue_.pop_front();
                    n_dropped_++;
                } else {
                    // Right arrived later than left -> Left is too old, discard left
                    left_queue_.pop_front();
                    n_dropped_++;
                }
            }
        }

        if (matched) {
            n_pairs_++;
            if (callback_) {
                callback_(left_frame, right_frame);
            }
        }
    }
}

}  // namespace passive_stereo_capture
