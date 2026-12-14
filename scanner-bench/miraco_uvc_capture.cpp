#define _CRT_SECURE_NO_WARNINGS
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <vector>
#include <string>
#include <fstream>
#include <algorithm>

#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mf.lib")
#pragma comment(lib, "mfreadwrite.lib")
#pragma comment(lib, "mfuuid.lib")
#pragma comment(lib, "ole32.lib")

// Factory Calibration recovered for MIRACO S/N A23B12265D6I01M27
// Default UVC Mode 6 (800x1200 @ 30fps Y16) streams the Near-Mode optical pair (fx=1147.035)
struct MiracoCalib {
    float depthScaleMm = 0.1f;
    // Depth 800x600 (Near optical pair, subproject 01032024211911)
    float d_fx = 1147.035f, d_fy = 1147.035f, d_cx = 185.689f, d_cy = 342.142f;
    // RGB scaled from 800x600 base -> 2000x1500 (x2.5)
    float r_fx = 615.420f * 2.5f, r_fy = 616.942f * 2.5f;
    float r_cx = 401.618f * 2.5f, r_cy = 297.988f * 2.5f;
    // Left-IR Depth -> RGB extrinsics (mm), Revopoint convention: P_rgb = R * (P_depth + T)
    float R[9] = {
        0.9921f, -0.0006f, -0.1254f,
        0.0017f,  1.0000f,  0.0086f,
        0.1254f, -0.0088f,  0.9921f
    };
    float T[3] = { 19.543f, 0.046f, 2.819f };
};

#pragma pack(push, 1)
struct PlyVertex {
    float x, y, z;
    float nx, ny, nz;
    uint8_t r, g, b, a;
};
#pragma pack(pop)

static uint8_t clampU8(int v) {
    return uint8_t(v < 0 ? 0 : (v > 255 ? 255 : v));
}

static void nv12ToRgb888(const uint8_t* nv12, int W, int H, std::vector<uint8_t>& rgb) {
    rgb.resize(size_t(W) * size_t(H) * 3);
    const uint8_t* yPlane = nv12;
    const uint8_t* uvPlane = nv12 + size_t(W) * size_t(H);
    for (int y = 0; y < H; ++y) {
        const uint8_t* yRow = yPlane + size_t(y) * size_t(W);
        const uint8_t* uvRow = uvPlane + size_t(y / 2) * size_t(W);
        for (int x = 0; x < W; ++x) {
            int Y = int(yRow[x]);
            int U = int(uvRow[(x & ~1) + 0]) - 128;
            int V = int(uvRow[(x & ~1) + 1]) - 128;
            int C = Y - 16;
            if (C < 0) C = 0;
            int R = (298 * C + 409 * V + 128) >> 8;
            int G = (298 * C - 100 * U - 208 * V + 128) >> 8;
            int B = (298 * C + 516 * U + 128) >> 8;
            size_t o = (size_t(y) * size_t(W) + size_t(x)) * 3;
            rgb[o + 0] = clampU8(R);
            rgb[o + 1] = clampU8(G);
            rgb[o + 2] = clampU8(B);
        }
    }
}

static bool captureDeviceFrame(IMFActivate* pAct, DWORD mediaTypeIdx, int maxWarmupFrames, bool waitValidZ16, std::vector<uint8_t>& outBuf) {
    IMFMediaSource* pSource = nullptr;
    if (FAILED(pAct->ActivateObject(IID_PPV_ARGS(&pSource))) || !pSource) return false;

    IMFSourceReader* pReader = nullptr;
    if (FAILED(MFCreateSourceReaderFromMediaSource(pSource, nullptr, &pReader)) || !pReader) {
        pSource->Release();
        return false;
    }

    IMFMediaType* pType = nullptr;
    if (SUCCEEDED(pReader->GetNativeMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, mediaTypeIdx, &pType))) {
        pReader->SetCurrentMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, pType);
        pType->Release();
    }

    bool ok = false;
    for (int f = 0; f < maxWarmupFrames; ++f) {
        DWORD sIdx = 0, flags = 0;
        LONGLONG ts = 0;
        IMFSample* pSample = nullptr;
        HRESULT hr = pReader->ReadSample((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &sIdx, &flags, &ts, &pSample);
        if (FAILED(hr)) break;
        if (pSample) {
            IMFMediaBuffer* pBuf = nullptr;
            if (SUCCEEDED(pSample->ConvertToContiguousBuffer(&pBuf)) && pBuf) {
                BYTE* ptr = nullptr;
                DWORD maxL = 0, curL = 0;
                if (SUCCEEDED(pBuf->Lock(&ptr, &maxL, &curL)) && ptr && curL > 0) {
                    outBuf.assign(ptr, ptr + curL);
                    ok = true;
                    pBuf->Unlock();
                }
                pBuf->Release();
            }
            pSample->Release();
        }
        // On cold UVC wake, MIRACO's 850nm projector + auto-exposure takes ~10-20 frames to lock stereo depth:
        if (ok && waitValidZ16 && f >= 6 && outBuf.size() >= 960000) {
            const uint16_t* z = reinterpret_cast<const uint16_t*>(outBuf.data());
            size_t good = 0;
            for (int i = 0; i < 800 * 600; i += 8) {
                if (z[i] >= 1200 && z[i] <= 30000) good++;
            }
            if (good >= 1500) break; // >= 2.5% valid stereo depth locked -> done warming up!
        } else if (ok && !waitValidZ16 && f >= 6) {
            break;
        }
    }

    pReader->Release();
    pSource->Shutdown();
    pSource->Release();
    return ok;
}

static bool writeBinaryPly(const std::string& path, const std::vector<PlyVertex>& verts) {
    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    out << "ply\n"
        << "format binary_little_endian 1.0\n"
        << "comment captured headless from MIRACO UVC (big-boi-laser Module 1)\n"
        << "element vertex " << verts.size() << "\n"
        << "property float x\n"
        << "property float y\n"
        << "property float z\n"
        << "property float nx\n"
        << "property float ny\n"
        << "property float nz\n"
        << "property uchar red\n"
        << "property uchar green\n"
        << "property uchar blue\n"
        << "property uchar alpha\n"
        << "end_header\n";
    out.write(reinterpret_cast<const char*>(verts.data()), verts.size() * sizeof(PlyVertex));
    return out.good();
}

int main(int argc, char** argv) {
    std::string outDir = (argc > 1) ? argv[1] : ".";
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    MFStartup(MF_VERSION);

    IMFAttributes* pConfig = nullptr;
    MFCreateAttributes(&pConfig, 1);
    pConfig->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);

    IMFActivate** ppDevices = nullptr;
    UINT32 count = 0;
    MFEnumDeviceSources(pConfig, &ppDevices, &count);

    IMFActivate* pDepthAct = nullptr;
    IMFActivate* pRgbAct = nullptr;
    for (UINT32 i = 0; i < count; ++i) {
        wchar_t* wName = nullptr; UINT32 len = 0;
        ppDevices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &wName, &len);
        if (wName) {
            if (std::wstring(wName) == L"DepthCam") pDepthAct = ppDevices[i];
            else if (std::wstring(wName) == L"RGBCam") pRgbAct = ppDevices[i];
            CoTaskMemFree(wName);
        }
    }

    if (!pDepthAct || !pRgbAct) {
        std::printf("[ERROR] Could not find both DepthCam and RGBCam over UVC (found count=%u)\n", count);
        return 1;
    }

    std::vector<uint8_t> rawDepth, rawRgbNv12;
    std::printf("[1/3] Capturing live 800x1200 Z16+IR frame from DepthCam (Mode 6 @ 30fps)...\n");
    if (!captureDeviceFrame(pDepthAct, 6, 36, true, rawDepth) || rawDepth.size() < 960000) {
        std::printf("[ERROR] DepthCam capture failed (bytes=%zu)\n", rawDepth.size());
        return 2;
    }
    std::printf("[2/3] Capturing live 2000x1500 NV12 color frame from RGBCam (Mode 0 @ 30fps)...\n");
    if (!captureDeviceFrame(pRgbAct, 0, 12, false, rawRgbNv12) || rawRgbNv12.size() < 4500000) {
        std::printf("[ERROR] RGBCam capture failed (bytes=%zu)\n", rawRgbNv12.size());
        return 3;
    }

    const int dW = 800, dH = 600;
    const int rW = 2000, rH = 1500;
    std::vector<uint8_t> rgb888;
    nv12ToRgb888(rawRgbNv12.data(), rW, rH, rgb888);

    const uint16_t* z16 = reinterpret_cast<const uint16_t*>(rawDepth.data());
    // Bytes 960,000..1,439,999 of Mode 6 (800x1200 Y16) contain the synchronized 800x600 Left-IR (850nm) image!
    const uint8_t* leftIr = (rawDepth.size() >= 1440000) ? (rawDepth.data() + 960000) : nullptr;
    MiracoCalib cal;

    // Compute ambient lighting & IR interference telemetry directly from raw sensor planes
    size_t validDepthPx = 0, irSatPx = 0, rgbDarkPx = 0;
    double irSum = 0.0, rgbLumaSum = 0.0;
    for (int i = 0; i < dW * dH; ++i) {
        if (z16[i] > 1200 && z16[i] < 30000) validDepthPx++;
        if (leftIr) {
            uint8_t irv = leftIr[i];
            irSum += double(irv);
            if (irv >= 245) irSatPx++;
        }
    }
    const size_t rgbStep = 16;
    size_t rgbSamples = 0;
    for (size_t off = 0; off + 2 < rgb888.size(); off += 3 * rgbStep) {
        double luma = 0.299 * rgb888[off] + 0.587 * rgb888[off + 1] + 0.114 * rgb888[off + 2];
        rgbLumaSum += luma;
        if (luma < 28.0) rgbDarkPx++;
        rgbSamples++;
    }
    double depthValidPct = 100.0 * double(validDepthPx) / double(dW * dH);
    double irMean        = leftIr ? (irSum / double(dW * dH)) : 90.0;
    double irSatPct      = leftIr ? (100.0 * double(irSatPx) / double(dW * dH)) : 0.0;
    double rgbLumaMean   = rgbSamples ? (rgbLumaSum / double(rgbSamples)) : 120.0;
    double rgbDarkPct    = rgbSamples ? (100.0 * double(rgbDarkPx) / double(rgbSamples)) : 0.0;

    const char* ambientRegime = "NOMINAL";
    if (irSatPct > 12.0 || (depthValidPct < 22.0 && rgbLumaMean > 135.0)) {
        ambientRegime = "DAYLIGHT_IR_WASHOUT";
    } else if (rgbLumaMean < 35.0 || rgbDarkPct > 65.0) {
        ambientRegime = "LOW_LIGHT_DARK";
    }

    std::vector<float> px(size_t(dW * dH), 0.f), py(size_t(dW * dH), 0.f), pz(size_t(dW * dH), 0.f);
    for (int v = 0; v < dH; ++v) {
        for (int u = 0; u < dW; ++u) {
            size_t idx = size_t(v) * size_t(dW) + size_t(u);
            uint16_t raw = z16[idx];
            if (raw == 0 || raw >= 65000) continue;
            float z_mm = float(raw) * cal.depthScaleMm;
            // Valid MIRACO Near+Far working range filter (120 mm .. 3000 mm)
            if (z_mm < 120.0f || z_mm > 3000.0f) continue;
            px[idx] = (float(u) - cal.d_cx) * z_mm / cal.d_fx;
            py[idx] = (float(v) - cal.d_cy) * z_mm / cal.d_fy;
            pz[idx] = z_mm;
        }
    }

    std::vector<PlyVertex> vertsMm, vertsMeters;
    vertsMm.reserve(300000);
    vertsMeters.reserve(300000);

    // Also build an 800x600 RGB-mapped preview image (PPM) to verify Depth->RGB registration visually
    std::vector<uint8_t> previewRgb(size_t(dW * dH * 3), 0);

    for (int v = 1; v < dH - 1; ++v) {
        for (int u = 1; u < dW - 1; ++u) {
            size_t idx = size_t(v) * size_t(dW) + size_t(u);
            float z = pz[idx];
            if (z <= 0.f) continue;

            // Require smooth neighbors (reject flying-pixel depth step > 15 mm)
            if (pz[idx + 1] <= 0.f || pz[idx + dW] <= 0.f) continue;
            if (std::fabs(pz[idx + 1] - z) > 15.0f || std::fabs(pz[idx + dW] - z) > 15.0f) continue;

            float dx_x = px[idx + 1] - px[idx], dx_y = py[idx + 1] - py[idx], dx_z = pz[idx + 1] - z;
            float dy_x = px[idx + dW] - px[idx], dy_y = py[idx + dW] - py[idx], dy_z = pz[idx + dW] - z;
            // Exact cross product dy x dx pointing toward -Z (outward toward scanner lens in OpenCV optical frame)
            float nx = dy_y * dx_z - dy_z * dx_y;
            float ny = dy_z * dx_x - dy_x * dx_z;
            float nz = dy_x * dx_y - dy_y * dx_x;
            float len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len < 1e-5f) continue;
            nx /= len; ny /= len; nz /= len;

            // Project 3D depth point (mm) into 2000x1500 RGB image via Revopoint Processing.hpp convention: P_rgb = R * (P_d + T)
            float tx = px[idx] + cal.T[0];
            float ty = py[idx] + cal.T[1];
            float tz = z       + cal.T[2];
            float rx = cal.R[0] * tx + cal.R[1] * ty + cal.R[2] * tz;
            float ry = cal.R[3] * tx + cal.R[4] * ty + cal.R[5] * tz;
            float rz = cal.R[6] * tx + cal.R[7] * ty + cal.R[8] * tz;

            uint8_t r = 160, g = 160, b = 160;
            if (rz > 1.0f) {
                int ru = int(std::round(cal.r_fx * (rx / rz) + cal.r_cx));
                int rv = int(std::round(cal.r_fy * (ry / rz) + cal.r_cy));
                if (ru >= 0 && ru < rW && rv >= 0 && rv < rH) {
                    size_t rOff = (size_t(rv) * size_t(rW) + size_t(ru)) * 3;
                    r = rgb888[rOff + 0];
                    g = rgb888[rOff + 1];
                    b = rgb888[rOff + 2];
                }
            }

            uint8_t ir8 = leftIr ? leftIr[idx] : 255;

            previewRgb[idx * 3 + 0] = r;
            previewRgb[idx * 3 + 1] = g;
            previewRgb[idx * 3 + 2] = b;

            // Store synchronized 850nm active Left-IR reflectance in alpha channel (preserves 28-byte RGBA PLY format!)
            vertsMm.push_back({px[idx], py[idx], z, nx, ny, nz, r, g, b, ir8});
            vertsMeters.push_back({px[idx] * 0.001f, py[idx] * 0.001f, z * 0.001f, nx, ny, nz, r, g, b, ir8});
        }
    }

    std::string plyMmPath = outDir + "\\live_uvc_capture_mm.ply";
    std::string plyMPath  = outDir + "\\live_uvc_capture_ur12_meters.ply";
    std::string ppmPath   = outDir + "\\live_uvc_depth_rgb_registered.ppm";
    std::string telPath   = outDir + "\\miraco_telemetry.json";

    writeBinaryPly(plyMmPath, vertsMm);
    writeBinaryPly(plyMPath, vertsMeters);

    {
        std::ofstream tel(telPath);
        tel << "{\n"
            << "  \"vertices\": " << vertsMeters.size() << ",\n"
            << "  \"depth_valid_pct\": " << depthValidPct << ",\n"
            << "  \"ir_mean\": " << irMean << ",\n"
            << "  \"ir_saturated_pct\": " << irSatPct << ",\n"
            << "  \"rgb_luma_mean\": " << rgbLumaMean << ",\n"
            << "  \"rgb_dark_pct\": " << rgbDarkPct << ",\n"
            << "  \"ambient_regime\": \"" << ambientRegime << "\"\n"
            << "}\n";
    }

    {
        std::ofstream ppm(ppmPath, std::ios::binary);
        ppm << "P6\n" << dW << " " << dH << "\n255\n";
        ppm.write(reinterpret_cast<const char*>(previewRgb.data()), previewRgb.size());
    }

    std::printf("[3/3] Exported %zu calibrated RGB-D+IR 3D vertices | depth=%.1f%% ir_sat=%.1f%% luma=%.1f regime=%s\n",
        vertsMeters.size(), depthValidPct, irSatPct, rgbLumaMean, ambientRegime);
    std::printf("  -> %s\n  -> %s\n", plyMmPath.c_str(), plyMPath.c_str());

    for (UINT32 i = 0; i < count; ++i) ppDevices[i]->Release();
    CoTaskMemFree(ppDevices);
    pConfig->Release();
    MFShutdown();
    CoUninitialize();
    return 0;
}
