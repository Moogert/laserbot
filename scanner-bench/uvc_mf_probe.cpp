#define _CRT_SECURE_NO_WARNINGS
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#include <cstdio>
#include <cstdint>
#include <string>
#include <vector>
#include <fstream>

#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mf.lib")
#pragma comment(lib, "mfreadwrite.lib")
#pragma comment(lib, "mfuuid.lib")
#pragma comment(lib, "ole32.lib")

static std::string guidToFourccOrStr(const GUID& g) {
    // Standard MediaFoundation video subtype GUIDs have FOURCC in Data1 when base matches 00000000-0000-0010-8000-00AA00389B71
    if (g.Data2 == 0x0000 && g.Data3 == 0x0010 &&
        g.Data4[0] == 0x80 && g.Data4[1] == 0x00 && g.Data4[2] == 0x00 && g.Data4[3] == 0xAA &&
        g.Data4[4] == 0x00 && g.Data4[5] == 0x38 && g.Data4[6] == 0x9B && g.Data4[7] == 0x71) {
        uint32_t d = g.Data1;
        char cc[5] = {
            char(d & 0xFF),
            char((d >> 8) & 0xFF),
            char((d >> 16) & 0xFF),
            char((d >> 24) & 0xFF),
            0
        };
        bool printable = true;
        for (int i = 0; i < 4; ++i) {
            if (cc[i] < 32 || cc[i] > 126) printable = false;
        }
        char buf[64];
        if (printable) {
            std::snprintf(buf, sizeof(buf), "FOURCC('%s') [0x%08X]", cc, d);
        } else {
            std::snprintf(buf, sizeof(buf), "MFVideoFormat_0x%08X", d);
        }
        return buf;
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "{%08lX-%04X-%04X-%02X%02X-%02X%02X%02X%02X%02X%02X}",
        g.Data1, g.Data2, g.Data3,
        g.Data4[0], g.Data4[1], g.Data4[2], g.Data4[3],
        g.Data4[4], g.Data4[5], g.Data4[6], g.Data4[7]);
    return buf;
}

static std::string wstrToUtf8(const wchar_t* ws) {
    if (!ws) return "";
    int len = WideCharToMultiByte(CP_UTF8, 0, ws, -1, nullptr, 0, nullptr, nullptr);
    if (len <= 1) return "";
    std::string out(size_t(len - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, ws, -1, out.data(), len, nullptr, nullptr);
    return out;
}

int main(int argc, char** argv) {
    std::string outDir = (argc > 1) ? argv[1] : ".";
    HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    hr = MFStartup(MF_VERSION);
    if (FAILED(hr)) {
        std::printf("[ERROR] MFStartup failed: 0x%08lX\n", hr);
        return 1;
    }

    IMFAttributes* pConfig = nullptr;
    MFCreateAttributes(&pConfig, 1);
    pConfig->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);

    IMFActivate** ppDevices = nullptr;
    UINT32 count = 0;
    hr = MFEnumDeviceSources(pConfig, &ppDevices, &count);
    std::printf("=== WINDOWS MEDIAFOUNDATION UVC VIDEO SOURCES (%u found) ===\n", count);

    for (UINT32 i = 0; i < count; ++i) {
        wchar_t* wName = nullptr;
        UINT32 nameLen = 0;
        ppDevices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &wName, &nameLen);

        wchar_t* wSym = nullptr;
        UINT32 symLen = 0;
        ppDevices[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &wSym, &symLen);

        std::string name = wstrToUtf8(wName);
        std::string sym = wstrToUtf8(wSym);
        CoTaskMemFree(wName);
        CoTaskMemFree(wSym);

        std::printf("\n[Device %u] FriendlyName: %s\n  SymbolicLink: %s\n", i, name.c_str(), sym.c_str());

        IMFMediaSource* pSource = nullptr;
        hr = ppDevices[i]->ActivateObject(IID_PPV_ARGS(&pSource));
        if (FAILED(hr) || !pSource) {
            std::printf("  [WARN] ActivateObject failed: 0x%08lX\n", hr);
            continue;
        }

        IMFSourceReader* pReader = nullptr;
        hr = MFCreateSourceReaderFromMediaSource(pSource, nullptr, &pReader);
        if (FAILED(hr) || !pReader) {
            std::printf("  [WARN] MFCreateSourceReaderFromMediaSource failed: 0x%08lX\n", hr);
            pSource->Release();
            continue;
        }

        std::printf("  Native UVC Media Types:\n");
        for (DWORD mtIdx = 0; ; ++mtIdx) {
            IMFMediaType* pType = nullptr;
            hr = pReader->GetNativeMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, mtIdx, &pType);
            if (hr == MF_E_NO_MORE_TYPES || FAILED(hr)) break;

            GUID subtype{};
            pType->GetGUID(MF_MT_SUBTYPE, &subtype);
            UINT32 w = 0, h = 0, fpsNum = 0, fpsDen = 1;
            MFGetAttributeSize(pType, MF_MT_FRAME_SIZE, &w, &h);
            MFGetAttributeRatio(pType, MF_MT_FRAME_RATE, &fpsNum, &fpsDen);
            double fps = (fpsDen > 0) ? double(fpsNum) / double(fpsDen) : 0.0;

            std::printf("    [%2lu] %4ux%-4u @ %5.1f fps | %s\n",
                mtIdx, w, h, fps, guidToFourccOrStr(subtype).c_str());
            pType->Release();
        }

        // Try reading up to 3 frames with a non-blocking/short check via synchronous ReadSample
        std::printf("  Testing standard UVC ReadSample on default stream...\n");
        for (int f = 0; f < 3; ++f) {
            DWORD streamIdx = 0, flags = 0;
            LONGLONG llTimeStamp = 0;
            IMFSample* pSample = nullptr;
            hr = pReader->ReadSample((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &streamIdx, &flags, &llTimeStamp, &pSample);
            if (FAILED(hr)) {
                std::printf("    Frame %d ReadSample failed: 0x%08lX\n", f, hr);
                break;
            }
            if (pSample) {
                DWORD totalLen = 0;
                pSample->GetTotalLength(&totalLen);
                std::printf("    Frame %d OK! flags=0x%lX, ts=%lld (100ns), byteLength=%lu\n", f, flags, llTimeStamp, totalLen);
                if (f == 2 && totalLen > 0) {
                    IMFMediaBuffer* pBuf = nullptr;
                    if (SUCCEEDED(pSample->ConvertToContiguousBuffer(&pBuf)) && pBuf) {
                        BYTE* ptr = nullptr;
                        DWORD maxL = 0, curL = 0;
                        if (SUCCEEDED(pBuf->Lock(&ptr, &maxL, &curL)) && ptr && curL > 0) {
                            std::string outFile = outDir + "\\uvc_sample_" + name + ".bin";
                            std::ofstream ofs(outFile, std::ios::binary);
                            ofs.write(reinterpret_cast<const char*>(ptr), curL);
                            std::printf("    Saved raw UVC sample -> %s (%lu bytes)\n", outFile.c_str(), curL);
                            pBuf->Unlock();
                        }
                        pBuf->Release();
                    }
                }
                pSample->Release();
            } else {
                std::printf("    Frame %d returned null sample (flags=0x%lX)\n", f, flags);
            }
        }

        pReader->Release();
        pSource->Shutdown();
        pSource->Release();
        ppDevices[i]->Release();
    }

    CoTaskMemFree(ppDevices);
    pConfig->Release();
    MFShutdown();
    CoUninitialize();
    return 0;
}
