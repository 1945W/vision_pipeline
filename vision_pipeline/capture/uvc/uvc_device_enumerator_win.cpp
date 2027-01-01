#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <dshow.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mferror.h>

#include "capture/uvc/uvc_device_enumerator.h"
#include "capture/uvc/uvc_win_string.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

#pragma comment(lib, "strmiids.lib")
#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mf.lib")
#pragma comment(lib, "mfuuid.lib")

namespace uvc {
namespace {

int evenDimension(int value)
{
    return (value % 2 == 0) ? value : value + 1;
}

int fpsFromAvgTimePerFrame(LONGLONG avgTimePerFrame)
{
    if (avgTimePerFrame <= 0)
        return 0;
    return static_cast<int>(std::lround(10000000.0 / static_cast<double>(avgTimePerFrame)));
}

PixelFormat formatFromSubtype(const GUID& subtype)
{
    if (subtype == MEDIASUBTYPE_NV12)
        return PixelFormat::NV12;
    if (subtype == MEDIASUBTYPE_YUY2 || subtype == MEDIASUBTYPE_YUYV)
        return PixelFormat::YUY2;
    if (subtype == MEDIASUBTYPE_MJPG)
        return PixelFormat::MJPEG;
    if (subtype == MEDIASUBTYPE_RGB24)
        return PixelFormat::RGB;
    return PixelFormat::Unknown;
}

int fourccFromSubtype(const GUID& subtype)
{
    if (subtype == MEDIASUBTYPE_NV12)
        return fourccFromChars('N', 'V', '1', '2');
    if (subtype == MEDIASUBTYPE_YUY2)
        return fourccFromChars('Y', 'U', 'Y', '2');
    if (subtype == MEDIASUBTYPE_MJPG)
        return fourccFromChars('M', 'J', 'P', 'G');
    return 0;
}

void insertMode(std::vector<CaptureMode>& modes, const CaptureMode& mode)
{
    if (mode.width <= 0 || mode.height <= 0 || mode.fps <= 0)
        return;
    const auto duplicate = [&](const CaptureMode& existing) {
        return existing.width == mode.width && existing.height == mode.height &&
            existing.fps == mode.fps && existing.format == mode.format &&
            existing.backend == mode.backend;
    };
    if (std::any_of(modes.begin(), modes.end(), duplicate))
        return;
    modes.push_back(mode);
}

std::vector<CaptureMode> enumerateDirectShowModes(const DeviceInfo& device)
{
    std::vector<CaptureMode> modes;

    HRESULT hrCo = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    const bool shouldUninit = SUCCEEDED(hrCo);
    if (FAILED(hrCo) && hrCo != RPC_E_CHANGED_MODE)
        return modes;

    ICreateDevEnum* devEnum = nullptr;
    IEnumMoniker* enumMoniker = nullptr;
    HRESULT hr = CoCreateInstance(
        CLSID_SystemDeviceEnum,
        nullptr,
        CLSCTX_INPROC_SERVER,
        IID_ICreateDevEnum,
        reinterpret_cast<void**>(&devEnum));
    if (SUCCEEDED(hr) && devEnum)
        hr = devEnum->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &enumMoniker, 0);

    IMoniker* targetMoniker = nullptr;
    if (hr == S_OK && enumMoniker)
    {
        IMoniker* moniker = nullptr;
        ULONG fetched = 0;
        int index = 0;
        while (enumMoniker->Next(1, &moniker, &fetched) == S_OK)
        {
            std::string path;
            IPropertyBag* propBag = nullptr;
            if (SUCCEEDED(moniker->BindToStorage(0, 0, IID_IPropertyBag, reinterpret_cast<void**>(&propBag))) &&
                propBag)
            {
                VARIANT varPath;
                VariantInit(&varPath);
                if (SUCCEEDED(propBag->Read(L"DevicePath", &varPath, 0)) && varPath.vt == VT_BSTR)
                    path = wideToUtf8(varPath.bstrVal);
                VariantClear(&varPath);
                propBag->Release();
            }

            const bool match = !device.devicePath.empty() ? path == device.devicePath : index == device.opencvIndex;
            if (match)
            {
                targetMoniker = moniker;
                break;
            }
            moniker->Release();
            ++index;
        }
    }

    if (targetMoniker)
    {
        IBaseFilter* captureFilter = nullptr;
        if (SUCCEEDED(targetMoniker->BindToObject(0, 0, IID_IBaseFilter, reinterpret_cast<void**>(&captureFilter))) &&
            captureFilter)
        {
            IEnumPins* enumPins = nullptr;
            if (SUCCEEDED(captureFilter->EnumPins(&enumPins)) && enumPins)
            {
                IPin* pin = nullptr;
                while (enumPins->Next(1, &pin, nullptr) == S_OK)
                {
                    PIN_DIRECTION direction = PINDIR_INPUT;
                    if (SUCCEEDED(pin->QueryDirection(&direction)) && direction == PINDIR_OUTPUT)
                    {
                        IAMStreamConfig* streamConfig = nullptr;
                        if (SUCCEEDED(pin->QueryInterface(IID_IAMStreamConfig, reinterpret_cast<void**>(&streamConfig))) &&
                            streamConfig)
                        {
                            int count = 0;
                            int size = 0;
                            if (SUCCEEDED(streamConfig->GetNumberOfCapabilities(&count, &size)) && size >= sizeof(VIDEO_STREAM_CONFIG_CAPS))
                            {
                                for (int i = 0; i < count; ++i)
                                {
                                    AM_MEDIA_TYPE* mediaType = nullptr;
                                    VIDEO_STREAM_CONFIG_CAPS caps{};
                                    if (FAILED(streamConfig->GetStreamCaps(i, &mediaType, reinterpret_cast<BYTE*>(&caps))))
                                        continue;

                                    if (mediaType && mediaType->formattype == FORMAT_VideoInfo &&
                                        mediaType->pbFormat)
                                    {
                                        const auto* videoInfo = reinterpret_cast<VIDEOINFOHEADER*>(mediaType->pbFormat);
                                        CaptureMode mode;
                                        mode.width = evenDimension(videoInfo->bmiHeader.biWidth);
                                        mode.height = evenDimension(std::abs(videoInfo->bmiHeader.biHeight));
                                        mode.fps = fpsFromAvgTimePerFrame(videoInfo->AvgTimePerFrame);
                                        mode.format = formatFromSubtype(mediaType->subtype);
                                        mode.fourcc = fourccFromSubtype(mediaType->subtype);
                                        mode.backend = CaptureBackend::DirectShow;
                                        mode.backendLabel = "DSHOW";
                                        insertMode(modes, mode);
                                    }
                                    if (mediaType)
                                    {
                                        if (mediaType->cbFormat != 0)
                                            CoTaskMemFree(mediaType->pbFormat);
                                        CoTaskMemFree(mediaType);
                                    }
                                }
                            }
                            streamConfig->Release();
                        }
                    }
                    pin->Release();
                }
                enumPins->Release();
            }
            captureFilter->Release();
        }
        targetMoniker->Release();
    }

    if (enumMoniker)
        enumMoniker->Release();
    if (devEnum)
        devEnum->Release();
    if (shouldUninit)
        CoUninitialize();
    return modes;
}

std::vector<CaptureMode> enumerateMediaFoundationModes(const DeviceInfo& device)
{
    std::vector<CaptureMode> modes;
    if (FAILED(MFStartup(MF_VERSION, MFSTARTUP_LITE)))
        return modes;

    IMFAttributes* attributes = nullptr;
    IMFActivate** devices = nullptr;
    UINT32 deviceCount = 0;
    HRESULT hr = MFCreateAttributes(&attributes, 2);
    if (SUCCEEDED(hr))
    {
        attributes->SetGUID(
            MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
            MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        hr = MFEnumDeviceSources(attributes, &devices, &deviceCount);
    }

    IMFMediaSource* mediaSource = nullptr;
    if (SUCCEEDED(hr))
    {
        for (UINT32 i = 0; i < deviceCount; ++i)
        {
            WCHAR* symbolicLink = nullptr;
            UINT32 linkLength = 0;
            std::string path;
            if (SUCCEEDED(devices[i]->GetAllocatedString(
                    MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK_NAME,
                    &symbolicLink,
                    &linkLength)))
            {
                path = wideToUtf8(symbolicLink);
                CoTaskMemFree(symbolicLink);
            }

            const bool match =
                !device.devicePath.empty() ? path == device.devicePath : static_cast<int>(i) == device.opencvIndex;
            if (!match)
                continue;

            if (SUCCEEDED(devices[i]->ActivateObject(IID_PPV_ARGS(&mediaSource))) && mediaSource)
                break;
        }
    }

    if (mediaSource)
    {
        IMFSourceReader* reader = nullptr;
        if (SUCCEEDED(MFCreateSourceReaderFromMediaSource(mediaSource, nullptr, &reader)) && reader)
        {
            DWORD typeIndex = 0;
            while (true)
            {
                IMFMediaType* nativeType = nullptr;
                const HRESULT typeHr = reader->GetNativeMediaType(
                    static_cast<DWORD>(MF_SOURCE_READER_FIRST_VIDEO_STREAM),
                    typeIndex,
                    &nativeType);
                if (typeHr == MF_E_NO_MORE_TYPES)
                    break;
                if (FAILED(typeHr) || !nativeType)
                    break;

                UINT32 width = 0;
                UINT32 height = 0;
                GUID subtype{};
                if (SUCCEEDED(MFGetAttributeSize(nativeType, MF_MT_FRAME_SIZE, &width, &height)) &&
                    SUCCEEDED(nativeType->GetGUID(MF_MT_SUBTYPE, &subtype)))
                {
                    CaptureMode mode;
                    mode.width = evenDimension(static_cast<int>(width));
                    mode.height = evenDimension(static_cast<int>(height));
                    UINT32 numerator = 0;
                    UINT32 denominator = 1;
                    if (SUCCEEDED(MFGetAttributeRatio(nativeType, MF_MT_FRAME_RATE, &numerator, &denominator)) &&
                        denominator > 0)
                        mode.fps = static_cast<int>(numerator / denominator);
                    mode.format = formatFromSubtype(subtype);
                    mode.fourcc = fourccFromSubtype(subtype);
                    mode.backend = CaptureBackend::MediaFoundation;
                    mode.backendLabel = "MSMF";
                    insertMode(modes, mode);
                }
                nativeType->Release();
                ++typeIndex;
            }
            reader->Release();
        }
        mediaSource->Release();
    }

    if (devices)
    {
        for (UINT32 i = 0; i < deviceCount; ++i)
            devices[i]->Release();
        CoTaskMemFree(devices);
    }
    if (attributes)
        attributes->Release();
    MFShutdown();
    return modes;
}

std::string backendLabel(CaptureBackend backend)
{
    switch (backend)
    {
    case CaptureBackend::MediaFoundation:
        return "MSMF";
    case CaptureBackend::DirectShow:
        return "DSHOW";
    default:
        return "AUTO";
    }
}

} // namespace

std::vector<DeviceInfo> listDevices()
{
    std::vector<DeviceInfo> devices;
    std::unordered_set<std::string> seenPaths;

    if (SUCCEEDED(MFStartup(MF_VERSION, MFSTARTUP_LITE)))
    {
        IMFAttributes* attributes = nullptr;
        IMFActivate** mfDevices = nullptr;
        UINT32 deviceCount = 0;
        if (SUCCEEDED(MFCreateAttributes(&attributes, 1)) &&
            SUCCEEDED(attributes->SetGUID(
                MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID)) &&
            SUCCEEDED(MFEnumDeviceSources(attributes, &mfDevices, &deviceCount)))
        {
            for (UINT32 i = 0; i < deviceCount; ++i)
            {
                WCHAR* friendlyName = nullptr;
                WCHAR* symbolicLink = nullptr;
                UINT32 length = 0;
                DeviceInfo info;
                if (SUCCEEDED(mfDevices[i]->GetAllocatedString(
                        MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME,
                        &friendlyName,
                        &length)))
                {
                    info.friendlyName = wideToUtf8(friendlyName);
                    CoTaskMemFree(friendlyName);
                }
                if (SUCCEEDED(mfDevices[i]->GetAllocatedString(
                        MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK_NAME,
                        &symbolicLink,
                        &length)))
                {
                    info.devicePath = wideToUtf8(symbolicLink);
                    CoTaskMemFree(symbolicLink);
                }
                info.opencvIndex = static_cast<int>(i);
                info.preferredBackend = CaptureBackend::MediaFoundation;
                if (!info.devicePath.empty() && seenPaths.insert(info.devicePath).second)
                    devices.push_back(std::move(info));
            }
        }
        if (mfDevices)
        {
            for (UINT32 i = 0; i < deviceCount; ++i)
                mfDevices[i]->Release();
            CoTaskMemFree(mfDevices);
        }
        if (attributes)
            attributes->Release();
        MFShutdown();
    }

    HRESULT hrCo = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    const bool shouldUninit = SUCCEEDED(hrCo);
    if (FAILED(hrCo) && hrCo != RPC_E_CHANGED_MODE)
        return devices;

    ICreateDevEnum* devEnum = nullptr;
    IEnumMoniker* enumMoniker = nullptr;
    HRESULT hr = CoCreateInstance(
        CLSID_SystemDeviceEnum,
        nullptr,
        CLSCTX_INPROC_SERVER,
        IID_ICreateDevEnum,
        reinterpret_cast<void**>(&devEnum));
    if (SUCCEEDED(hr) && devEnum)
        hr = devEnum->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &enumMoniker, 0);

    if (hr == S_OK && enumMoniker)
    {
        IMoniker* moniker = nullptr;
        ULONG fetched = 0;
        int index = 0;
        while (enumMoniker->Next(1, &moniker, &fetched) == S_OK)
        {
            DeviceInfo info;
            info.opencvIndex = index;
            info.preferredBackend = CaptureBackend::DirectShow;

            IPropertyBag* propBag = nullptr;
            if (SUCCEEDED(moniker->BindToStorage(0, 0, IID_IPropertyBag, reinterpret_cast<void**>(&propBag))) &&
                propBag)
            {
                VARIANT varName;
                VariantInit(&varName);
                if (SUCCEEDED(propBag->Read(L"FriendlyName", &varName, 0)) && varName.vt == VT_BSTR)
                    info.friendlyName = wideToUtf8(varName.bstrVal);
                VariantClear(&varName);

                VARIANT varPath;
                VariantInit(&varPath);
                if (SUCCEEDED(propBag->Read(L"DevicePath", &varPath, 0)) && varPath.vt == VT_BSTR)
                    info.devicePath = wideToUtf8(varPath.bstrVal);
                VariantClear(&varPath);
                propBag->Release();
            }
            moniker->Release();

            if (!info.devicePath.empty() && seenPaths.insert(info.devicePath).second)
                devices.push_back(std::move(info));
            ++index;
        }
        enumMoniker->Release();
    }
    if (devEnum)
        devEnum->Release();
    if (shouldUninit)
        CoUninitialize();

    return devices;
}

int resolveOpenCvIndex(const DeviceInfo& device, CaptureBackend backend)
{
    if (backend == CaptureBackend::MediaFoundation)
    {
        if (FAILED(MFStartup(MF_VERSION, MFSTARTUP_LITE)))
            return device.opencvIndex;

        IMFAttributes* attributes = nullptr;
        IMFActivate** mfDevices = nullptr;
        UINT32 deviceCount = 0;
        int resolved = device.opencvIndex;
        if (SUCCEEDED(MFCreateAttributes(&attributes, 1)) &&
            SUCCEEDED(attributes->SetGUID(
                MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID)) &&
            SUCCEEDED(MFEnumDeviceSources(attributes, &mfDevices, &deviceCount)))
        {
            for (UINT32 i = 0; i < deviceCount; ++i)
            {
                WCHAR* symbolicLink = nullptr;
                UINT32 length = 0;
                std::string path;
                if (SUCCEEDED(mfDevices[i]->GetAllocatedString(
                        MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK_NAME,
                        &symbolicLink,
                        &length)))
                {
                    path = wideToUtf8(symbolicLink);
                    CoTaskMemFree(symbolicLink);
                }
                if (!device.devicePath.empty() && path == device.devicePath)
                {
                    resolved = static_cast<int>(i);
                    break;
                }
            }
        }
        if (mfDevices)
        {
            for (UINT32 i = 0; i < deviceCount; ++i)
                mfDevices[i]->Release();
            CoTaskMemFree(mfDevices);
        }
        if (attributes)
            attributes->Release();
        MFShutdown();
        return resolved;
    }

    HRESULT hrCo = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    const bool shouldUninit = SUCCEEDED(hrCo);
    if (FAILED(hrCo) && hrCo != RPC_E_CHANGED_MODE)
        return device.opencvIndex;

    ICreateDevEnum* devEnum = nullptr;
    IEnumMoniker* enumMoniker = nullptr;
    HRESULT hr = CoCreateInstance(
        CLSID_SystemDeviceEnum,
        nullptr,
        CLSCTX_INPROC_SERVER,
        IID_ICreateDevEnum,
        reinterpret_cast<void**>(&devEnum));
    if (SUCCEEDED(hr) && devEnum)
        hr = devEnum->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &enumMoniker, 0);

    int resolved = device.opencvIndex;
    if (hr == S_OK && enumMoniker)
    {
        IMoniker* moniker = nullptr;
        ULONG fetched = 0;
        int index = 0;
        while (enumMoniker->Next(1, &moniker, &fetched) == S_OK)
        {
            std::string path;
            IPropertyBag* propBag = nullptr;
            if (SUCCEEDED(moniker->BindToStorage(0, 0, IID_IPropertyBag, reinterpret_cast<void**>(&propBag))) &&
                propBag)
            {
                VARIANT varPath;
                VariantInit(&varPath);
                if (SUCCEEDED(propBag->Read(L"DevicePath", &varPath, 0)) && varPath.vt == VT_BSTR)
                    path = wideToUtf8(varPath.bstrVal);
                VariantClear(&varPath);
                propBag->Release();
            }
            moniker->Release();
            if (!device.devicePath.empty() && path == device.devicePath)
            {
                resolved = index;
                break;
            }
            ++index;
        }
        enumMoniker->Release();
    }
    if (devEnum)
        devEnum->Release();
    if (shouldUninit)
        CoUninitialize();
    return resolved;
}

std::vector<CaptureMode> listModes(const DeviceInfo& device)
{
    std::vector<CaptureMode> modes = enumerateMediaFoundationModes(device);
    const auto dshowModes = enumerateDirectShowModes(device);
    modes.insert(modes.end(), dshowModes.begin(), dshowModes.end());
    std::sort(modes.begin(), modes.end(), [](const CaptureMode& a, const CaptureMode& b) {
        if (a.width != b.width)
            return a.width > b.width;
        if (a.fps != b.fps)
            return a.fps > b.fps;
        return static_cast<int>(a.format) < static_cast<int>(b.format);
    });
    return modes;
}

} // namespace uvc