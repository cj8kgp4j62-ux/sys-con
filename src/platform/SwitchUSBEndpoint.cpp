#include "SwitchUSBEndpoint.h"
#include "SwitchUSBLock.h"
#include "SwitchLogger.h"
#include <algorithm>
#include <cstring>

using namespace controllerlib;

SwitchUSBEndpoint::SwitchUSBEndpoint(UsbHsClientIfSession &if_session, usb_endpoint_descriptor &desc)
    : m_ifSession(&if_session),
      m_descriptor(&desc)
{
    if (desc.bEndpointAddress & USB_ENDPOINT_IN)
        m_readBuffer = std::make_unique<PageAligned<0x1000>>();
}

SwitchUSBEndpoint::~SwitchUSBEndpoint()
{
}

Status SwitchUSBEndpoint::Open(int maxPacketSize)
{
    maxPacketSize = maxPacketSize != 0 ? maxPacketSize : m_descriptor->wMaxPacketSize;

    // usbHsEpPostBufferAsync requires a page-sized transfer buffer. IN reads use the
    // full PageAligned buffer; OUT writes keep their configured/descriptor transfer size.
    const u32 maxTransferSize = GetDirection() == USB_ENDPOINT_IN
        ? sizeof(m_readBuffer->buffer)
        : static_cast<u32>(maxPacketSize);

    ::syscon::logger::LogDebug("SwitchUSBEndpoint[0x%02X] Opening (Max transfer size: %u)...", m_descriptor->bEndpointAddress, maxTransferSize);

    Result rc;
    {
        SwitchUSBLock usbLock;
        rc = usbHsIfOpenUsbEp(m_ifSession, &m_epSession, 1, maxTransferSize, m_descriptor);
    }

    if (R_FAILED(rc))
    {
        ::syscon::logger::LogError("SwitchUSBEndpoint[0x%02X] Failed to open: 0x%08X (Module: 0x%X, Desc: 0x%X)", m_descriptor->bEndpointAddress, rc, R_MODULE(rc), R_DESCRIPTION(rc));
        return Status::UsbEndpointOpen;
    }

    ::syscon::logger::LogDebug("SwitchUSBEndpoint[0x%02X] Successfully opened !", m_descriptor->bEndpointAddress);

    if (GetDirection() == USB_ENDPOINT_OUT)
        return Status::Success;

    m_readSize = sizeof(m_readBuffer->buffer);

    /* usb:hs must already hold a transfer on an interrupt IN endpoint when the device first
       talks on it, otherwise its first report (an Xbox 360 LED ack, the GC adapter's first
       frame, a pad already streaming at enumeration) wedges the endpoint for 30-60 s. */
    return PostRead();
}

Status SwitchUSBEndpoint::PostRead()
{
    // usbHsEpPostBufferAsync does not perform cache maintenance for its DMA buffer.
    // Match libnx's synchronous IN-transfer path: discard stale/dirty cache lines
    // before handing the page-aligned buffer to usb:hs.
    armDCacheFlush(m_readBuffer->buffer, m_readSize);

    Result rc;
    {
        SwitchUSBLock usbLock;
        rc = usbHsEpPostBufferAsync(&m_epSession, m_readBuffer->buffer, m_readSize, 0, &m_xferIdRead);
    }

    if (R_FAILED(rc))
    {
        ::syscon::logger::LogError("SwitchUSBEndpoint[0x%02X] Read post failed: 0x%08X", m_descriptor->bEndpointAddress, rc);
        return Status::ReadFailed;
    }

    return Status::Success;
}

void SwitchUSBEndpoint::Close()
{
    SwitchUSBLock usbLock;

    usbHsEpClose(&m_epSession);
}

Status SwitchUSBEndpoint::Write(const uint8_t *inBuffer, size_t bufferSize)
{
    // usb:hs wants a 0x1000-aligned transfer buffer; every write copies into it under the USB lock.
    alignas(0x1000) static u8 transferBuffer[0x1000];

    if (GetDirection() == USB_ENDPOINT_IN)
        ::syscon::logger::LogError("SwitchUSBEndpoint[0x%02X] Trying to write an INPUT endpoint!", m_descriptor->bEndpointAddress);

    if (bufferSize > sizeof(transferBuffer))
    {
        ::syscon::logger::LogError("SwitchUSBEndpoint[0x%02X] Write of %d bytes exceeds the %d-byte transfer buffer", m_descriptor->bEndpointAddress, static_cast<int>(bufferSize), static_cast<int>(sizeof(transferBuffer)));
        return Status::InvalidArgument;
    }

    ::syscon::logger::LogTrace("SwitchUSBEndpoint[0x%02X] Write %d bytes", m_descriptor->bEndpointAddress, bufferSize);
    ::syscon::logger::LogBuffer(LogLevel::Trace, inBuffer, bufferSize);

    Result rc;
    {
        SwitchUSBLock usbLock;
        u32 transferredSize = 0;

        memcpy(transferBuffer, inBuffer, bufferSize);
        rc = usbHsEpPostBuffer(&m_epSession, transferBuffer, bufferSize, &transferredSize);
    }

    if (R_FAILED(rc))
    {
        ::syscon::logger::LogError("SwitchUSBEndpoint[0x%02X] Write failed: 0x%08X (Module: 0x%X, Desc: 0x%X)", m_descriptor->bEndpointAddress, rc, R_MODULE(rc), R_DESCRIPTION(rc));
        return Status::WriteFailed;
    }

    /* bInterval pacing belongs to this endpoint: sleeping under the global USB lock stalls every
       other controller's polling thread for the whole interval. */
    svcSleepThread(m_descriptor->bInterval * 1000000);

    return Status::Success;
}

Status SwitchUSBEndpoint::Read(uint8_t *outBuffer, size_t *bufferSizeInOut, u64 aTimeoutUs)
{
    if (GetDirection() == USB_ENDPOINT_OUT)
    {
        ::syscon::logger::LogError("SwitchUSBEndpoint[0x%02X] Trying to read an OUTPUT endpoint!", m_descriptor->bEndpointAddress);
        return Status::InvalidArgument;
    }

    u32 count = 0;
    UsbHsXferReport report;
    u32 tmpXcferId = 0;
    Result rc;

    if (m_xferIdRead == 0)
    {
        Status postStatus = PostRead();
        if (postStatus != Status::Success)
            return postStatus;
    }

    /* eventWait/eventClear are syscalls on the endpoint's own event, not usbHs IPC. Holding the
       global USB lock across the wait would pin it for the whole polling timeout and starve every
       other controller and the discovery thread. */
    if (R_FAILED(eventWait(usbHsEpGetXferEvent(&m_epSession), aTimeoutUs * 1000)))
        return Status::Timeout;

    eventClear(usbHsEpGetXferEvent(&m_epSession));

    // The USB host controller has now finished writing the IN buffer. Invalidate
    // the CPU cache before reading it, otherwise later reports can appear stale
    // after the first packet populated the cache line.
    armDCacheFlush(m_readBuffer->buffer, m_readSize);

    tmpXcferId = m_xferIdRead;
    m_xferIdRead = 0;

    memset(&report, 0, sizeof(report));
    size_t copySize = 0;
    {
        SwitchUSBLock usbLock;
        rc = usbHsEpGetXferReport(&m_epSession, &report, 1, &count);
        if (R_SUCCEEDED(rc) && (count > 0) && (tmpXcferId == report.xferId) && R_SUCCEEDED(report.res))
        {
            copySize = std::min<size_t>(report.transferredSize, *bufferSizeInOut);
            memcpy(outBuffer, m_readBuffer->buffer, copySize);
        }
    }

    if (R_FAILED(rc))
    {
        ::syscon::logger::LogError("SwitchUSBEndpoint[0x%02X] Read report failed: 0x%08X", m_descriptor->bEndpointAddress, rc);
        return Status::ReadFailed;
    }

    if ((count <= 0) || (tmpXcferId != report.xferId))
    {
        ::syscon::logger::LogTrace("SwitchUSBEndpoint[0x%02X] Read no report (Count: %d, xferId %d/%d)", m_descriptor->bEndpointAddress, count, tmpXcferId, report.xferId);
        return Status::NoDataAvailable;
    }

    if (R_FAILED(report.res))
    {
        if (m_consecutiveReadErrors < 3)
            ++m_consecutiveReadErrors;

        ::syscon::logger::LogError(
            "SwitchUSBEndpoint[0x%02X] Read transfer failed: 0x%08X (Module: 0x%X, Desc: 0x%X); attempting to re-arm IN transfer",
            m_descriptor->bEndpointAddress, report.res, R_MODULE(report.res), R_DESCRIPTION(report.res));

        /*
         * usb:hs can complete an asynchronous interrupt-IN request with a failed
         * transfer report while the interface session is still usable. Do not
         * immediately propagate that single failed packet as a dead controller:
         * the virtual pad layer treats ReadFailed as a disconnect and destroys
         * the controller. Re-arm once; if the host rejects the new request, let
         * the caller handle it as a real endpoint failure.
         */
        if (m_consecutiveReadErrors <= 3)
        {
            Status retryStatus = PostRead();
            if (retryStatus == Status::Success)
                return Status::NoDataAvailable;
        }

        ::syscon::logger::LogError(
            "SwitchUSBEndpoint[0x%02X] Could not re-arm IN transfer after failed report",
            m_descriptor->bEndpointAddress);
        return Status::ReadFailed;
    }

    m_consecutiveReadErrors = 0;
    *bufferSizeInOut = copySize;

    if (copySize == 0)
        return Status::NoDataAvailable;

    ::syscon::logger::LogTrace("SwitchUSBEndpoint[0x%02X] Read %d bytes", m_descriptor->bEndpointAddress, *bufferSizeInOut);
    ::syscon::logger::LogBuffer(LogLevel::Trace, outBuffer, *bufferSizeInOut);

    return Status::Success;
}

IUSBEndpoint::Direction SwitchUSBEndpoint::GetDirection()
{
    return ((m_descriptor->bEndpointAddress & USB_ENDPOINT_IN) ? USB_ENDPOINT_IN : USB_ENDPOINT_OUT);
}

IUSBEndpoint::EndpointDescriptor *SwitchUSBEndpoint::GetDescriptor()
{
    return reinterpret_cast<IUSBEndpoint::EndpointDescriptor *>(m_descriptor);
}