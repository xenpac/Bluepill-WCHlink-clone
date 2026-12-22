//
// WCH-Link Composite USB Implementation (Vendor Specific Debugger + CDC-ACM)
// Target: STM32F103C6 (EP1 0x01/0x81 Command + EP2 0x02/0x82 Data)
//
#include "usb.h"
#include "stm32f103usb.h"
#include <stddef.h>
#include <stdint.h>


static enum usb_state_t _usb_state = USB_UNATTACHED;

enum usb_state_t usb_state(void)
{
    return _usb_state;
}

static const char* _sstr[] =
{
    "UNATTACHED", "DEFAULT", "ADDRESS", "CONFIGURED", "SUSPENDED",
};

const char* usb_state_str(enum usb_state_t s)
{
    size_t ss = s;
    if (ss < (sizeof(_sstr) / sizeof(_sstr[0])))
        return _sstr[ss];
    return "UNDEFINED";
}

// ============================================================================
// PMA Memory Map (512 bytes total = 0x200)
// BDT for 5 endpoints (EP0..EP4): 64 bytes (0x000..0x03F)
// ============================================================================
#define EP0_MAX_PKT       32

#define PMA_EP0_TX_ADDR   0x040  // 32B (0x040..0x05F) - Control IN
#define PMA_EP0_RX_ADDR   0x060  // 32B (0x060..0x07F) - Control OUT
#define PMA_EP1_TX_ADDR   0x080  // 64B (0x080..0x0BF) - 0x81 WCH-Link RSP IN
#define PMA_EP1_RX_ADDR   0x0C0  // 64B (0x0C0..0x0FF) - 0x01 WCH-Link CMD OUT
#define PMA_EP2_TX_ADDR   0x100  // 64B (0x100..0x13F) - 0x82 WCH-Link DATA IN
#define PMA_EP2_RX_ADDR   0x140  // 64B (0x140..0x17F) - 0x02 WCH-Link DATA OUT
#define PMA_EP3_TX_ADDR   0x180  // 64B (0x180..0x1BF) - 0x83 CDC Data IN
#define PMA_EP3_RX_ADDR   0x1C0  // 32B (0x1C0..0x1DF) - 0x03 CDC Data OUT
#define PMA_EP4_TX_ADDR   0x1E0  // 32B (0x1E0..0x1FF) - 0x84 CDC Notification IN

void usb_init(void)
{
    _usb_state = USB_UNATTACHED;

    USB.CNTR   = USB_CNTR_FRES; // hold in reset, clear power down
    USB.ISTR   = 0;
    USB.DADDR  = 0;
    USB.BTABLE = 0;

    for (int i = 0; i < 8; ++i)
    {
        usb_ep_reset(i);
    }

    // EP0: Control (0x00 / 0x80)
    USB_PMA.btable[0].ADDR_TX = PMA_EP0_TX_ADDR;
    USB_PMA.btable[0].ADDR_RX = PMA_EP0_RX_ADDR;
    usb_ep_set_rx_size(0, EP0_MAX_PKT);

    // EP1: WCH-Link Debugger RSP IN (0x81) + CMD OUT (0x01)
    USB_PMA.btable[1].ADDR_TX = PMA_EP1_TX_ADDR;
    USB_PMA.btable[1].ADDR_RX = PMA_EP1_RX_ADDR;
    usb_ep_set_rx_size(1, 64);

    // EP2: WCH-Link Debugger DATA IN (0x82) + DATA OUT (0x02)
    USB_PMA.btable[2].ADDR_TX = PMA_EP2_TX_ADDR;
    USB_PMA.btable[2].ADDR_RX = PMA_EP2_RX_ADDR;
    usb_ep_set_rx_size(2, 64);

    // EP3: CDC Data IN (0x83) + CDC Data OUT (0x03)
    USB_PMA.btable[3].ADDR_TX = PMA_EP3_TX_ADDR;
    USB_PMA.btable[3].ADDR_RX = PMA_EP3_RX_ADDR;
    usb_ep_set_rx_size(3, 32);

    // EP4: CDC Interrupt IN (0x84)
    USB_PMA.btable[4].ADDR_TX = PMA_EP4_TX_ADDR;

    // Bring out of reset and enable interrupts
    USB.CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM;
}

void usb_shutdown(void)
{
    USB.CNTR = USB_CNTR_FRES;
    USB.ISTR = 0;
    USB.CNTR = USB_CNTR_FRES | USB_CNTR_PDWN | USB_CNTR_LPMODE;

    _usb_state = USB_UNATTACHED;
}

static inline uint16_t read_le16(const uint8_t* src)
{
    return ((uint16_t)(src[0])) | (((uint16_t)(src[1])) << 8);
}

static size_t read_buffer(uint8_t ep, uint8_t* buf, size_t sz)
{
    uint16_t len = usb_ep_get_rx_count(ep);
    if (len > sz)
    {
        len = sz;
    }

    const uint16_t* src = usb_ep_rx_buf(ep);
    for (size_t i = 0; 2 * i + 1 < len; ++i)
    {
        buf[2 * i]     = src[2 * i];
        buf[2 * i + 1] = src[2 * i] >> 8;
    }

    if (len & 1)
    {
        buf[len - 1] = src[len - 1];
    }

    return len;
}



static size_t write_buffer(uint8_t ep, const uint8_t* buf, size_t len)
{
    size_t max_pkt = 64;
    if (ep == 0)
        max_pkt = EP0_MAX_PKT; // 32 bytes
    else if (ep == 4)
        max_pkt = 32;          // EP4 PMA buffer is 32 bytes (0x1E0..0x1FF)

    if (len > max_pkt)
    {
        len = max_pkt;
    }

    uint16_t* dst = usb_ep_tx_buf(ep);
    for (size_t i = 0; 2 * i + 1 < len; ++i)
    {
        dst[2 * i] = read_le16(buf + 2 * i);
    }

    if (len & 1)
    {
        dst[len - 1] = buf[len - 1];
    }

    usb_ep_set_tx_count(ep, len);
    return len;
}

// ============================================================================
// WCH-Link Descriptors (EP1 0x01/0x81 Command + EP2 0x02/0x82 Data)
// ============================================================================
static const uint8_t _deviceDescriptor[18] =
{
    18,             // bLength
    0x01,           // bDescriptorType: DEVICE
    0x00, 0x02,     // bcdUSB: 2.00
    0xEF,           // bDeviceClass: 239 (Miscellaneous Device)
    0x02,           // bDeviceSubClass: 2 (Common Class)
    0x01,           // bDeviceProtocol: 1 (Interface Association)
    EP0_MAX_PKT,    // bMaxPacketSize0: 32
    0x86, 0x1A,     // idVendor: 0x1A86 (QinHeng Electronics)
    0x10, 0x80,     // idProduct: 0x8010 (WCH-Link)
    0x09, 0x02,     // bcdDevice: 2.09
    1,              // iManufacturer
    2,              // iProduct
    3,              // iSerialNumber
    1,              // bNumConfigurations
};

static const uint8_t _configDescriptor[112] =
{
    // Configuration Descriptor (9 bytes)
    9,              // bLength
    0x02,           // bDescriptorType: CONFIGURATION
    112, 0,         // wTotalLength: 112 (0x0070)
    3,              // bNumInterfaces: 3
    1,              // bConfigurationValue: 1
    0,              // iConfiguration: 0
    0x80,           // bmAttributes: Bus Powered
    250,            // bMaxPower: 500mA

    // --- Interface 0: Vendor Specific Debugger (9 bytes) ---
    9,              // bLength
    0x04,           // bDescriptorType: INTERFACE
    0, 0,           // bInterfaceNumber: 0, bAlternateSetting: 0
    4,              // bNumEndpoints: 4 (0x01, 0x81, 0x02, 0x82)
    0xFF,           // bInterfaceClass: 255 (Vendor Specific)
    0x00,           // bInterfaceSubClass: 0
    0x00,           // bInterfaceProtocol: 0
    4,              // iInterface: 4

    // Endpoint 0x01: EP1 OUT Bulk (7 bytes) - WCH-Link CMD OUT
    7, 0x05, 0x01, 0x02, 64, 0, 0,

    // Endpoint 0x81: EP1 IN Bulk (7 bytes) - WCH-Link RSP IN
    7, 0x05, 0x81, 0x02, 64, 0, 0,

    // Endpoint 0x02: EP2 OUT Bulk (7 bytes) - WCH-Link DATA OUT
    7, 0x05, 0x02, 0x02, 64, 0, 0,

    // Endpoint 0x82: EP2 IN Bulk (7 bytes) - WCH-Link DATA IN
    7, 0x05, 0x82, 0x02, 64, 0, 0,

    // --- Interface Association Descriptor (IAD) for CDC (8 bytes) ---
    8,              // bLength
    0x0B,           // bDescriptorType: INTERFACE ASSOCIATION
    1,              // bFirstInterface: 1
    2,              // bInterfaceCount: 2
    0x02,           // bFunctionClass: 2 (Communications)
    0x02,           // bFunctionSubClass: 2 (Abstract Control Model)
    0x01,           // bFunctionProtocol: 1 (AT-commands)
    4,              // iFunction: 4

    // --- Interface 1: CDC Data (9 bytes) ---
    9,              // bLength
    0x04,           // bDescriptorType: INTERFACE
    1, 0,           // bInterfaceNumber: 1, bAlternateSetting: 0
    2,              // bNumEndpoints: 2
    0x0A,           // bInterfaceClass: 10 (CDC Data)
    0x00,           // bInterfaceSubClass: 0
    0x00,           // bInterfaceProtocol: 0
    0,              // iInterface: 0

    // Endpoint 0x03: EP3 OUT Bulk (7 bytes) - CDC Data OUT
    7, 0x05, 0x03, 0x02, 32, 0, 0,

    // Endpoint 0x83: EP3 IN Bulk (7 bytes) - CDC Data IN
    7, 0x05, 0x83, 0x02, 64, 0, 0,

    // --- Interface 2: CDC Control (9 bytes) ---
    9,              // bLength
    0x04,           // bDescriptorType: INTERFACE
    2, 0,           // bInterfaceNumber: 2, bAlternateSetting: 0
    1,              // bNumEndpoints: 1
    0x02,           // bInterfaceClass: 2 (Communications)
    0x02,           // bInterfaceSubClass: 2 (Abstract Control Model)
    0x01,           // bInterfaceProtocol: 1 (AT-commands)
    0,              // iInterface: 0

    // CDC Header Functional Descriptor (5 bytes)
    5, 0x24, 0x00, 0x10, 0x01,

    // CDC Call Management Functional Descriptor (5 bytes)
    5, 0x24, 0x01, 0x00, 0x01,

    // CDC ACM Functional Descriptor (4 bytes)
    4, 0x24, 0x02, 0x02,

    // CDC Union Functional Descriptor (5 bytes)
    5, 0x24, 0x06, 0x02, 0x01,

    // Endpoint 0x84: EP4 IN Interrupt (7 bytes)
    7, 0x05, 0x84, 0x03, 32, 0, 1,
};

// UTF-16LE String Descriptors
static const uint8_t _strLangID[] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t _strManuf[]  = { 14, 0x03, 'w',0, 'c',0, 'h',0, '.',0, 'c',0, 'n',0 };
static const uint8_t _strProd[]   = { 18, 0x03, 'W',0, 'C',0, 'H',0, '-',0, 'L',0, 'i',0, 'n',0, 'k',0 };
static const uint8_t _strSerial[] = { 26, 0x03, 'B',0, 'C',0, '5',0, 'D',0, 'C',0, '2',0, 'A',0, '7',0, '7',0, 'F',0, '0',0, '4',0 };
static const uint8_t _strFunc[]   = { 18, 0x03, 'W',0, 'C',0, 'H',0, '-',0, 'L',0, 'i',0, 'n',0, 'k',0 };

// ============================================================================
// Multi-Packet EP0 TX & CDC Control State
// ============================================================================
static struct
{
    const uint8_t* ptr;
    size_t         rem;
    uint8_t        zlp;
} _ep0_tx = {0, 0, 0};

// Default CDC Line Coding: 115200 8N1 (0x0001C200 = 115200)
static uint8_t _cdc_line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08 };
static uint8_t _ep0_expect_out_data = 0;

static void ep0_start_tx(const uint8_t* data, size_t desc_len, size_t req_len)
{
    size_t total  = (req_len < desc_len) ? req_len : desc_len;
    _ep0_tx.ptr   = data;
    _ep0_tx.rem   = total;
    _ep0_tx.zlp   = (total > 0 && (total % EP0_MAX_PKT == 0) && (req_len > total)) ? 1 : 0;
    size_t sent   = write_buffer(0, _ep0_tx.ptr, _ep0_tx.rem);
    _ep0_tx.ptr  += sent;
    _ep0_tx.rem  -= sent;
}
// ============================================================================
// Public Send / Receive Functions
// ============================================================================
// Send packet on a specific IN endpoint:
//   ep = 1 -> WCH-Link Debugger Reply IN (0x81)
//   ep = 2 -> WCH-Link Debugger Data IN (0x82)
//   ep = 3 -> CDC Data IN (0x83)
//   ep = 4 -> CDC Interrupt IN (0x84)
size_t usb_send_ep(uint8_t ep, const uint8_t* buf, size_t len)
{
    if (_usb_state != USB_CONFIGURED)
        return 0;
    if (usb_ep_get_stat_tx(ep) != USB_EP_STAT_NAK)
        return 0;
    len = write_buffer(ep, buf, len);
    usb_ep_set_stat_tx(ep, USB_EP_STAT_VALID);
    return len;
}



// Backward-compatible wrapper (defaults to EP3 CDC Data IN)
size_t usb_send(const uint8_t* buf, size_t len)
{
    return usb_send_ep(3, buf, len);
}



static void handle_ep0(void);






// Poll USB events; when OUT data arrives, sets ep_out to:
//   1 -> WCH-Link CMD OUT (0x01)
//   2 -> WCH-Link DATA OUT (0x02)
//   3 -> CDC Data OUT (0x03)
size_t usb_recv_ep(uint8_t *ep_out, uint8_t *buf, size_t sz)
{
    uint16_t istr = USB.ISTR; // get the USB interrupt status register
    USB.ISTR &= ~(USB_ISTR_SOF | USB_ISTR_ESOF | USB_ISTR_ERR | USB_ISTR_PMAOVR);  //clear relevant status bits

    if (istr & USB_ISTR_RESET)  // if a USB Reset is detected, do it
    {
        USB.ISTR &= ~(USB_ISTR_RESET | USB_ISTR_WKUP | USB_ISTR_SUSP);
        USB.CNTR &= ~(USB_CNTR_RESUME | USB_CNTR_FSUSP | USB_CNTR_LPMODE | USB_CNTR_PDWN | USB_CNTR_FRES);
        usb_ep_config(0, USB_EP_TYPE_CONTROL, 0);
        usb_ep_set_stat_tx(0, USB_EP_STAT_STALL);
        usb_ep_set_stat_rx(0, USB_EP_STAT_STALL);
        for (int i = 1; i < 8; ++i)
        {
            usb_ep_reset(i);
        }
        _ep0_tx.rem          = 0;
        _ep0_tx.zlp          = 0;
        _ep0_expect_out_data = 0;
        usb_daddr_set_add(0);
        USB.DADDR |= USB_DADDR_EF;
        _usb_state = USB_DEFAULT;
        return 0;
    }
    if (istr & USB_ISTR_CTR) // if correct transfer is set
    {
        uint8_t ep = usb_istr_get_ep_id(); // get the endpoint that caused it
        if (ep == 0) // if control transfer, handle it
        {
            handle_ep0();
            return 0;
        }
        if (USB.EPR[ep] & USB_EPRx_CTR_TX) //if transmit ep, do it
        {
            usb_ep_clr_ctr_tx(ep);
        }
        if (USB.EPR[ep] & USB_EPRx_CTR_RX) // if receive ep, get the data
        {
            usb_ep_clr_ctr_rx(ep);
            size_t len = read_buffer(ep, buf, sz);
            usb_ep_set_stat_rx(ep, USB_EP_STAT_VALID); // re-arm endpoint
            if (ep_out != NULL)
            {
                *ep_out = ep;
            }
            return len;
        }
    }
    return 0;
}


size_t usb_recv(uint8_t* buf, size_t sz)
{
    uint8_t dummy_ep = 0;
    return usb_recv_ep(&dummy_ep, buf, sz);
}
// ============================================================================
// Standard & Class Request Handling
// ============================================================================
enum
{
    REQ_TYPE_TX        = 1 << 7,
    REQ_TYPE_CLASS     = 1 << 5,
    REQ_TYPE_INTERFACE = 0x01,
    REQ_TYPE_ENDPOINT  = 0x02,
    REQ_GET_STATUS        = (0 << 8) | REQ_TYPE_TX,
    REQ_CLR_FEATURE       = (1 << 8),
    REQ_SET_FEATURE       = (3 << 8),
    REQ_SET_ADDRESS       = (5 << 8),
    REQ_GET_DESCRIPTOR    = (6 << 8) | REQ_TYPE_TX,
    REQ_GET_CONFIGURATION = (8 << 8) | REQ_TYPE_TX,
    REQ_SET_CONFIGURATION = (9 << 8),
    REQ_GET_INTERFACE     = (10 << 8) | REQ_TYPE_TX | REQ_TYPE_INTERFACE,
    REQ_SET_INTERFACE     = (11 << 8) | REQ_TYPE_INTERFACE,
    REQ_GET_STATUS_INTERFACE  = REQ_GET_STATUS | REQ_TYPE_INTERFACE,
    REQ_CLR_FEATURE_INTERFACE = REQ_CLR_FEATURE | REQ_TYPE_INTERFACE,
    REQ_SET_FEATURE_INTERFACE = REQ_SET_FEATURE | REQ_TYPE_INTERFACE,
    REQ_GET_STATUS_ENDPOINT  = REQ_GET_STATUS | REQ_TYPE_ENDPOINT,
    REQ_CLR_FEATURE_ENDPOINT = REQ_CLR_FEATURE | REQ_TYPE_ENDPOINT,
    REQ_SET_FEATURE_ENDPOINT = REQ_SET_FEATURE | REQ_TYPE_ENDPOINT,
// CDC ACM Class Requests (Interface 2)
    REQ_CDC_SET_LINE_CODING        = (0x20 << 8) | REQ_TYPE_CLASS | REQ_TYPE_INTERFACE,
    REQ_CDC_GET_LINE_CODING        = (0x21 << 8) | REQ_TYPE_TX | REQ_TYPE_CLASS | REQ_TYPE_INTERFACE,
    REQ_CDC_SET_CONTROL_LINE_STATE = (0x22 << 8) | REQ_TYPE_CLASS | REQ_TYPE_INTERFACE,
};
static struct
{
    uint16_t req;
    uint16_t val;
    uint16_t idx;
    uint16_t len;
} _ctrl_req = {0, 0, 0, 0};
static void configure_wch_link_endpoints(void)
{
// EP1: 0x81 WCH-Link Debugger RSP IN + 0x01 WCH-Link Debugger CMD OUT (Bulk)
    usb_ep_config(1, USB_EP_TYPE_BULK, 0x01);
    usb_ep_clr_dtog_tx(1);
    usb_ep_clr_dtog_rx(1);
    usb_ep_set_stat_tx(1, USB_EP_STAT_NAK);
    usb_ep_set_stat_rx(1, USB_EP_STAT_VALID);
// EP2: 0x82 WCH-Link Debugger DATA IN + 0x02 WCH-Link Debugger DATA OUT (Bulk)
    usb_ep_config(2, USB_EP_TYPE_BULK, 0x02);
    usb_ep_clr_dtog_tx(2);
    usb_ep_clr_dtog_rx(2);
    usb_ep_set_stat_tx(2, USB_EP_STAT_NAK);
    usb_ep_set_stat_rx(2, USB_EP_STAT_VALID);
// EP3: 0x83 CDC Data IN + 0x03 CDC Data OUT (Bulk)
    usb_ep_config(3, USB_EP_TYPE_BULK, 0x03);
    usb_ep_clr_dtog_tx(3);
    usb_ep_clr_dtog_rx(3);
    usb_ep_set_stat_tx(3, USB_EP_STAT_NAK);
    usb_ep_set_stat_rx(3, USB_EP_STAT_VALID);
// EP4: 0x84 CDC Notification IN (Interrupt)
    usb_ep_config(4, USB_EP_TYPE_INTERRUPT, 0x04);
    usb_ep_clr_dtog_tx(4);
    usb_ep_set_stat_tx(4, USB_EP_STAT_NAK);
    usb_ep_set_stat_rx(4, USB_EP_STAT_DISABLED);
}
static int handle_set_request(void)
{
    switch (_ctrl_req.req)
    {
    case REQ_SET_ADDRESS:
        return (_usb_state != USB_CONFIGURED) && (_ctrl_req.val < 128) && (_ctrl_req.idx == 0);
    case REQ_SET_CONFIGURATION:
        switch (_usb_state)
        {
        case USB_ADDRESS:
            if (_ctrl_req.val == 1)
            {
                configure_wch_link_endpoints();
                _usb_state = USB_CONFIGURED;
                return 1;
            }
            return (_ctrl_req.val == 0);
        case USB_CONFIGURED:
            if (_ctrl_req.val == 0)
            {
                for (int i = 1; i <= 4; ++i)
                {
                    usb_ep_reset(i);
                }
                _usb_state = USB_ADDRESS;
                return 1;
            }
            return (_ctrl_req.val == 1);
        default:
            break;
        }
        return 0;
    case REQ_SET_INTERFACE:
        return (_usb_state == USB_CONFIGURED) && (_ctrl_req.idx < 3);
    case REQ_CDC_SET_CONTROL_LINE_STATE:
        return (_ctrl_req.idx == 2);
    case REQ_CLR_FEATURE_ENDPOINT:
    {
        uint8_t ep = _ctrl_req.idx & 0x0F;
        if ((_usb_state != USB_CONFIGURED) || (ep < 1) || (ep > 4))
            return 0;
        if (_ctrl_req.idx & 0x80)
        {
            usb_ep_set_stat_tx(ep, USB_EP_STAT_NAK);
            usb_ep_clr_dtog_tx(ep);
        }
        else
        {
            usb_ep_set_stat_rx(ep, USB_EP_STAT_VALID);
            usb_ep_clr_dtog_rx(ep);
        }
        return 1;
    }
    case REQ_SET_FEATURE_ENDPOINT:
    {
        uint8_t ep = _ctrl_req.idx & 0x0F;
        if ((_usb_state != USB_CONFIGURED) || (ep < 1) || (ep > 4))
            return 0;
        if (_ctrl_req.idx & 0x80)
            usb_ep_set_stat_tx(ep, USB_EP_STAT_STALL);
        else
            usb_ep_set_stat_rx(ep, USB_EP_STAT_STALL);
        return 1;
    }
    }
    return 0;
}
static int handle_get_request(void)
{
    uint8_t data[2] = {0, 0};
    switch (_ctrl_req.req)
    {
    case REQ_GET_DESCRIPTOR:
        switch (_ctrl_req.val)
        {
        case 0x0100:
            ep0_start_tx(_deviceDescriptor, sizeof(_deviceDescriptor), _ctrl_req.len);
            return 1;
        case 0x0200:
            ep0_start_tx(_configDescriptor, sizeof(_configDescriptor), _ctrl_req.len);
            return 1;
        case 0x0300:
            ep0_start_tx(_strLangID, sizeof(_strLangID), _ctrl_req.len);
            return 1;
        case 0x0301:
            ep0_start_tx(_strManuf, sizeof(_strManuf), _ctrl_req.len);
            return 1;
        case 0x0302:
            ep0_start_tx(_strProd, sizeof(_strProd), _ctrl_req.len);
            return 1;
        case 0x0303:
            ep0_start_tx(_strSerial, sizeof(_strSerial), _ctrl_req.len);
            return 1;
        case 0x0304:
            ep0_start_tx(_strFunc, sizeof(_strFunc), _ctrl_req.len);
            return 1;
        default:
            return 0;
        }
    case REQ_CDC_GET_LINE_CODING:
        if (_ctrl_req.idx != 2)
            return 0;
        ep0_start_tx(_cdc_line_coding, sizeof(_cdc_line_coding), _ctrl_req.len);
        return 1;
    case REQ_GET_STATUS:
        if ((_usb_state == USB_DEFAULT) || (_ctrl_req.val != 0) || (_ctrl_req.idx != 0) || (_ctrl_req.len != 2))
            return 0;
        break;
    case REQ_GET_STATUS_INTERFACE:
        if ((_usb_state == USB_DEFAULT) || (_ctrl_req.val != 0) || (_ctrl_req.idx >= 3) || (_ctrl_req.len != 2))
            return 0;
        break;
    case REQ_GET_STATUS_ENDPOINT:
    {
        uint8_t ep = _ctrl_req.idx & 0x0F;
        if ((_usb_state == USB_DEFAULT) || (_ctrl_req.val != 0) || (_ctrl_req.len != 2) || (ep > 4))
            return 0;
        if (_ctrl_req.idx & 0x80)
            data[0] = (usb_ep_get_stat_tx(ep) == USB_EP_STAT_STALL) ? 1 : 0;
        else
            data[0] = (usb_ep_get_stat_rx(ep) == USB_EP_STAT_STALL) ? 1 : 0;
        break;
    }
    case REQ_GET_CONFIGURATION:
        if ((_usb_state == USB_DEFAULT) || (_ctrl_req.len != 1))
            return 0;
        data[0] = (_usb_state == USB_CONFIGURED) ? 1 : 0;
        break;
    case REQ_GET_INTERFACE:
        if ((_usb_state != USB_CONFIGURED) || (_ctrl_req.idx >= 3) || (_ctrl_req.len != 1))
            return 0;
        break;
    default:
        return 0;
    }
    ep0_start_tx(data, _ctrl_req.len, _ctrl_req.len);
    return 1;
}


static void handle_ep0(void)
{
    switch (USB.EPR[0] & (USB_EPRx_CTR_RX | USB_EPRx_SETUP | USB_EPRx_CTR_TX))
    {
    case USB_EPRx_CTR_RX | USB_EPRx_SETUP:
    {
        if (usb_ep_get_rx_count(0) != 8)
            break;
        const uint16_t* src  = usb_ep_rx_buf(0);
        _ctrl_req.req        = src[0];
        _ctrl_req.val        = src[2];
        _ctrl_req.idx        = src[4];
        _ctrl_req.len        = src[6];
        usb_ep_clr_ctr_rx(0);
        _ep0_tx.rem          = 0;
        _ep0_tx.zlp          = 0;
        _ep0_expect_out_data = 0;
// Handle DATA-OUT control transfer (CDC SET_LINE_CODING: 7 bytes from host)
        if ((_ctrl_req.len > 0) && !(_ctrl_req.req & REQ_TYPE_TX))
        {
            if ((_ctrl_req.req == REQ_CDC_SET_LINE_CODING) && (_ctrl_req.idx == 2) && (_ctrl_req.len == 7))
            {
                _ep0_expect_out_data = 1;
                usb_ep_set_stat_rx(0, USB_EP_STAT_VALID);
                return;
            }
            break;
        }
        if (_ctrl_req.len == 0)
        {
            if (!handle_set_request())
                break;
            usb_ep_set_tx_count(0, 0); // ZLP status-in reply
        }
        else
        {
            if (!handle_get_request())
                break;
        }
        usb_ep_set_stat_tx(0, USB_EP_STAT_VALID);
        return;
    }
    case USB_EPRx_CTR_TX:
        usb_ep_clr_ctr_tx(0);
        if (_ctrl_req.len == 0)
        {
            if (_ctrl_req.req == REQ_SET_ADDRESS)
            {
                usb_daddr_set_add(_ctrl_req.val);
                USB.DADDR |= USB_DADDR_EF;
                _usb_state = (_ctrl_req.val == 0) ? USB_DEFAULT : USB_ADDRESS;
            }
        }
        else if (_ep0_tx.rem > 0)
        {
// Send next chunk of multi-packet descriptor
            size_t sent  = write_buffer(0, _ep0_tx.ptr, _ep0_tx.rem);
            _ep0_tx.ptr += sent;
            _ep0_tx.rem -= sent;
            usb_ep_set_stat_tx(0, USB_EP_STAT_VALID);
        }
        else if (_ep0_tx.zlp)
        {
            _ep0_tx.zlp = 0;
            usb_ep_set_tx_count(0, 0);
            usb_ep_set_stat_tx(0, USB_EP_STAT_VALID);
        }
        else if (_ctrl_req.req & REQ_TYPE_TX)
        {
// All DATA-IN chunks sent -> arm EP0 OUT for host Status ZLP
            usb_ep_set_stat_rx(0, USB_EP_STAT_VALID);
        }
        return;
    case USB_EPRx_CTR_RX:
        usb_ep_clr_ctr_rx(0);
        if (_ep0_expect_out_data)
        {
// Read 7-byte CDC line coding payload (baud rate, stop bits, parity, data bits)
            _ep0_expect_out_data = 0;
            read_buffer(0, _cdc_line_coding, sizeof(_cdc_line_coding));
// Send 0-byte Status IN ZLP
            usb_ep_set_tx_count(0, 0);
            usb_ep_set_stat_tx(0, USB_EP_STAT_VALID);
            return;
        }
// Otherwise this is the 0-byte Status OUT ZLP from the host after a GET request
        if (usb_ep_get_rx_count(0) != 0)
            break;
        return;
    }
// Unhandled or invalid request -> STALL
    usb_ep_set_stat_rx(0, USB_EP_STAT_STALL);
    usb_ep_set_stat_tx(0, USB_EP_STAT_STALL);
}