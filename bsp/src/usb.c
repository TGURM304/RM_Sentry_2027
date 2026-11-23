#include "bsp/usb.h"
#include "bsp/sys.h"
#include "ring.h"
#include "usb_dwc2_param.h"
#include "usbd_cdc_acm.h"
#include "usbd_core.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

enum { USB_BUS_ID = 0, USB_PACKET_SIZE = 64, CDC_OUT = 1, CDC_IN = 0x81, CDC_INT = 0x82 };
enum { USB_RX_FIFO_WORDS = 5 + 8 + 64 / 4 + 1 + 2 * 8 + 1, USB_TX_FIFO_WORDS = 16 };
static bool initialized;
static char serial_number[16];

typedef enum {
    USB_TX_IDLE,
    USB_TX_ACTIVE,
    USB_TX_ZLP,
} usb_tx_state_e;

static void serial_append_hex(char *dst, uint32_t value, uint8_t digits) {
    for (uint8_t index = 0; index < digits; index++) {
        const uint8_t digit = (uint8_t) (value >> 28U);
        dst[index] = digit < 10U
            ? (char) ('0' + (char) digit)
            : (char) ('A' + (char) digit - 10);
        value <<= 4U;
    }
}


static void make_serial_number(void) {
    serial_append_hex(serial_number, HAL_GetUIDw0() + HAL_GetUIDw2(), 8);
    serial_append_hex(serial_number + 8, HAL_GetUIDw1(), 4);
    memcpy(serial_number + 12, "1SN", 4);
}

static bool ep_supported(const struct dwc2_hw_params *hw, uint8_t ep) {
    const uint8_t idx = ep & 0x7fU;
    return idx <= hw->num_dev_ep && idx <= 7 &&
        ((hw->dev_ep_dirs >> (2U * idx)) & (ep & 0x80U ? 2U : 1U)) == 0;
}

static bool validate_fifo(void) {
    struct dwc2_hw_params hw;
    dwc2_get_hwparams(USB_OTG_HS_PERIPH_BASE, &hw);
    if (hw.num_dev_in_eps < 2 || !hw.en_multiple_tx_fifo || !hw.enable_dynamic_fifo ||
        USB_RX_FIFO_WORDS + 3 * USB_TX_FIFO_WORDS > hw.total_fifo_size ||
        (USB_OTG_HS->GRXFSIZ & 0xffffU) < USB_RX_FIFO_WORDS) return false;
    return ep_supported(&hw, CDC_IN) && ep_supported(&hw, CDC_OUT) && ep_supported(&hw, CDC_INT) &&
           (USB_OTG_HS->DIEPTXF0_HNPTXFSIZ >> 16) >= USB_TX_FIFO_WORDS &&
           (USB_OTG_HS->DIEPTXF[0] >> 16) >= USB_TX_FIFO_WORDS &&
           (USB_OTG_HS->DIEPTXF[1] >> 16) >= USB_TX_FIFO_WORDS;
}

typedef struct {
    struct usbd_interface control;
    struct usbd_interface data;
    struct usbd_endpoint out;
    struct usbd_endpoint in;
    bsp_frame_ring_t tx_queue;
    USB_MEM_ALIGNX uint8_t tx_buffer[BSP_USB_CDC_BUFFER_SIZE];
    USB_MEM_ALIGNX uint8_t rx_buffer[2][USB_PACKET_SIZE];
    struct cdc_line_coding line_coding;
    bsp_usb_cdc_callback_t callback;
    usb_tx_state_e tx_state;
    uint16_t tx_length;
    uint8_t rx_active;
    bool ready;
    uint32_t session;
} cdc_channel_t;

static cdc_channel_t cdc;

static void cdc_reset(cdc_channel_t *channel) {
    bsp_frame_ring_reset(&channel->tx_queue);
    channel->tx_state = USB_TX_IDLE;
    channel->tx_length = 0;
}

static int cdc_start_write(cdc_channel_t *channel) {
    return usbd_ep_start_write(
        USB_BUS_ID,
        channel->in.ep_addr,
        channel->tx_buffer,
        channel->tx_length
    );
}

static void cdc_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes) {
    (void) busid;
    cdc_channel_t *const channel = &cdc;
    const uint8_t completed = channel->rx_active;
    channel->rx_active ^= 1U;

    const int read_status = usbd_ep_start_read(
        USB_BUS_ID,
        channel->out.ep_addr,
        channel->rx_buffer[channel->rx_active],
        USB_PACKET_SIZE
    );
    if (read_status != 0) {
        const unsigned long state = bsp_sys_enter_critical();
        channel->ready = false;
        bsp_sys_exit_critical(state);
    }
    if (nbytes <= USB_PACKET_SIZE && nbytes > 0 && channel->callback != NULL) {
        channel->callback(
            channel->rx_buffer[completed],
            nbytes
        );
    }
}

static void cdc_in_callback(uint8_t busid, uint8_t ep, uint32_t nbytes) {
    (void) busid;
    (void) nbytes;
    cdc_channel_t *const channel = &cdc;

    const unsigned long state = bsp_sys_enter_critical();
    int status = 0;
    if (channel->tx_state == USB_TX_ACTIVE && channel->tx_length % USB_PACKET_SIZE == 0) {
        channel->tx_state = USB_TX_ZLP;
        status = usbd_ep_start_write(USB_BUS_ID, ep, NULL, 0);
    } else if (channel->tx_state != USB_TX_IDLE) {
        if (bsp_frame_ring_pop(&channel->tx_queue, channel->tx_buffer, &channel->tx_length)) {
            channel->tx_state = USB_TX_ACTIVE;
            status = cdc_start_write(channel);
        } else {
            channel->tx_state = USB_TX_IDLE;
        }
    }
    if (status != 0) cdc_reset(channel);
    bsp_sys_exit_critical(state);
}

static bool open_ep(uint8_t busid, uint8_t ep, uint8_t type, uint16_t mps) {
    const struct usb_endpoint_descriptor desc = {
        .bEndpointAddress = ep, .bmAttributes = type, .wMaxPacketSize = mps,
    };
    return usbd_ep_open(busid, &desc) == 0;
}

static bool stop_ep(uint8_t busid, uint8_t ep) {
    const uintptr_t USBx_BASE = USB_OTG_HS_PERIPH_BASE;
    const unsigned index = ep & 0x7fU;
    if (ep & 0x80U) USBx_DEVICE->DIEPEMPMSK &= ~(1UL << index);
    if (usbd_ep_close(busid, ep) != 0) return false;
    if (ep & 0x80U) {
        if (USBx_INEP(index)->DIEPCTL & USB_OTG_DIEPCTL_EPENA) return false;
        USBx_INEP(index)->DIEPINT = USB_OTG_DIEPINT_XFRC | USB_OTG_DIEPINT_EPDISD;
    } else {
        if (USBx_OUTEP(index)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) return false;
        USBx_OUTEP(index)->DOEPINT = USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_EPDISD;
    }
    return true;
}

static bool reset_bulk(uint8_t busid, uint8_t out, uint8_t in, uint8_t event) {
    /* RESET clears the DWC2 transfer records. DEINIT stops the controller. */
    if (event == USBD_EVENT_RESET || event == USBD_EVENT_DEINIT) return true;
    const bool stopped_in = stop_ep(busid, in);
    if (!stop_ep(busid, out) || !stopped_in) return false;
    if (event != USBD_EVENT_CONFIGURED && event != USBD_EVENT_SET_INTERFACE) return true;
    return open_ep(busid, out, USB_ENDPOINT_TYPE_BULK, USB_PACKET_SIZE) &&
           open_ep(busid, in, USB_ENDPOINT_TYPE_BULK, USB_PACKET_SIZE);
}

static void cdc_event(uint8_t busid, cdc_channel_t *channel, uint8_t event) {
    channel->ready = false;
    channel->session++;
    if (!reset_bulk(busid, channel->out.ep_addr, channel->in.ep_addr, event)) return;
    cdc_reset(channel);
    if (event == USBD_EVENT_CONFIGURED || event == USBD_EVENT_SET_INTERFACE) {
        channel->rx_active = 0;
        channel->ready = usbd_ep_start_read(busid, channel->out.ep_addr,
                                            channel->rx_buffer[0], USB_PACKET_SIZE) == 0;
    }
}

static void interface_event(uint8_t busid, uint8_t event, void *arg) {
    if (event != USBD_EVENT_SET_INTERFACE || !arg) return;
    const struct usb_interface_descriptor *desc = arg;
    if (desc->bAlternateSetting != 0) return;
    if (desc->bInterfaceNumber == 1) cdc_event(busid, &cdc, event);
    else if (desc->bInterfaceNumber == 0) (void) open_ep(busid, CDC_INT, USB_ENDPOINT_TYPE_INTERRUPT, 8);
}

static void event_handler(uint8_t busid, uint8_t event) {
    if (event != USBD_EVENT_CONFIGURED && event != USBD_EVENT_ERROR &&
        event != USBD_EVENT_RESET && event != USBD_EVENT_DISCONNECTED &&
        event != USBD_EVENT_DEINIT) return;
    cdc_event(busid, &cdc, event);
}

static const uint8_t device_descriptor[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0xef, 2, 1, 0x0483, 0x5741, 0x0210, 1)
};
static const uint8_t config_descriptor[] = {
    USB_CONFIG_DESCRIPTOR_INIT(9 + CDC_ACM_DESCRIPTOR_LEN, 2, 1, USB_CONFIG_BUS_POWERED, 100),
    CDC_ACM_DESCRIPTOR_INIT(0, CDC_INT, CDC_OUT, CDC_IN, USB_PACKET_SIZE, 5),
    0
};

static const uint8_t *device_descriptor_callback(uint8_t speed) {
    (void) speed;
    return device_descriptor;
}

static const uint8_t *config_descriptor_callback(uint8_t speed) {
    (void) speed;
    return config_descriptor;
}

static const char *string_descriptor_callback(uint8_t speed, uint8_t index) {
    (void) speed;
    switch (index) {
        case 0: return "\x09\x04";
        case 1: return "trobot";
        case 2: return "dm-mc02";
        case 3: return serial_number;
        case 5: return "trobot cdc";
        default: return NULL;
    }
}

static struct usb_descriptor descriptor = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback,
};

bsp_status_t bsp_usb_init(void) {
    if (initialized) return BSP_STATUS_OK;
    /* Inspect reset FIFO depths before CherryUSB programs them or enables the USB IRQ. */
    __HAL_RCC_USB_OTG_HS_CLK_ENABLE();
    __HAL_RCC_USB_OTG_HS_FORCE_RESET();
    __HAL_RCC_USB_OTG_HS_RELEASE_RESET();
    if (!validate_fifo()) {
        __HAL_RCC_USB_OTG_HS_CLK_DISABLE();
        return BSP_STATUS_ERROR;
    }
    make_serial_number();
    usbd_desc_register(USB_BUS_ID, &descriptor);
    cdc.line_coding = (struct cdc_line_coding) {115200, 0, 0, 8};
    cdc.out = (struct usbd_endpoint) {.ep_addr = CDC_OUT, .ep_cb = cdc_out_callback};
    cdc.in = (struct usbd_endpoint) {.ep_addr = CDC_IN, .ep_cb = cdc_in_callback};
    usbd_add_interface(USB_BUS_ID, usbd_cdc_acm_init_intf(USB_BUS_ID, &cdc.control));
    usbd_add_interface(USB_BUS_ID, usbd_cdc_acm_init_intf(USB_BUS_ID, &cdc.data));
    cdc.control.notify_handler = interface_event;
    cdc.data.notify_handler = interface_event;
    usbd_add_endpoint(USB_BUS_ID, &cdc.out);
    usbd_add_endpoint(USB_BUS_ID, &cdc.in);
    if (usbd_initialize(USB_BUS_ID, USB_OTG_HS_PERIPH_BASE, event_handler) != 0) {
        (void) usbd_deinitialize(USB_BUS_ID);
        return BSP_STATUS_ERROR;
    }
    initialized = true;
    return BSP_STATUS_OK;
}

bsp_status_t bsp_usb_cdc_send(const uint8_t *data, uint16_t len) {
    if (data == NULL || len == 0 || len > BSP_USB_CDC_BUFFER_SIZE) {
        return BSP_STATUS_ERROR;
    }
    cdc_channel_t *const channel = &cdc;
    bsp_status_t status = BSP_STATUS_OK;
    const unsigned long state = bsp_sys_enter_critical();
    if (!channel->ready || !usb_device_is_configured(USB_BUS_ID) || usb_device_is_suspend(USB_BUS_ID)) {
        status = BSP_STATUS_OFFLINE;
    } else if (channel->tx_state == USB_TX_IDLE) {
        memcpy(channel->tx_buffer, data, len);
        channel->tx_length = (uint16_t) len;
        if (cdc_start_write(channel) == 0) channel->tx_state = USB_TX_ACTIVE;
        else status = BSP_STATUS_ERROR;
    } else if (!bsp_frame_ring_push(&channel->tx_queue, data, (uint16_t) len)) {
        status = BSP_STATUS_BUSY;
    }
    bsp_sys_exit_critical(state);
    return status;
}

bsp_status_t bsp_usb_cdc_printf(const char *fmt, ...) {
    if (fmt == NULL) return BSP_STATUS_ERROR;
    va_list args;
    va_start(args, fmt);
    uint8_t buffer[BSP_USB_CDC_BUFFER_SIZE];
    const int len = vsnprintf((char *) buffer, sizeof(buffer), fmt, args);
    va_end(args);
    if (len <= 0) return BSP_STATUS_ERROR;
    return bsp_usb_cdc_send(buffer, len < (int) sizeof(buffer) ? (uint16_t) len : sizeof(buffer) - 1U);
}

bsp_status_t bsp_usb_cdc_set_callback(bsp_usb_cdc_callback_t callback) {
    if (!callback) return BSP_STATUS_ERROR;
    const unsigned long state = bsp_sys_enter_critical();
    const bool busy = cdc.callback && cdc.callback != callback;
    if (!busy) cdc.callback = callback;
    bsp_sys_exit_critical(state);
    return busy ? BSP_STATUS_BUSY : BSP_STATUS_OK;
}

uint32_t bsp_usb_cdc_session(void) {
    const unsigned long state = bsp_sys_enter_critical();
    const uint32_t session = cdc.session;
    bsp_sys_exit_critical(state);
    return session;
}

void dwc2_get_user_fifo_config(uint32_t reg_base, struct usb_dwc2_user_fifo_config *config) {
    (void) reg_base;
    *config = (struct usb_dwc2_user_fifo_config) { .device_rx_fifo_size = USB_RX_FIFO_WORDS };
    for (uint8_t ep = 0; ep <= 2; ep++) config->device_tx_fifo_size[ep] = USB_TX_FIFO_WORDS;
}

void usbd_cdc_acm_set_line_coding(uint8_t busid, uint8_t intf, struct cdc_line_coding *coding) {
    (void) busid;
    (void) intf;
    cdc.line_coding = *coding;
}

void usbd_cdc_acm_get_line_coding(uint8_t busid, uint8_t intf, struct cdc_line_coding *coding) {
    (void) busid;
    (void) intf;
    *coding = cdc.line_coding;
}
