/*
  usb_stream.c - grblHAL stream over the ClearCore USB CDC port

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include "driver.h"
#include "clearcore_shim.h"
#include "grbl/protocol.h"

#define TX_ABORT_CYCLES (120000UL * 5) // 5 ms

static stream_rx_buffer_t rxbuf = {0};
static on_execute_realtime_ptr on_execute_realtime;
static enqueue_realtime_command_ptr enqueue_realtime_command = protocol_enqueue_realtime_command;

// PendSV fills the ring and runs realtime commands, which may flush it. Foreground changes
// to the ring keep it out with BASEPRI: USB and the sample interrupt are not held off, and
// the library enabling interrupts (PRIMASK) unconditionally does not break the lock.
static inline uint32_t rx_lock (void)
{
    uint32_t basepri = __get_BASEPRI();

    __set_BASEPRI(((1U << __NVIC_PRIO_BITS) - 1) << (8 - __NVIC_PRIO_BITS));
    __DSB();
    __ISB();

    return basepri;
}

static inline void rx_unlock (uint32_t basepri)
{
    __set_BASEPRI(basepri);
}

static uint16_t rx_count (void)
{
    uint_fast16_t tail = rxbuf.tail, head = rxbuf.head;

    return (uint16_t)BUFCOUNT(head, tail, RX_BUFFER_SIZE);
}

static uint16_t rx_free (void)
{
    return (uint16_t)((RX_BUFFER_SIZE - 1) - rx_count());
}

// Called from PendSV, the only reader of the USB port except rx_flush().
// Characters are left in the USB buffers, holding off the host, when there is no room.
void usb_stream_poll (void)
{
    int32_t c;

    while(rx_free() && (c = cc_usb_getc()) != -1) {
        if(!enqueue_realtime_command((uint8_t)c)) {
            uint_fast16_t head = rxbuf.head;
            rxbuf.data[head] = (uint8_t)c;
            rxbuf.head = BUFNEXT(head, rxbuf);
        }
    }
}

// Drops characters still held by the USB code too.
static void rx_flush (void)
{
    uint32_t lock = rx_lock();

    while(cc_usb_getc() != -1);
    rxbuf.tail = rxbuf.head;

    rx_unlock(lock);
}

static void rx_cancel (void)
{
    uint32_t lock = rx_lock();
    uint_fast16_t head = rxbuf.head;

    rxbuf.data[head] = ASCII_CAN;
    rxbuf.tail = head;
    rxbuf.head = BUFNEXT(head, rxbuf);

    rx_unlock(lock);
}

// When a reset is pending output is abandoned rather than waited for, but not before the buffer
// has had time to drain: the alarm message of the event causing the reset has to get out.
static bool tx (uint8_t c)
{
    static bool aborting = false; // Kept between calls: one wait per pending reset.
    static uint32_t start = 0;

    while(cc_usb_connected()) {
        if(cc_usb_tx_free()) {
            cc_usb_putc(c);
            aborting = false;
            return true;
        }
        if(hal.stream_blocking_callback())
            aborting = false;
        else if(!aborting) {
            aborting = true;
            start = DWT->CYCCNT;
        } else if(DWT->CYCCNT - start > TX_ABORT_CYCLES)
            return false;
    }

    return false; // Not connected, drop.
}

static bool write_char (const uint8_t c)
{
    return tx(c);
}

static void write_s (const char *s)
{
    while(*s && tx((uint8_t)*s))
        s++;
}

static void write_n (const uint8_t *s, uint16_t length)
{
    while(length-- && tx(*s))
        s++;
}

static int32_t read_char (void)
{
    int32_t c = SERIAL_NO_DATA;

    if(rxbuf.tail != rxbuf.head) {

        uint32_t lock = rx_lock();
        uint_fast16_t tail = rxbuf.tail;

        if(tail != rxbuf.head) {
            c = (int32_t)rxbuf.data[tail];
            rxbuf.tail = BUFNEXT(tail, rxbuf);
        }

        rx_unlock(lock);
    }

    return c;
}

static bool suspend_input (bool suspend)
{
    uint32_t lock = rx_lock();
    bool ok = stream_rx_suspend(&rxbuf, suspend);

    rx_unlock(lock);

    return ok;
}

static bool enqueue_rt (uint8_t c)
{
    return enqueue_realtime_command(c);
}

static enqueue_realtime_command_ptr set_rt_handler (enqueue_realtime_command_ptr handler)
{
    enqueue_realtime_command_ptr prev = enqueue_realtime_command;

    if(handler)
        enqueue_realtime_command = handler;

    return prev;
}

// Foreground: reports the host opening or closing the port, the core then sends its banner.
static void linestate_poll (sys_state_t state)
{
    static bool connected = false;
    bool now = cc_usb_connected();

    if(now != connected) {
        connected = now;
        stream_usb_linestate_changed(0, (serial_linestate_t){ .dtr = now });
    }

    on_execute_realtime(state);
}

const io_stream_t *usb_stream_init (void)
{
    static const io_stream_t stream = {
        .type = StreamType_Serial,
        .instance = 0,
        .state = { .is_usb = On, .linestate_event = On },
        .is_connected = cc_usb_connected,
        .get_rx_buffer_free = rx_free,
        .get_rx_buffer_count = rx_count,
        .write = write_s,
        .write_char = write_char,
        .write_n = write_n,
        .enqueue_rt_command = enqueue_rt,
        .read = read_char,
        .reset_read_buffer = rx_flush,
        .cancel_read_buffer = rx_cancel,
        .suspend_read = suspend_input,
        .set_enqueue_rt_handler = set_rt_handler
    };

    on_execute_realtime = grbl.on_execute_realtime;
    grbl.on_execute_realtime = linestate_poll;

    cc_usb_open();

    return &stream;
}
